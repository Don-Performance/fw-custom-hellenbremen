#include "pch.h"

#include "board_learn_run.h"
#include "board_autotune.h"
#include "board_atIdleBase.h"
#include "table_helper.h"

#include <algorithm>

LearnRun learnRun;

template<>
const board_learn_run_state_s* getLiveData(size_t) {
	return &learnRun;
}

namespace {
// A cell with at least this share of the required weight was reached, even if not learned
constexpr float LEARN_RUN_REACHED_SHARE = 0.1f;
// The RPM counts as still rising while it gains at least this much within learnRunStallTime
constexpr float LEARN_RUN_STALL_RPM_DELTA = 50.0f;
// Time the ETB gets to reach the column target on top of the opening ramp before the run aborts
constexpr float LEARN_RUN_ARRIVAL_TIMEOUT_S = 3.0f;
// After the run the real grip counts as closed below this
constexpr float LEARN_RUN_GRIP_CLOSED = 3.0f;
// Longer ETB pauses are not ramped across
constexpr float LEARN_RUN_RAMP_MAX_DT = 0.1f;

float getRequiredCellWeight() {
	return std::max(config->learnRunCellWeight, 1.0f);
}
} // namespace

const char* getLearnRunAbortReasonName(LearnRunAbortReason reason) {
	switch (reason) {
		case LearnRunAbortReason::None:               return "none";
		case LearnRunAbortReason::UserCommand:        return "abort command";
		case LearnRunAbortReason::NotEnabled:         return "not enabled";
		case LearnRunAbortReason::VeAxisNotTps:       return "VE load axis not TPS";
		case LearnRunAbortReason::NoCells:            return "no cells in range";
		case LearnRunAbortReason::EngineNotRunning:   return "engine not running";
		case LearnRunAbortReason::NoGear:             return "neutral or unknown gear";
		case LearnRunAbortReason::ReservedGripOpened:     return "grip opened (unused)";
		case LearnRunAbortReason::ReservedGripRolledBack: return "grip rolled back (unused)";
		case LearnRunAbortReason::HandBrake:          return "front brake";
		case LearnRunAbortReason::FootBrake:          return "rear brake";
		case LearnRunAbortReason::Clutch:             return "clutch";
		case LearnRunAbortReason::RpmLimit:           return "RPM limit";
		case LearnRunAbortReason::TempLimit:          return "ETS limit";
		case LearnRunAbortReason::LeanLimit:          return "too lean";
		case LearnRunAbortReason::SensorInvalid:      return "sensor invalid";
		case LearnRunAbortReason::ThrottleTracking:   return "TPS not following target";
		case LearnRunAbortReason::AutotuneStopped:    return "autotune stopped";
		case LearnRunAbortReason::Shutdown:           return "shutdown";
		case LearnRunAbortReason::IdleAutotuneActive: return "idle autotune active";
		case LearnRunAbortReason::ReturnTimeout:      return "min RPM not reached in time";
		case LearnRunAbortReason::InvalidConfig:      return "RPM settings invalid";
	}

	return "unknown";
}

void LearnRun::requestStart() {
	m_startRequested = true;
}

// Also called from the CAN RX thread (brake, clutch) and on shutdown. Releases the throttle
// right away, everything else is left to update().
void LearnRun::requestAbort(LearnRunAbortReason reason) {
	if (!isActive()) {
		return;
	}

	m_throttleOverride = false;
	latchGrip();
	m_abortRequest     = reason;
}

// Ends the throttle override without handing the throttle to a grip that may still be open:
// the virtual pedal reads 0 (idle) until updateGripLatch() saw the real grip closed.
void LearnRun::latchGrip() {
	m_gripLatched = true;
	Sensor::setMockValue(SensorType::AcceleratorPedal, 0.0f, true);
}

// Slow callback
void LearnRun::updateGripLatch() {
	if (!m_gripLatched) {
		return;
	}

	// An invalid grip is left to rusEFI's own pedal fault handling (closed throttle)
	const auto grip = Sensor::get(SensorType::AcceleratorPedalPrimary);
	if (!grip || grip.Value < LEARN_RUN_GRIP_CLOSED) {
		m_gripLatched = false;
		applyVirtualPedal(false);
	}
}

// ETB thread, every ETB cycle
float LearnRun::adjustEtbTarget(float pedalTarget) {
	if (!m_throttleOverride) {
		m_rampActive = false;
		return pedalTarget;
	}

	const efitick_t nowNt = getTimeNowNt();
	if (!m_rampActive) {
		// Take over from wherever the throttle is
		m_rampActive = true;
		m_rampValue  = pedalTarget;
		m_rampTimer.reset(nowNt);
	}

	float dt = m_rampTimer.getElapsedSecondsAndReset(nowNt);
	if (dt < 0.0f || dt > LEARN_RUN_RAMP_MAX_DT) {
		dt = 0.0f;
	}

	// Opening is ramped, closing is immediate. The ETB target slew limit applies on top.
	const float target = m_throttleTarget;
	const float rate   = config->learnRunOpenRate;
	if (target > m_rampValue && rate > 0.0f) {
		m_rampValue = std::min(target, m_rampValue + rate * dt);
	} else {
		m_rampValue = target;
	}

	return m_rampValue;
}

// While the run holds the throttle, the filtered pedal reads a virtual value at least as open
// as the target (same approach as the idle autotune). Everything consuming DriverThrottleIntent
// (idle phase and idle ignition/VE, DFCO, engine braking) then sees an open grip instead of
// coasting. The real grip stays readable through AcceleratorPedalPrimary, see checkLimits().
void LearnRun::applyVirtualPedal(bool active) {
	if (active) {
		const float pedal = std::max({
			(float)m_throttleTarget,
			engineConfiguration->idlePidDeactivationTpsThreshold + 1.0f,
			engineConfiguration->coastingFuelCutTps + 1.0f,
		});
		Sensor::setMockValue(SensorType::AcceleratorPedal, clampPercentValue(pedal), true);
	} else if (!atIdleBaseState.isRunning()) {
		// A running idle autotune owns the virtual pedal now: leave its value in place
		Sensor::resetMockValue(SensorType::AcceleratorPedal);
	}
}

bool LearnRun::isActive() const {
	return m_state == LearnRunState::Returning || m_state == LearnRunState::Sweeping;
}

void LearnRun::onValidSample(const bilinear_cell_selection_s& selection) {
	// Only samples of the sweep count, once the throttle reached the column
	if (m_state != LearnRunState::Sweeping || !m_throttleArrived) {
		return;
	}

	m_cellWeight[selection.loadIdx0][selection.rpmIdx0] += selection.cell00Weight;
	m_cellWeight[selection.loadIdx0][selection.rpmIdx1] += selection.cell01Weight;
	m_cellWeight[selection.loadIdx1][selection.rpmIdx0] += selection.cell10Weight;
	m_cellWeight[selection.loadIdx1][selection.rpmIdx1] += selection.cell11Weight;
}

bool LearnRun::isCellInRun(size_t loadIdx, size_t rpmIdx) const {
	const uint16_t tps = config->veLoadBins[loadIdx];
	const uint16_t rpm = config->veRpmBins[rpmIdx];

	return tps >= config->learnRunMinTps && tps <= config->learnRunMaxTps
		&& rpm >= config->learnRunMinRpm && rpm <= config->learnRunMaxRpm;
}

bool LearnRun::isCellLearned(size_t loadIdx, size_t rpmIdx) const {
	return m_cellWeight[loadIdx][rpmIdx] >= getRequiredCellWeight();
}

LearnRunAbortReason LearnRun::checkStartConditions() const {
	if (!config->learnRunEnabled) {
		return LearnRunAbortReason::NotEnabled;
	}

	// The run holds TPS values from the VE load axis
	if (engineConfiguration->veOverrideMode != VE_TPS) {
		return LearnRunAbortReason::VeAxisNotTps;
	}

	// The sweep must turn around before the abort limit, and must have an RPM band to sweep
	if (config->learnRunAbortRpm <= config->learnRunMaxRpm || config->learnRunMinRpm >= config->learnRunMaxRpm) {
		return LearnRunAbortReason::InvalidConfig;
	}

	bool anyCell = false;
	for (size_t loadIdx = 0; loadIdx < VE_LOAD_COUNT && !anyCell; loadIdx++) {
		for (size_t rpmIdx = 0; rpmIdx < VE_RPM_COUNT; rpmIdx++) {
			if (isCellInRun(loadIdx, rpmIdx)) {
				anyCell = true;
				break;
			}
		}
	}
	if (!anyCell) {
		return LearnRunAbortReason::NoCells;
	}

	if (atIdleBaseState.isRunning()) {
		return LearnRunAbortReason::IdleAutotuneActive;
	}

	if (!engine->rpmCalculator.isRunning()) {
		return LearnRunAbortReason::EngineNotRunning;
	}

	// Neutral reads 0.5, an unknown gear is invalid
	const auto gear = Sensor::get(SensorType::DetectedGear);
	if (!gear || gear.Value < 1.0f) {
		return LearnRunAbortReason::NoGear;
	}

	return LearnRunAbortReason::None;
}

// Limits checked while the run controls the throttle. Returns the first violated one.
LearnRunAbortReason LearnRun::checkLimits(float rpm) {
	if (!engine->rpmCalculator.isRunning()) {
		return LearnRunAbortReason::EngineNotRunning;
	}

	if (!autotuneState.running) {
		return LearnRunAbortReason::AutotuneStopped;
	}

	if (atIdleBaseState.isRunning()) {
		return LearnRunAbortReason::IdleAutotuneActive;
	}

	const auto gear = Sensor::get(SensorType::DetectedGear);
	if (!gear || gear.Value < 1.0f) {
		return LearnRunAbortReason::NoGear;
	}

	if (rpm > config->learnRunAbortRpm) {
		return LearnRunAbortReason::RpmLimit;
	}

	// The grip is ignored during the run (it may be open at the start and moved at any time)
	const auto tps = Sensor::get(SensorType::Tps1);
	const auto clt = Sensor::get(SensorType::Clt);
	if (!tps || !clt) {
		return LearnRunAbortReason::SensorInvalid;
	}

	if (clt.Value > config->learnRunAbortEts) {
		return LearnRunAbortReason::TempLimit;
	}

	if (m_state == LearnRunState::Returning) {
		// Throttle (nearly) closed, no load: mixture and throttle tracking are not checked
		if (m_phaseTimer.hasElapsedSec(config->learnRunReturnTimeout)) {
			return LearnRunAbortReason::ReturnTimeout;
		}

		m_leanTimer.reset();
		return LearnRunAbortReason::None;
	}

	// Sweeping under load: too lean or no lambda reading for longer than the limit time
	const auto lambdaRear  = Sensor::get(SensorType::Lambda1);
	const auto lambdaFront = Sensor::get(SensorType::Lambda2);
	const bool lambdaValid = lambdaRear && lambdaFront;
	const bool tooLean = lambdaValid
		&& (lambdaRear.Value * 14.7f > config->learnRunAbortAfr || lambdaFront.Value * 14.7f > config->learnRunAbortAfr);

	if (lambdaValid && !tooLean) {
		m_leanTimer.reset();
	} else if (m_leanTimer.hasElapsedMs(config->learnRunLeanTime)) {
		return lambdaValid ? LearnRunAbortReason::LeanLimit : LearnRunAbortReason::SensorInvalid;
	}

	// The throttle must reach the column target (it opens at the ETB slew rate) and then follow it
	const bool onTarget = std::abs(tps.Value - m_throttleTarget) <= config->learnRunMaxTpsError;
	if (onTarget && !m_throttleArrived) {
		m_throttleArrived = true;
		// The engine only starts to pull from here on
		m_stallTimer.reset();
		m_sweepPeakRpm = rpm;
	}

	if (!m_throttleArrived) {
		if (m_phaseTimer.hasElapsedSec(m_arrivalTimeoutS)) {
			return LearnRunAbortReason::ThrottleTracking;
		}
	} else if (onTarget) {
		m_trackingTimer.reset();
	} else if (m_trackingTimer.hasElapsedMs(config->learnRunTpsErrorTime)) {
		return LearnRunAbortReason::ThrottleTracking;
	}

	return LearnRunAbortReason::None;
}

void LearnRun::start() {
	const LearnRunAbortReason refused = checkStartConditions();
	if (refused != LearnRunAbortReason::None) {
		m_state               = LearnRunState::Aborted;
		learnRunAbortReason   = (uint8_t)refused;
		learnRunEndCount++;
		efiPrintf("Learning run refused: %s (%d)", getLearnRunAbortReasonName(refused), (int)refused);
		return;
	}

	setTable(m_cellWeight, 0.0f);

	// Use the running autotune session if there is one, otherwise start one for the run only
	m_startedAutotune = !autotuneState.running;
	if (m_startedAutotune) {
		autotuneState.toggleRunning();
	}

	m_hasRun = true;
	m_gripLatched = false;
	learnRunAbortReason = (uint8_t)LearnRunAbortReason::None;

	if (!selectColumn(0)) {
		// Unreachable: checkStartConditions() found a cell
		finish(LearnRunState::Finished, LearnRunAbortReason::None);
		return;
	}

	// Every sweep starts at the minimum RPM
	beginReturn();

	efiPrintf("Learning run started");
}

// Selects the first column from fromLoadIdx on that has cells in the run.
// Returns false if there is none left.
bool LearnRun::selectColumn(int fromLoadIdx) {
	for (int loadIdx = fromLoadIdx; loadIdx < VE_LOAD_COUNT; loadIdx++) {
		for (size_t rpmIdx = 0; rpmIdx < VE_RPM_COUNT; rpmIdx++) {
			if (isCellInRun(loadIdx, rpmIdx)) {
				m_loadIdx    = loadIdx;
				m_sweepCount = 0;
				return true;
			}
		}
	}

	return false;
}

void LearnRun::setThrottle(float target) {
	m_throttleTarget = target;
	// An abort requested meanwhile (CAN RX thread) must not get the throttle back
	m_throttleOverride = m_abortRequest == LearnRunAbortReason::None;
	// On a pending abort the grip latch (requestAbort()) keeps the virtual pedal at 0
	if (m_throttleOverride) {
		applyVirtualPedal(true);
	}
}

// Throttle to the return position until the eddy current brake has pulled the RPM down to the minimum
void LearnRun::beginReturn() {
	m_state = LearnRunState::Returning;
	setThrottle(config->learnRunReturnTps);
	m_phaseTimer.reset();
}

// Throttle to the column and let the engine pull up against the brake
void LearnRun::beginSweep() {
	m_state           = LearnRunState::Sweeping;
	m_throttleArrived = false;
	m_sweepPeakRpm    = Sensor::getOrZero(SensorType::Rpm);

	const float target = config->veLoadBins[m_loadIdx];
	const float rampS  = config->learnRunOpenRate > 0
		? std::max(target - (float)m_throttleTarget, 0.0f) / config->learnRunOpenRate
		: 0.0f;
	m_arrivalTimeoutS = LEARN_RUN_ARRIVAL_TIMEOUT_S + rampS;

	setThrottle(target);
	m_phaseTimer.reset();
	m_stallTimer.reset();
	m_trackingTimer.reset();
	m_leanTimer.reset();
}

void LearnRun::sweep(float rpm) {
	if (!m_throttleArrived) {
		return;
	}

	if (rpm > m_sweepPeakRpm + LEARN_RUN_STALL_RPM_DELTA) {
		m_sweepPeakRpm = rpm;
		m_stallTimer.reset();
	}

	// The sweep ends at the maximum RPM, or where this throttle cannot pull the RPM any higher
	if (rpm >= config->learnRunMaxRpm || m_stallTimer.hasElapsedSec((float)config->learnRunStallTime)) {
		endSweep(std::max(rpm, m_sweepPeakRpm));
	}
}

void LearnRun::endSweep(float peakRpm) {
	m_sweepCount++;

	// Sweep the column again while cells up to the RPM it reached are missing weight
	bool missing = false;
	for (size_t rpmIdx = 0; rpmIdx < VE_RPM_COUNT; rpmIdx++) {
		if (isCellInRun(m_loadIdx, rpmIdx) && config->veRpmBins[rpmIdx] <= peakRpm && !isCellLearned(m_loadIdx, rpmIdx)) {
			missing = true;
			break;
		}
	}

	if (!missing || m_sweepCount >= config->learnRunMaxSweeps) {
		if (!selectColumn(m_loadIdx + 1)) {
			finish(LearnRunState::Finished, LearnRunAbortReason::None);
			return;
		}
	}

	beginReturn();
}

void LearnRun::finish(LearnRunState endState, LearnRunAbortReason reason) {
	// Throttle to idle first, back to the real grip once it was closed (updateGripLatch())
	m_throttleOverride = false;
	latchGrip();

	m_state             = endState;
	learnRunAbortReason = (uint8_t)reason;
	m_loadIdx           = -1;

	// Restores closed loop and the narrowband settings. Learned data stays for apply/burn.
	if (m_startedAutotune && autotuneState.running) {
		autotuneState.toggleRunning();
	}
	m_startedAutotune = false;

	// Publish the final tables and the cell status on page 4
	autotuneState.prepareFetchData();

	// Lets the front end notice every end, also two aborts in a row with the same reason
	learnRunEndCount++;

	efiPrintf("Learning run %s: %s (%d)", endState == LearnRunState::Finished ? "finished" : "aborted",
		getLearnRunAbortReasonName(reason), (int)reason);
}

void LearnRun::update() {
	const LearnRunAbortReason abortRequest = m_abortRequest;
	if (abortRequest != LearnRunAbortReason::None) {
		m_abortRequest = LearnRunAbortReason::None;
		if (isActive()) {
			finish(LearnRunState::Aborted, abortRequest);
		}
	}

	if (m_startRequested) {
		m_startRequested = false;
		if (!isActive()) {
			start();
		}
	}

	updateGripLatch();

	if (isActive()) {
		const float rpm = Sensor::getOrZero(SensorType::Rpm);
		const LearnRunAbortReason violated = checkLimits(rpm);

		if (violated != LearnRunAbortReason::None) {
			finish(LearnRunState::Aborted, violated);
		} else if (m_state == LearnRunState::Returning) {
			if (rpm <= config->learnRunMinRpm) {
				beginSweep();
			}
		} else {
			sweep(rpm);
		}
	}

	updateLiveData();
}

void LearnRun::fillCellStatus(uint8_t (&status)[VE_LOAD_COUNT][VE_RPM_COUNT]) const {
	const float required = getRequiredCellWeight();

	for (size_t loadIdx = 0; loadIdx < VE_LOAD_COUNT; loadIdx++) {
		for (size_t rpmIdx = 0; rpmIdx < VE_RPM_COUNT; rpmIdx++) {
			LearnRunCellStatus cell;
			const float weight = m_cellWeight[loadIdx][rpmIdx];

			if (!m_hasRun || !isCellInRun(loadIdx, rpmIdx)) {
				cell = LearnRunCellStatus::NotInRun;
			} else if (weight >= required) {
				cell = LearnRunCellStatus::Learned;
			} else if (weight >= required * LEARN_RUN_REACHED_SHARE) {
				cell = LearnRunCellStatus::Reached;
			} else {
				cell = LearnRunCellStatus::NotReached;
			}

			status[loadIdx][rpmIdx] = (uint8_t)cell;
		}
	}
}

void LearnRun::updateLiveData() {
	const bool active = isActive();

	learnRunActive    = active;
	learnRunGripLatched = m_gripLatched;
	learnRunState     = (uint8_t)m_state;
	learnRunTargetTps = active ? (float)m_throttleTarget : 0.0f;
	learnRunColumn    = active ? (uint8_t)(m_loadIdx + 1) : 0;

	learnRunSweep        = active ? (uint8_t)(m_sweepCount + 1) : 0;
	learnRunSweepPeakRpm = active && m_state == LearnRunState::Sweeping ? (uint16_t)m_sweepPeakRpm : 0;

	if (!m_hasRun) {
		return;
	}

	const float required = getRequiredCellWeight();
	uint16_t total   = 0;
	uint16_t learned = 0;
	uint16_t reached = 0;
	uint8_t  columnLearned = 0;

	for (size_t loadIdx = 0; loadIdx < VE_LOAD_COUNT; loadIdx++) {
		for (size_t rpmIdx = 0; rpmIdx < VE_RPM_COUNT; rpmIdx++) {
			if (!isCellInRun(loadIdx, rpmIdx)) {
				continue;
			}

			total++;
			const float weight = m_cellWeight[loadIdx][rpmIdx];
			if (weight >= required) {
				learned++;
				if (active && (int)loadIdx == m_loadIdx) {
					columnLearned++;
				}
			} else if (weight >= required * LEARN_RUN_REACHED_SHARE) {
				reached++;
			}
		}
	}

	learnRunCellsTotal   = total;
	learnRunCellsLearned = learned;
	learnRunCellsReached = reached;
	learnRunColumnLearned = columnLearned;
	learnRunProgress     = total > 0 ? (uint8_t)((100u * learned) / total) : 0;
}
