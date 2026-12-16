#pragma once

#include "pch.h"
#include "cyclic_buffer.h"
#include "generated/live_data_generated/board_autotune_state_generated.h"
#include <rusefi/timer.h>

struct bilinear_cell_selection_s {
	size_t loadIdx0; // Is size_t necessary? I don't need such big types here
	size_t loadIdx1; // Is size_t necessary? I don't need such big types here

	size_t rpmIdx0; // Is size_t necessary? I don't need such big types here
	size_t rpmIdx1; // Is size_t necessary? I don't need such big types here

	float cell00Weight; // Bottom-Left
	float cell01Weight; // Bottom-Right
	float cell10Weight; // Top-Left
	float cell11Weight; // Top-Right

	float  cell00; // Bottom-Left
	float  cell01; // Bottom-Right
	float  cell10; // Top-Left
	float  cell11; // Top-Right
};

struct live_data_autotune_s {
	float veTable[VE_LOAD_COUNT][VE_RPM_COUNT];
	float preTuneVeTable[VE_LOAD_COUNT][VE_RPM_COUNT];
	float veTableDelta[VE_LOAD_COUNT][VE_RPM_COUNT];

	float    accumulatedWeight[VE_LOAD_COUNT][VE_RPM_COUNT];
	uint16_t hitCount[VE_LOAD_COUNT][VE_RPM_COUNT];
};

// One tick's worth of what a bank's closed-loop correction needs, buffered so it can be
// looked back up once the lambda sensor's transport delay for that (rpm, load) has passed.
struct autotune_sample_s {
	float   rpm;
	float   fuelLoad;
	float   targetAFR;

	float   correctionFront;
	float   correctionRear;

	bilinear_cell_selection_s frontCellSelection;
	bilinear_cell_selection_s rearCellSelection;

	// Ticks remaining until this sample fires; capped below the buffer's size so it
	// always fires before the buffer could cycle back around and evict it. See comment
	// in board_autotune.cpp:AutotuneState::recordProcessing() for more information.
	size_t delayIndex; // Is size_t necessary? I don't need such big types here

	bool processed = false;
};

class AutotuneState : public board_autotune_state_s {
public:
	AutotuneState();
	~AutotuneState();

	void initializeStates();

	void initializeLiveDataStructs();
	void checkCyclicBufferSize();

	void checkHistory();

	void toggleRunning();
	void toggleAutoApply();
	void applyingToRAM();
	void burningROM();
	void onShutdown();
	void resetUntrackedData();
	void prepareFetchData();
	void onLiveDataRead();
	void resetApplyToRAMIndicator();
	void prepareNarrowBandTuning();
	void endNarrowBandTuning();

	void recordProcessing();
	autotune_sample_s getProposedVECellValue(float frontMeasuredAFR, float rearMeasuredAFR, autotune_sample_s& sample);
	void evaluateNewVECellValue(size_t idx); // Is size_t necessary? I don't need such big types here
	void averageWeighting(live_data_autotune_s& cylinder, const bilinear_cell_selection_s& proposed);
	void applyCellChangeResistancePreset();

	bilinear_cell_selection_s bilinearCellSelection(float rpm, float fuelLoad, scaled_channel<uint16_t, 10, 1> (&veTable)[VE_LOAD_COUNT][VE_RPM_COUNT]);

	bool tuneRan           = false;
	bool running           = false;
	bool fetchDataDone     = false;

	bool narrowbandTuning;
	bool stftBefore;

private:
	void saveTune(bool untracked);
	void recordUntrackedChanges();

	Timer m_autoApplyTimer;
	// Applying to RAM and persisting to flash are separate operations.
	bool m_pendingBurn = false;
	// New data was fetched into page 4 and TS has not been told yet
	bool m_pageRefreshPending = false;

	live_data_autotune_s m_front;
	live_data_autotune_s m_rear;

	// TODO: Originally, it was intended to have a dynamic cyclic_buffert
	// depending on the choice of values in the Lambda delay table.
	// Make this dynamic, maybe with a pointer? Requires adquate steps in
	// AutotuneState, ~AutotuneState and checkCyclicBufferSize

	// Currently, default size is 128 records, covering 128 * 5ms = 640 ms
	cyclic_buffer<autotune_sample_s> m_autotuneHistory;

};

extern AutotuneState autotuneState;
