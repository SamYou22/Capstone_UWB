#pragma once
// ─────────────────────────────────────────────────────────────────────────────
// ranging_filter.h — per-radio ranging state on the vest and the median filter that
// smooths each radio's distance to the beacon.
// ─────────────────────────────────────────────────────────────────────────────
#include <Arduino.h>

// ─── Filter configuration ────────────────────────────────────────────────────
#define FILTER_SIZE      30       // samples in the median window (per radio)
#define MIN_DISTANCE     0        // cm; raw distances outside [MIN, MAX] are left out of the median
#define MAX_DISTANCE     1000.0   // cm

// ─── Latest DS-TWR result of one vest radio ──────────────────────────────────
// Timestamps and intervals are DW3000 device time units (~15.65 ps each), all taken
// from THIS radio's clock. In DS-TWR notation t_roundA = Ra and t_replyA = Da.
struct RangeResult
{
    int        t_roundA      = 0;   // T4 - T1: Poll sent -> Response received
    int        t_replyA      = 0;   // T5 - T4: Response received -> Final sent
    long long  rx            = 0;   // last RX timestamp (T4)
    long long  tx            = 0;   // last TX timestamp (T1, then T5)
    int        clock_offset  = 0;   // raw clock offset measured on the Report (DRX register)

    float distance                       = 0;   // cm, latest raw measurement
    float distance_history[FILTER_SIZE]  = {0}; // cm, ring buffer of raw measurements
    int   history_index                  = 0;   // next slot to overwrite
    int   history_count                  = 0;   // slots filled so far (0..FILTER_SIZE)
    float filtered_distance              = 0;   // cm, median of the valid samples (0 = none yet)

    float signal_strength    = 0;   // dBm, estimated RX power of the Report
    float fp_signal_strength = 0;   // dBm, estimated first-path power of the Report
};

// ─── Filter functions ────────────────────────────────────────────────────────
bool  isValidDistance(float distance_cm);
float calculateMedian(float arr[], int size);
void  updateFilteredDistance(RangeResult &data);   // add data.distance, recompute the median
