#pragma once

#include <Arduino.h>

// ─── Ranging Configuration ────────────────────────────────────────────────────
#define FILTER_SIZE      30
#define MIN_DISTANCE     0
#define MAX_DISTANCE     1000.0

// ─── Anchor Data Structure ────────────────────────────────────────────────────

struct AnchorData
{
    int anchor_id;

    int        t_roundA      = 0;
    int        t_replyA      = 0;
    long long  rx            = 0;
    long long  tx            = 0;
    int        clock_offset  = 0;
    int        cs            = 0;
    int        reset_pin     = 0;

    float distance                       = 0;
    float distance_history[FILTER_SIZE]  = {0};
    int   history_index                  = 0;   // next slot to overwrite
    int   history_count                  = 0;   // slots filled so far (0..FILTER_SIZE)
    float filtered_distance              = 0;

    float signal_strength    = 0;
    float fp_signal_strength = 0;
};

// ─── Anchor Helper Functions ──────────────────────────────────────────────────

bool  isValidDistance(float distance);
float calculateMedian(float arr[], int size);
void  updateFilteredDistance(AnchorData &data);
