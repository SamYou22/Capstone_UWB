// ─────────────────────────────────────────────────────────────────────────────
// ranging_filter.cpp — median filter for each vest radio's distance (see ranging_filter.h).
// ─────────────────────────────────────────────────────────────────────────────
#include "ranging_filter.h"

bool isValidDistance(float distance_cm)
{
    return (distance_cm >= MIN_DISTANCE && distance_cm <= MAX_DISTANCE);
}

float calculateMedian(float arr[], int size)
{
    float temp[size];
    for (int i = 0; i < size; i++) temp[i] = arr[i];

    for (int i = 0; i < size - 1; i++)
        for (int j = i + 1; j < size; j++)
            if (temp[j] < temp[i]) { float t = temp[i]; temp[i] = temp[j]; temp[j] = t; }

    return (size % 2 == 0)
        ? (temp[size / 2 - 1] + temp[size / 2]) / 2.0f
        : temp[size / 2];
}

// Median of the last FILTER_SIZE samples, ignoring out-of-range ones.
// Only filled slots are used: before the buffer is full the unused slots hold 0, which
// isValidDistance() accepts, so counting them pulled the median toward 0 at start-up.
void updateFilteredDistance(RangeResult &data)
{
    data.distance_history[data.history_index] = data.distance;
    data.history_index = (data.history_index + 1) % FILTER_SIZE;
    if (data.history_count < FILTER_SIZE) data.history_count++;

    float valid_distances[FILTER_SIZE];
    int valid_count = 0;

    for (int i = 0; i < data.history_count; i++)
        if (isValidDistance(data.distance_history[i]))
            valid_distances[valid_count++] = data.distance_history[i];

    data.filtered_distance = valid_count > 0
        ? calculateMedian(valid_distances, valid_count)
        : 0;
}
