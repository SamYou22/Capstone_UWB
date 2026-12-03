#include "ranging_filter.h"

// ─── Anchor Helper Function Implementations ───────────────────────────────────

bool isValidDistance(float distance)
{
    return (distance >= MIN_DISTANCE && distance <= MAX_DISTANCE);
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

void updateFilteredDistance(AnchorData &data)
{
    data.distance_history[data.history_index] = data.distance;
    data.history_index = (data.history_index + 1) % FILTER_SIZE;

    float valid_distances[FILTER_SIZE];
    int valid_count = 0;

    for (int i = 0; i < FILTER_SIZE; i++)
        if (isValidDistance(data.distance_history[i]))
            valid_distances[valid_count++] = data.distance_history[i];

    data.filtered_distance = valid_count > 0
        ? calculateMedian(valid_distances, valid_count)
        : 0;
}
