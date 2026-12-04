#pragma once
// ─────────────────────────────────────────────────────────────────────────────
// vest_radios.h — the DWM3000 radios wired to the vest ESP32. ONE LINE PER RADIO.
//
// Used by the vest firmware (src/Vest) and the vest bus test (src/VestBusTest).
// To add a radio, add a line here (up to MAX_VEST_RADIOS). Radio k then transmits as
// over-the-air ID VEST_RADIO_ID_BASE + k and joins the rotation; nothing else changes.
//
// Wiring: all radios share SCK 18 / MISO 19 / MOSI 23 (ESP32 VSPI defaults). Each radio
// needs its OWN CS. Separate RST lines are strongly recommended: with a shared RST,
// re-initialising one radio also resets (and so de-configures) the others.
//
// Positions (x_in, y_in, z_in) are used to trilaterate the beacon (src/Vest/trilateration.h).
// Measure each radio's antenna centre in inches, as straight lines from one origin point
// on the vest (0, 0, 0):
//   x = left/right, + toward the WEARER'S RIGHT
//   y = depth,      + FORWARD (the way the wearer faces)
//   z = height,     + UP
// The beacon's location is printed in the same frame, and the display shows its x, y
// from above with the observer at the origin. At least 3 radios, not in one line.
//
// Mount positions (final presentation, slide 24): chest, plus two on the sides of the vest.
// ─────────────────────────────────────────────────────────────────────────────
#include <Arduino.h>

#include "uwb_config.h"

struct VestRadioConfig
{
    uint8_t cs;                // chip-select GPIO (active low; idles high)
    uint8_t rst;               // RSTn GPIO (pulled low to reset, then released; never driven high)
    int     tx_antenna_delay;  // DW time units (~15.65 ps each); 16350 = uncalibrated default
    float   x_in, y_in, z_in;  // antenna position in the vest frame, inches (see above)
};

// Measured by the user 2026-12-04 with R0 as the origin: R1 and R2 on the sides of the vest,
// 12 in to each side, 4 in behind and 8 in below R0. (R1 on the right is inferred from the
// numbers given; if the display shows left and right swapped, swap R1's and R2's x.)
// Set to true to flag the location output while positions are only guesses.
constexpr bool RADIO_POSITIONS_ARE_PLACEHOLDERS = false;

// With 3 radios (always in one plane) two mirror points, one on each side of the radios'
// plane, give the same distances. The beacon is taken to be on this side: forward (+y).
constexpr float BEACON_SIDE_X = 0.0f, BEACON_SIDE_Y = 1.0f, BEACON_SIDE_Z = 0.0f;

static const VestRadioConfig VEST_RADIOS[] = {
//    CS  RST  TX ant.   x_in   y_in   z_in
    {  4, 27, 16380,    0.0f,  0.0f,  0.0f },   // R0 -> over-the-air ID 10 (origin)
    {  5, 26, 16412,   12.0f, -4.0f, -8.0f },   // R1 -> over-the-air ID 11 (right side)
    { 15, 25, 16378,  -12.0f, -4.0f, -8.0f },   // R2 -> over-the-air ID 12 (left side)
};
// TX antenna delays: calibration rounds 1-2 (2026-12-04), beacon 88 in straight ahead of R0
// at R0's height; started from 16350 on every radio.
constexpr int NUM_VEST_RADIOS = sizeof(VEST_RADIOS) / sizeof(VEST_RADIOS[0]);
static_assert(NUM_VEST_RADIOS <= MAX_VEST_RADIOS, "the beacon only answers MAX_VEST_RADIOS vest radio IDs");
