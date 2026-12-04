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
// Positions (x_in, y_in) are used to trilaterate the beacon (src/Vest/trilateration.h).
// Measure each radio's antenna centre in inches from one common origin, in the plane the
// radios lie in (the vest front, or the table top for a bench test). At least 3 radios
// must have positions that are NOT in one line. The beacon's location is printed in the
// same axes and units.
//
// Mount positions on the vest (final presentation, slide 24): chest centre, left hip,
// right hip. Which radio is at which position is not recorded yet.
// ─────────────────────────────────────────────────────────────────────────────
#include <Arduino.h>

#include "uwb_config.h"

struct VestRadioConfig
{
    uint8_t cs;                // chip-select GPIO (active low; idles high)
    uint8_t rst;               // RSTn GPIO (pulled low to reset, then released; never driven high)
    int     tx_antenna_delay;  // DW time units (~15.65 ps each); 16350 = uncalibrated default
    float   x_in, y_in;        // antenna position in the radios' plane, inches (see above)
};

// PLACEHOLDER positions (a 12 x 10 in triangle), not measured. Replace them with the real
// positions and set this to false; until then the vest flags its location output.
constexpr bool RADIO_POSITIONS_ARE_PLACEHOLDERS = true;

// How the radios' plane sits, for the display's top-down view (src/Vest/display_link.cpp).
//   false: radios lie flat (bench test on a table). +y is forward, +x is right.
//   true:  radios are on the vest front. +x is the wearer's right, +y is up, and the
//          beacon's distance from the plane (z) is how far in front of the wearer it is.
constexpr bool RADIO_PLANE_IS_VERTICAL = false;

static const VestRadioConfig VEST_RADIOS[] = {
//    CS  RST  TX ant.   x_in   y_in
    {  4, 27, 16350,    0.0f,  0.0f },   // R0 -> over-the-air ID 10
    {  5, 26, 16350,   12.0f,  0.0f },   // R1 -> over-the-air ID 11
    { 15, 25, 16350,    6.0f, 10.0f },   // R2 -> over-the-air ID 12
};
constexpr int NUM_VEST_RADIOS = sizeof(VEST_RADIOS) / sizeof(VEST_RADIOS[0]);
static_assert(NUM_VEST_RADIOS <= MAX_VEST_RADIOS, "the beacon only answers MAX_VEST_RADIOS vest radio IDs");
