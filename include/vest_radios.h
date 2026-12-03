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
};

static const VestRadioConfig VEST_RADIOS[] = {
    { 4, 27, 16350 },      // R0 -> over-the-air ID 10
    { 5, 26, 16350 },      // R1 -> over-the-air ID 11
//  { 15, 25, 16350 },     // R2 -> ID 12 (pins from the old `cycle` branch; confirm before use)
};
constexpr int NUM_VEST_RADIOS = sizeof(VEST_RADIOS) / sizeof(VEST_RADIOS[0]);
static_assert(NUM_VEST_RADIOS <= MAX_VEST_RADIOS, "the beacon only answers MAX_VEST_RADIOS vest radio IDs");
