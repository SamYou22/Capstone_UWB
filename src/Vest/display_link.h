#pragma once
// ─────────────────────────────────────────────────────────────────────────────
// display_link.h — the vest's Wi-Fi access point and the UDP stream that feeds the
// PIP-RADAR display (the "Cheap Yellow Display" ESP32, separate project).
//
// The vest hosts the access point; the display joins it as a station. The vest
// broadcasts plain-text lines, the format the display already parses:
//   UWB,<seq>,<x_m>,<y_m>,<d1_m>,<d2_m>,<d3_m>,<quality 0-100>   beacon fix
//   ANC,<x1>,<y1>,<x2>,<y2>,<x3>,<y3>                            radio positions, metres
// in the display's frame: observer at the centroid of the radios, +Y forward, +X right.
// How the radios' plane maps to that frame is set by RADIO_PLANE_IS_VERTICAL
// (include/vest_radios.h).
//
// Only call these between ranging exchanges (sending takes ~1 ms).
// ─────────────────────────────────────────────────────────────────────────────
#include "trilateration.h"

// Must match WIFI_SSID / WIFI_PASS / UDP_PORT in the display's src/config.h.
#define DISPLAY_WIFI_SSID     "PIPBOY-RADAR"
#define DISPLAY_WIFI_PASS     "vaulttec101"   // >= 8 characters (WPA2)
#define DISPLAY_WIFI_CHANNEL  1
#define DISPLAY_UDP_PORT      4210

// Starts the access point and the UDP socket; prints one "[WIFI]" line.
void displayLinkBegin();

// Sends one fix (plus the radio positions about once a second) to every station on the
// access point. distance_in[k] is radio k's distance in inches, NAN if it has none.
// Does nothing while no station is connected.
void displayLinkSend(const BeaconFix &fix, const float *distance_in, int num_radios);

// One "[WIFI]" status line: connected stations, packets sent, send errors.
void displayLinkPrintStatus();
