// ─────────────────────────────────────────────────────────────────────────────
// display_link.cpp — Wi-Fi access point + UDP stream to the PIP-RADAR display
// (see display_link.h).
//
// Timing: in this Arduino core the Wi-Fi driver and the lwIP task are pinned to core 0,
// and loop() (the ranging state machine) runs on core 1, so network traffic does not
// preempt an exchange. A send itself blocks loop() briefly, so it happens only between
// exchanges.
// ─────────────────────────────────────────────────────────────────────────────
#include <Arduino.h>
#include <WiFi.h>
#include <WiFiUdp.h>
#include <math.h>

#include "display_link.h"
#include "vest_radios.h"

static constexpr float INCH_TO_M       = 0.0254f;
static constexpr float QUALITY_SCALE_M = 0.25f;   // fit error at which quality falls to 37 % (e^-1)
static constexpr int   ANC_EVERY_N     = 10;      // radio positions with every Nth fix (~1 s at 10 Hz)

static WiFiUDP   udp;
static IPAddress broadcast_ip;
static bool      ap_up = false;
static uint32_t  seq = 0, packets_sent = 0, send_errors = 0;

// Radio plane (inches) -> display frame (metres): observer at the centroid of the radios,
// +Y forward, +X right. z_in is the beacon's distance from the radios' plane.
static void toDisplayFrame(float x_in, float y_in, float z_in, float &x_m, float &y_m)
{
    float cx = 0, cy = 0;
    for (int k = 0; k < NUM_VEST_RADIOS; k++)
    {
        cx += VEST_RADIOS[k].x_in;
        cy += VEST_RADIOS[k].y_in;
    }
    cx /= NUM_VEST_RADIOS;
    cy /= NUM_VEST_RADIOS;

    x_m = (x_in - cx) * INCH_TO_M;
    y_m = (RADIO_PLANE_IS_VERTICAL ? z_in        // radios on the vest front: forward = out of the plane
                                   : y_in - cy)  // radios flat: forward = +y in the plane
          * INCH_TO_M;
}

void displayLinkBegin()
{
    WiFi.persistent(false);   // don't rewrite the Wi-Fi config in flash on every boot
    WiFi.mode(WIFI_AP);
    ap_up = WiFi.softAP(DISPLAY_WIFI_SSID, DISPLAY_WIFI_PASS, DISPLAY_WIFI_CHANNEL);
    if (!ap_up)
    {
        Serial.println("[WIFI] ERROR: access point did not start; ranging continues without the display.");
        return;
    }
    broadcast_ip = WiFi.softAPBroadcastIP();
    Serial.printf("[WIFI] Access point '%s' (channel %d) at %s; fixes broadcast to %s:%d\n",
                  DISPLAY_WIFI_SSID, DISPLAY_WIFI_CHANNEL, WiFi.softAPIP().toString().c_str(),
                  broadcast_ip.toString().c_str(), DISPLAY_UDP_PORT);
}

void displayLinkSend(const BeaconFix &fix, const float *distance_in, int num_radios)
{
    if (!ap_up || !fix.ok || num_radios < 1 || WiFi.softAPgetStationNum() == 0) return;

    char text[256];
    int  len = 0;

    if (seq % ANC_EVERY_N == 0)   // the display has 3 anchor slots: radios 0..2
    {
        float ax[3], ay[3];
        for (int i = 0; i < 3; i++)
        {
            const int k = min(i, num_radios - 1);
            toDisplayFrame(VEST_RADIOS[k].x_in, VEST_RADIOS[k].y_in, 0, ax[i], ay[i]);
        }
        len += snprintf(text + len, sizeof(text) - len, "ANC,%.3f,%.3f,%.3f,%.3f,%.3f,%.3f\n",
                        ax[0], ay[0], ax[1], ay[1], ax[2], ay[2]);
    }

    float x_m, y_m;
    toDisplayFrame(fix.x, fix.y, fix.z, x_m, y_m);
    float d_m[3];
    for (int i = 0; i < 3; i++)
        d_m[i] = (i < num_radios && isfinite(distance_in[i])) ? distance_in[i] * INCH_TO_M : NAN;
    const int quality = constrain((int)lroundf(100.0f * expf(-fix.fit_error * INCH_TO_M / QUALITY_SCALE_M)), 0, 100);

    len += snprintf(text + len, sizeof(text) - len, "UWB,%lu,%.3f,%.3f,%.3f,%.3f,%.3f,%d",
                    (unsigned long)++seq, x_m, y_m, d_m[0], d_m[1], d_m[2], quality);

    if (udp.beginPacket(broadcast_ip, DISPLAY_UDP_PORT) &&
        udp.write((const uint8_t *)text, len) == (size_t)len &&
        udp.endPacket())
        packets_sent++;
    else
        send_errors++;
}

void displayLinkPrintStatus()
{
    if (!ap_up)
    {
        Serial.println("[WIFI] access point down");
        return;
    }
    Serial.printf("[WIFI] stations %d | packets sent %lu | send errors %lu\n", WiFi.softAPgetStationNum(),
                  (unsigned long)packets_sent, (unsigned long)send_errors);
}
