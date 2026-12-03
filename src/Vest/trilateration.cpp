// ─────────────────────────────────────────────────────────────────────────────
// trilateration.cpp — beacon position from the vest radios' distances (see trilateration.h).
//
// Doubles throughout: squared distances reach ~10^6 in² and the subtraction that makes
// the system linear cancels most of them, which would cost a float its precision.
// ─────────────────────────────────────────────────────────────────────────────
#include <Arduino.h>
#include <math.h>

#include "trilateration.h"

// det(AᵀA) divided by the largest value it can have for the same baselines (0..1).
// For 3 radios with equally long baselines from radio 0 it is sin² of the angle between
// them. Below this the radios count as lying in a line and x, y are not solvable.
static constexpr double MIN_GEOMETRY = 1e-3;

BeaconFix trilaterate(const float *radio_x, const float *radio_y, const float *range, int n)
{
    BeaconFix fix = { false, nullptr, 0, 0, 0, 0 };
    if (n < 3)
    {
        fix.why_not = "need 3 radios with a distance";
        return fix;
    }

    // Row i (i >= 1): 2(xi − x0)·x + 2(yi − y0)·y = r0² − ri² + xi² − x0² + yi² − y0²
    const double x0 = radio_x[0], y0 = radio_y[0], r0 = range[0];
    double m00 = 0, m01 = 0, m11 = 0, v0 = 0, v1 = 0;   // AᵀA and Aᵀb
    for (int i = 1; i < n; i++)
    {
        const double xi = radio_x[i], yi = radio_y[i], ri = range[i];
        const double a0 = 2.0 * (xi - x0);
        const double a1 = 2.0 * (yi - y0);
        const double b  = r0 * r0 - ri * ri + xi * xi - x0 * x0 + yi * yi - y0 * y0;
        m00 += a0 * a0;  m01 += a0 * a1;  m11 += a1 * a1;
        v0  += a0 * b;   v1  += a1 * b;
    }

    const double det   = m00 * m11 - m01 * m01;
    const double scale = (m00 + m11) * (m00 + m11) / 4.0;   // det <= scale always
    if (scale <= 0 || det / scale < MIN_GEOMETRY)
    {
        fix.why_not = "radios are (nearly) in a line";
        return fix;
    }
    const double x = ( m11 * v0 - m01 * v1) / det;
    const double y = (-m01 * v0 + m00 * v1) / det;

    // Height above the plane: what is left of each distance after the in-plane part.
    double z2 = 0;
    for (int i = 0; i < n; i++)
    {
        const double dx = x - radio_x[i], dy = y - radio_y[i], ri = range[i];
        z2 += ri * ri - (dx * dx + dy * dy);
    }
    z2 /= n;
    const double z = z2 > 0 ? sqrt(z2) : 0.0;

    double sum_sq = 0;
    for (int i = 0; i < n; i++)
    {
        const double dx = x - radio_x[i], dy = y - radio_y[i];
        const double e  = sqrt(dx * dx + dy * dy + z * z) - range[i];
        sum_sq += e * e;
    }

    fix.ok        = true;
    fix.x         = (float)x;
    fix.y         = (float)y;
    fix.z         = (float)z;
    fix.fit_error = (float)sqrt(sum_sq / n);
    return fix;
}

bool trilaterationSelfTest()
{
    // Four radios; the cases use the first 3 (exact solve) and all 4 (least squares).
    const float rx[] = { 0, 12, 6, -5 };
    const float ry[] = { 0, 0, 10, 8 };
    struct Case { float x, y, z; };
    const Case cases[] = { { 30, 40, 50 }, { -100, 20, 0 }, { 6, 4, 200 } };
    constexpr float TOLERANCE = 0.1f;

    bool pass = true;
    for (int n = 3; n <= 4; n++)
    {
        for (const Case &c : cases)
        {
            float r[4];
            for (int i = 0; i < n; i++)
            {
                const float dx = c.x - rx[i], dy = c.y - ry[i];
                r[i] = sqrtf(dx * dx + dy * dy + c.z * c.z);
            }
            const BeaconFix f = trilaterate(rx, ry, r, n);
            if (!f.ok || fabsf(f.x - c.x) > TOLERANCE || fabsf(f.y - c.y) > TOLERANCE || fabsf(f.z - c.z) > TOLERANCE)
            {
                Serial.printf("[TRILAT] self-test FAILED: %d radios, beacon (%.1f, %.1f, %.1f) -> %s (%.2f, %.2f, %.2f)\n",
                              n, c.x, c.y, c.z, f.ok ? "fix" : f.why_not, f.x, f.y, f.z);
                pass = false;
            }
        }
    }

    const float line_x[] = { 0, 10, 20 }, line_y[] = { 0, 0, 0 }, line_r[] = { 5, 6, 7 };
    if (trilaterate(line_x, line_y, line_r, 3).ok)
    {
        Serial.println("[TRILAT] self-test FAILED: radios in a line were not refused");
        pass = false;
    }

    if (pass) Serial.println("[TRILAT] self-test passed (3- and 4-radio cases, in-line radios refused)");
    return pass;
}
