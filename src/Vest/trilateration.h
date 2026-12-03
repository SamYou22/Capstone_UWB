#pragma once
// ─────────────────────────────────────────────────────────────────────────────
// trilateration.h — where is the beacon, given each vest radio's distance to it?
//
// Inputs: the radios' positions (x, y) in ONE plane (the vest; see include/vest_radios.h)
// and each radio's measured distance to the beacon, all in the same unit (the vest
// passes inches).
//
// Output frame: the same x, y axes as the radio positions. x, y is the beacon's position
// projected onto the radios' plane; z is how far the beacon is from that plane. Radios in
// one plane cannot tell the two sides of the plane apart, so z is always >= 0 (the
// beacon is assumed to be in front of the vest).
//
// Method: subtracting radio 0's sphere equation from each other radio's removes the
// x² + y² + z² terms, leaving a linear system in x, y that is exact for the projection
// whatever z is (least squares when there are more than 3 radios). Then
// z² = mean over radios of (distance² − in-plane distance²), clamped at 0.
// ─────────────────────────────────────────────────────────────────────────────

struct BeaconFix
{
    bool        ok;         // false: see why_not
    const char *why_not;    // reason there is no fix (nullptr when ok)
    float       x, y;       // beacon projected onto the radios' plane
    float       z;          // beacon's distance from that plane (>= 0)
    float       fit_error;  // RMS of (distance from fix to radio − measured distance).
                            // Large = the distances disagree (calibration, multipath).
};

// n >= 3 radios, not all in one line. Units of x, y, range are the caller's.
BeaconFix trilaterate(const float *radio_x, const float *radio_y, const float *range, int n);

// Runs trilaterate() on synthetic cases with known answers; prints one "[TRILAT]" line.
bool trilaterationSelfTest();
