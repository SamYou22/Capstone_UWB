#pragma once
// ─────────────────────────────────────────────────────────────────────────────
// trilateration.h — where is the beacon, given each vest radio's distance to it?
//
// Frame (the vest frame, include/vest_radios.h): origin = a chosen point on the vest,
// +x = toward the wearer's right, +y = forward, +z = up. Radio positions, distances and
// the result all use the caller's unit (the vest passes inches).
//
// Method:
//  • The radios always lie in one plane when there are 3 of them (any 3 points do), and
//    may when there are more. Then the distances fix the beacon's position within that
//    plane exactly (linearised least squares) and its distance h from the plane, but not
//    which SIDE of the plane it is on: the two mirror points give identical distances.
//    The side is chosen by `preferred_side` (the vest uses "forward").
//  • With 4+ radios that are clearly NOT in one plane, the position is solved directly
//    in 3D (linearised least squares) and there is no mirror ambiguity.
// ─────────────────────────────────────────────────────────────────────────────

struct Point3
{
    float x, y, z;
};

struct BeaconFix
{
    bool        ok;         // false: see why_not
    const char *why_not;    // reason there is no fix (nullptr when ok)
    float       x, y, z;    // beacon position in the radios' frame
    float       fit_error;  // RMS of (distance from fix to radio − measured distance).
                            // Large = the distances disagree (calibration, multipath).
};

// n >= 3 radios, not all in one line.
BeaconFix trilaterate(const Point3 *radio, const float *range, int n, const Point3 &preferred_side);

// Checks the radio layout once (at boot). Returns nullptr if it is usable, else a warning:
// radios in a line (no fix possible), or a radio plane that nearly contains
// `preferred_side` (front and back mirror points could be confused).
const char *radioGeometryWarning(const Point3 *radio, int n, const Point3 &preferred_side);

// Runs trilaterate() on synthetic cases with known answers; prints one "[TRILAT]" line.
bool trilaterationSelfTest();
