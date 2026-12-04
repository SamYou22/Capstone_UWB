// ─────────────────────────────────────────────────────────────────────────────
// trilateration.cpp — beacon position from the vest radios' distances (see trilateration.h).
//
// Doubles throughout: squared distances reach ~10^6 in² and the subtraction that makes
// the system linear cancels most of them, which would cost a float its precision.
// ─────────────────────────────────────────────────────────────────────────────
#include <Arduino.h>
#include <math.h>

#include "trilateration.h"

namespace
{
struct V
{
    double x, y, z;
};
V      vec(const Point3 &p) { return { p.x, p.y, p.z }; }
V      add(V a, V b)        { return { a.x + b.x, a.y + b.y, a.z + b.z }; }
V      sub(V a, V b)        { return { a.x - b.x, a.y - b.y, a.z - b.z }; }
V      mul(V a, double s)   { return { a.x * s, a.y * s, a.z * s }; }
double dot(V a, V b)        { return a.x * b.x + a.y * b.y + a.z * b.z; }
V      cross(V a, V b)      { return { a.y * b.z - a.z * b.y, a.z * b.x - a.x * b.z, a.x * b.y - a.y * b.x }; }
double len(V a)             { return sqrt(dot(a, a)); }

constexpr double MIN_WIDTH    = 0.03;   // radios farther than 3 % of their span from a line: not in a line
constexpr double OFF_PLANE_3D = 0.10;   // 4+ radios: any radio this far (relative to span) from the plane -> 3D solve
constexpr double MIN_GEOMETRY = 1e-3;   // in-plane solve: det(AᵀA) / its maximum for those baselines
constexpr double MIN_3D_DET   = 1e-6;   // 3D solve: det(AᵀA) / (trace/3)³
constexpr double MIN_SIDE_COS = 0.25;   // |cos| between the plane normal and the preferred side

// The radios' plane: origin p0 (radio 0), orthonormal in-plane axes e1, e2, normal nrm.
struct RadioPlane
{
    V      p0, e1, e2, nrm;
    double span;        // distance from radio 0 to the farthest radio
    double off_plane;   // largest distance of any radio from the plane
};

const char *fitPlane(const Point3 *radio, int n, RadioPlane &pl)
{
    pl.p0 = vec(radio[0]);
    int    far1 = -1;
    double best = 0;
    for (int i = 1; i < n; i++)
    {
        const double d = len(sub(vec(radio[i]), pl.p0));
        if (d > best) { best = d; far1 = i; }
    }
    if (far1 < 0 || best <= 0) return "radio positions coincide";
    pl.span = best;
    pl.e1   = mul(sub(vec(radio[far1]), pl.p0), 1.0 / best);

    V w  = { 0, 0, 0 };
    best = 0;
    for (int i = 1; i < n; i++)   // the radio farthest from the line through radio 0 along e1
    {
        const V      d  = sub(vec(radio[i]), pl.p0);
        const V      o  = sub(d, mul(pl.e1, dot(d, pl.e1)));
        const double ol = len(o);
        if (ol > best) { best = ol; w = o; }
    }
    if (best < MIN_WIDTH * pl.span) return "radios are (nearly) in a line";
    pl.e2  = mul(w, 1.0 / best);
    pl.nrm = cross(pl.e1, pl.e2);

    pl.off_plane = 0;
    for (int i = 0; i < n; i++)
        pl.off_plane = fmax(pl.off_plane, fabs(dot(sub(vec(radio[i]), pl.p0), pl.nrm)));
    return nullptr;
}

bool needs3D(int n, const RadioPlane &pl) { return n >= 4 && pl.off_plane > OFF_PLANE_3D * pl.span; }

// Radios in one plane. Row i (i >= 1), in plane coordinates (u, w) with radio 0 at (0, 0):
//   2·ui·u + 2·wi·w = r0² − ri² + ui² + wi²   (exact for the projection, whatever the height)
// Then h² = mean(ri² − in-plane distance²), and the beacon goes on the preferred side.
bool solvePlanar(const Point3 *radio, const float *range, int n, const RadioPlane &pl,
                 const Point3 &preferred_side, V &q)
{
    double ru[n], rw[n];
    for (int i = 0; i < n; i++)
    {
        const V d = sub(vec(radio[i]), pl.p0);
        ru[i]     = dot(d, pl.e1);
        rw[i]     = dot(d, pl.e2);
    }
    const double r0 = range[0];
    double m00 = 0, m01 = 0, m11 = 0, v0 = 0, v1 = 0;   // AᵀA and Aᵀb
    for (int i = 1; i < n; i++)
    {
        const double ri = range[i];
        const double a0 = 2.0 * (ru[i] - ru[0]);
        const double a1 = 2.0 * (rw[i] - rw[0]);
        const double b  = r0 * r0 - ri * ri + ru[i] * ru[i] - ru[0] * ru[0] + rw[i] * rw[i] - rw[0] * rw[0];
        m00 += a0 * a0;  m01 += a0 * a1;  m11 += a1 * a1;
        v0  += a0 * b;   v1  += a1 * b;
    }
    const double det   = m00 * m11 - m01 * m01;
    const double scale = (m00 + m11) * (m00 + m11) / 4.0;   // det <= scale always
    if (scale <= 0 || det / scale < MIN_GEOMETRY) return false;
    const double u = ( m11 * v0 - m01 * v1) / det;
    const double w = (-m01 * v0 + m00 * v1) / det;

    double h2 = 0;
    for (int i = 0; i < n; i++)
    {
        const double du = u - ru[i], dw = w - rw[i], ri = range[i];
        h2 += ri * ri - (du * du + dw * dw);
    }
    h2 /= n;
    const double h    = h2 > 0 ? sqrt(h2) : 0.0;
    const double side = dot(pl.nrm, vec(preferred_side)) >= 0 ? 1.0 : -1.0;

    q = add(add(pl.p0, mul(pl.e1, u)), add(mul(pl.e2, w), mul(pl.nrm, side * h)));
    return true;
}

// 4+ radios not in one plane. Row i (i >= 1): 2(pi − p0)·q = r0² − ri² + |pi|² − |p0|²
bool solve3D(const Point3 *radio, const float *range, int n, V &q)
{
    const V      p0 = vec(radio[0]);
    const double r0 = range[0];
    double m[3][3] = { { 0 } }, v[3] = { 0 };
    for (int i = 1; i < n; i++)
    {
        const V      pi = vec(radio[i]);
        const double ri = range[i];
        const double a[3] = { 2.0 * (pi.x - p0.x), 2.0 * (pi.y - p0.y), 2.0 * (pi.z - p0.z) };
        const double b    = r0 * r0 - ri * ri + dot(pi, pi) - dot(p0, p0);
        for (int r = 0; r < 3; r++)
        {
            for (int c = 0; c < 3; c++) m[r][c] += a[r] * a[c];
            v[r] += a[r] * b;
        }
    }
    const double c00 = m[1][1] * m[2][2] - m[1][2] * m[2][1];
    const double c01 = m[1][2] * m[2][0] - m[1][0] * m[2][2];
    const double c02 = m[1][0] * m[2][1] - m[1][1] * m[2][0];
    const double det = m[0][0] * c00 + m[0][1] * c01 + m[0][2] * c02;
    const double tr  = (m[0][0] + m[1][1] + m[2][2]) / 3.0;
    if (tr <= 0 || det / (tr * tr * tr) < MIN_3D_DET) return false;

    // q = M⁻¹ v (M is symmetric, so its adjugate is the cofactor matrix)
    const double c11 = m[0][0] * m[2][2] - m[0][2] * m[2][0];
    const double c12 = m[0][1] * m[2][0] - m[0][0] * m[2][1];
    const double c22 = m[0][0] * m[1][1] - m[0][1] * m[1][0];
    q.x = (c00 * v[0] + c01 * v[1] + c02 * v[2]) / det;
    q.y = (c01 * v[0] + c11 * v[1] + c12 * v[2]) / det;
    q.z = (c02 * v[0] + c12 * v[1] + c22 * v[2]) / det;
    return true;
}
}  // namespace

BeaconFix trilaterate(const Point3 *radio, const float *range, int n, const Point3 &preferred_side)
{
    BeaconFix fix = { false, nullptr, 0, 0, 0, 0 };
    if (n < 3)
    {
        fix.why_not = "need 3 radios with a distance";
        return fix;
    }
    RadioPlane pl;
    if (const char *why = fitPlane(radio, n, pl))
    {
        fix.why_not = why;
        return fix;
    }

    V q;
    const bool solved = (needs3D(n, pl) && solve3D(radio, range, n, q)) ||
                        solvePlanar(radio, range, n, pl, preferred_side, q);
    if (!solved)
    {
        fix.why_not = "radios are (nearly) in a line";
        return fix;
    }

    double sum_sq = 0;
    for (int i = 0; i < n; i++)
    {
        const double e = len(sub(q, vec(radio[i]))) - range[i];
        sum_sq += e * e;
    }
    fix.ok        = true;
    fix.x         = (float)q.x;
    fix.y         = (float)q.y;
    fix.z         = (float)q.z;
    fix.fit_error = (float)sqrt(sum_sq / n);
    return fix;
}

const char *radioGeometryWarning(const Point3 *radio, int n, const Point3 &preferred_side)
{
    if (n < 3) return "fewer than 3 radios: no location possible";
    RadioPlane pl;
    if (const char *why = fitPlane(radio, n, pl)) return why;
    if (needs3D(n, pl)) return nullptr;
    const V      side   = vec(preferred_side);
    const double side_l = len(side);
    if (side_l <= 0 || fabs(dot(pl.nrm, side)) / side_l < MIN_SIDE_COS)
        return "the radios' plane nearly contains the preferred side direction, so the beacon "
               "can be mirrored to the wrong side of the radios";
    return nullptr;
}

bool trilaterationSelfTest()
{
    // Vest-like layout: two radios on the sides, one on the chest (x right, y forward, z up).
    const Point3 vest3[]        = { { -8, 0, 0 }, { 8, 0, 0 }, { 0, 4, 10 } };
    const Point3 vest4_planar[] = { { -8, 0, 0 }, { 8, 0, 0 }, { 0, 4, 10 }, { 0, 2, 5 } };    // 4th in the same plane
    const Point3 vest4_3d[]     = { { -8, 0, 0 }, { 8, 0, 0 }, { 0, 4, 10 }, { 0, -6, 4 } };   // 4th behind: 3D solve
    const Point3 forward        = { 0, 1, 0 };
    struct Case { const Point3 *radio; int n; Point3 beacon; };
    const Case cases[] = {
        { vest3, 3, { 30, 60, 5 } },     { vest3, 3, { -40, 100, -20 } },  { vest3, 3, { 20, 2, 5 } },   // last: in the plane
        { vest4_planar, 4, { 30, 60, 5 } },
        { vest4_3d, 4, { 30, 60, 5 } },  { vest4_3d, 4, { -50, -40, 30 } },   // 3D: behind is fine too
    };
    constexpr float TOLERANCE = 0.1f;

    bool pass = true;
    for (const Case &c : cases)
    {
        float r[4];
        for (int i = 0; i < c.n; i++)
        {
            const float dx = c.beacon.x - c.radio[i].x, dy = c.beacon.y - c.radio[i].y, dz = c.beacon.z - c.radio[i].z;
            r[i] = sqrtf(dx * dx + dy * dy + dz * dz);
        }
        const BeaconFix f = trilaterate(c.radio, r, c.n, forward);
        if (!f.ok || fabsf(f.x - c.beacon.x) > TOLERANCE || fabsf(f.y - c.beacon.y) > TOLERANCE ||
            fabsf(f.z - c.beacon.z) > TOLERANCE)
        {
            Serial.printf("[TRILAT] self-test FAILED: %d radios, beacon (%.1f, %.1f, %.1f) -> %s (%.2f, %.2f, %.2f)\n",
                          c.n, c.beacon.x, c.beacon.y, c.beacon.z, f.ok ? "fix" : f.why_not, f.x, f.y, f.z);
            pass = false;
        }
    }

    const Point3 line[]  = { { 0, 0, 0 }, { 10, 0, 0 }, { 20, 0, 0 } };
    const float  line_r[] = { 5, 6, 7 };
    if (trilaterate(line, line_r, 3, forward).ok)
    {
        Serial.println("[TRILAT] self-test FAILED: radios in a line were not refused");
        pass = false;
    }
    const Point3 flat[] = { { 0, 0, 0 }, { 12, 0, 0 }, { 6, 10, 0 } };   // horizontal plane contains "forward"
    if (!radioGeometryWarning(flat, 3, forward) || radioGeometryWarning(vest3, 3, forward))
    {
        Serial.println("[TRILAT] self-test FAILED: radio geometry check");
        pass = false;
    }

    if (pass) Serial.println("[TRILAT] self-test passed (3 radios, 4 in one plane, 4 in 3D; in-line radios refused)");
    return pass;
}
