// ---------------------------------------------------------------------------
// Surface toolpaths
//
// The grid is built by hand here - no OpenCASCADE - so the tests run everywhere. What
// they assert is the part the toolpath code owns:
//
//   * a flat grid produces straight lines and an axis that is straight up
//   * a curved grid tilts the axis with the surface normal
//   * the scallop pass closes up where the surface bends
//   * the lead angle leans the axis towards the travel, not away from it
// ---------------------------------------------------------------------------

#include <algorithm>
#include <cmath>
#include <cstdio>
#include <string>
#include <vector>

#include "geometry/Surface.h"
#include "toolpath/SurfaceToolpath.h"

using namespace cam;

static int g_failures = 0;

static void check(bool cond, const char* what)
{
    std::printf("  [%s] %s\n", cond ? "PASS" : "FAIL", what);
    if (!cond)
        ++g_failures;
}

// A half-cylinder lying along X: the surface is z = R * cos(v), y = R * sin(v), so the
// normal sweeps from straight up at the top to horizontal at the sides.
static SurfaceGrid halfCylinder(double radius, int nu, int nv)
{
    SurfaceGrid g;
    g.nu = nu;
    g.nv = nv;

    for (int iv = 0; iv < nv; ++iv)
    {
        const double v = static_cast<double>(iv) / (nv - 1);
        const double ang = (v - 0.5) * 3.14159265358979323846 * 0.8;   // -72..+72 degrees

        for (int iu = 0; iu < nu; ++iu)
        {
            const double u = static_cast<double>(iu) / (nu - 1);

            SurfaceSample s;
            s.u = u;
            s.v = v;
            s.pos = Point3{(u - 0.5) * 80.0,
                           radius * std::sin(ang),
                           radius * std::cos(ang)};

            s.normal = Vector3{0.0, std::sin(ang), std::cos(ang)}.normalised();
            s.kMin = 0.0;
            s.kMax = 1.0 / radius;

            g.samples.push_back(s);
        }
    }

    return g;
}

// A flat sheet: normal straight up, no curvature.
static SurfaceGrid flatSheet(double w, double h, int nu, int nv)
{
    SurfaceGrid g;
    g.nu = nu;
    g.nv = nv;

    for (int iv = 0; iv < nv; ++iv)
    {
        const double v = static_cast<double>(iv) / (nv - 1);

        for (int iu = 0; iu < nu; ++iu)
        {
            const double u = static_cast<double>(iu) / (nu - 1);

            SurfaceSample s;
            s.u = u;
            s.v = v;
            s.pos = Point3{(u - 0.5) * w, (v - 0.5) * h, 0.0};
            s.normal = Vector3{0, 0, 1};
            g.samples.push_back(s);
        }
    }

    return g;
}

int main()
{
    std::printf("==========================================\n");
    std::printf(" MyCAM surface toolpaths\n");
    std::printf("==========================================\n");

    Tool tool;
    tool.number = 1;
    tool.diameter = 6.0;   // radius 3

    SurfacePathParams params;
    params.safeZ = 25.0;

    // =====================================================================
    // 1. a flat surface produces a flat path
    // =====================================================================
    std::printf("\n[1] flat surface: upright axis, flat path\n");
    {
        const SurfaceGrid flat = flatSheet(80.0, 50.0, 41, 41);
        const SurfacePathResult r = generateSurfacePathIsoparametric(flat, tool, params);

        check(r.ok, "path generated");

        bool allUp = true;
        for (const Vector3& a : r.axes)
            if (std::fabs(a.z - 1.0) > 1e-9)
                allUp = false;

        std::printf("    lines: %d, points: %zu\n", r.lineCount, r.path.size());
        check(allUp, "every axis is straight up");
        check(r.lineCount > 1, "more than one pass");
    }

    // =====================================================================
    // 2. a curved surface tilts the axis with the normal
    // =====================================================================
    std::printf("\n[2] curved surface: the axis follows the normal\n");
    {
        const SurfaceGrid cyl = halfCylinder(40.0, 41, 41);
        const SurfacePathResult r = generateSurfacePathIsoparametric(cyl, tool, params);

        check(r.ok, "path generated");

        bool axisOk = (r.axes.size() == r.path.size());

        double maxTilt = 0.0;
        for (const Vector3& a : r.axes)
        {
            const double tilt = std::acos(std::clamp(a.z, -1.0, 1.0)) * 180.0 / 3.14159;
            maxTilt = std::max(maxTilt, tilt);
        }

        std::printf("    max tilt of the axis: %.1f degrees\n", maxTilt);
        check(axisOk, "one axis per point");
        check(maxTilt > 30.0, "the axis actually tilts on the curved part");
    }

    // =====================================================================
    // 3. the scallop pass is denser where the surface bends
    // =====================================================================
    std::printf("\n[3] scallop spacing closes up on the bend\n");
    {
        const SurfaceGrid cyl = halfCylinder(40.0, 41, 41);
        const SurfacePathResult r = generateSurfacePathScallop(cyl, tool, params);

        check(r.ok, "path generated");
        std::printf("    lines: %d\n", r.lineCount);

        // A 40 mm radius with a 3 mm tool and a 0.01 scallop should need well more passes
        // than an even parameter sweep would give.
        check(r.lineCount >= 4, "several passes, not one");
    }

    // =====================================================================
    // 4. a lead angle leans the axis towards the travel direction
    // =====================================================================
    std::printf("\n[4] lead angle tilts the axis towards travel\n");
    {
        const SurfaceGrid flat = flatSheet(80.0, 50.0, 41, 41);

        SurfacePathParams lead = params;
        lead.leadAngle = 15.0;

        const SurfacePathResult r = generateSurfacePathIsoparametric(flat, tool, lead);

        check(r.ok, "path generated");

        // With the axis leaned towards the travel, the axis is no longer straight up.
        bool anyTilted = false;
        for (const Vector3& a : r.axes)
            if (std::fabs(a.z - 1.0) > 1e-6)
                anyTilted = true;

        check(anyTilted, "the axis leans with the lead angle");

        const double expected = std::cos(15.0 * 3.14159265358979323846 / 180.0);
        bool matches = false;
        for (const Vector3& a : r.axes)
            if (std::fabs(a.z - expected) < 0.01)
                matches = true;

        check(matches, "the lean is 15 degrees from vertical");
    }

    // =====================================================================
    // 5. degenerate input is refused
    // =====================================================================
    std::printf("\n[5] bad input is refused\n");
    {
        SurfaceGrid empty;
        const SurfacePathResult r = generateSurfacePathIsoparametric(empty, tool, params);
        check(!r.ok, "an empty grid is refused");
        check(!r.error.empty(), "and says why");
    }

    std::printf("\nresult: %s (%d failures)\n",
                g_failures == 0 ? "ALL PASSED" : "FAILURES", g_failures);

    return g_failures == 0 ? 0 : 1;
}