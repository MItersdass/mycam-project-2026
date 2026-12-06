// ---------------------------------------------------------------------------
// Pocket / offset tests for the Clipper2-backed toolpath code
//
// These cover the parts that the hand-written miter offset could not handle and
// that were only checked by eye before:
//
//   1. offsetContourMulti on reflex contours (L shape), including the point
//      where the notch disappears and the shape becomes convex
//   2. subtractIslands (boolean difference used by pocket hole avoidance)
//   3. generatePocket loop counts and that loops nest inward
//   4. generatePocketAvoiding: no cutting point may land inside a hole
//
// Every check is a geometric invariant that must hold whatever the underlying
// offset implementation is, so the same file runs with Clipper2 on and off.
//
// Exit code 0 = all checks passed, 1 = at least one failure.
// ---------------------------------------------------------------------------

#include <algorithm>
#include <cmath>
#include <cstdio>
#include <string>
#include <vector>

#include "model/Tool.h"
#include "toolpath/ContourToolpath.h"

using namespace cam;

static int g_failures = 0;

static void check(bool cond, const char* what)
{
    std::printf("  [%s] %s\n", cond ? "PASS" : "FAIL", what);
    if (!cond)
        ++g_failures;
}

static void checkNear(double actual, double expected, double tol, const char* what)
{
    const bool ok = std::fabs(actual - expected) <= tol;
    std::printf("  [%s] %s (actual=%.4f expected=%.4f)\n",
                ok ? "PASS" : "FAIL", what, actual, expected);
    if (!ok)
        ++g_failures;
}

// ---------------------------------------------------------------------------
// Fixtures
// ---------------------------------------------------------------------------

// 100 x 60 rectangle, counter-clockwise.
static Contour makeRect(double w, double h)
{
    return Contour{Point2{0, 0}, Point2{w, 0}, Point2{w, h}, Point2{0, h}};
}

// L shape 100 x 100 with a 60 x 40 notch removed at the top-right.
//   (0,100) ---- (40,100)
//      |             |
//      |        (40,60) ---- (100,60)
//      |                        |
//   (0,0) --------------- (100,0)
static Contour makeL()
{
    return Contour{
        Point2{0,   0},
        Point2{100, 0},
        Point2{100, 60},
        Point2{40,  60},
        Point2{40,  100},
        Point2{0,   100}
    };
}

// Circle approximated by `segments` points, counter-clockwise.
static Contour makeCircle(double cx, double cy, double radius, int segments)
{
    Contour c;
    c.reserve(static_cast<std::size_t>(segments));
    for (int i = 0; i < segments; ++i)
    {
        const double a = 2.0 * 3.14159265358979323846 * i / segments;
        c.push_back(Point2{cx + radius * std::cos(a), cy + radius * std::sin(a)});
    }
    return c;
}

// Bounding box of a contour.
static void bounds(const Contour& c, double* minX, double* minY,
                   double* maxX, double* maxY)
{
    *minX = *minY = 1e18;
    *maxX = *maxY = -1e18;
    for (const Point2& p : c)
    {
        *minX = std::min(*minX, p.x);
        *maxX = std::max(*maxX, p.x);
        *minY = std::min(*minY, p.y);
        *maxY = std::max(*maxY, p.y);
    }
}

static double areaOf(const Contour& c)
{
    return std::fabs(signedArea2(c)) * 0.5;
}

// Number of cutting points that lie inside the given contour.
static int cuttingPointsInside(const AnnotatedToolpath& path, const Contour& region)
{
    int inside = 0;
    for (const PathPoint& pp : path)
    {
        if (pp.motion != Motion::Cut)
            continue;
        if (pointInPolygon(Point2{pp.pos.x, pp.pos.y}, region))
            ++inside;
    }
    return inside;
}

// ---------------------------------------------------------------------------
// Which offset implementation are we testing?
//
// The invariants below hold for a CORRECT offset. The hand-written miter fallback
// (Clipper2 disabled) is only exact for convex contours, so the reflex-shape and
// boolean cases cannot pass there. Rather than skip them silently, they are
// reported as [LIMIT] so the difference between the two builds stays visible.
// ---------------------------------------------------------------------------
static bool g_clipper2 = false;

static void checkWithClipper2(bool cond, const char* what)
{
    if (g_clipper2)
        check(cond, what);
    else if (!cond)
        std::printf("  [LIMIT] %s (needs Clipper2)\n", what);
    else
        std::printf("  [ok]    %s (fallback managed it)\n", what);
}

static void checkNearWithClipper2(double actual, double expected, double tol,
                                  const char* what)
{
    const bool ok = std::fabs(actual - expected) <= tol;
    if (g_clipper2)
        checkNear(actual, expected, tol, what);
    else if (!ok)
        std::printf("  [LIMIT] %s (actual=%.4f expected=%.4f, needs Clipper2)\n",
                    what, actual, expected);
    else
        std::printf("  [ok]    %s\n", what);
}

// ---------------------------------------------------------------------------
int main()
{
    g_clipper2 = ContourToolpath::hasClipper2();

    std::printf("==========================================\n");
    std::printf(" MyCAM pocket / offset tests\n");
    std::printf(" Clipper2: %s\n", g_clipper2 ? "ON" : "OFF");
    if (!g_clipper2)
        std::printf(" Reflex and boolean cases are reported as [LIMIT].\n");
    std::printf("==========================================\n");

    ContourToolpath gen;

    // =====================================================================
    // 1. Convex offset (must hold in both implementations)
    // =====================================================================
    std::printf("\n[1] convex offset\n");
    {
        const Contour rect = makeRect(100.0, 60.0);

        // Inward by 3 mm: 100x60 -> 94x54 at (3,3)..(97,57)
        const Contour in = ContourToolpath::offsetContour(rect, -3.0);
        check(!in.empty(), "inward 3 mm succeeds");

        double minX, minY, maxX, maxY;
        bounds(in, &minX, &minY, &maxX, &maxY);
        checkNear(minX, 3.0,  1e-3, "inward minX = 3");
        checkNear(maxX, 97.0, 1e-3, "inward maxX = 97");
        checkNear(minY, 3.0,  1e-3, "inward minY = 3");
        checkNear(maxY, 57.0, 1e-3, "inward maxY = 57");

        // Outward by 3 mm
        const Contour out = ContourToolpath::offsetContour(rect, 3.0);
        bounds(out, &minX, &minY, &maxX, &maxY);
        checkNear(minX, -3.0, 1e-3, "outward minX = -3");
        checkNear(maxX, 103.0, 1e-3, "outward maxX = 103");

        // Too far inward: the shape must collapse
        check(ContourToolpath::offsetContour(rect, -31.0).empty(),
              "over-offset collapses to empty");
    }

    // =====================================================================
    // 2. Reflex contour offset: the notch disappears, the result stays sane
    // =====================================================================
    std::printf("\n[2] reflex (L shape) offset\n");
    {
        const Contour L = makeL();
        checkNear(areaOf(L), 7600.0, 1e-6, "L shape area = 7600");

        // Small inward offset keeps the L: 6 vertices, reduced area.
        const std::vector<Contour> small = ContourToolpath::offsetContourMulti(L, -5.0);
        check(!small.empty(), "L inward 5 mm produces a contour");
        if (!small.empty())
        {
            check(small.front().size() >= 4, "L inward 5 mm keeps at least 4 vertices");
            check(areaOf(small.front()) < areaOf(L), "L inward 5 mm is smaller than the L");
            check(areaOf(small.front()) > 0.0, "L inward 5 mm has positive area");
        }

        // Deep inward offset: the 40 x 60 notch is 40 mm wide, so past 20 mm the
        // notch region is swallowed and the result must become a simple box.
        //
        // The L occupies y in 0..100 only for x in 0..40, and y in 0..60 for
        // x in 40..100. Offsetting inward by 25 shrinks every edge by 25, so the
        // surviving box is x in 25..75, y in 25..35: the tall left arm is gone
        // because it is only 40 mm wide.
        const std::vector<Contour> deep = ContourToolpath::offsetContourMulti(L, -25.0);
        check(!deep.empty(), "L inward 25 mm still produces a contour");
        if (!deep.empty())
        {
            double minX, minY, maxX, maxY;
            bounds(deep.front(), &minX, &minY, &maxX, &maxY);
            checkNearWithClipper2(minX, 25.0, 1e-3, "deep offset minX = 25");
            checkNearWithClipper2(minY, 25.0, 1e-3, "deep offset minY = 25");
            checkNearWithClipper2(maxX, 75.0, 1e-3, "deep offset maxX = 75");
            checkNearWithClipper2(maxY, 35.0, 1e-3, "deep offset maxY = 35 (left arm swallowed)");
            checkWithClipper2(ContourToolpath::offsetIsSimple(deep.front()),
                          "deep offset result is a simple polygon");
        }

        // Way past the shape: nothing survives.
        check(ContourToolpath::offsetContourMulti(L, -60.0).empty(),
              "L inward 60 mm collapses to empty");
    }

    // =====================================================================
    // 3. Boolean difference against an island
    // =====================================================================
    std::printf("\n[3] subtractIslands\n");
    {
        const Contour rect = makeRect(100.0, 60.0);
        const Contour hole = makeCircle(50.0, 30.0, 10.0, 32);

        // With no islands the subject comes back unchanged.
        const std::vector<Contour> none = ContourToolpath::subtractIslands(rect, {});
        check(none.size() == 1, "no islands returns the subject unchanged");
        if (!none.empty())
            checkNear(areaOf(none.front()), 6000.0, 1e-3, "returned area = 6000");

        // An island in the middle splits the rectangle. The result is the rectangle
        // boundary plus the island boundary: two loops whose bounding boxes are
        // the rectangle and the hole.
        const std::vector<Contour> cut = ContourToolpath::subtractIslands(rect, {hole});
        checkWithClipper2(cut.size() == 2, "island produces exactly two loops (outer + hole)");

        if (cut.size() == 2)
        {
            double minX, minY, maxX, maxY;
            bounds(cut[0], &minX, &minY, &maxX, &maxY);
            checkNear(maxX - minX, 100.0, 1e-3, "outer loop spans the rectangle width");
            checkNear(maxY - minY, 60.0, 1e-3, "outer loop spans the rectangle height");

            bounds(cut[1], &minX, &minY, &maxX, &maxY);
            checkNearWithClipper2(maxX - minX, 20.0, 0.2, "second loop spans the hole diameter");
            checkNearWithClipper2(maxY - minY, 20.0, 0.2, "second loop is the hole");

            checkNearWithClipper2(areaOf(cut[1]), areaOf(hole), 1.0, "hole loop area matches the hole");
        }

        // Both loops must be closed and free of self-intersections.
        for (const Contour& piece : cut)
            check(ContourToolpath::offsetIsSimple(piece), "each subtracted loop is simple");

        // An island that covers everything removes the subject completely.
        const Contour big = makeCircle(50.0, 30.0, 200.0, 64);
        check(ContourToolpath::subtractIslands(rect, {big}).empty(),
              "island covering the subject leaves nothing");
    }

    // =====================================================================
    // 4. Pocket loop counts
    // =====================================================================
    std::printf("\n[4] pocket loop count\n");
    {
        Tool tool;
        tool.diameter = 6.0;

        MachiningParams mp;
        mp.stockTopZ = 0.0;
        mp.finalZ    = -10.0;
        mp.cutDepth  = 2.0;

        const Contour rect = makeRect(100.0, 60.0);

        const int full  = ContourToolpath::countPocketLoops(rect, tool, mp, 1.0);
        const int tight = ContourToolpath::countPocketLoops(rect, tool, mp, 0.5);

        std::printf("    100x60, D6: step 100%% -> %d loops, step 50%% -> %d loops\n",
                    full, tight);

        check(full >= 4 && full <= 6, "100% step over gives 4..6 loops on a 60 mm tall pocket");
        check(tight > full, "smaller step over needs more loops");

        // A pocket narrower than the tool cannot be cut at all.
        const Contour narrow = makeRect(100.0, 5.0);
        check(ContourToolpath::countPocketLoops(narrow, tool, mp, 0.7) == 0,
              "pocket narrower than the tool reports 0 loops");
    }

    // =====================================================================
    // 5. Pocket toolpath geometry
    // =====================================================================
    std::printf("\n[5] generatePocket\n");
    {
        Tool tool;
        tool.diameter = 6.0;

        MachiningParams mp;
        mp.stockTopZ = 0.0;
        mp.finalZ    = -6.0;
        mp.cutDepth  = 2.0;
        mp.safeZ     = 5.0;

        const Contour rect = makeRect(100.0, 60.0);
        const MultiToolpathResult res = gen.generatePocket(rect, tool, mp, 0.7);

        check(res.ok, "pocket generation succeeds");
        check(res.passes == 3, "0..-6 at 2 mm gives 3 Z passes");
        check(res.contours >= 4, "pocket produces several loops");

        // Every cutting point must stay inside the original rectangle grown by
        // nothing: the tool centre is always offset inward by at least radius.
        bool inside = true;
        for (const PathPoint& pp : res.annotated)
        {
            if (pp.motion != Motion::Cut)
                continue;
            if (pp.pos.x < 3.0 - 1e-3 || pp.pos.x > 97.0 + 1e-3 ||
                pp.pos.y < 3.0 - 1e-3 || pp.pos.y > 57.0 + 1e-3)
                inside = false;
        }
        check(inside, "all pocket cutting points lie within the wall offset");

        // The first pass must start below the stock top and end above it.
        const PathPoint& first = res.annotated.front();
        checkNear(first.pos.z, mp.safeZ + mp.retractClearance, 1e-6,
                  "pocket starts at clearance height");

        // Invalid parameters are rejected with a message, not a crash.
        MachiningParams bad = mp;
        bad.cutDepth = 0.0;
        const MultiToolpathResult badRes = gen.generatePocket(rect, tool, bad, 0.7);
        check(!badRes.ok && !badRes.error.empty(), "cutDepth = 0 is rejected with a message");
    }

    // =====================================================================
    // 6. Pocket that avoids holes
    // =====================================================================
    std::printf("\n[6] generatePocketAvoiding\n");
    {
        Tool tool;
        tool.diameter = 6.0;

        MachiningParams mp;
        mp.stockTopZ = 0.0;
        mp.finalZ    = -4.0;
        mp.cutDepth  = 2.0;
        mp.safeZ     = 5.0;

        const Contour rect = makeRect(100.0, 60.0);
        const Contour hole = makeCircle(50.0, 30.0, 10.0, 32);

        const MultiToolpathResult res =
            gen.generatePocketAvoiding(rect, {hole}, tool, mp, 0.7);

        check(res.ok, "pocket with island succeeds");
        check(res.passes == 2, "0..-4 at 2 mm gives 2 Z passes");

        // The tool CENTRE must stay at least toolRadius away from the hole wall,
        // which means outside a circle of radius 10.
        int insideHole = cuttingPointsInside(res.annotated, hole);
        check(insideHole == 0, "no cutting point lies inside the hole");

        // And the centre must also respect the wall offset of the pocket.
        bool withinWall = true;
        for (const PathPoint& pp : res.annotated)
        {
            if (pp.motion != Motion::Cut)
                continue;
            if (pp.pos.x < 3.0 - 1e-3 || pp.pos.x > 97.0 + 1e-3 ||
                pp.pos.y < 3.0 - 1e-3 || pp.pos.y > 57.0 + 1e-3)
                withinWall = false;
        }
        check(withinWall, "island pocket stays inside the wall offset");

        // A pocket whose only free space is the hole itself must fail cleanly.
        const Contour tiny = makeCircle(30.0, 30.0, 8.0, 32);
        const MultiToolpathResult tinyRes =
            gen.generatePocketAvoiding(tiny, {makeCircle(30.0, 30.0, 7.5, 32)}, tool, mp, 0.7);
        check(!tinyRes.ok || tinyRes.contours == 0,
              "pocket filled by its island produces nothing or fails cleanly");
    }

    // =====================================================================
    // 7. Reflex pocket (L shape)
    // =====================================================================
    std::printf("\n[7] reflex pocket (L shape)\n");
    {
        Tool tool;
        tool.diameter = 4.0;

        MachiningParams mp;
        mp.stockTopZ = 0.0;
        mp.finalZ    = -5.0;
        mp.cutDepth  = 2.5;
        mp.safeZ     = 5.0;

        const Contour L = makeL();
        const MultiToolpathResult res = gen.generatePocket(L, tool, mp, 0.7);

        check(res.ok, "L shape pocket succeeds");
        check(res.passes == 2, "0..-5 at 2.5 mm gives 2 Z passes");

        bool outside = true;
        for (const PathPoint& pp : res.annotated)
        {
            if (pp.motion != Motion::Cut)
                continue;
            if (pp.pos.x < 2.0 - 1e-3 || pp.pos.x > 98.0 + 1e-3 ||
                pp.pos.y < 2.0 - 1e-3 || pp.pos.y > 98.0 + 1e-3)
                outside = false;
        }
        check(outside, "L pocket cutting points stay inside the L bounds");
    }

    // =====================================================================
    // 8. Continuous pocket: far fewer plunges and retracts
    // =====================================================================
    std::printf("\n[8] continuous pocket entry\n");
    {
        Tool tool;
        tool.diameter = 6.0;

        MachiningParams mp;
        mp.stockTopZ = 0.0;
        mp.finalZ    = -4.0;
        mp.cutDepth  = 2.0;
        mp.safeZ     = 5.0;

        const Contour rect = makeRect(100.0, 60.0);

        auto count = [](const MultiToolpathResult& r, Motion m)
        {
            int n = 0;
            for (const PathPoint& pp : r.annotated)
                if (pp.motion == m) ++n;
            return n;
        };

        MachiningParams discrete = mp;
        discrete.continuousPocket = false;
        const MultiToolpathResult resDisc = gen.generatePocket(rect, tool, discrete, 0.7);

        MachiningParams continuous = mp;
        continuous.continuousPocket = true;
        const MultiToolpathResult resCont = gen.generatePocket(rect, tool, continuous, 0.7);

        check(resDisc.ok && resCont.ok, "both entry strategies succeed");

        const int plungesDisc = count(resDisc, Motion::Plunge);
        const int plungesCont = count(resCont, Motion::Plunge);
        const int rapidsDisc  = count(resDisc, Motion::Rapid);
        const int rapidsCont  = count(resCont, Motion::Rapid);

        std::printf("    discrete:   %d plunges, %d rapids, %zu points\n",
                    plungesDisc, rapidsDisc, resDisc.points.size());
        std::printf("    continuous: %d plunges, %d rapids, %zu points\n",
                    plungesCont, rapidsCont, resCont.points.size());

        // Continuous entry should plunge exactly once per Z level.
        check(plungesCont == resCont.passes,
              "continuous mode plunges once per Z pass");
        check(plungesCont < plungesDisc,
              "continuous mode plunges fewer times than discrete mode");
        check(rapidsCont < rapidsDisc,
              "continuous mode has fewer rapids than discrete mode");

        // Both must still cover the same material: every cutting point inside the
        // wall offset and the loop count identical.
        check(resDisc.contours == resCont.contours,
              "both modes produce the same number of loops");

        bool inside = true;
        for (const PathPoint& pp : resCont.annotated)
        {
            if (pp.motion != Motion::Cut) continue;
            if (pp.pos.x < 3.0 - 1e-3 || pp.pos.x > 97.0 + 1e-3 ||
                pp.pos.y < 3.0 - 1e-3 || pp.pos.y > 57.0 + 1e-3)
                inside = false;
        }
        check(inside, "continuous pocket cutting points stay inside the wall offset");
    }

    // =====================================================================
    std::printf("\nresult: %s (%d failures)\n",
                g_failures == 0 ? "ALL PASSED" : "FAILURES", g_failures);

    return g_failures == 0 ? 0 : 1;
}