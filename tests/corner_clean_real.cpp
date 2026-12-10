// ---------------------------------------------------------------------------
// Corner cleaning end-to-end, with the part the user actually machines
//
// The synthetic rectangle in corner_clean_test proves the pass removes material; this
// one repeats the exercise on the geometry of 00.stp - a 79 x 47 outline with four
// through holes - because the holes change what "leftover" means: the cutter must go
// around them, and the cleaning pass must not cut into them either.
//
// It runs the same three stages the UI builds: rough with Ø6, measure, clean with Ø2.
// ---------------------------------------------------------------------------

#include <algorithm>
#include <cmath>
#include <cstdio>

#include "model/Tool.h"
#include "toolpath/ContourToolpath.h"
#include "toolpath/CornerClean.h"
#include "toolpath/LeftoverCheck.h"

using namespace cam;

static int g_failures = 0;

static void check(bool cond, const char* what)
{
    std::printf("  [%s] %s\n", cond ? "PASS" : "FAIL", what);
    if (!cond)
        ++g_failures;
}

// A circle as a closed polygon.
static Contour circle(Point2 centre, double diameter, int n = 64)
{
    Contour c;
    double minX = 1e18, maxX = -1e18, minY = 1e18, maxY = -1e18;
    for (int i = 0; i < n; ++i)
    {
        const double a = 2.0 * 3.14159265358979323846 * i / n;
        const Point2 p{centre.x + diameter * 0.5 * std::cos(a),
                       centre.y + diameter * 0.5 * std::sin(a)};
        c.push_back(p);
        minX = std::min(minX, p.x); maxX = std::max(maxX, p.x);
        minY = std::min(minY, p.y); maxY = std::max(maxY, p.y);
    }
    (void)minX; (void)maxX; (void)minY; (void)maxY;
    return c;
}

int main()
{
    std::printf("==========================================\n");
    std::printf(" MyCAM corner cleaning on the real part shape\n");
    std::printf("==========================================\n");

    // 00.stp after the user's rotation: 79 x 47 outline, Z from 0 to 16, four Ø3.5
    // through holes at (+-19, +-12.5).
    const Contour outline{Point2{-39.5, -23.5}, Point2{39.5, -23.5},
                          Point2{39.5, 23.5},  Point2{-39.5, 23.5}};

    std::vector<Contour> holes;
    holes.push_back(circle(Point2{-19.0, -12.5}, 3.5));
    holes.push_back(circle(Point2{ 19.0, -12.5}, 3.5));
    holes.push_back(circle(Point2{ 19.0,  12.5}, 3.5));
    holes.push_back(circle(Point2{-19.0,  12.5}, 3.5));

    std::printf("\npart: 79 x 47, 4 x Ø3.5 through holes\n");

    Tool mill;
    mill.number   = 1;
    mill.diameter = 6.0;

    Tool clean;
    clean.number   = 3;
    clean.diameter = 2.0;

    MachiningParams mp;
    mp.stockTopZ = 0.0;
    mp.finalZ    = -16.0;
    mp.cutDepth  = 2.0;
    mp.safeZ     = 26.0;
    mp.continuousPocket = true;

    // ---- roughing, avoiding the holes ----
    std::printf("\n[1] pocket with the Ø%.1f mill, going around the holes\n", mill.diameter);

    ContourToolpath gen;
    const MultiToolpathResult rough =
        gen.generatePocketAvoiding(outline, holes, mill, mp, 0.7);

    if (!rough.ok)
    {
        std::printf("    pocket failed: %s\n", rough.error.c_str());
        return 1;
    }

    std::printf("    %zu points, %d loops, %d levels\n",
                rough.annotated.size(), rough.contours, rough.passes);
    check(rough.ok, "pocket path generated around the holes");

    // ---- leftover, measured against the ROUGHING tool's target ----
    //
    // findPocketLeftover() shrinks the target by the tool radius: a Ø2 cutter is expected
    // to reach within 1 mm of the wall, a Ø6 one only within 3 mm. Measuring the Ø6 path
    // against a Ø2 target therefore reports the entire 2 mm band it can never reach as
    // "uncut" - 100 %, which says nothing about the corners.
    //
    // Both measurements below use the roughing tool, so the target is the area the Ø6 was
    // responsible for, and the difference isolates what the cleaning pass added.
    std::printf("\n[2] leftover after roughing (measured for the Ø%.1f mill)\n",
                mill.diameter);

    const LeftoverReport before =
        findPocketLeftover(rough.annotated, outline, holes, mill);

    std::printf("    uncut: %.1f mm^2 (%.2f %% of the pocket)\n",
                before.leftoverArea, before.leftoverFraction * 100.0);
    std::printf("    regions: %zu, missed: %d\n",
                before.regions.size(), before.missedRegionCount);
    std::printf("    radius-limited: %.1f mm^2, missed: %.1f mm^2\n",
                before.radiusLimitedArea, before.missedArea);

    check(before.radiusLimitedArea > 0.0, "the mill leaves corner material");
    check(before.missedRegionCount == 0, "nothing was skipped outright");
    check(before.leftoverFraction < 0.20, "roughing clears most of the pocket");

    // ---- cleaning ----
    std::printf("\n[3] cleaning with the Ø%.1f cutter\n", clean.diameter);

    CornerCleanParams cp;
    cp.safeZ = mp.safeZ;

    const CornerCleanResult cr = generateCornerClean(before, clean, mp, cp);

    if (!cr.ok)
    {
        std::printf("    cleaning failed: %s\n", cr.error.c_str());
        return 1;
    }

    std::printf("    %d regions, %d loops, %zu points\n",
                cr.regionsCleaned, cr.loops, cr.path.size());

    check(cr.ok, "cleaning path generated");
    check(cr.regionsCleaned > 0, "corners were identified");

    // ---- after ----
    std::printf("\n[4] leftover after cleaning\n");

    AnnotatedToolpath combined = rough.annotated;
    combined.insert(combined.end(), cr.path.begin(), cr.path.end());

    const LeftoverReport after =
        findPocketLeftover(combined, outline, holes, mill);

    const double removed = before.leftoverArea - after.leftoverArea;
    const double pct = before.leftoverArea > 0.0
                           ? removed / before.leftoverArea * 100.0 : 0.0;

    std::printf("    uncut: %.1f mm^2\n", after.leftoverArea);
    std::printf("    removed: %.1f mm^2 (%.1f %%)\n", removed, pct);

    check(after.leftoverArea < before.leftoverArea, "uncut area went down");
    check(pct > 50.0, "more than half of the corner material was removed");

    // ---- the cleaning pass must not cut into the holes ----
    std::printf("\n[5] the cleaning pass keeps out of the holes\n");

    {
        // A Ø2 cutter centred closer than (3.5 + 2) / 2 = 2.75 mm to a hole's centre
        // would overlap the wall.
        int insideHole = 0;

        for (const PathPoint& p : cr.path)
        {
            if (p.motion != Motion::Cut)
                continue;

            for (const Point2& c : {Point2{-19.0, -12.5}, Point2{19.0, -12.5},
                                    Point2{19.0, 12.5}, Point2{-19.0, 12.5}})
            {
                if (std::hypot(p.pos.x - c.x, p.pos.y - c.y) < 2.75)
                {
                    ++insideHole;
                    break;
                }
            }
        }

        std::printf("    cut points inside a hole wall: %d\n", insideHole);
        check(insideHole == 0, "no cutting move enters a hole");
    }

    // ---- depth ----
    std::printf("\n[6] the cleaning pass reaches the bottom\n");

    {
        double lowest = 0.0;
        for (const PathPoint& p : cr.path)
            lowest = std::min(lowest, p.pos.z);

        std::printf("    lowest Z: %.2f (final is %.2f)\n", lowest, mp.finalZ);
        check(std::fabs(lowest - mp.finalZ) < 1e-6, "the pass reaches the final depth");
    }

    // =====================================================================
    // 7. no cutting move crosses the part
    // =====================================================================
    //
    // Regions were visited with a greedy nearest-neighbour walk, which on this shape hopped
    // around the left corners and then jumped to the right ones: 69 mm at depth through
    // material, and 56 other moves over 10 mm. The pass now orders by angle and lifts when
    // the next region is more than a few tool diameters away.
    std::printf("\n[7] the pass never drags across the part\n");
    {
        double longest = 0.0;
        int over10 = 0;

        for (std::size_t i = 1; i < cr.path.size(); ++i)
        {
            if (cr.path[i].motion != Motion::Cut || cr.path[i - 1].motion != Motion::Cut)
                continue;

            const double dx = cr.path[i].pos.x - cr.path[i - 1].pos.x;
            const double dy = cr.path[i].pos.y - cr.path[i - 1].pos.y;
            const double d = std::sqrt(dx * dx + dy * dy);

            longest = std::max(longest, d);
            if (d > 10.0)
                ++over10;
        }

        std::printf("    longest cutting move: %.2f mm, over 10 mm: %d\n", longest, over10);

        check(longest < 10.0, "no cutting move is longer than 10 mm");
        check(over10 == 0, "nothing resembles a traverse across the part");
    }

    std::printf("\nresult: %s (%d failures)\n",
                g_failures == 0 ? "ALL PASSED" : "FAILURES", g_failures);

    return g_failures == 0 ? 0 : 1;
}