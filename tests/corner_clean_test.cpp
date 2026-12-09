// ---------------------------------------------------------------------------
// Corner cleaning tests
//
// The property that matters is the one the feature exists for: after the cleaning pass,
// less material is left uncut than before. Anything else (loop counts, ordering) is
// cosmetic.
//
// Exit code 0 = all checks passed.
// ---------------------------------------------------------------------------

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

int main()
{
    std::printf("==========================================\n");
    std::printf(" MyCAM corner cleaning tests\n");
    std::printf("==========================================\n");

    const Contour rect{Point2{0, 0}, Point2{100, 0}, Point2{100, 60}, Point2{0, 60}};

    // ---- rough out the pocket with a Ø6 cutter ----
    Tool rough;
    rough.diameter = 6.0;

    MachiningParams mp;
    mp.stockTopZ = 0.0;
    mp.finalZ    = -4.0;
    mp.cutDepth  = 2.0;
    mp.safeZ     = 10.0;

    ContourToolpath gen;
    const MultiToolpathResult roughPath = gen.generatePocket(rect, rough, mp, 0.7);
    check(roughPath.ok, "roughing path generated");

    const LeftoverReport before = findPocketLeftover(roughPath.annotated, rect, {}, rough);
    std::printf("    before: %.1f mm^2 uncut (%.2f %%), %zu regions\n",
                before.leftoverArea, before.leftoverFraction * 100.0,
                before.regions.size());

    check(before.radiusLimitedArea > 0.0, "the roughing pass leaves corner material");
    check(before.missedRegionCount == 0, "all of it is radius-limited");

    // =====================================================================
    // 1. cleaning with a smaller cutter produces a path
    // =====================================================================
    std::printf("\n[1] a small cutter produces a cleaning path\n");
    {
        Tool clean;
        clean.diameter = 2.0;

        CornerCleanParams cp;
        CornerCleanResult r = generateCornerClean(before, clean, mp, cp);

        std::printf("    cleaned %d regions, %d loops, longest %.2f mm, %zu points\n",
                    r.regionsCleaned, r.loops, r.longestLoop, r.path.size());

        check(r.ok, "cleaning path generated");
        check(r.regionsCleaned > 0, "at least one corner was cleaned");
        check(!r.path.empty(), "the path has points");
    }

    // =====================================================================
    // 2. the cleaning pass actually removes material
    // =====================================================================
    std::printf("\n[2] the cleaning pass removes material\n");
    {
        Tool clean;
        clean.diameter = 2.0;

        CornerCleanParams cp;
        CornerCleanResult r = generateCornerClean(before, clean, mp, cp);

        // Both passes together.
        AnnotatedToolpath combined = roughPath.annotated;
        combined.insert(combined.end(), r.path.begin(), r.path.end());

        // Both measurements must use the SAME tool.
        //
        // findPocketLeftover() shrinks the target region by the tool radius (a cutter
        // cannot reach within its own radius of a wall, and that band is not a defect),
        // so measures with different tools are of different targets and cannot be
        // compared. Using the roughing tool for both keeps the target fixed and isolates
        // exactly what the cleaning pass added.
        const LeftoverReport after = findPocketLeftover(combined, rect, {}, rough);
        const LeftoverReport roughOnly = findPocketLeftover(roughPath.annotated, rect, {}, rough);

        std::printf("    before cleaning: %.1f mm^2 uncut\n", roughOnly.leftoverArea);
        std::printf("    after  cleaning: %.1f mm^2 uncut\n", after.leftoverArea);

        check(after.leftoverArea < roughOnly.leftoverArea,
              "the cleaned path leaves less material than roughing alone");

        const double removed = roughOnly.leftoverArea - after.leftoverArea;
        std::printf("    removed: %.1f mm^2 (%.1f %% of the leftover)\n", removed,
                    roughOnly.leftoverArea > 0.0
                        ? removed / roughOnly.leftoverArea * 100.0
                        : 0.0);

        check(removed > 1.0, "a measurable amount was removed");
    }

    // =====================================================================
    // 3. no leftover means nothing to do
    // =====================================================================
    std::printf("\n[3] an already-clean pocket needs no cleaning\n");
    {
        LeftoverReport empty;
        empty.ok = true;

        Tool clean;
        clean.diameter = 2.0;

        const CornerCleanResult r =
            generateCornerClean(empty, clean, mp, CornerCleanParams{});
        check(!r.ok, "cleaning is refused when there is no leftover");
    }

    // =====================================================================
    // 4. missed regions are not silently "cleaned"
    // =====================================================================
    std::printf("\n[4] skipped areas are not passed off as corners\n");
    {
        LeftoverReport missed;
        missed.ok = true;

        LeftoverRegion reg;
        reg.area = 500.0;
        reg.centroid = Point2{50, 30};
        reg.kind = LeftoverKind::Missed;
        for (int i = 0; i < 4; ++i)
        {
            const double a = 2.0 * 3.14159265358979 * i / 4.0;
            reg.outline.push_back(Point2{50 + 20 * std::cos(a), 30 + 20 * std::sin(a)});
        }
        missed.regions.push_back(reg);
        missed.missedRegionCount = 1;
        missed.missedArea = 500.0;

        Tool clean;
        clean.diameter = 2.0;

        const CornerCleanResult r =
            generateCornerClean(missed, clean, mp, CornerCleanParams{});
        check(!r.ok, "a path made only of missed regions is refused");
    }

    std::printf("\nresult: %s (%d failures)\n",
                g_failures == 0 ? "ALL PASSED" : "FAILURES", g_failures);

    return g_failures == 0 ? 0 : 1;
}