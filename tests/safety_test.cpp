// ---------------------------------------------------------------------------
// Leftover detection and parameter validation tests
//
// These two checks are what turn "generates G-code" into "generates G-code that is
// safe to run on a machine", so each invariant here maps to a real failure mode:
//
//   * leftover detection must find a region the toolpath genuinely missed
//   * it must NOT report the tool radius band along a wall as a defect
//   * parameter checks must flag the numbers that break tools
//   * they must NOT flag ordinary, sensible values
//
// Exit code 0 = all checks passed.
// ---------------------------------------------------------------------------

#include <cmath>
#include <cstdio>
#include <string>

#include "gcode/ParamCheck.h"
#include "model/Tool.h"
#include "toolpath/ContourToolpath.h"
#include "toolpath/LeftoverCheck.h"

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

static Contour makeRect(double w, double h)
{
    return Contour{Point2{0, 0}, Point2{w, 0}, Point2{w, h}, Point2{0, h}};
}

// ---------------------------------------------------------------------------
int main()
{
    std::printf("==========================================\n");
    std::printf(" MyCAM leftover + parameter tests\n");
    std::printf("==========================================\n");

    // =====================================================================
    // 1. a fully pocketed rectangle leaves nothing
    // =====================================================================
    std::printf("\n[1] complete pocket has no leftover\n");
    {
        Tool tool;
        tool.diameter = 6.0;

        MachiningParams mp;
        mp.stockTopZ = 0.0;
        mp.finalZ    = -4.0;
        mp.cutDepth  = 2.0;
        mp.safeZ     = 5.0;

        const Contour rect = makeRect(100.0, 60.0);

        ContourToolpath gen;
        const MultiToolpathResult path = gen.generatePocket(rect, tool, mp, 0.7);
        check(path.ok, "pocket generated");

        const LeftoverReport rep =
            findPocketLeftover(path.annotated, rect, {}, tool);

        std::printf("    target %.1f mm^2, swept %.1f mm^2, leftover %.3f mm^2 (%.4f %%)\n",
                    rep.targetArea, rep.sweptArea, rep.leftoverArea,
                    rep.leftoverFraction * 100.0);

        check(rep.available, "leftover check available");
        check(rep.ok, "leftover check ran");

        // Concentric-loop pocketing leaves small triangles in the inside corners:
        // the loops are square but the cutter is round, so each corner keeps a
        // sliver. That is inherent to the strategy and normal for clearing, so the
        // expectation is a small fraction, not zero.
        check(rep.leftoverFraction < 0.08,
              "corner slivers stay under 8 % of the pocket");

        // Every one of those slivers is a corner the cutter cannot enter, so the
        // report must classify them as radius-limited rather than as misses. A
        // correct program that is flagged as "missing material" would be useless.
        std::printf("    radius-limited %.1f mm^2, missed %.1f mm^2 (%d regions)\n",
                    rep.radiusLimitedArea, rep.missedArea, rep.missedRegionCount);
        check(rep.missedRegionCount == 0,
              "corner slivers are classified as radius-limited, not misses");
        check(rep.onlyRadiusLimited, "the report says nothing was actually missed");

        // What must NOT happen is a large contiguous region left behind: that is a
        // genuine programming error.
        double largest = 0.0;
        for (const LeftoverRegion& r : rep.regions)
            largest = std::max(largest, r.area);
        std::printf("    largest leftover region %.1f mm^2\n", largest);
        check(largest < rep.targetArea * 0.02,
              "no single leftover region exceeds 2 % of the pocket");

        // The CENTRE of the pocket must be covered. Concentric loops stop when the
        // inset collapses, leaving a band along the short axis that no loop reaches;
        // before the centre-band pass was added this was a single contiguous region
        // of tens of square millimetres right in the middle of the part.
        {
            const Point2 centre{50.0, 30.0};
            bool centreInLeftover = false;
            for (const LeftoverRegion& r : rep.regions)
            {
                if (pointInPolygon(centre, r.outline))
                {
                    centreInLeftover = true;
                    break;
                }
            }
            check(!centreInLeftover, "the pocket centre is machined");
        }

        // The tool radius band along the wall is unreachable by definition and must
        // not be counted as a defect.
        check(rep.targetArea < 100.0 * 60.0, "wall band excluded from the target");
        check(rep.targetArea > 80.0 * 40.0, "most of the pocket is in the target");
    }

    // =====================================================================
    // 2. a toolpath that skips a corner is detected
    // =====================================================================
    std::printf("\n[2] a deliberately incomplete path is detected\n");
    {
        Tool tool;
        tool.diameter = 6.0;

        const Contour rect = makeRect(100.0, 60.0);

        // Build a path that only walks the outer wall, never clearing the interior.
        AnnotatedToolpath sparse;
        auto add = [&sparse](double x, double y, double z, Motion m)
        {
            sparse.push_back(PathPoint{Point3{x, y, z}, m});
        };

        add(3.0,  3.0, 5.0,  Motion::Rapid);
        add(3.0,  3.0, -4.0, Motion::Plunge);
        add(97.0, 3.0, -4.0, Motion::Cut);
        add(97.0, 57.0, -4.0, Motion::Cut);
        add(3.0,  57.0, -4.0, Motion::Cut);
        add(3.0,  3.0, -4.0, Motion::Cut);
        add(3.0,  3.0, 5.0,  Motion::Rapid);

        const LeftoverReport rep =
            findPocketLeftover(sparse, rect, {}, tool);

        std::printf("    leftover %.1f mm^2 (%.1f %% of target)\n",
                    rep.leftoverArea, rep.leftoverFraction * 100.0);

        check(rep.ok, "check ran on the sparse path");
        check(!rep.clean, "a wall-only path is reported as leaving material");
        check(rep.leftoverFraction > 0.5,
              "most of the interior is reported uncut");
        check(!rep.regions.empty(), "at least one leftover region is returned");

        // The whole interior is far from the wall pass, so it must be classified as
        // MISSED - this is the case the distinction exists to catch.
        std::printf("    radius-limited %.1f mm^2, missed %.1f mm^2 (%d regions)\n",
                    rep.radiusLimitedArea, rep.missedArea, rep.missedRegionCount);
        check(rep.missedRegionCount > 0,
              "skipped interior is classified as a miss, not a corner artefact");
        check(!rep.onlyRadiusLimited,
              "the report does not claim the path is complete");
    }

    // =====================================================================
    // 3. holes reduce the target area
    // =====================================================================
    std::printf("\n[3] holes shrink the target region\n");
    {
        Tool tool;
        tool.diameter = 6.0;

        MachiningParams mp;
        mp.stockTopZ = 0.0;
        mp.finalZ    = -4.0;
        mp.cutDepth  = 2.0;
        mp.safeZ     = 5.0;

        const Contour rect = makeRect(100.0, 60.0);

        Contour hole;
        for (int i = 0; i < 24; ++i)
        {
            const double a = 2.0 * 3.14159265358979 * i / 24;
            hole.push_back(Point2{50.0 + 10.0 * std::cos(a),
                                  30.0 + 10.0 * std::sin(a)});
        }

        ContourToolpath gen;

        // The target is built from the pocket and its holes, independent of which
        // generator produced the path. That is the point of the check: it measures
        // what SHOULD be removed against what WAS removed.
        const MultiToolpathResult path = gen.generatePocket(rect, tool, mp, 0.7);

        const LeftoverReport repNoHole =
            findPocketLeftover(path.annotated, rect, {}, tool);

        const LeftoverReport repHole =
            findPocketLeftover(path.annotated, rect, {hole}, tool);

        std::printf("    without hole: target %.1f mm^2\n", repNoHole.targetArea);
        std::printf("    with hole:    target %.1f mm^2\n", repHole.targetArea);

        // A hole removes a disc of radius 10 plus the tool radius band around it,
        // so the target must shrink by well over the hole area itself.
        check(repHole.targetArea < repNoHole.targetArea,
              "a hole reduces the target area");
        check(repHole.ok, "check ran with a hole");

        const double removed = repNoHole.targetArea - repHole.targetArea;
        std::printf("    target reduced by %.1f mm^2\n", removed);
        check(removed > 3.14159 * 10.0 * 10.0,
              "the reduction is at least the hole's own area");
    }

    // =====================================================================
    // 4. parameter checks catch broken values
    // =====================================================================
    std::printf("\n[4] parameter checks catch unsafe values\n");
    {
        ParamCheckInput in;
        in.tool.diameter = 6.0;
        in.material      = Material::Aluminium;

        in.params.stockTopZ    = 0.0;
        in.params.finalZ       = -5.0;
        in.params.cutDepth     = 2.0;
        in.params.feedRate     = 800.0;
        in.params.plungeFeed   = 300.0;
        in.params.spindleSpeed = 6000.0;
        in.params.safeZ        = 5.0;

        const ParamCheckResult good = checkParameters(in);
        std::printf("    sensible parameters: %d critical, %d warning\n",
                    good.criticalCount, good.warningCount);
        check(good.ok, "sensible parameters pass");
        check(good.criticalCount == 0, "no critical issues for sensible values");
        check(good.suggestedRpm > 1000.0 && good.suggestedRpm < 40000.0,
              "a plausible spindle speed is suggested");

        // Depth of cut beyond 1.5 x diameter is critical.
        ParamCheckInput deep = in;
        deep.params.cutDepth = 20.0;
        const ParamCheckResult deepRes = checkParameters(deep);
        check(!deepRes.ok, "20 mm depth of cut with a 6 mm tool is critical");

        // Plunge feed above the cutting feed is a classic dangerous typo.
        ParamCheckInput plunge = in;
        plunge.params.plungeFeed = 2000.0;
        const ParamCheckResult plungeRes = checkParameters(plunge);
        check(!plungeRes.ok, "plunge feed above cutting feed is critical");

        // Zero spindle speed.
        ParamCheckInput zeroRpm = in;
        zeroRpm.params.spindleSpeed = 0.0;
        check(!checkParameters(zeroRpm).ok, "zero spindle speed is critical");

        // Final Z above the stock top.
        ParamCheckInput badZ = in;
        badZ.params.finalZ = 10.0;
        check(!checkParameters(badZ).ok, "bottom above top is critical");

        // Clearance below the stock top is FATAL, not a warning.
        //
        // G43 H<n> Z<safeZ> moves the tool to that height the moment the length
        // offset applies, so a clearance plane below the part drives the tool into
        // the workpiece before the first cutting move. The toolpath clamps its own
        // retract height, which hides the problem inside the path but leaves the
        // program's G43 and retract blocks at the unsafe height - so the mistake
        // must be refused, not warned about.
        ParamCheckInput lowSafe = in;
        lowSafe.params.safeZ = -5.0;
        const ParamCheckResult lowRes = checkParameters(lowSafe);
        check(!lowRes.ok, "clearance below the stock is critical");
        check(lowRes.criticalCount > 0, "and blocks program generation");
    }

    // =====================================================================
    // 5. extreme spindle speed is warned about
    // =====================================================================
    std::printf("\n[5] unrealistic spindle speed is flagged\n");
    {
        ParamCheckInput in;
        in.tool.diameter       = 6.0;
        in.material            = Material::MildSteel;
        in.params.cutDepth     = 2.0;
        in.params.feedRate     = 400.0;
        in.params.plungeFeed   = 150.0;
        in.params.spindleSpeed = 30000.0;   // far too fast for steel with a 6 mm tool
        in.params.safeZ        = 5.0;

        const ParamCheckResult res = checkParameters(in);
        std::printf("    6 mm tool, steel, 30000 rpm: %d warnings\n", res.warningCount);
        check(res.warningCount > 0, "30000 rpm in steel raises a warning");
    }

    std::printf("\nresult: %s (%d failures)\n",
                g_failures == 0 ? "ALL PASSED" : "FAILURES", g_failures);

    return g_failures == 0 ? 0 : 1;
}