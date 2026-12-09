// ---------------------------------------------------------------------------
// Pocket path sanity: no long traverse through uncut material
//
// The bug this guards against produced a single diagonal move spanning the whole part:
// each concentric loop entered at an arbitrary vertex, so the connecting move between two
// loops ran from one corner to the opposite one, straight through material the roughing
// pass had not reached yet.
//
// A connecting move is legitimate - it crosses already-cleared ground - but it must be
// about one step over long. Anything much longer is a traverse across the part.
// ---------------------------------------------------------------------------

#include <algorithm>
#include <cmath>
#include <cstdio>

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

int main()
{
    std::printf("==========================================\n");
    std::printf(" MyCAM pocket path sanity\n");
    std::printf("==========================================\n");

    const Contour rect{Point2{0, 0}, Point2{100, 0}, Point2{100, 60}, Point2{0, 60}};

    Tool tool;
    tool.diameter = 6.0;

    MachiningParams mp;
    mp.stockTopZ = 0.0;
    mp.finalZ    = -6.0;
    mp.cutDepth  = 2.0;
    mp.safeZ     = 10.0;
    mp.continuousPocket = true;

    ContourToolpath gen;
    const double stepOver = 0.7 * tool.diameter;

    const MultiToolpathResult r = gen.generatePocket(rect, tool, mp, 0.7);
    check(r.ok, "pocket generated");

    const AnnotatedToolpath& p = r.annotated;

    // =====================================================================
    // 1. no DIAGONAL cut move spans the part
    // =====================================================================
    //
    // Centre clean-up passes legitimately run the full width of the pocket's inner
    // region - they are straight lines along an axis, and that is the whole point. What
    // must not happen is a diagonal move crossing from one corner of the part to the
    // opposite one, which is what an unaligned loop entry produced.
    //
    // So the test looks at moves that are both long AND oblique.
    std::printf("\n[1] no oblique cut move traverses the part\n");
    {
        double worstDiag = 0.0;
        std::size_t worstAt = 0;

        for (std::size_t i = 1; i < p.size(); ++i)
        {
            if (p[i].motion != Motion::Cut)
                continue;

            const double dx = p[i].pos.x - p[i - 1].pos.x;
            const double dy = p[i].pos.y - p[i - 1].pos.y;
            const double d = std::sqrt(dx * dx + dy * dy);

            // "Oblique" means neither component dominates: a pure horizontal or vertical
            // pass is fine however long it is.
            const double minor = std::min(std::fabs(dx), std::fabs(dy));
            const double major = std::max(std::fabs(dx), std::fabs(dy));

            if (major < 1e-9 || minor / major > 0.2)
            {
                if (d > worstDiag)
                {
                    worstDiag = d;
                    worstAt = i;
                }
            }
        }

        std::printf("    longest oblique cut: %.2f mm (step over is %.2f)\n",
                    worstDiag, stepOver);

        if (worstAt > 0 && worstDiag > 1.0)
        {
            std::printf("    at (%.1f,%.1f) -> (%.1f,%.1f)\n",
                        p[worstAt - 1].pos.x, p[worstAt - 1].pos.y,
                        p[worstAt].pos.x, p[worstAt].pos.y);
        }

        check(worstDiag < stepOver * 3.0,
              "no oblique cut move is longer than 3x the step over");
    }

    // =====================================================================
    // 1b. the axis-aligned clean-up passes stay inside the part
    // =====================================================================
    std::printf("\n[1b] long straight passes stay within the pocket\n");
    {
        double worst = 0.0;
        for (std::size_t i = 1; i < p.size(); ++i)
        {
            if (p[i].motion != Motion::Cut)
                continue;
            const double dx = std::fabs(p[i].pos.x - p[i - 1].pos.x);
            const double dy = std::fabs(p[i].pos.y - p[i - 1].pos.y);
            worst = std::max(worst, std::max(dx, dy));
        }

        std::printf("    longest axis-aligned cut: %.2f mm (pocket is 100 x 60)\n", worst);

        // The pass may reach the inner wall minus the tool radius, never beyond the part.
        check(worst < 100.0, "no straight pass exceeds the pocket width");
    }

    // =====================================================================
    // 1c. concentric loops stay rectangular
    // =====================================================================
    //
    // Offsetting each loop from the previous one accumulated the offsetter's per-vertex
    // rounding, and by the fourth loop a 100x60 rectangle had turned into a visibly
    // skewed parallelogram. Offsetting the base by an increasing distance removes the
    // drift; this check pins that down by verifying the loops are still axis-aligned.
    std::printf("\n[1c] concentric loops stay axis-aligned\n");
    {
        // Collect each loop as the maximal run of cut moves that returns to its start.
        // A rectangle's edges are horizontal or vertical; a skewed one has oblique edges.
        int axisAligned = 0;
        int oblique = 0;

        for (std::size_t i = 1; i < p.size(); ++i)
        {
            if (p[i].motion != Motion::Cut)
                continue;

            const double dx = std::fabs(p[i].pos.x - p[i - 1].pos.x);
            const double dy = std::fabs(p[i].pos.y - p[i - 1].pos.y);

            if (dx < 1e-6 || dy < 1e-6)
                ++axisAligned;
            else
                ++oblique;
        }

        std::printf("    axis-aligned cut moves: %d, oblique: %d\n", axisAligned, oblique);

        // The only oblique cut moves left should be the short loop-to-loop connections,
        // which are a small minority of all moves.
        check(oblique < axisAligned,
              "axis-aligned moves outnumber oblique ones");
    }

    // =====================================================================
    // 1d. the retract happens where the tool is
    // =====================================================================
    //
    // In continuous mode one retract is emitted per level. It used to be placed at
    // loops.back().front() - the START of the last loop - but the last loop is the open
    // centre pass, which the tool leaves at its far END. The result was a cut-across move
    // from one side of the pocket to the other before retracting.
    std::printf("\n[1d] the retract starts where the tool stopped\n");
    {
        double worst = 0.0;

        for (std::size_t i = 1; i < p.size(); ++i)
        {
            if (p[i].motion != Motion::Rapid || p[i - 1].motion == Motion::Rapid)
                continue;

            // A rapid that follows cutting: it must not move far in XY while still at
            // depth, or the tool drags sideways through the part.
            const double dx = std::fabs(p[i].pos.x - p[i - 1].pos.x);
            const double dy = std::fabs(p[i].pos.y - p[i - 1].pos.y);
            const double d = std::sqrt(dx * dx + dy * dy);

            if (std::fabs(p[i].pos.z - p[i - 1].pos.z) > 1e-6 && d > worst)
                worst = d;
        }

        std::printf("    largest XY move during a retract: %.2f mm\n", worst);
        check(worst < 1e-6, "a retract lifts straight up, with no sideways travel");
    }

    // =====================================================================
    // 2. the pocket is actually cleared
    // =====================================================================
    std::printf("\n[2] the pocket is cleared\n");
    {
        const LeftoverReport lr = findPocketLeftover(p, rect, {}, tool);
        std::printf("    uncut: %.1f mm^2 (%.2f %%)\n",
                    lr.leftoverArea, lr.leftoverFraction * 100.0);

        // Only corners may remain, and only a small fraction of the area.
        check(lr.leftoverFraction < 0.08, "less than 8% of the pocket is uncut");
        check(lr.missedRegionCount == 0, "nothing was skipped outright");
    }

    // =====================================================================
    // 3. every Z level reaches the bottom
    // =====================================================================
    std::printf("\n[3] the path reaches the final depth\n");
    {
        double lowest = 0.0;
        for (const PathPoint& q : p)
            lowest = std::min(lowest, q.pos.z);

        std::printf("    lowest Z: %.2f (final is %.2f)\n", lowest, mp.finalZ);
        check(std::fabs(lowest - mp.finalZ) < 1e-6, "the last level is the final depth");
    }

    std::printf("\nresult: %s (%d failures)\n",
                g_failures == 0 ? "ALL PASSED" : "FAILURES", g_failures);

    return g_failures == 0 ? 0 : 1;
}