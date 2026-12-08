// ---------------------------------------------------------------------------
// Playback tests
//
// Playback is what the operator watches instead of running the machine, so it has
// to be trustworthy in the small things: the cursor must not overshoot, the tool
// position must lie between the surrounding points, seeking must clamp, and the
// traversed colouring must never run ahead of the tool.
//
// Exit code 0 = all checks passed.
// ---------------------------------------------------------------------------

#include <cmath>
#include <cstdio>

#include "toolpath/Playback.h"

using namespace cam;

static int g_failures = 0;

static void check(bool cond, const char* what)
{
    std::printf("  [%s] %s\n", cond ? "PASS" : "FAIL", what);
    if (!cond)
        ++g_failures;
}

static AnnotatedToolpath makePath()
{
    // A short L-shaped cut: rapid, plunge, two cuts, retract.
    AnnotatedToolpath p;
    p.push_back(PathPoint{Point3{0, 0, 20}, Motion::Rapid});
    p.push_back(PathPoint{Point3{0, 0, -2}, Motion::Plunge});
    p.push_back(PathPoint{Point3{10, 0, -2}, Motion::Cut});
    p.push_back(PathPoint{Point3{10, 10, -2}, Motion::Cut});
    p.push_back(PathPoint{Point3{10, 10, 20}, Motion::Rapid});
    return p;
}

int main()
{
    std::printf("==========================================\n");
    std::printf(" MyCAM playback tests\n");
    std::printf("==========================================\n");

    // =====================================================================
    // 1. the cursor starts at the beginning and stops at the end
    // =====================================================================
    std::printf("\n[1] playback starts at the beginning and stops at the end\n");
    {
        Playback pb;
        pb.setPath(makePath());

        check(!pb.empty(), "path attached");
        check(pb.progressFraction() == 0.0, "starts at zero progress");
        check(!pb.finished(), "not finished at the start");

        pb.state().movesPerSecond = 100.0;
        pb.play();

        // Far more time than needed.
        pb.advance(10.0);

        check(pb.finished(), "reaches the end");
        check(pb.progressFraction() == 1.0, "progress is exactly 1.0");
        check(!pb.state().playing, "playback stops at the end instead of looping");

        const ToolPosition tp = pb.toolPosition();
        check(std::fabs(tp.x - 10.0) < 1e-9 && std::fabs(tp.z - 20.0) < 1e-9,
              "the tool ends at the last point");
    }

    // =====================================================================
    // 2. the tool position is interpolated between points
    // =====================================================================
    std::printf("\n[2] the tool position lies between consecutive points\n");
    {
        Playback pb;
        pb.setPath(makePath());

        // The path is: 0:(0,0,20)  1:(0,0,-2)  2:(10,0,-2)  3:(10,10,-2)  4:(10,10,20)
        //
        // At cursor 1.0 the tool is exactly on point 1.
        pb.state().cursor = 1.0;
        const ToolPosition t1 = pb.toolPosition();
        check(t1.index == 1, "index is the point at the cursor");
        check(std::fabs(t1.fraction) < 1e-9, "fraction is zero at an integer cursor");
        check(std::fabs(t1.x - 0.0) < 1e-9 && std::fabs(t1.z + 2.0) < 1e-9,
              "the tool is exactly on point 1");

        // Halfway between 1:(0,0,-2) and 2:(10,0,-2) -> (5,0,-2).
        pb.state().cursor = 1.5;
        const ToolPosition tp = pb.toolPosition();
        std::printf("    tool at (%.2f, %.2f, %.2f)\n", tp.x, tp.y, tp.z);
        check(std::fabs(tp.x - 5.0) < 1e-9, "X is interpolated halfway along the cut");
        check(std::fabs(tp.y - 0.0) < 1e-9, "Y is on the segment");
        check(std::fabs(tp.z + 2.0) < 1e-9, "Z is at the cut depth");
        check(tp.index == 1, "index is the point before the cursor");
        check(std::fabs(tp.fraction - 0.5) < 1e-9, "fraction is one half");

        // Quarter of the way between 2:(10,0,-2) and 3:(10,10,-2) -> (10,2.5,-2).
        pb.state().cursor = 2.25;
        const ToolPosition tp2 = pb.toolPosition();
        std::printf("    tool at (%.2f, %.2f, %.2f)\n", tp2.x, tp2.y, tp2.z);
        check(std::fabs(tp2.y - 2.5) < 1e-6, "Y is a quarter of the way along");
    }

    // =====================================================================
    // 3. seeking clamps to the path
    // =====================================================================
    std::printf("\n[3] seeking clamps\n");
    {
        Playback pb;
        pb.setPath(makePath());

        pb.seekFraction(-1.0);
        check(pb.progressFraction() == 0.0, "negative seek clamps to the start");

        pb.seekFraction(2.0);
        check(pb.progressFraction() == 1.0, "over-unity seek clamps to the end");

        pb.seekFraction(0.5);
        check(std::fabs(pb.progressFraction() - 0.5) < 1e-9, "half seek is half");
    }

    // =====================================================================
    // 4. the traversed prefix never runs ahead of the tool
    // =====================================================================
    std::printf("\n[4] the traversed prefix matches the cursor\n");
    {
        Playback pb;
        pb.setPath(makePath());
        pb.state().cursor = 2.0;

        const AnnotatedToolpath t = pb.traversed();
        std::printf("    traversed %zu points for cursor 2.0\n", t.size());

        check(t.size() == 3, "points 0..2 are traversed");

        pb.state().cursor = 2.5;
        const AnnotatedToolpath t2 = pb.traversed();
        check(t2.size() == 4, "a fractional cursor adds the interpolated point");
        check(std::fabs(t2.back().pos.y - 5.0) < 1e-6,
              "the added point is the interpolated one");
    }

    // =====================================================================
    // 5. an empty or single-point path is safe
    // =====================================================================
    std::printf("\n[5] degenerate paths are safe\n");
    {
        Playback pb;
        pb.setPath({});
        check(pb.empty(), "empty path");
        check(pb.finished(), "an empty path counts as finished");
        check(!pb.advance(1.0), "advance does nothing");

        const ToolPosition tp = pb.toolPosition();
        check(tp.x == 0.0 && tp.y == 0.0, "tool position is the origin");

        AnnotatedToolpath one;
        one.push_back(PathPoint{Point3{5, 5, 5}, Motion::Cut});
        pb.setPath(one);
        check(pb.finished(), "a single point is finished");
        check(!pb.advance(1.0), "no movement with one point");
    }

    // =====================================================================
    // 6. speed scales the advance
    // =====================================================================
    std::printf("\n[6] speed scales the advance\n");
    {
        // A LONG path, so neither run reaches the end and the clamping at the last
        // point does not mask the scaling.
        AnnotatedToolpath longPath;
        for (int i = 0; i < 200; ++i)
            longPath.push_back(PathPoint{Point3{static_cast<double>(i), 0, 0},
                                         Motion::Cut});

        Playback slow;
        slow.setPath(longPath);
        slow.state().movesPerSecond = 1.0;
        slow.state().speed = 1.0;
        slow.play();
        slow.advance(1.0);

        Playback fast;
        fast.setPath(longPath);
        fast.state().movesPerSecond = 1.0;
        fast.state().speed = 5.0;
        fast.play();
        fast.advance(1.0);

        std::printf("    cursor after 1 s: 1x = %.2f, 5x = %.2f\n",
                    slow.state().cursor, fast.state().cursor);
        check(std::fabs(slow.state().cursor - 1.0) < 1e-9, "1x advances one move per second");
        check(std::fabs(fast.state().cursor - 5.0) < 1e-9,
              "5x advances five times as far");
    }

    std::printf("\nresult: %s (%d failures)\n",
                g_failures == 0 ? "ALL PASSED" : "FAILURES", g_failures);

    return g_failures == 0 ? 0 : 1;
}