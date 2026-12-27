// ---------------------------------------------------------------------------
// Five-axis (3+2) output
//
// What is checked here is that the two things which matter are both true:
//
//   1. With the tilt angles at zero the program is byte-for-byte the three-axis
//      program it always was - the feature must not disturb the existing path.
//   2. With a tilt the machine is TOLD to tilt, in the right dialect, before any
//      motion and is told to stop at the end.
//
// And that the checks refuse what they should: a tilt with no rotary axis, and a
// tilt with the post-processor set to three-axis.
// ---------------------------------------------------------------------------

#include <cmath>
#include <cstdio>
#include <string>
#include <vector>

#include "gcode/GCodeWriter.h"
#include "gcode/Program.h"
#include "model/Tool.h"

using namespace cam;

static int g_failures = 0;

static void check(bool cond, const char* what)
{
    std::printf("  [%s] %s\n", cond ? "PASS" : "FAIL", what);
    if (!cond)
        ++g_failures;
}

static bool contains(const std::string& haystack, const std::string& needle)
{
    return haystack.find(needle) != std::string::npos;
}

// Position of the first occurrence, or -1.
static int findLine(const std::string& text, const std::string& needle)
{
    const std::size_t at = text.find(needle);
    return at == std::string::npos ? -1 : static_cast<int>(at);
}

static AnnotatedToolpath simplePath()
{
    AnnotatedToolpath p;

    auto add = [&p](double x, double y, double z, Motion m)
    {
        PathPoint pt;
        pt.pos = Point3{x, y, z};
        pt.motion = m;
        p.push_back(pt);
    };

    add(0, 0, 20, Motion::Rapid);
    add(0, 0, 0, Motion::Plunge);
    add(20, 0, 0, Motion::Cut);
    add(20, 20, 0, Motion::Cut);
    add(0, 20, 0, Motion::Cut);
    add(0, 0, 20, Motion::Rapid);

    return p;
}

int main()
{
    std::printf("==========================================\n");
    std::printf(" MyCAM 3+2 (indexed five-axis)\n");
    std::printf("==========================================\n");

    const AnnotatedToolpath path = simplePath();

    Tool tool;
    tool.number = 1;
    tool.diameter = 6.0;

    auto makeParams = [](double a, double b)
    {
        MachiningParams mp;
        mp.spindleSpeed = 6000;
        mp.feedRate = 500;
        mp.plungeFeed = 200;
        mp.safeZ = 20;
        mp.stockTopZ = 0;
        mp.finalZ = 0;
        mp.cutDepth = 2;
        mp.tiltA = a;
        mp.tiltB = b;
        return mp;
    };

    auto build = [&](double a, double b, FiveAxisPost post)
    {
        GCodeOptions opt;
        opt.emitLineNumbers = false;
        opt.emitComments = true;
        opt.fiveAxis = post;

        GCodeWriter w;
        return w.build(path, tool, makeParams(a, b), opt);
    };

    // =====================================================================
    // 1. no tilt means no five-axis words
    // =====================================================================
    std::printf("\n[1] a three-axis program is untouched\n");
    {
        const std::string threeAxis = build(0, 0, FiveAxisPost::Off);
        const std::string threeAxisPost = build(0, 0, FiveAxisPost::Fanuc);

        check(threeAxis == threeAxisPost,
              "the post choice changes nothing when no tilt is asked for");
        check(!contains(threeAxis, "G68.2"), "no G68.2 in a three-axis program");
        check(!contains(threeAxis, "CYCLE800"), "no CYCLE800 in a three-axis program");
        check(!contains(threeAxis, "G53.1"), "no G53.1 in a three-axis program");
    }

    // =====================================================================
    // 2. Fanuc: G68.2 with the angles, then G53.1
    // =====================================================================
    std::printf("\n[2] Fanuc tilted work plane\n");
    {
        const std::string code = build(30.0, 0.0, FiveAxisPost::Fanuc);

        check(contains(code, "G68.2 P1 Q0 I30.000 J0.000 K0.000"),
              "G68.2 carries the tilt angles");
        check(contains(code, "G53.1"), "G53.1 sets the tool axis");

        const int g682 = findLine(code, "G68.2");
        const int move = findLine(code, "X20.0");
        check(g682 >= 0 && move >= 0 && g682 < move,
              "the tilt is established before the first move");

        check(contains(code, "G69"), "G69 cancels the tilted plane at the end");

        const int g69 = findLine(code, "G69");
        const int m30 = findLine(code, "M30");
        check(g69 >= 0 && m30 >= 0 && g69 < m30, "G69 comes before M30");
    }

    // =====================================================================
    // 3. both angles
    // =====================================================================
    std::printf("\n[3] A and B together\n");
    {
        const std::string code = build(15.0, 45.0, FiveAxisPost::Fanuc);
        check(contains(code, "I15.000 J45.000"), "both angles appear");
    }

    // =====================================================================
    // 4. Siemens dialect
    // =====================================================================
    std::printf("\n[4] Siemens CYCLE800\n");
    {
        const std::string code = build(30.0, 0.0, FiveAxisPost::Siemens);
        check(contains(code, "CYCLE800"), "CYCLE800 is emitted");
        check(contains(code, "30.000"), "the angle is in the cycle");
        check(!contains(code, "G68.2"), "not the Fanuc word");
        check(contains(code, "CYCLE800()"), "the cycle is cancelled at the end");
    }

    // =====================================================================
    // 5. buildProgram refuses a tilt it cannot do
    // =====================================================================
    std::printf("\n[5] impossible tilts are refused\n");
    {
        const Contour outline{Point2{-40, -25}, Point2{40, -25},
                              Point2{40, 25}, Point2{-40, 25}};

        Operation pocket;
        pocket.type = OperationType::Pocket;
        pocket.tool.number = 1;
        pocket.tool.diameter = 6.0;
        pocket.tiltA = 30.0;
        pocket.safeZ = 20.0;
        pocket.stockTopZ = 0.0;
        pocket.finalZ = -2.0;

        ProgramOptions po;

        // three-axis post with a tilted operation
        {
            const ProgramResult r = buildProgram({pocket}, {}, outline, {}, po);
            check(!r.ok, "a tilt with the post set to three-axis is refused");
            check(contains(r.error, "三轴"), "the message says why");
        }

        // five-axis post but the machine has no A axis
        {
            po.fiveAxis = FiveAxisPost::Fanuc;
            const ProgramResult r = buildProgram({pocket}, {}, outline, {}, po);
            check(!r.ok, "a tilt with no A axis is refused");
            check(contains(r.error, "A 轴"), "the message names the missing axis");
        }

        // has the axis: accepted
        {
            po.hasAxisA = true;
            const ProgramResult r = buildProgram({pocket}, {}, outline, {}, po);
            check(r.ok, "with the axis declared it is accepted");
            if (r.ok)
                check(contains(r.code, "G68.2"), "and the program carries the tilt");
        }
    }

    // =====================================================================
    // 6. B axis named too
    // =====================================================================
    std::printf("\n[6] missing B axis is named\n");
    {
        const Contour outline{Point2{-40, -25}, Point2{40, -25},
                              Point2{40, 25}, Point2{-40, 25}};

        Operation pocket;
        pocket.type = OperationType::Pocket;
        pocket.tool.diameter = 6.0;
        pocket.tiltB = 20.0;
        pocket.safeZ = 20.0;
        pocket.stockTopZ = 0.0;
        pocket.finalZ = -2.0;

        ProgramOptions po;
        po.fiveAxis = FiveAxisPost::Fanuc;
        po.hasAxisA = true;   // A present, B not

        const ProgramResult r = buildProgram({pocket}, {}, outline, {}, po);
        check(!r.ok, "missing B axis is refused");
        check(contains(r.error, "B 轴"), "the message names B");
    }

    std::printf("\nresult: %s (%d failures)\n",
                g_failures == 0 ? "ALL PASSED" : "FAILURES", g_failures);

    return g_failures == 0 ? 0 : 1;
}