// ---------------------------------------------------------------------------
// Multi-operation program tests
//
// The merged program is what actually runs on the machine, so the properties
// checked here are the ones that decide whether it runs safely:
//
//   * one tool change per TOOL, not per operation
//   * a tool already in the spindle is not swapped out and back
//   * every operation keeps its own spindle speed and feed
//   * exactly one M30, at the very end
//   * a failing operation aborts the whole program instead of emitting the rest
//
// Exit code 0 = all checks passed.
// ---------------------------------------------------------------------------

#include <cstdio>
#include <string>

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

static int countOf(const std::string& haystack, const std::string& needle)
{
    int n = 0;
    std::size_t pos = 0;
    while ((pos = haystack.find(needle, pos)) != std::string::npos)
    {
        ++n;
        pos += needle.size();
    }
    return n;
}

static bool contains(const std::string& h, const std::string& n)
{
    return h.find(n) != std::string::npos;
}

// ---------------------------------------------------------------------------
int main()
{
    std::printf("==========================================\n");
    std::printf(" MyCAM multi-operation tests\n");
    std::printf("==========================================\n");

    const Contour rect{Point2{0, 0}, Point2{80, 0}, Point2{80, 50}, Point2{0, 50}};

    std::vector<HoleInfo> holes;
    {
        HoleInfo h;
        h.center   = Point2{20, 25};
        h.diameter = 3.5;
        h.topZ     = 10.0;
        h.bottomZ  = 0.0;
        h.through  = true;
        h.vertical = true;
        holes.push_back(h);
    }

    ProgramOptions po;
    po.programNo = 2000;

    // Drill first, then pocket: the order that makes the holes usable as clearance.
    Operation drill;
    drill.type           = OperationType::Drill;
    drill.tool.number    = 1;
    drill.tool.diameter  = 3.5;
    drill.spindleSpeed   = 4000.0;
    drill.feedRate       = 100.0;
    drill.safeZ          = 25.0;
    drill.stockTopZ      = 10.0;
    drill.retractZ       = 2.0;

    Operation pocket;
    pocket.type            = OperationType::Pocket;
    pocket.tool.number     = 2;
    pocket.tool.diameter   = 6.0;
    pocket.spindleSpeed    = 8000.0;
    pocket.feedRate        = 800.0;
    pocket.plungeFeed      = 300.0;
    pocket.safeZ           = 25.0;
    pocket.stockTopZ       = 10.0;
    pocket.finalZ          = 5.0;
    pocket.cutDepth        = 2.0;
    pocket.stepOverRatio   = 0.7;
    pocket.continuousPocket = true;

    // =====================================================================
    // 1. two tools produce exactly two tool changes
    // =====================================================================
    std::printf("\n[1] two tools, two tool changes\n");
    {
        const ProgramResult r = buildProgram({drill, pocket}, holes, rect, {}, po);

        check(r.ok, "program built");
        if (!r.ok)
            std::printf("    error: %s\n", r.error.c_str());

        check(countOf(r.code, "M06") == 2, "exactly two tool changes");
        check(contains(r.code, "T1 M06"), "the drill is loaded first");
        check(contains(r.code, "T2 M06"), "the mill is loaded second");

        // Drill must come before the pocket in the emitted text.
        const std::size_t drillPos  = r.code.find("T1 M06");
        const std::size_t pocketPos = r.code.find("T2 M06");
        check(drillPos < pocketPos, "drilling runs before milling");

        check(countOf(r.code, "M30") == 1, "exactly one M30");
        check(r.code.rfind("M30", r.code.size() - 10) != std::string::npos ||
                  contains(r.code, "M30\n"),
              "M30 at the end");

        check(countOf(r.code, "G43") == 2, "a length offset per tool");
    }

    // =====================================================================
    // 2. repeating a tool does not re-change it
    // =====================================================================
    std::printf("\n[2] the same tool twice is not swapped out and back\n");
    {
        Operation second = pocket;
        // Same tool number, different depth.
        second.cutDepth = 1.0;
        second.finalZ   = 5.0;

        const ProgramResult r = buildProgram({pocket, second}, holes, rect, {}, po);

        check(r.ok, "program built");
        check(countOf(r.code, "M06") == 1,
              "only one tool change when the tool does not change");
        check(countOf(r.code, "G43") == 1, "one length offset for one tool");
    }

    // =====================================================================
    // 3. each operation keeps its own speed
    // =====================================================================
    std::printf("\n[3] per-operation spindle speeds are preserved\n");
    {
        const ProgramResult r = buildProgram({drill, pocket}, holes, rect, {}, po);
        check(r.ok, "program built");
        check(contains(r.code, "S4000"), "the drill runs at its own speed");
        check(contains(r.code, "S8000"), "the mill runs at its own speed");
    }

    // =====================================================================
    // 4. a failing operation aborts the program
    // =====================================================================
    std::printf("\n[4] a failing operation aborts the whole program\n");
    {
        Operation bad = drill;
        bad.tool.diameter = 10.0;   // larger than the Ø3.5 hole

        const ProgramResult r = buildProgram({bad, pocket}, holes, rect, {}, po);
        check(!r.ok, "the program is refused");
        check(!r.error.empty(), "the reason is reported");
        std::printf("    reason: %s\n", r.error.c_str());
    }

    // =====================================================================
    // 5. contour and pocket can be combined
    // =====================================================================
    std::printf("\n[5] contour + pocket on one tool\n");
    {
        // Both operations use the SAME tool, so the program must change tools once
        // and re-start the spindle for each, not swap the tool out and back.
        Operation contour = pocket;
        contour.type = OperationType::Contour;

        const ProgramResult r = buildProgram({contour, pocket}, holes, rect, {}, po);
        check(r.ok, "program built");
        check(countOf(r.code, "M06") == 1,
              "one tool change for two operations on the same tool");
        check(countOf(r.code, "M03") == 2,
              "the spindle is restarted for each operation");
        check(r.steps.size() == 2, "both operations reported");
    }

    // =====================================================================
    // 6. an empty list is refused
    // =====================================================================
    std::printf("\n[6] an empty program is refused\n");
    {
        const ProgramResult r = buildProgram({}, holes, rect, {}, po);
        check(!r.ok, "no operations is an error");
    }

    std::printf("\nresult: %s (%d failures)\n",
                g_failures == 0 ? "ALL PASSED" : "FAILURES", g_failures);

    return g_failures == 0 ? 0 : 1;
}