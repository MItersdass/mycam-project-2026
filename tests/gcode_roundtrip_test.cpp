// ---------------------------------------------------------------------------
// G-code round trip: read the written file back and compare it to the toolpath.
//
// The point of this suite is that it FAILS when the file is wrong. A round-trip test that
// only ever confirms success proves nothing, so every negative case below deliberately
// damages the program and asserts that the comparison notices.
// ---------------------------------------------------------------------------

#include <cmath>
#include <cstdio>
#include <string>
#include <vector>

#include "gcode/GCodeReader.h"
#include "gcode/GCodeWriter.h"
#include "gcode/Runoff.h"
#include "model/Tool.h"

using namespace cam;

static int g_failures = 0;

static void check(bool cond, const char* what)
{
    std::printf("  [%s] %s\n", cond ? "PASS" : "FAIL", what);
    if (!cond)
        ++g_failures;
}

// A short toolpath: rapid in, three cuts, retract.
static AnnotatedToolpath samplePath()
{
    AnnotatedToolpath path;

    auto add = [&path](double x, double y, double z, Motion m)
    {
        PathPoint p;
        p.pos    = Point3{x, y, z};
        p.motion = m;
        path.push_back(p);
    };

    add(0, 0, 0, Motion::Rapid);
    add(-20, -10, 20, Motion::Rapid);
    add(-20, -10, 0, Motion::Plunge);
    add(20, -10, 0, Motion::Cut);
    add(20, 10, 0, Motion::Cut);
    add(-20, 10, 0, Motion::Cut);
    add(-20, 10, 20, Motion::Rapid);

    return path;
}

static std::string buildProgram(const AnnotatedToolpath& path)
{
    Tool tool;
    tool.number   = 1;
    tool.diameter = 6.0;

    MachiningParams mp;
    mp.spindleSpeed = 6000.0;
    mp.feedRate     = 500.0;
    mp.plungeFeed   = 200.0;
    mp.safeZ        = 20.0;
    mp.stockTopZ    = 0.0;
    mp.finalZ       = 0.0;
    mp.cutDepth     = 2.0;

    GCodeOptions opt;
    opt.emitLineNumbers = false;
    opt.emitComments    = true;

    GCodeWriter w;
    return w.build(path, tool, mp, opt);
}

int main()
{
    std::printf("==========================================\n");
    std::printf(" MyCAM G-code round trip\n");
    std::printf("==========================================\n");

    const AnnotatedToolpath path = samplePath();
    const std::string code = buildProgram(path);

    std::printf("\n  program:\n");
    {
        std::size_t start = 0;
        int shown = 0;
        while (start < code.size() && shown < 40)
        {
            const std::size_t nl = code.find('\n', start);
            const std::string one = code.substr(start, nl == std::string::npos ? std::string::npos : nl - start);
            std::printf("    | %s\n", one.c_str());
            if (nl == std::string::npos)
                break;
            start = nl + 1;
            ++shown;
        }
    }

    // =====================================================================
    // 1. the reader understands what the writer produces
    // =====================================================================
    std::printf("\n[1] the reader parses the writer's output\n");
    const GCodeReadResult read = readGCode(code);
    {
        std::printf("    moves read: %zu, issues: %zu\n", read.moves.size(), read.issues.size());
        for (const ReadIssue& is : read.issues)
            std::printf("    line %d: %s\n", is.line, is.message.c_str());

        check(read.issues.empty(), "no parse issues");
        check(read.moves.size() == path.size(), "every point is reconstructed");
    }

    // =====================================================================
    // 2. the round trip matches
    // =====================================================================
    std::printf("\n[2] the file matches the toolpath it came from\n");
    const RunoffReport rep = compareRunoff(path, read, 0.02);
    {
        std::printf("    %s\n", rep.summary.c_str());
        check(rep.ok, "no differences");
        check(rep.worstDeviation <= 0.02, "within the writer's rounding");
    }

    // =====================================================================
    // 3. a moved coordinate is caught
    // =====================================================================
    std::printf("\n[3] a hand-edited coordinate is caught\n");
    {
        std::string tampered = code;
        const std::size_t at = tampered.find("X20");
        if (at != std::string::npos)
            tampered.replace(at, 3, "X25");

        const GCodeReadResult r2 = readGCode(tampered);
        const RunoffReport rep2 = compareRunoff(path, r2, 0.02);

        std::printf("    %s\n", rep2.summary.c_str());
        check(!rep2.ok, "the edit is reported");
    }

    // =====================================================================
    // 4. a removed move is caught
    // =====================================================================
    std::printf("\n[4] a deleted move is caught\n");
    {
        // Drop the line that cuts to Y10.
        std::string tampered = code;
        const std::size_t at = tampered.find("Y10.0");
        if (at != std::string::npos)
        {
            const std::size_t bol = tampered.rfind('\n', at);
            const std::size_t eol = tampered.find('\n', at);
            if (bol != std::string::npos && eol != std::string::npos)
                tampered.erase(bol, eol - bol);
        }

        const GCodeReadResult r3 = readGCode(tampered);
        const RunoffReport rep3 = compareRunoff(path, r3, 0.02);

        std::printf("    %s\n", rep3.summary.c_str());
        check(!rep3.ok, "the missing move is reported");
    }

    // =====================================================================
    // 5. a rapid turned into a cut is caught
    // =====================================================================
    std::printf("\n[5] a cutting move demoted to a rapid is caught\n");
    {
        std::string tampered = code;

        // The cut to X20 Y10 becomes a rapid: the points are identical, so only the motion
        // comparison can catch it. This is the failure that matters most - a promoted move
        // flies through material at rapid speed.
        const std::size_t at = tampered.find("X20.0 Y10.0");
        if (at != std::string::npos)
        {
            const std::size_t bol = tampered.rfind('\n', at);
            const std::size_t gPos = tampered.find("G01", bol);
            if (gPos != std::string::npos && gPos < at)
                tampered.replace(gPos, 3, "G00");
        }

        const GCodeReadResult r4 = readGCode(tampered);
        const RunoffReport rep4  = compareRunoff(path, r4, 0.02);

        std::printf("    %s\n", rep4.summary.c_str());
        std::printf("    motion mismatches: %d\n", rep4.motionMismatches);
        check(rep4.motionMismatches > 0, "the motion change is reported");
        check(!rep4.ok, "the file no longer matches the toolpath");
    }

    // =====================================================================
    // 6. malformed input is reported, not crashed on
    // =====================================================================
    std::printf("\n[6] malformed input is reported\n");
    {
        const GCodeReadResult r5 = readGCode("G00 X\nG1 Y??\n(\nM30\n");
        std::printf("    issues: %zu\n", r5.issues.size());
        check(!r5.issues.empty(), "garbage is reported");

        const GCodeReadResult r6 = readGCode("");
        check(!r6.issues.empty(), "an empty program is reported (no M30)");
    }

    std::printf("\nresult: %s (%d failures)\n",
                g_failures == 0 ? "ALL PASSED" : "FAILURES", g_failures);

    return g_failures == 0 ? 0 : 1;
}