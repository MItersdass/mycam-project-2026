// End-to-end round trip on a real STEP file.
//
// Usage: runoff_real <part.stp>
//
// Runs the full pipeline (import, drill, pocket, clean), writes the program, reads it back
// and compares the result to the toolpath it came from. This is the check the GUI button
// performs, without needing a window.

#include <algorithm>
#include <cmath>
#include <cstdio>
#include <fstream>
#include <sstream>
#include <string>
#include <vector>

#include "gcode/GCodeReader.h"
#include "gcode/Program.h"
#include "gcode/Runoff.h"
#include "geometry/StepImporter.h"
#include "model/Tool.h"

using namespace cam;

static int g_failures = 0;

static void check(bool cond, const std::string& what)
{
    std::printf("  [%s] %s\n", cond ? "PASS" : "FAIL", what.c_str());
    if (!cond)
        ++g_failures;
}

int main(int argc, char* argv[])
{
    const std::string stepPath =
        (argc > 1) ? argv[1] : "C:\\Users\\ASUS\\Desktop\\00.stp";

    std::printf("==========================================\n");
    std::printf(" MyCAM round trip on a real part\n");
    std::printf("==========================================\n");

    StepImporter importer;
    const StepImportResult imported = importer.import(stepPath, 0.0, 0.02, 0.1);

    if (!imported.ok)
    {
        std::fprintf(stderr, "import failed: %s\n", imported.error.c_str());
        return 1;
    }

    std::printf("\npart: %s\n", stepPath.c_str());
    std::printf("  Z: %.2f .. %.2f\n", imported.minZ, imported.maxZ);
    std::printf("  holes: %zu\n", imported.holes.size());

    // Outer contour.
    const ContourLoop* outer = nullptr;
    for (const ContourLoop& loop : imported.loops)
    {
        if (!loop.isOuter)
            continue;
        if (!outer || loop.points.size() > outer->points.size())
            outer = &loop;
    }
    if (!outer)
    {
        std::fprintf(stderr, "no outer contour\n");
        return 1;
    }

    const double topZ    = imported.maxZ;
    const double bottomZ = imported.minZ;

    // Hole loops for the pocket's island avoidance.
    std::vector<Contour> holeLoops;
    for (const HoleInfo& h : imported.holes)
    {
        if (!h.vertical)
            continue;
        Contour c;
        const int n = 48;
        for (int k = 0; k < n; ++k)
        {
            const double a = 2.0 * 3.14159265358979323846 * k / n;
            c.push_back(Point2{h.center.x + h.diameter * 0.5 * std::cos(a),
                               h.center.y + h.diameter * 0.5 * std::sin(a)});
        }
        holeLoops.push_back(c);
    }

    Operation drill;
    drill.type = OperationType::Drill;
    drill.tool.number = 2;
    drill.tool.diameter = 3.5;
    drill.spindleSpeed = 3000.0;
    drill.feedRate = 100.0;
    drill.safeZ = topZ + 10.0;
    drill.stockTopZ = topZ;
    drill.retractZ = 2.0;

    Operation pocket;
    pocket.type = OperationType::Pocket;
    pocket.tool.number = 1;
    pocket.tool.diameter = 6.0;
    pocket.spindleSpeed = 6000.0;
    pocket.feedRate = 500.0;
    pocket.plungeFeed = 200.0;
    pocket.safeZ = topZ + 10.0;
    pocket.stockTopZ = topZ;
    pocket.finalZ = bottomZ;
    pocket.cutDepth = 2.0;
    pocket.stepOverRatio = 0.7;

    Operation clean;
    clean.type = OperationType::CornerClean;
    clean.tool.number = 3;
    clean.tool.diameter = 2.0;
    clean.spindleSpeed = 9000.0;
    clean.feedRate = 150.0;
    clean.plungeFeed = 60.0;
    clean.safeZ = topZ + 10.0;
    clean.stockTopZ = topZ;
    clean.finalZ = bottomZ;
    clean.cutDepth = 2.0;
    clean.stepOverRatio = 0.5;

    ProgramOptions po;
    po.useG54 = true;
    po.programNo = 1000;

    const ProgramResult pr = buildProgram(
        {drill, pocket, clean}, imported.holes, outer->points, holeLoops, po);

    if (!pr.ok)
    {
        std::fprintf(stderr, "program failed: %s\n", pr.error.c_str());
        return 1;
    }

    std::printf("\nprogram: %d lines, %zu preview points\n",
                pr.lineCount, pr.preview.size());

    // ---- read back ----
    const GCodeReadResult read = readGCode(pr.code);

    std::printf("\nread back: %zu moves, %zu issues, %d cycles, %d tool changes\n",
                read.moves.size(), read.issues.size(), read.cycleCount, read.toolsChanged);

    for (const ReadIssue& is : read.issues)
        std::printf("  line %d: %s\n", is.line, is.message.c_str());

    // ---- compare ----
    const RunoffReport rep = compareRunoff(pr.preview, read, 0.02);

    std::printf("\n%s\n", rep.summary.c_str());

    for (std::size_t k = 0; k < rep.mismatches.size() && k < 10; ++k)
    {
        const RunoffMismatch& m = rep.mismatches[k];
        std::printf("  #%d line %d: %s\n", m.index, m.line, m.what.c_str());
        std::printf("     expected (%.2f, %.2f, %.2f)  actual (%.2f, %.2f, %.2f)\n",
                    m.expected.x, m.expected.y, m.expected.z,
                    m.actual.x, m.actual.y, m.actual.z);
    }

    std::printf("\n");
    check(read.issues.empty(), "program parses with no issues");
    check(rep.ok, "the file reproduces the toolpath exactly");

    std::printf("\nresult: %s (%d failures)\n",
                g_failures == 0 ? "ALL PASSED" : "FAILURES", g_failures);

    return g_failures == 0 ? 0 : 1;
}