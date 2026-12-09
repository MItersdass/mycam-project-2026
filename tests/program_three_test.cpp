// ---------------------------------------------------------------------------
// Three-operation program: drill, pocket, corner clean
//
// The corner operation was emitted as a tool change and a spindle start followed
// immediately by M30 - valid G-code with no motion. A `continue` in the operation loop
// skipped the shared epilogue, and the epilogue is where the body is appended.
//
// This test is the guard against that class of mistake: it builds the whole program and
// checks that every operation contributes actual motion.
// ---------------------------------------------------------------------------

#include <cstdio>
#include <string>
#include <vector>

#include "gcode/Program.h"
#include "geometry/StepImporter.h"
#include "model/Tool.h"

using namespace cam;

static int g_failures = 0;

static void check(bool cond, const char* what)
{
    std::printf("  [%s] %s\n", cond ? "PASS" : "FAIL", what);
    if (!cond)
        ++g_failures;
}

// Counts moves in a slice of the program: linear/circular interpolation, and the fixed
// cycle calls a drill operation uses instead of G01.
static int countCutMoves(const std::string& s)
{
    int n = 0;
    for (const char* opcode : {"G01", "G02", "G03", "G81", "G82", "G83"})
    {
        std::size_t pos = 0;
        while ((pos = s.find(opcode, pos)) != std::string::npos)
        {
            ++n;
            pos += 3;
        }
    }
    return n;
}

int main()
{
    std::printf("==========================================\n");
    std::printf(" MyCAM three-operation program\n");
    std::printf("==========================================\n");

    const Contour outline{Point2{-39.5, -23.5}, Point2{39.5, -23.5},
                          Point2{39.5, 23.5},  Point2{-39.5, 23.5}};

    std::vector<Contour> holeLoops;
    for (const Point2& c : {Point2{-19.0, -12.5}, Point2{19.0, -12.5},
                            Point2{19.0, 12.5}, Point2{-19.0, 12.5}})
    {
        Contour h;
        const int n = 48;
        for (int i = 0; i < n; ++i)
        {
            const double a = 2.0 * 3.14159265358979323846 * i / n;
            h.push_back(Point2{c.x + 1.75 * std::cos(a), c.y + 1.75 * std::sin(a)});
        }
        holeLoops.push_back(h);
    }

    std::vector<HoleInfo> holes;
    for (const Point2& c : {Point2{-19.0, -12.5}, Point2{19.0, -12.5},
                            Point2{19.0, 12.5}, Point2{-19.0, 12.5}})
    {
        HoleInfo h;
        h.center    = Point2{c.x, c.y};
        h.diameter  = 3.5;
        h.topZ      = 0.0;
        h.bottomZ   = -16.0;
        h.through   = true;
        h.vertical  = true;
        holes.push_back(h);
    }

    Operation drill;
    drill.type         = OperationType::Drill;
    drill.tool.number  = 2;
    drill.tool.diameter = 3.5;
    drill.spindleSpeed = 3000.0;
    drill.feedRate     = 100.0;
    drill.safeZ        = 26.0;
    drill.stockTopZ    = 0.0;
    drill.retractZ     = 2.0;

    Operation pocket;
    pocket.type          = OperationType::Pocket;
    pocket.tool.number   = 1;
    pocket.tool.diameter = 6.0;
    pocket.spindleSpeed  = 6000.0;
    pocket.feedRate      = 500.0;
    pocket.plungeFeed    = 200.0;
    pocket.safeZ         = 26.0;
    pocket.stockTopZ     = 0.0;
    pocket.finalZ        = -16.0;
    pocket.cutDepth      = 2.0;
    pocket.stepOverRatio = 0.7;

    Operation clean;
    clean.type          = OperationType::CornerClean;
    clean.tool.number   = 3;
    clean.tool.diameter = 2.0;
    clean.spindleSpeed  = 9000.0;
    clean.feedRate      = 150.0;
    clean.plungeFeed    = 60.0;
    clean.safeZ         = 26.0;
    clean.stockTopZ     = 0.0;
    clean.finalZ        = -16.0;
    clean.cutDepth      = 2.0;
    clean.stepOverRatio = 0.5;

    ProgramOptions po;
    po.useG54    = true;
    po.programNo = 1000;

    const ProgramResult r =
        buildProgram({drill, pocket, clean}, holes, outline, holeLoops, po);

    if (!r.ok)
    {
        std::printf("\nprogram failed: %s\n", r.error.c_str());
        return 1;
    }

    std::printf("\nprogram: %zu lines, %zu steps\n", r.lineCount, r.steps.size());

    // =====================================================================
    // 1. three operations, all successful
    // =====================================================================
    std::printf("\n[1] every operation is present and reports success\n");
    check(r.steps.size() == 3, "three operations in the program");

    for (const ProgramResult::Step& s : r.steps)
        std::printf("    %d. %s  %s%s\n", s.index + 1, s.label.c_str(),
                    s.ok ? "OK" : "FAILED", s.error.empty() ? "" : (" - " + s.error).c_str());

    for (const ProgramResult::Step& s : r.steps)
        check(s.ok, "operation reports success");

    // =====================================================================
    // 2. three tool changes
    // =====================================================================
    std::printf("\n[2] one tool change per tool\n");
    {
        int m06 = 0;
        std::size_t pos = 0;
        while ((pos = r.code.find("M06", pos)) != std::string::npos)
        {
            ++m06;
            pos += 3;
        }

        std::printf("    M06 count: %d\n", m06);
        check(m06 == 3, "three tool changes");
    }

    // =====================================================================
    // 3. every operation emits motion
    // =====================================================================
    //
    // This is the check the bug would have tripped: the corner section contained a tool
    // change, G43, S, M03, M08 and then nothing.
    std::printf("\n[3] each operation emits motion\n");
    {
        // Split the program at the "(=== ... ===)" markers the writer emits per operation.
        struct Section { std::string label; std::string body; };
        std::vector<Section> sections;

        std::size_t pos = 0;
        while (true)
        {
            const std::size_t begin = r.code.find("(=== ", pos);
            if (begin == std::string::npos)
                break;

            const std::size_t end = r.code.find("(=== ", begin + 5);

            Section s;
            s.label = r.code.substr(begin + 5, r.code.find("===", begin + 5) - begin - 5);
            s.body  = r.code.substr(begin, end == std::string::npos ? std::string::npos
                                                                   : end - begin);
            sections.push_back(s);
            pos = (end == std::string::npos) ? r.code.size() : end;
        }

        std::printf("    sections: %zu\n", sections.size());
        check(sections.size() == 3, "three sections in the file");

        for (const Section& s : sections)
        {
            const int moves = countCutMoves(s.body);
            std::printf("    %-22s G01 moves: %d\n", s.label.c_str(), moves);
            check(moves > 0, "section contains cutting motion");
        }
    }

    // =====================================================================
    // 4. spindle is stopped after every operation
    // =====================================================================
    std::printf("\n[4] the spindle is stopped between operations\n");
    {
        int m05 = 0;
        std::size_t pos = 0;
        while ((pos = r.code.find("M05", pos)) != std::string::npos)
        {
            ++m05;
            pos += 3;
        }

        std::printf("    M05 count: %d\n", m05);
        check(m05 == 3, "one M05 per operation");
    }

    // =====================================================================
    // 5. one program end
    // =====================================================================
    std::printf("\n[5] the program ends exactly once\n");
    {
        int m30 = 0;
        std::size_t pos = 0;
        while ((pos = r.code.find("M30", pos)) != std::string::npos)
        {
            ++m30;
            pos += 3;
        }

        std::printf("    M30 count: %d\n", m30);
        check(m30 == 1, "a single M30");
    }

    // =====================================================================
    // 6. preview covers all three operations
    // =====================================================================
    std::printf("\n[6] the preview contains every operation\n");
    {
        std::printf("    preview points: %zu\n", r.preview.size());
        check(r.preview.size() > 100, "the preview has a substantial path");
    }

    // =====================================================================
    // 7. a deep hole gets a peck cycle, not a plain drill
    // =====================================================================
    //
    // The cycle depends on the depth measured from stockTopZ to the hole bottom. When the
    // operation carried a stockTopZ of 0 against a part whose top is at Z=16, the depth
    // came out as 2 mm, the ratio as 0.6, and an 18 mm Ø3.5 hole was given G81 - a drill
    // that would break. This checks the program actually asks for G83 there.
    std::printf("\n[7] a deep hole gets G83\n");
    {
        std::vector<HoleInfo> deepHoles;
        HoleInfo h;
        h.center   = Point2{0.0, 0.0};
        h.diameter = 3.5;
        h.topZ     = 16.0;
        h.bottomZ  = 0.0;
        h.through  = true;
        h.vertical = true;
        deepHoles.push_back(h);

        Operation deep;
        deep.type          = OperationType::Drill;
        deep.tool.number   = 2;
        deep.tool.diameter = 3.5;
        deep.spindleSpeed  = 3000.0;
        deep.feedRate      = 100.0;
        deep.safeZ         = 26.0;
        deep.stockTopZ     = 16.0;   // the model's real top
        deep.retractZ      = 2.0;

        const ProgramResult dr =
            buildProgram({deep}, deepHoles, outline, {}, po);

        if (!dr.ok)
        {
            std::printf("    failed: %s\n", dr.error.c_str());
            check(false, "deep drill program builds");
        }
        else
        {
            const bool g83 = dr.code.find("G83") != std::string::npos;
            const bool g81 = dr.code.find("G81") != std::string::npos;

            std::printf("    G83 present: %s, G81 present: %s\n",
                        g83 ? "yes" : "no", g81 ? "yes" : "no");

            check(g83, "an 18 mm Ø3.5 hole uses G83 peck drilling");
            check(!g81, "it does not also emit a plain G81");
        }
    }

    // =====================================================================
    // 8. every preview point maps to a real line
    // =====================================================================
    //
    // The G-code pane follows the simulation using this map. A wrong or missing entry
    // makes the pane jump to an unrelated block - or stop following altogether.
    std::printf("\n[8] preview points map to program lines\n");
    {
        std::printf("    preview points: %zu, map entries: %zu\n",
                    r.preview.size(), r.previewLine.size());

        check(r.previewLine.size() == r.preview.size(),
              "the map has one entry per preview point");

        // Count how many lines the program actually has, then verify every mapped line is
        // inside that range.
        int lines = 0;
        for (char c : r.code)
            if (c == '\n')
                ++lines;

        int negative = 0;
        int outOfRange = 0;
        int firstBad = -1;

        for (std::size_t i = 0; i < r.previewLine.size(); ++i)
        {
            const int ln = r.previewLine[i];
            if (ln < 0)
            {
                ++negative;
                if (firstBad < 0)
                    firstBad = static_cast<int>(i);
            }
            else if (ln >= lines)
            {
                ++outOfRange;
                if (firstBad < 0)
                    firstBad = static_cast<int>(i);
            }
        }

        std::printf("    negatives: %d, out of range: %d (program has %d lines)\n",
                    negative, outOfRange, lines);

        check(negative == 0, "no preview point lacks a line");
        check(outOfRange == 0, "no mapped line is beyond the program");

        // The mapping must be monotonic: a later point cannot belong to an earlier line.
        int inversions = 0;
        for (std::size_t i = 1; i < r.previewLine.size(); ++i)
        {
            if (r.previewLine[i] >= 0 && r.previewLine[i - 1] >= 0 &&
                r.previewLine[i] < r.previewLine[i - 1])
                ++inversions;
        }

        std::printf("    ordering inversions: %d\n", inversions);
        check(inversions == 0, "line numbers advance with the path");
    }

    std::printf("\nresult: %s (%d failures)\n",
                g_failures == 0 ? "ALL PASSED" : "FAILURES", g_failures);

    return g_failures == 0 ? 0 : 1;
}