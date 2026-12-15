// Dump a complete program to a file, for inspection in a machine simulator.
//
// Usage: gcode_dump <output.nc>
//
// Writes the three-operation program for the 79x47 part with four Ø3.5 through holes:
// drill, pocket, corner clean. That is the program the UI builds for 00.stp, so it is what
// a simulator will be fed.

#include <cstdio>
#include <fstream>
#include <string>
#include <vector>

#include "gcode/Program.h"
#include "geometry/StepImporter.h"
#include "model/Tool.h"

using namespace cam;

int main(int argc, char* argv[])
{
    const std::string outPath = (argc > 1) ? argv[1] : "mycam_dump.nc";

    const Contour outline{Point2{-39.5, -23.5}, Point2{39.5, -23.5},
                          Point2{39.5, 23.5},  Point2{-39.5, 23.5}};

    std::vector<Contour> holeLoops;
    std::vector<HoleInfo> holes;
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

        HoleInfo hi;
        hi.center   = c;
        hi.diameter = 3.5;
        hi.topZ     = 16.0;
        hi.bottomZ  = 0.0;
        hi.through  = true;
        hi.vertical = true;
        holes.push_back(hi);
    }

    Operation drill;
    drill.type          = OperationType::Drill;
    drill.tool.number   = 2;
    drill.tool.diameter = 3.5;
    drill.spindleSpeed  = 3000.0;
    drill.feedRate      = 100.0;
    drill.safeZ         = 26.0;
    drill.stockTopZ     = 16.0;
    drill.retractZ      = 2.0;

    Operation pocket;
    pocket.type          = OperationType::Pocket;
    pocket.tool.number   = 1;
    pocket.tool.diameter = 6.0;
    pocket.spindleSpeed  = 6000.0;
    pocket.feedRate      = 500.0;
    pocket.plungeFeed    = 200.0;
    pocket.safeZ         = 26.0;
    pocket.stockTopZ     = 16.0;
    pocket.finalZ        = 0.0;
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
    clean.stockTopZ     = 16.0;
    clean.finalZ        = 0.0;
    clean.cutDepth      = 2.0;
    clean.stepOverRatio = 0.5;

    ProgramOptions po;
    po.useG54    = true;
    po.programNo = 1000;

    const ProgramResult r =
        buildProgram({drill, pocket, clean}, holes, outline, holeLoops, po);

    if (!r.ok)
    {
        std::fprintf(stderr, "build failed: %s\n", r.error.c_str());
        return 1;
    }

    std::ofstream out(outPath, std::ios::binary);
    out << r.code;
    out.close();

    std::printf("wrote %s (%d lines, %zu preview points)\n",
                outPath.c_str(), r.lineCount, r.preview.size());

    return 0;
}