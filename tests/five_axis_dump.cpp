// Print a 3+2 program so the tilt output can be read directly.

#include <cstdio>
#include <string>
#include <vector>

#include "gcode/Program.h"
#include "model/Tool.h"

using namespace cam;

int main()
{
    const Contour outline{Point2{-40, -25}, Point2{40, -25},
                          Point2{40, 25},  Point2{-40, 25}};

    Operation pocket;
    pocket.type          = OperationType::Pocket;
    pocket.tool.number   = 1;
    pocket.tool.diameter = 6.0;
    pocket.spindleSpeed  = 6000.0;
    pocket.feedRate      = 500.0;
    pocket.plungeFeed    = 200.0;
    pocket.safeZ         = 20.0;
    pocket.stockTopZ     = 0.0;
    pocket.finalZ        = -2.0;
    pocket.cutDepth      = 2.0;
    pocket.stepOverRatio = 0.7;
    pocket.tiltA         = 30.0;   // 30 degrees about X

    ProgramOptions po;
    po.fiveAxis  = FiveAxisPost::Fanuc;
    po.hasAxisA  = true;

    const ProgramResult r = buildProgram({pocket}, {}, outline, {}, po);

    if (!r.ok)
    {
        std::printf("build failed: %s\n", r.error.c_str());
        return 1;
    }

    // First 40 lines are enough to see the header and the tilt block.
    int n = 0;
    std::size_t start = 0;
    while (start < r.code.size() && n < 40)
    {
        const std::size_t nl = r.code.find('\n', start);
        const std::string one = r.code.substr(start, nl == std::string::npos ? std::string::npos : nl - start);
        std::printf("%3d | %s\n", n + 1, one.c_str());
        if (nl == std::string::npos)
            break;
        start = nl + 1;
        ++n;
    }

    std::printf("\n... (%d lines total)\n", r.lineCount);

    // Show the tail with the cancel.
    const std::size_t tail = r.code.rfind("G69");
    if (tail != std::string::npos)
    {
        std::printf("\n--- tail from G69 ---\n%s\n", r.code.substr(tail).c_str());
    }

    return 0;
}