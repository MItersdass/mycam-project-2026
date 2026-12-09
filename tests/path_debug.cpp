// Debug: dump the actual toolpath points for a pocket, to see whether the emitted path
// is skewed or whether only the preview draws it that way.

#include <cstdio>
#include <cmath>

#include "model/Tool.h"
#include "toolpath/ContourToolpath.h"

using namespace cam;

int main()
{
    const Contour rect{Point2{0, 0}, Point2{100, 0}, Point2{100, 60}, Point2{0, 60}};

    Tool tool;
    tool.diameter = 6.0;

    MachiningParams mp;
    mp.stockTopZ = 0.0;
    mp.finalZ    = -2.0;
    mp.cutDepth  = 2.0;
    mp.safeZ     = 26.0;
    mp.continuousPocket = true;

    ContourToolpath gen;
    const MultiToolpathResult r = gen.generatePocket(rect, tool, mp, 0.7);

    std::printf("ok=%d  points=%zu\n\n", static_cast<int>(r.ok), r.annotated.size());

    int n = 0;
    for (const PathPoint& p : r.annotated)
    {
        if (n >= 60)
        {
            std::printf("... (truncated)\n");
            break;
        }

        const char* m = (p.motion == Motion::Rapid) ? "G00"
                      : (p.motion == Motion::Plunge) ? "G01-Z" : "G01";

        std::printf("%3d  %-6s X%8.3f Y%8.3f Z%7.3f\n", n, m, p.pos.x, p.pos.y, p.pos.z);
        ++n;
    }

    return 0;
}