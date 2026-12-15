// Debug: read a real MyCAM program back and compare it to a regenerated toolpath.
//
// Usage: runoff_debug <file.nc>
//
// Prints the reader's verdict page by page, so the round-trip result on the real 00.stp
// output can be inspected without the GUI.

#include <cstdio>
#include <fstream>
#include <sstream>
#include <string>

#include "gcode/GCodeReader.h"

using namespace cam;

int main(int argc, char* argv[])
{
    if (argc < 2)
    {
        std::fprintf(stderr, "usage: runoff_debug <file.nc>\n");
        return 2;
    }

    std::ifstream in(argv[1], std::ios::binary);
    if (!in)
    {
        std::fprintf(stderr, "cannot open %s\n", argv[1]);
        return 1;
    }

    std::ostringstream os;
    os << in.rdbuf();

    const GCodeReadResult r = readGCode(os.str());

    std::printf("file: %s\n", argv[1]);
    std::printf("moves read: %zu\n", r.moves.size());
    std::printf("issues: %zu\n", r.issues.size());
    std::printf("tool changes: %d, cycles: %d, M30: %s\n",
                r.toolsChanged, r.cycleCount, r.sawProgramEnd ? "yes" : "NO");

    std::printf("bounds: X %.2f..%.2f  Y %.2f..%.2f  Z %.2f..%.2f\n",
                r.minX, r.maxX, r.minY, r.maxY, r.minZ, r.maxZ);

    for (const ReadIssue& is : r.issues)
        std::printf("  line %d: %s\n", is.line, is.message.c_str());

    // How many moves at each depth, which is the quickest way to see whether the layer
    // structure came back intact.
    std::printf("\nmoves per Z level:\n");
    {
        double lastZ = 1e9;
        int count = 0;
        for (const ReadMove& m : r.moves)
        {
            const double z = m.pos.z;
            if (lastZ < 1e8 && std::abs(z - lastZ) > 1e-6)
            {
                std::printf("  Z%8.2f : %d\n", lastZ, count);
                count = 0;
            }
            lastZ = z;
            ++count;
        }
        if (count > 0)
            std::printf("  Z%8.2f : %d\n", lastZ, count);
    }

    return r.issues.empty() ? 0 : 1;
}