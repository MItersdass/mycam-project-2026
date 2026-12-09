// Debug: what does the importer think the holes are?

#include <cstdio>

#include "geometry/StepImporter.h"
#include "model/Tool.h"

using namespace cam;

int main(int argc, char* argv[])
{
    if (argc < 2)
    {
        std::printf("usage: hole_debug <file.stp>\n");
        return 2;
    }

    StepImporter importer;
    const ImportResult r = importer.import(argv[1], 0.0, 0.02, 0.1);

    if (!r.ok)
    {
        std::printf("import failed: %s\n", r.error.c_str());
        return 1;
    }

    std::printf("model Z: %.2f .. %.2f\n", r.minZ, r.maxZ);
    std::printf("outline points: %zu\n", r.contour.size());
    std::printf("holes: %zu\n\n", r.holes.size());

    for (std::size_t i = 0; i < r.holes.size(); ++i)
    {
        const HoleInfo& h = r.holes[i];

        std::printf("hole %zu: centre (%.3f, %.3f)  Ø%.3f\n", i, h.center.x, h.center.y,
                    h.diameter);
        std::printf("         topZ %.3f  bottomZ %.3f  depth %.3f\n",
                    h.topZ, h.bottomZ, h.depth());
        std::printf("         through %s, vertical %s\n",
                    h.through ? "yes" : "no", h.vertical ? "yes" : "no");

        // What a drill programme would actually use.
        const double target = h.through ? (h.bottomZ - 2.0) : h.bottomZ;
        std::printf("         drill target if through-over-travel 2: Z%.2f\n\n", target);
    }

    return 0;
}