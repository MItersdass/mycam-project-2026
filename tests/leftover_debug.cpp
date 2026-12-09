// Debug: where exactly are the leftover regions on the real part?

#include <cstdio>
#include <cmath>
#include <algorithm>

#include "model/Tool.h"
#include "toolpath/ContourToolpath.h"
#include "toolpath/LeftoverCheck.h"

using namespace cam;

static Contour circle(Point2 centre, double diameter, int n = 32)
{
    Contour c;
    for (int i = 0; i < n; ++i)
    {
        const double a = 2.0 * 3.14159265358979323846 * i / n;
        c.push_back(Point2{centre.x + diameter * 0.5 * std::cos(a),
                           centre.y + diameter * 0.5 * std::sin(a)});
    }
    return c;
}

int main()
{
    const Contour outline{Point2{-39.5, -23.5}, Point2{39.5, -23.5},
                          Point2{39.5, 23.5},  Point2{-39.5, 23.5}};

    std::vector<Contour> holes;
    holes.push_back(circle(Point2{-19.0, -12.5}, 3.5));
    holes.push_back(circle(Point2{ 19.0, -12.5}, 3.5));
    holes.push_back(circle(Point2{ 19.0,  12.5}, 3.5));
    holes.push_back(circle(Point2{-19.0,  12.5}, 3.5));

    Tool mill;
    mill.diameter = 6.0;

    MachiningParams mp;
    mp.stockTopZ = 0.0;
    mp.finalZ    = -16.0;
    mp.cutDepth  = 2.0;
    mp.safeZ     = 26.0;
    mp.continuousPocket = true;

    ContourToolpath gen;
    const MultiToolpathResult r = gen.generatePocketAvoiding(outline, holes, mill, mp, 0.7);

    std::printf("path: ok=%d points=%zu loops=%d levels=%d\n",
                static_cast<int>(r.ok), r.annotated.size(), r.contours, r.passes);

    const LeftoverReport lr = findPocketLeftover(r.annotated, outline, holes, mill);

    std::printf("\nleftover: %.1f mm^2, target %.1f mm^2 (%.2f %%)\n",
                lr.leftoverArea, lr.targetArea, lr.leftoverFraction * 100.0);
    std::printf("regions: %zu (radius-limited %d, missed %d)\n\n",
                lr.regions.size(), (int)lr.onlyRadiusLimited, lr.missedRegionCount);

    // Sort by area, biggest first.
    std::vector<LeftoverRegion> sorted = lr.regions;
    std::sort(sorted.begin(), sorted.end(),
              [](const LeftoverRegion& a, const LeftoverRegion& b)
              { return a.area > b.area; });

    for (std::size_t i = 0; i < sorted.size() && i < 20; ++i)
    {
        const LeftoverRegion& g = sorted[i];
        std::printf("  region %2zu: area %7.2f  centroid (%7.2f, %7.2f)  %s\n",
                    i, g.area, g.centroid.x, g.centroid.y,
                    g.kind == LeftoverKind::RadiusLimited ? "corner" : "MISSED");
    }

    return 0;
}