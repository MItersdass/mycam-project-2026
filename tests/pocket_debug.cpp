// Debug: pocket that avoids islands, dump bbox and a few points.

#include <cstdio>
#include <cmath>
#include <algorithm>

#include "model/Tool.h"
#include "toolpath/ContourToolpath.h"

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
    mp.finalZ    = -2.0;
    mp.cutDepth  = 2.0;
    mp.safeZ     = 26.0;
    mp.continuousPocket = true;

    ContourToolpath gen;
    const MultiToolpathResult r = gen.generatePocketAvoiding(outline, holes, mill, mp, 0.7);

    std::printf("ok=%d err=%s points=%zu loops=%d levels=%d\n",
                static_cast<int>(r.ok), r.error.c_str(),
                r.annotated.size(), r.contours, r.passes);

    if (r.annotated.empty())
        return 1;

    double minX = 1e18, maxX = -1e18, minY = 1e18, maxY = -1e18, minZ = 1e18, maxZ = -1e18;
    int cuts = 0, rapids = 0, plunges = 0;
    for (const PathPoint& p : r.annotated)
    {
        minX = std::min(minX, p.pos.x); maxX = std::max(maxX, p.pos.x);
        minY = std::min(minY, p.pos.y); maxY = std::max(maxY, p.pos.y);
        minZ = std::min(minZ, p.pos.z); maxZ = std::max(maxZ, p.pos.z);
        if (p.motion == Motion::Cut) ++cuts;
        else if (p.motion == Motion::Rapid) ++rapids;
        else ++plunges;
    }

    std::printf("bbox X[%.2f,%.2f] Y[%.2f,%.2f] Z[%.2f,%.2f]\n",
                minX, maxX, minY, maxY, minZ, maxZ);
    std::printf("cut=%d rapid=%d plunge=%d\n", cuts, rapids, plunges);

    std::printf("\nfirst 40 points:\n");
    for (std::size_t i = 0; i < r.annotated.size() && i < 40; ++i)
    {
        const PathPoint& p = r.annotated[i];
        const char* m = (p.motion == Motion::Rapid) ? "G00"
                      : (p.motion == Motion::Plunge) ? "G01Z" : "G01";
        std::printf("%3zu  %-5s X%8.3f Y%8.3f Z%7.3f\n",
                    i, m, p.pos.x, p.pos.y, p.pos.z);
    }

    return 0;
}