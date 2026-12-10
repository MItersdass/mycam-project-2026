// Debug: how long are the jumps between corner-clean regions?

#include <cmath>
#include <cstdio>
#include <algorithm>
#include <vector>

#include "model/Tool.h"
#include "toolpath/ContourToolpath.h"
#include "toolpath/CornerClean.h"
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

    Tool clean;
    clean.diameter = 2.0;

    MachiningParams mp;
    mp.stockTopZ = 16.0;
    mp.finalZ    = 0.0;
    mp.cutDepth  = 2.0;
    mp.safeZ     = 26.0;
    mp.continuousPocket = true;

    ContourToolpath gen;
    const MultiToolpathResult rough =
        gen.generatePocketAvoiding(outline, holes, mill, mp, 0.7);

    const LeftoverReport before =
        findPocketLeftover(rough.annotated, outline, holes, mill);

    CornerCleanParams cp;
    cp.safeZ = mp.safeZ;

    const CornerCleanResult cr = generateCornerClean(before, clean, mp, cp);

    std::printf("corner path: %zu points, %d regions\n\n", cr.path.size(), cr.regionsCleaned);

    // The longest cutting move that is NOT part of a small loop: a loop stays within a
    // few millimetres, so anything long is a jump between regions.
    double longestJump = 0.0;
    std::size_t jumpAt = 0;

    for (std::size_t i = 1; i < cr.path.size(); ++i)
    {
        if (cr.path[i].motion != Motion::Cut || cr.path[i - 1].motion != Motion::Cut)
            continue;

        const double dx = cr.path[i].pos.x - cr.path[i - 1].pos.x;
        const double dy = cr.path[i].pos.y - cr.path[i - 1].pos.y;
        const double d = std::sqrt(dx * dx + dy * dy);

        if (d > longestJump)
        {
            longestJump = d;
            jumpAt = i;
        }
    }

    std::printf("longest cutting move: %.2f mm\n", longestJump);
    if (jumpAt > 0)
    {
        std::printf("  from (%.2f, %.2f) to (%.2f, %.2f)\n",
                    cr.path[jumpAt - 1].pos.x, cr.path[jumpAt - 1].pos.y,
                    cr.path[jumpAt].pos.x, cr.path[jumpAt].pos.y);
    }

    // Count moves longer than 10 mm.
    int longMoves = 0;
    for (std::size_t i = 1; i < cr.path.size(); ++i)
    {
        if (cr.path[i].motion != Motion::Cut)
            continue;
        const double dx = cr.path[i].pos.x - cr.path[i - 1].pos.x;
        const double dy = cr.path[i].pos.y - cr.path[i - 1].pos.y;
        if (std::sqrt(dx * dx + dy * dy) > 10.0)
            ++longMoves;
    }

    std::printf("cutting moves longer than 10 mm: %d\n", longMoves);

    return 0;
}