#include "toolpath/CornerClean.h"

#include <algorithm>
#include <cmath>

#include "toolpath/ContourToolpath.h"

namespace cam {

namespace {

double polygonLength(const Contour& c)
{
    double total = 0.0;
    for (std::size_t i = 1; i < c.size(); ++i)
        total += length(c[i] - c[i - 1]);
    if (c.size() > 2)
        total += length(c.front() - c.back());
    return total;
}

} // namespace

CornerCleanResult generateCornerClean(const LeftoverReport&    leftover,
                                      const Tool&              tool,
                                      const MachiningParams&   params,
                                      const CornerCleanParams& clean)
{
    CornerCleanResult out;

    // The corner pass follows the existing Z levels exactly: the leftover is a shape in
    // plan, present at every depth the roughing pass cut to, so the same layer list
    // applies. clean.cutDepth is therefore informational here - it documents the intent
    // for the caller, which builds the layer list.
    (void)clean;

    if (tool.diameter <= 0.0)
    {
        out.error = "清角刀具直径必须大于 0";
        return out;
    }

    if (!leftover.ok)
    {
        out.error = "没有可用的残料信息";
        return out;
    }

    if (leftover.regions.empty())
    {
        out.error = "没有残料，不需要清角";
        return out;
    }

    const std::vector<double> levels = planZLevels(params);
    if (levels.empty())
    {
        out.error = "Z 范围无效";
        return out;
    }

    const double rapidZ = std::max(params.safeZ, params.stockTopZ) + params.retractClearance;

    // A leftover region is a closed polygon whose interior is the uncut material. The
    // cutter must trace just INSIDE it by its own radius, so its edge reaches the
    // region boundary - the same inward-offset rule the contour path uses.
    std::vector<Contour> loops;
    int cleaned = 0;
    int skippedMissed = 0;

    for (const LeftoverRegion& reg : leftover.regions)
    {
        // Corners only. A "missed" region is an area the roughing pass skipped entirely;
        // skimming its edge with a small tool would not clear it and would give a false
        // impression that the program is complete.
        if (reg.kind != LeftoverKind::RadiusLimited)
        {
            ++skippedMissed;
            continue;
        }

        if (reg.outline.size() < 3)
            continue;

        // Inset by the small tool's radius.
        const Contour inset = ContourToolpath::offsetContour(reg.outline, -tool.radius());

        // A corner sliver is often narrower than the small tool too. When the inset
        // collapses, a single pass AT the region's centroid still removes most of it -
        // the cutter's disc covers the sliver from the middle. That degenerates to a
        // plunge-and-retract, which is what a real operator does with a corner.
        if (inset.size() >= 3)
        {
            loops.push_back(inset);
        }
        else
        {
            Contour dot;
            const double step = tool.radius() * 0.9;
            for (int i = 0; i < 8; ++i)
            {
                const double a = 2.0 * 3.14159265358979323846 * i / 8.0;
                dot.push_back(Point2{reg.centroid.x + step * std::cos(a),
                                     reg.centroid.y + step * std::sin(a)});
            }
            loops.push_back(dot);
        }

        ++cleaned;
    }

    if (loops.empty())
    {
        if (skippedMissed > 0)
        {
            out.error = "残料都是「漏切」区域，清角无法处理（需要重新加工）";
        }
        else
        {
            out.error = "没有需要清角的区域";
        }
        return out;
    }

    // Nearest-neighbour ordering: the regions are scattered corners, and visiting them in
    // declaration order would cross the part between each pair.
    std::vector<Contour> ordered;
    ordered.reserve(loops.size());

    std::vector<bool> used(loops.size(), false);
    Point2 cursor = loops.front().front();

    for (std::size_t n = 0; n < loops.size(); ++n)
    {
        std::size_t best = 0;
        double bestDist = 1e18;

        for (std::size_t i = 0; i < loops.size(); ++i)
        {
            if (used[i])
                continue;

            for (const Point2& p : loops[i])
            {
                const double d = length(p - cursor);
                if (d < bestDist)
                {
                    bestDist = d;
                    best = i;
                }
            }
        }

        used[best] = true;

        // Rotate so it starts nearest the cursor.
        Contour c = loops[best];
        std::size_t bi = 0;
        double bd = 1e18;
        for (std::size_t i = 0; i < c.size(); ++i)
        {
            const double d = length(c[i] - cursor);
            if (d < bd)
            {
                bd = d;
                bi = i;
            }
        }
        if (bi != 0)
            std::rotate(c.begin(), c.begin() + static_cast<std::ptrdiff_t>(bi), c.end());

        cursor = c.front();
        ordered.push_back(std::move(c));
    }

    // ---- emit ----
    auto add = [&out](double x, double y, double z, Motion m)
    {
        out.path.push_back(PathPoint{Point3{x, y, z}, m});
    };

    double longest = 0.0;

    // One plunge and one retract per LEVEL, not per region.
    //
    // Each region used to be reached from the clearance plane: rapid down, plunge, trace,
    // retract. On the 79x47 test part that is 51 regions at 8 levels - over 400 descents
    // and 400 ascents for a pass whose whole job is a handful of light cuts in the corners.
    // The resulting program ran to about 10000 lines, most of it vertical travel.
    //
    // Staying at depth between regions is correct here because the material between them
    // is already cleared: every region was found by measuring the roughing pass, so the
    // cutter only crosses ground the big tool has been over. The traverse is marked as a
    // cutting move for the same reason - it removes nothing, but it must not be emitted as
    // G00, which would lift the tool at every block.
    for (double z : levels)
    {
        bool atDepth = false;

        for (const Contour& loop : ordered)
        {
            if (loop.size() < 3)
                continue;

            const Point2 start = loop.front();

            if (!atDepth)
            {
                // First region of this level: come down from the clearance plane.
                add(start.x, start.y, rapidZ, Motion::Rapid);
                add(start.x, start.y, z, Motion::Plunge);
                atDepth = true;
            }
            else
            {
                // Between regions at the same depth.
                add(start.x, start.y, z, Motion::Cut);
            }

            for (std::size_t i = 1; i < loop.size(); ++i)
                add(loop[i].x, loop[i].y, z, Motion::Cut);

            add(start.x, start.y, z, Motion::Cut);   // close the loop

            longest = std::max(longest, polygonLength(loop));
        }

        // Retract once, after every region at this level is done.
        if (atDepth && !ordered.empty())
        {
            const Point2 last = ordered.back().front();
            add(last.x, last.y, rapidZ, Motion::Rapid);
        }
    }

    out.ok             = true;
    out.regionsCleaned = cleaned;
    out.loops          = static_cast<int>(ordered.size() * levels.size());
    out.longestLoop    = longest;
    return out;
}

} // namespace cam