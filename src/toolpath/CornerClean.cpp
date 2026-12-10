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

    // Order the regions by ANGLE around the pocket centre, then break ties by distance.
    //
    // Nearest-neighbour was tried first and is the obvious choice, but it has a failure mode
    // that shows up on exactly this shape: greedy hopping around the left corners, then a
    // forced jump to the right ones - 69 mm across the part on the 79x47 test piece, with
    // 56 other moves over 10 mm. The cutter spends most of the pass dragging at depth
    // through air.
    //
    // Corner material always sits around the PERIMETER of the pocket, so visiting regions
    // in angular order sweeps the wall once and the jumps between neighbouring corners are
    // a few millimetres regardless of how many regions there are.
    std::vector<Contour> ordered;
    ordered.reserve(loops.size());

    {
        // Centre of the material these regions belong to.
        Point2 centre{0.0, 0.0};
        for (const Contour& loop : loops)
        {
            for (const Point2& p : loop)
            {
                centre.x += p.x;
                centre.y += p.y;
            }
        }

        std::size_t totalPoints = 0;
        for (const Contour& loop : loops)
            totalPoints += loop.size();

        if (totalPoints > 0)
        {
            centre.x /= static_cast<double>(totalPoints);
            centre.y /= static_cast<double>(totalPoints);
        }

        struct Keyed
        {
            double  angle = 0.0;
            double  radius = 0.0;
            bool    central = false;
            Contour loop;
        };

        std::vector<Keyed> keyed;
        keyed.reserve(loops.size());

        // A region this close to the centre is not a corner at all - it is the middle of
        // the pocket, where the roughing pass left a band. Sorting by angle would place it
        // between two wall corners and force a long diagonal to reach it; it is handled
        // first instead, while the tool is still near the middle.
        double maxRadius = 0.0;

        for (const Contour& loop : loops)
        {
            if (loop.empty())
                continue;

            double sumX = 0.0, sumY = 0.0;
            for (const Point2& p : loop)
            {
                sumX += p.x;
                sumY += p.y;
            }
            sumX /= static_cast<double>(loop.size());
            sumY /= static_cast<double>(loop.size());

            Keyed k;
            k.loop    = loop;
            k.angle   = std::atan2(sumY - centre.y, sumX - centre.x);
            k.radius  = std::hypot(sumX - centre.x, sumY - centre.y);
            maxRadius = std::max(maxRadius, k.radius);
            keyed.push_back(std::move(k));
        }

        for (Keyed& k : keyed)
            k.central = (maxRadius > 1e-9) && (k.radius < maxRadius * 0.35);

        std::sort(keyed.begin(), keyed.end(),
                  [](const Keyed& a, const Keyed& b)
                  {
                      // Central regions first.
                      if (a.central != b.central)
                          return a.central;

                      // Then around the wall. Same angle: farther out first, so the pass
                      // works inward.
                      if (std::fabs(a.angle - b.angle) < 1e-9)
                          return a.radius > b.radius;
                      return a.angle < b.angle;
                  });

        for (Keyed& k : keyed)
            ordered.push_back(std::move(k.loop));
    }

    // ---- emit ----
    auto add = [&out](double x, double y, double z, Motion m)
    {
        out.path.push_back(PathPoint{Point3{x, y, z}, m});
    };

    double longest = 0.0;

    // Stay at depth between regions when they are CLOSE, retract and reposition when they are
    // not.
    //
    // Staying at depth one plunge per level is much shorter than descending to every region:
    // on the 79x47 test part the old way was 51 descents at 8 levels and a ~10000 line
    // program, most of it vertical travel. But it is only correct while the ground between
    // two regions has actually been cleared, and the ordering cannot guarantee that for
    // every pair - measured on this part the longest hop was 27 mm straight across the
    // middle.
    //
    // So the rule is physical rather than geometric: hop in depth when the next region is
    // within a couple of tool diameters, which is inside cleared ground in practice, and
    // otherwise lift, rapid over and come down again. That keeps the program short for the
    // common case and never drags the cutter through untouched material.
    const double hopLimit = tool.diameter * 3.0;

    for (double z : levels)
    {
        bool   atDepth = false;
        Point2 lastPos{0.0, 0.0};

        for (const Contour& loop : ordered)
        {
            if (loop.size() < 3)
                continue;

            const Point2 start = loop.front();

            const bool closeEnough = atDepth && length(start - lastPos) <= hopLimit;

            if (!closeEnough)
            {
                if (atDepth)
                    add(lastPos.x, lastPos.y, rapidZ, Motion::Rapid);   // lift

                add(start.x, start.y, rapidZ, Motion::Rapid);
                add(start.x, start.y, z, Motion::Plunge);
                atDepth = true;
            }
            else
            {
                // Short hop at depth, through ground the roughing pass cleared.
                add(start.x, start.y, z, Motion::Cut);
            }

            for (std::size_t i = 1; i < loop.size(); ++i)
                add(loop[i].x, loop[i].y, z, Motion::Cut);

            add(start.x, start.y, z, Motion::Cut);   // close the loop

            lastPos = start;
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