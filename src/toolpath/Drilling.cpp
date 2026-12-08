#include "toolpath/Drilling.h"

#include <algorithm>
#include <cmath>
#include <cstdio>

namespace cam {

namespace {

std::string fmt(double v, int decimals = 3)
{
    char buf[64];
    std::snprintf(buf, sizeof(buf), "%.*f", decimals, v);
    std::string s(buf);

    // Trim trailing zeros so the output reads like hand-written G-code.
    if (s.find('.') != std::string::npos)
    {
        while (!s.empty() && s.back() == '0')
            s.pop_back();
        if (!s.empty() && s.back() == '.')
            s.pop_back();
    }
    return s;
}

// Ordered by position so the drill works across the part instead of jumping back
// and forth: sort by Y descending, then X ascending (a raster).
void orderHoles(std::vector<HoleInfo>& holes)
{
    std::stable_sort(holes.begin(), holes.end(),
                     [](const HoleInfo& a, const HoleInfo& b)
                     {
                         if (std::fabs(a.center.y - b.center.y) > 1.0)
                             return a.center.y > b.center.y;
                         return a.center.x < b.center.x;
                     });
}

} // namespace

DrillResult generateDrilling(const std::vector<HoleInfo>& holes,
                             const Tool&                  drill,
                             const DrillParams&           params,
                             double                       partTopZ)
{
    DrillResult res;

    if (drill.diameter <= 0.0)
    {
        res.error = "钻头直径必须大于 0";
        return res;
    }
    if (holes.empty())
    {
        res.error = "模型中没有可钻孔的圆柱孔";
        return res;
    }
    if (params.retractZ <= partTopZ)
    {
        res.error = "R 平面必须高于工件顶面";
        return res;
    }
    if (params.safeZ <= params.retractZ)
    {
        res.error = "安全高度必须高于 R 平面";
        return res;
    }

    // ---- filter ----
    std::vector<HoleInfo> usable;
    usable.reserve(holes.size());

    for (const HoleInfo& h : holes)
    {
        if (!h.vertical)
        {
            ++res.skippedNotVertical;
            continue;
        }

        // The drill must not be larger than the hole. The usual case that fails
        // here is drilling with the same end mill used for the pocket: a Ø6 cutter
        // cannot make a Ø3.5 hole.
        if (drill.diameter > h.diameter + 1e-6)
        {
            ++res.skippedTooSmall;
            continue;
        }

        usable.push_back(h);
    }

    if (usable.empty())
    {
        if (res.skippedTooSmall > 0)
        {
            char buf[256];
            std::snprintf(buf, sizeof(buf),
                          "%d 个孔小于钻头直径 %.2f mm，无法钻孔",
                          res.skippedTooSmall, drill.diameter);
            res.error = buf;
        }
        else if (res.skippedNotVertical > 0)
        {
            res.error = "所有孔都不是垂直的，三轴钻孔无法加工";
        }
        else
        {
            res.error = "没有可用的孔";
        }
        return res;
    }

    orderHoles(usable);

    // ---- depth and cycle ----
    //
    // The drilled depth is measured to the DEEPEST usable hole: one cycle setting,
    // every hole. A through hole goes past the bottom by the over-travel so the
    // drill point clears the far surface.
    double deepestBottom = usable.front().bottomZ;
    bool   anyThrough    = false;

    for (const HoleInfo& h : usable)
    {
        deepestBottom = std::min(deepestBottom, h.bottomZ);
        anyThrough    = anyThrough || h.through;
    }

    double target = deepestBottom;
    if (anyThrough)
        target -= params.throughOverTravel;

    res.drillDepth = partTopZ - target;

    // Peck depth: past a few diameters the chips cannot clear, so the drill has to
    // back out repeatedly.
    double peck = params.peckDepth;
    if (peck <= 0.0)
        peck = drill.diameter * 1.5;

    const double ratio = res.drillDepth / drill.diameter;
    res.cycle = (ratio > params.peckThresholdRatio) ? DrillCycle::G83 : DrillCycle::G81;
    res.peckDepthUsed = (res.cycle == DrillCycle::G83) ? peck : 0.0;

    // ---- emit ----
    std::string& g = res.code;

    // A merged multi-tool program supplies the header, tool change and spindle
    // commands once for the whole program, so this operation contributes only its
    // motion. Emitting its own T/M06 here would re-select a tool mid-program.
    if (!params.motionOnly)
    {
        g += "%\n";
        g += "O1001 (DRILL " + fmt(drill.diameter, 2) + ")\n";
        g += "T" + std::to_string(drill.number) + " M06\n";
        g += "G90 G17";
        if (params.useG54)
            g += " G54";
        g += "\n";
        g += "G43 H" + std::to_string(drill.number) + " Z" + fmt(params.safeZ, 1) + "\n";
        g += "S" + fmt(params.spindleSpeed, 0) + " M03\n";
        g += "M08\n";
    }

    // Rapids can be collapsed from the clearance plane to the R plane: that is the
    // whole point of a fixed cycle.
    g += "G00 X" + fmt(usable.front().center.x) + " Y" + fmt(usable.front().center.y)
       + "\n";

    if (res.cycle == DrillCycle::G83)
    {
        g += "G83 Z" + fmt(target) + " R" + fmt(params.retractZ, 1)
           + " Q" + fmt(peck) + " F" + fmt(params.feedRate, 0) + "\n";
    }
    else
    {
        g += "G81 Z" + fmt(target) + " R" + fmt(params.retractZ, 1)
           + " F" + fmt(params.feedRate, 0) + "\n";
    }

    // The first hole is positioned by the G00 above, then the cycle block itself
    // drills it - a fixed cycle drills at the CURRENT position as soon as it is
    // commanded. Repeating the first hole inside the loop would drill it twice.
    for (std::size_t i = 1; i < usable.size(); ++i)
    {
        const HoleInfo& h = usable[i];
        g += "X" + fmt(h.center.x) + " Y" + fmt(h.center.y) + "\n";
    }

    g += "G80\n";
    g += "G00 Z" + fmt(params.safeZ, 1) + "\n";

    if (!params.motionOnly)
    {
        g += "M09\n";
        g += "M05\n";
        g += "M30\n";
        g += "%\n";
    }

    // ---- preview path ----
    //
    // A drill cycle is a vertical plunge per hole, so the preview shows a rapid to
    // each hole followed by a plunge and a retract. Drawing the pecks as detailed
    // moves would add clutter that does not help.
    for (const HoleInfo& h : usable)
    {
        res.path.push_back(PathPoint{Point3{h.center.x, h.center.y, params.safeZ},
                                     Motion::Rapid});
        res.path.push_back(PathPoint{Point3{h.center.x, h.center.y, params.retractZ},
                                     Motion::Rapid});
        res.path.push_back(PathPoint{Point3{h.center.x, h.center.y, target},
                                     Motion::Plunge});
        res.path.push_back(PathPoint{Point3{h.center.x, h.center.y, params.safeZ},
                                     Motion::Rapid});
    }

    res.holeCount = static_cast<int>(usable.size());
    res.ok        = true;
    return res;
}

} // namespace cam