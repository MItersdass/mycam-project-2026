#include "plan/ProcessPlanner.h"

#include <algorithm>
#include <cmath>
#include <cstdio>

namespace cam {

namespace {

// Surface speed in m/min by material, for the tool being used. The values are the usual
// starting point for a carbide cutter in each material; a shop would adjust them, which is
// exactly why they are named here instead of buried in the arithmetic.
double surfaceSpeed(Material m, bool drilling)
{
    switch (m)
    {
    case Material::Aluminium:
        return drilling ? 80.0 : 200.0;
    case Material::MildSteel:
        return drilling ? 30.0 : 80.0;
    case Material::StainlessSteel:
        return drilling ? 15.0 : 40.0;
    case Material::Plastic:
        return drilling ? 60.0 : 150.0;
    }
    return 100.0;
}

// Chip load per tooth, mm. The usual rule of thumb: a thousandth of the diameter for
// aluminium, less for steel.
double chipLoadPerTooth(Material m, double diameter)
{
    double k = 0.0;

    switch (m)
    {
    case Material::Aluminium: k = 0.012; break;
    case Material::MildSteel: k = 0.006; break;
    case Material::StainlessSteel: k = 0.003; break;
    case Material::Plastic:   k = 0.02;  break;
    }

    return std::max(0.005, k * diameter);
}

// How many flutes the default cutter has. Three for an end mill in aluminium, two for a
// drill.
int flutesFor(bool drilling)
{
    return drilling ? 2 : 3;
}

} // namespace


CuttingData recommendedCutting(double diameter, Material material, bool drilling)
{
    CuttingData d;

    if (diameter <= 0.0)
        return d;

    const double v = surfaceSpeed(material, drilling);            // m/min
    const double n = v * 1000.0 / (3.14159265358979323846 * diameter);

    const double fz = chipLoadPerTooth(material, diameter);       // mm / tooth
    const int z = flutesFor(drilling);
    const double feed = n * fz * static_cast<double>(z);

    d.spindleSpeed = std::clamp(n, 500.0, 20000.0);
    d.feedRate = std::clamp(feed, 30.0, 4000.0);
    d.plungeFeed = std::clamp(feed * 0.4, 20.0, 1500.0);

    // Depth of cut: one diameter is a common roughing cut in aluminium, a third in steel.
    double kDepth = 1.0;
    switch (material)
    {
    case Material::Aluminium: kDepth = 1.0;  break;
    case Material::MildSteel: kDepth = 0.5;  break;
    case Material::StainlessSteel: kDepth = 0.25; break;
    case Material::Plastic:   kDepth = 1.5;  break;
    }

    d.cutDepth = std::max(0.3, diameter * kDepth);
    d.stepOver = (material == Material::Aluminium) ? 0.7 : 0.5;

    return d;
}

std::string ProcessPlan::summary() const
{
    std::string out = "工序：" ;

    for (std::size_t i = 0; i < steps.size(); ++i)
    {
        if (i > 0)
            out += " → ";
        out += steps[i].title;
    }

    return out;
}

ProcessPlan planProcess(const FeatureSet& features, Material material)
{
    ProcessPlan plan;
    plan.material = material;

    // ---- ordering ----
    //
    // Drill first: a hole that becomes an island in a pocket must exist before the pocket
    // is cut, or the pocket tool runs into material that should not be there. Then the
    // pockets, then the bosses, then slots, then the chamfer last because it touches the
    // finished edges.
    auto rank = [](FeatureType t) -> int
    {
        switch (t)
        {
        case FeatureType::Hole:     return 0;
        case FeatureType::Pocket:   return 1;
        case FeatureType::Boss:     return 2;
        case FeatureType::Slot:     return 3;
        case FeatureType::Chamfer:  return 4;
        default:                    return 5;
        }
    };

    std::vector<const Feature*> ordered;
    ordered.reserve(features.features.size());

    for (const Feature& f : features.features)
        ordered.push_back(&f);

    std::stable_sort(ordered.begin(), ordered.end(),
                     [&rank](const Feature* a, const Feature* b)
                     { return rank(a->type) < rank(b->type); });

    // ---- one step per feature ----
    for (const Feature* f : ordered)
    {
        if (f->type == FeatureType::Face)
            continue;   // the datum is not machined

        ProcessStep step;
        step.feature = f->type;
        step.source = *f;

        switch (f->type)
        {
        case FeatureType::Hole:
        {
            step.diameter = f->diameter;
            step.depth = f->maxZ - f->minZ;

            const CuttingData d = recommendedCutting(step.diameter, material, true);
            step.spindleSpeed = d.spindleSpeed;
            step.feedRate = d.feedRate;
            step.plungeFeed = d.plungeFeed;
            step.cutDepth = step.depth;

            step.title = f->label();
            step.reason = "按孔径选钻头；先钻后铣保证孔在腔内不被刀具覆盖";
            break;
        }

        case FeatureType::Pocket:
        case FeatureType::Slot:
        case FeatureType::Boss:
        {
            // Largest tool that fits: three quarters of the smallest dimension, because a
            // tool that is as wide as the pocket cannot reach into its corners.
            const double w = f->maxX - f->minX;
            const double d = f->maxY - f->minY;
            const double smallest = std::min(w, d);

            double dia = smallest * 0.75;
            dia = std::clamp(dia, 1.0, 12.0);

            step.diameter = dia;
            step.depth = f->depth;
            step.toolNumber = (f->type == FeatureType::Pocket && f->depth > 0.0) ? 1 : 1;

            const CuttingData cd = recommendedCutting(dia, material, false);
            step.spindleSpeed = cd.spindleSpeed;
            step.feedRate = cd.feedRate;
            step.plungeFeed = cd.plungeFeed;
            step.cutDepth = std::min(cd.cutDepth, std::max(0.5, f->depth / 2.0));
            step.stepOverPercent = cd.stepOver * 100.0;

            step.title = f->label();
            step.reason = "按型腔最小边选最大可用刀具，减少环数";
            break;
        }

        case FeatureType::Chamfer:
        {
            step.diameter = 6.0;   // a chamfer mill is usually a fixed small tool
            step.depth = 0.5;

            const CuttingData cd = recommendedCutting(step.diameter, material, false);
            step.spindleSpeed = cd.spindleSpeed;
            step.feedRate = cd.feedRate;
            step.plungeFeed = cd.plungeFeed;
            step.cutDepth = 0.5;

            step.title = f->label();
            step.reason = "倒角用固定小刀沿边，最后执行";
            break;
        }

        case FeatureType::FreeForm:
        {
            step.diameter = 6.0;   // ball nose is the usual choice; diameter is the tip radius
            step.depth = f->maxZ - f->minZ;

            const CuttingData cd = recommendedCutting(step.diameter, material, false);
            step.spindleSpeed = cd.spindleSpeed;
            step.feedRate = cd.feedRate;
            step.plungeFeed = cd.plungeFeed;
            step.cutDepth = 0.5;
            step.stepOverPercent = 20.0;   // scallop pass: much tighter

            step.title = f->label();
            step.reason = "曲面用球头刀，按残留高度加密走刀";
            break;
        }

        case FeatureType::Face:
            break;
        }

        // Flute length: long enough for the depth, with a little margin.
        step.fluteLength = std::max(step.diameter * 2.0, step.depth + 2.0);

        plan.steps.push_back(step);
    }

    return plan;
}

} // namespace cam
