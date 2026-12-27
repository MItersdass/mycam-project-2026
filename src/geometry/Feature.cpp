#include "geometry/Feature.h"

#include <cmath>
#include <cstdio>

namespace cam {

const char* featureTypeName(FeatureType t)
{
    switch (t)
    {
    case FeatureType::Hole:     return "孔";
    case FeatureType::Pocket:   return "型腔";
    case FeatureType::Boss:     return "凸台";
    case FeatureType::Slot:     return "长槽";
    case FeatureType::Face:     return "平面";
    case FeatureType::Chamfer:  return "倒角";
    case FeatureType::FreeForm: return "曲面";
    }
    return "未知";
}

std::string Feature::label() const
{
    char buf[160];

    switch (type)
    {
    case FeatureType::Hole:
        std::snprintf(buf, sizeof(buf), "孔 Ø%.2f%s",
                      diameter, through ? "（通）" : "（盲）");
        break;
    case FeatureType::Pocket:
        std::snprintf(buf, sizeof(buf), "型腔 %.1f×%.1f 深 %.1f",
                      maxX - minX, maxY - minY, depth);
        break;
    case FeatureType::Boss:
        std::snprintf(buf, sizeof(buf), "凸台 %.1f×%.1f 高 %.1f",
                      maxX - minX, maxY - minY, depth);
        break;
    case FeatureType::Slot:
        std::snprintf(buf, sizeof(buf), "长槽 %.1f×%.1f 深 %.1f",
                      length, width, depth);
        break;
    case FeatureType::Chamfer:
        std::snprintf(buf, sizeof(buf), "倒角 %.1f×%.1f",
                      maxX - minX, maxY - minY);
        break;
    case FeatureType::FreeForm:
        std::snprintf(buf, sizeof(buf), "曲面 %.1f×%.1f",
                      maxX - minX, maxY - minY);
        break;
    case FeatureType::Face:
        std::snprintf(buf, sizeof(buf), "平面 %.1f×%.1f",
                      maxX - minX, maxY - minY);
        break;
    }

    return buf;
}

std::string FeatureSet::summary() const
{
    int holes = 0, pockets = 0, bosses = 0, slots = 0, chamfers = 0, free = 0;

    for (const Feature& f : features)
    {
        switch (f.type)
        {
        case FeatureType::Hole:     ++holes;    break;
        case FeatureType::Pocket:   ++pockets;  break;
        case FeatureType::Boss:     ++bosses;   break;
        case FeatureType::Slot:     ++slots;    break;
        case FeatureType::Chamfer:  ++chamfers; break;
        case FeatureType::FreeForm: ++free;     break;
        default: break;
        }
    }

    std::string out;
    auto add = [&out](int n, const char* name)
    {
        if (n <= 0)
            return;
        if (!out.empty())
            out += "，";
        out += std::to_string(n);
        out += " 个";
        out += name;
    };

    add(holes, "孔");
    add(pockets, "型腔");
    add(bosses, "凸台");
    add(slots, "长槽");
    add(chamfers, "倒角");
    add(free, "曲面");

    if (out.empty())
        out = "未识别到特征";

    return out;
}

} // namespace cam