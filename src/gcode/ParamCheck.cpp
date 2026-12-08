#include "gcode/ParamCheck.h"

#include <algorithm>
#include <cmath>
#include <cstdio>

namespace cam {

namespace {

constexpr double kPi = 3.14159265358979323846;

// Material data used to derive sensible ranges.
//
// surfaceSpeed : cutting speed in m/min, the usual shop-floor figure
// chipLoad     : feed per tooth in mm, for a cutter in the 3..20 mm range
//
// The ranges are the conservative end of published tables for HSS/carbide in a
// hobby-to-production shop. They are used only to produce ADVISORY messages.
struct MaterialData
{
    double surfaceSpeedMin;
    double surfaceSpeedMax;
    double chipLoadMin;
    double chipLoadMax;
};

MaterialData dataFor(Material m)
{
    switch (m)
    {
    case Material::Aluminium:      return {200.0, 500.0, 0.02, 0.10};
    case Material::MildSteel:      return { 60.0, 120.0, 0.01, 0.05};
    case Material::StainlessSteel: return { 40.0,  90.0, 0.01, 0.04};
    case Material::Plastic:        return {150.0, 400.0, 0.05, 0.20};
    case Material::Unknown:
    default:                       return { 60.0, 200.0, 0.01, 0.08};
    }
}

// Depth of cut limit as a multiple of the tool diameter.
//
// Radial (side) milling can take a full slot but the axial depth must stay below
// roughly half a diameter to avoid chatter; a full-width slot is limited further.
double maxDepthRatio(Material m)
{
    switch (m)
    {
    case Material::Aluminium:      return 0.75;
    case Material::MildSteel:      return 0.50;
    case Material::StainlessSteel: return 0.30;
    case Material::Plastic:        return 1.00;
    case Material::Unknown:
    default:                       return 0.50;
    }
}

void addIssue(ParamCheckResult& res, ParamSeverity sev,
              const char* code, std::string msg, std::string suggestion = {})
{
    ParamIssue iss;
    iss.severity   = sev;
    iss.code       = code;
    iss.message    = std::move(msg);
    iss.suggestion = std::move(suggestion);
    res.issues.push_back(std::move(iss));

    if (sev == ParamSeverity::Critical) ++res.criticalCount;
    else if (sev == ParamSeverity::Warning) ++res.warningCount;
}

std::string fmt(const char* f, double a)
{
    char buf[256];
    std::snprintf(buf, sizeof(buf), f, a);
    return buf;
}

// Variadic formatter: the messages below pass anywhere from one to four numbers.
template <typename... Args>
std::string fmtN(const char* f, Args... args)
{
    char buf[512];
    std::snprintf(buf, sizeof(buf), f, args...);
    return buf;
}

} // namespace

const char* materialName(Material m)
{
    switch (m)
    {
    case Material::Aluminium:      return "铝";
    case Material::MildSteel:      return "低碳钢";
    case Material::StainlessSteel: return "不锈钢";
    case Material::Plastic:        return "塑料";
    case Material::Unknown:
    default:                       return "未知";
    }
}

std::vector<Material> allMaterials()
{
    return {Material::Aluminium, Material::MildSteel,
            Material::StainlessSteel, Material::Plastic, Material::Unknown};
}

// ---------------------------------------------------------------------------
ParamCheckResult checkParameters(const ParamCheckInput& input)
{
    ParamCheckResult res;

    const Tool&            tool = input.tool;
    const MachiningParams& p    = input.params;
    const MaterialData     md   = dataFor(input.material);

    // ---- derived recommendations, shown even when nothing is wrong ----
    if (tool.diameter > 0.0)
    {
        const double vMid   = 0.5 * (md.surfaceSpeedMin + md.surfaceSpeedMax);
        const double rpmMid = (vMid * 1000.0) / (kPi * tool.diameter);
        const double chipMid = 0.5 * (md.chipLoadMin + md.chipLoadMax);
        const double teeth   = 2.0;   // assume a standard 2-flute cutter

        res.suggestedRpm        = std::round(rpmMid / 50.0) * 50.0;
        res.suggestedFeed       = std::round(res.suggestedRpm * teeth * chipMid / 10.0) * 10.0;
        res.suggestedPlungeFeed = std::round(res.suggestedFeed * 0.4 / 10.0) * 10.0;
        res.maxDepthOfCut       = tool.diameter * maxDepthRatio(input.material);
    }

    // ---- hard mistakes ----
    if (tool.diameter <= 0.0)
    {
        addIssue(res, ParamSeverity::Critical, "TOOL_DIAMETER",
                 "刀具直径必须大于 0");
        res.ok = false;
        return res;
    }

    if (p.cutDepth <= 0.0)
    {
        addIssue(res, ParamSeverity::Critical, "CUT_DEPTH",
                 "每刀深度必须大于 0");
        res.ok = false;
    }

    if (p.finalZ >= p.stockTopZ)
    {
        addIssue(res, ParamSeverity::Critical, "Z_RANGE",
                 "加工底面 Z 必须低于毛坯顶面 Z",
                 fmtN("顶面 %.2f mm，底面 %.2f mm", p.stockTopZ, p.finalZ));
        res.ok = false;
    }

    if (p.feedRate <= 0.0)
    {
        addIssue(res, ParamSeverity::Critical, "FEED_RATE", "切削进给必须大于 0");
        res.ok = false;
    }

    if (p.plungeFeed <= 0.0)
    {
        addIssue(res, ParamSeverity::Critical, "PLUNGE_FEED", "下刀进给必须大于 0");
        res.ok = false;
    }

    // The clearance plane must be ABOVE the stock, or the first rapid drives straight
    // through material.
    //
    // This is CRITICAL, not a warning. G43 H<n> Z<safeZ> moves the tool to that Z as
    // soon as the offset applies, and every G00 retract later goes there too; a
    // clearance plane below the part therefore drives the tool into the workpiece
    // before the first cutting move. The toolpath code clamps its internal retract
    // height to max(safeZ, stockTopZ), which prevents the crash but leaves the
    // program's own G43 and retract lines at the unsafe height, so the mistake has
    // to be refused rather than papered over.
    if (p.safeZ <= p.stockTopZ)
    {
        addIssue(res, ParamSeverity::Critical, "SAFE_Z",
                 fmtN("安全高度 %.2f mm 不高于毛坯顶面 %.2f mm，换刀后刀具会撞上工件",
                      p.safeZ, p.stockTopZ),
                 fmt("必须设为 %.1f mm 以上", p.stockTopZ + 5.0));
        res.ok = false;
    }

    // ---- depth of cut ----
    if (p.cutDepth > 0.0)
    {
        const double maxDepth = tool.diameter * maxDepthRatio(input.material);
        const double hardMax  = tool.diameter * 1.5;

        if (p.cutDepth > hardMax)
        {
            addIssue(res, ParamSeverity::Critical, "DEPTH_OF_CUT",
                     fmtN("每刀 %.2f mm 超过刀具直径的 1.5 倍（D=%.1f mm）",
                          p.cutDepth, tool.diameter),
                     fmt("建议 ≤ %.1f mm", maxDepth));
            res.ok = false;
        }
        else if (p.cutDepth > maxDepth)
        {
            addIssue(res, ParamSeverity::Warning, "DEPTH_OF_CUT",
                     fmtN("每刀 %.2f mm 偏大（%s 建议 ≤ %.2f mm）",
                          p.cutDepth, materialName(input.material),
                          tool.diameter * maxDepthRatio(input.material)),
                     fmt("建议 %.1f mm", maxDepth));
        }
    }

    // ---- spindle speed ----
    if (p.spindleSpeed <= 0.0)
    {
        addIssue(res, ParamSeverity::Critical, "SPINDLE_SPEED",
                 "主轴转速必须大于 0",
                 fmt("建议 %.0f rpm", res.suggestedRpm));
        res.ok = false;
    }
    else
    {
        const double vMax  = (kPi * tool.diameter * p.spindleSpeed) / 1000.0;
        const double vHigh = md.surfaceSpeedMax * 1.3;
        const double vLow  = md.surfaceSpeedMin * 0.5;

        if (vMax > vHigh)
        {
            addIssue(res, ParamSeverity::Warning, "SPINDLE_SPEED",
                     fmtN("转速 %.0f rpm 对应切削速度 %.0f m/min，超过 %s 建议上限",
                          p.spindleSpeed, vMax, materialName(input.material)),
                     fmt("建议降到 %.0f rpm 左右", res.suggestedRpm));
        }
        else if (vMax < vLow && vMax > 0.0)
        {
            addIssue(res, ParamSeverity::Info, "SPINDLE_SPEED",
                     fmtN("转速 %.0f rpm 偏低（切削速度 %.0f m/min）",
                          p.spindleSpeed, vMax),
                     fmt("典型值 %.0f rpm", res.suggestedRpm));
        }
    }

    // ---- feed ----
    if (p.feedRate > 0.0 && p.spindleSpeed > 0.0)
    {
        // Feed per tooth for an assumed 2-flute cutter.
        const double feedPerTooth = p.feedRate / (p.spindleSpeed * 2.0);

        if (feedPerTooth > md.chipLoadMax * 1.5)
        {
            addIssue(res, ParamSeverity::Warning, "FEED_RATE",
                     fmtN("每齿进给 %.3f mm 偏大（%s 建议 ≤ %.3f mm）",
                          feedPerTooth, materialName(input.material),
                          md.chipLoadMax),
                     fmt("建议进给 %.0f mm/min", res.suggestedFeed));
        }
        else if (feedPerTooth < md.chipLoadMin * 0.3)
        {
            addIssue(res, ParamSeverity::Info, "FEED_RATE",
                     fmtN("每齿进给 %.4f mm 偏小，容易摩擦生热", feedPerTooth),
                     fmt("典型进给 %.0f mm/min", res.suggestedFeed));
        }

        // Plunge feed faster than the cutting feed is a common and dangerous typo.
        if (p.plungeFeed > p.feedRate)
        {
            addIssue(res, ParamSeverity::Critical, "PLUNGE_FEED",
                     fmtN("下刀进给 %.0f 大于切削进给 %.0f mm/min",
                          p.plungeFeed, p.feedRate),
                     fmt("建议 %.0f mm/min（切削进给的 40%%）", p.plungeFeed * 0.0 + p.feedRate * 0.4));
            res.ok = false;
        }
    }

    // ---- arc tolerance vs tool size ----
    if (p.useArcs && p.arcTolerance > tool.radius() * 0.1)
    {
        addIssue(res, ParamSeverity::Warning, "ARC_TOLERANCE",
                 fmtN("圆弧公差 %.4f mm 相对刀具过大（半径 %.1f mm）",
                      p.arcTolerance, tool.radius()),
                 "建议 ≤ 0.01 mm");
    }

    // ---- sort: critical, then warning, then info ----
    std::stable_sort(res.issues.begin(), res.issues.end(),
                     [](const ParamIssue& a, const ParamIssue& b)
                     { return static_cast<int>(a.severity) > static_cast<int>(b.severity); });

    return res;
}

} // namespace cam