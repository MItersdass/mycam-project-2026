#pragma once

// Sanity checks on cutting parameters, run before a program is generated.
//
// The generated G-code is only as safe as the numbers that produced it: a 20 mm
// depth of cut with a 3 mm cutter, or a feed the spindle cannot sustain, destroys
// the tool on the first move. Nothing in the toolpath math prevents that, because
// the math has no idea what the numbers mean.
//
// The limits below are deliberately conservative and expressed as RATIOS of the
// tool diameter and as surface speeds per material, which is how a machinist
// reasons. They are advisory ranges, not machine limits: a check reports a
// warning, it never blocks generation (a user may know their setup better than
// this table does).
//
// The rules are collected in one place so they can be reviewed and tuned.

#include <string>
#include <vector>

#include "model/Tool.h"

namespace cam {

enum class ParamSeverity
{
    Info,       // worth knowing, not a problem
    Warning,    // likely to cut badly: chatter, poor finish
    Critical    // likely to break the tool or scrap the part
};

// Workpiece material, used to pick cutting speed and feed per tooth ranges.
enum class Material
{
    Aluminium,
    MildSteel,
    StainlessSteel,
    Plastic,
    Unknown
};

const char* materialName(Material m);
std::vector<Material> allMaterials();

struct ParamIssue
{
    ParamSeverity severity = ParamSeverity::Info;
    std::string   code;         // stable tag, e.g. "DEPTH_OF_CUT"
    std::string   message;      // ASCII, English
    std::string   suggestion;   // optional: what to change it to
};

struct ParamCheckResult
{
    bool ok = true;                   // no Critical issues
    std::vector<ParamIssue> issues;
    int criticalCount = 0;
    int warningCount  = 0;

    // Values the checks derived from the parameters, useful in a UI.
    double suggestedRpm        = 0.0;
    double suggestedFeed       = 0.0;
    double suggestedPlungeFeed = 0.0;
    double maxDepthOfCut       = 0.0;
};

struct ParamCheckInput
{
    Tool            tool;
    MachiningParams params;
    Material        material = Material::Aluminium;
};

// Runs every rule and collects the findings, most severe first.
ParamCheckResult checkParameters(const ParamCheckInput& input);

} // namespace cam