#pragma once

// From features to a process plan: what to machine, with what, in what order.
//
// This is the part of CAM that a machinist does in their head before touching the
// machine: "pocket first, then drill, then the boss, finish with a chamfer; use a Ø6 for
// the pocket because it is 30 mm wide, a Ø3.5 for those four holes, a 60° chamfer mill for
// the edges".
//
// The rules here are the ones a shop would write down:
//
//   order       drill before milling when a hole must exist before a pocket can start
//               (it does not have to here, but the ordering convention is maintained:
//               drill - pocket - boss - slot - chamfer)
//   tool        the largest cutter that fits the feature, because a larger cutter leaves
//               a sharper finish and takes fewer passes; capped by the tool library
//   speeds      from the tool diameter and the material, the same table a machinist
//               carries in their head
//
// Everything is a plain function of the feature set, so the plan can be inspected and
// argued with, and the tests can pin the rules down.

#include <string>
#include <vector>

#include "geometry/Feature.h"
#include "model/Tool.h"
#include "gcode/ParamCheck.h"

namespace cam {


// Recommended cutting data for a tool of `diameter` in `material`.
struct CuttingData
{
    double spindleSpeed = 6000.0;   // rpm
    double feedRate     = 500.0;    // mm/min
    double plungeFeed   = 200.0;    // mm/min
    double cutDepth     = 1.0;      // mm per pass
    double stepOver     = 0.7;      // fraction of the diameter
};

// The recommendation for one operation.
struct ProcessStep
{
    FeatureType feature = FeatureType::Pocket;   // what is being made
    std::string title;                            // e.g. "型腔 30×20 深 5"
    std::string reason;                           // why this tool and this order

    // The tool to use.
    int    toolNumber   = 1;
    double diameter     = 6.0;
    double fluteLength  = 15.0;
    double spindleSpeed = 6000.0;
    double feedRate     = 500.0;
    double plungeFeed   = 200.0;
    double cutDepth     = 2.0;
    double stepOverPercent = 70.0;
    double depth        = 0.0;

    // Where the feature is.
    Feature source;
};

// The whole plan.
struct ProcessPlan
{
    std::vector<ProcessStep> steps;
    Material material = Material::Aluminium;

    std::string summary() const;
};

// Builds the plan for a feature set.
ProcessPlan planProcess(const FeatureSet& features,
                        Material material = Material::Aluminium);

// The recommended cutting data for a tool and material.
//
// The table is the usual starting point: surface speed in m/min by material, then
// n = v * 1000 / (pi * D), feed from the chip load.
CuttingData recommendedCutting(double diameter,
                               Material material,
                               bool drilling = false);

} // namespace cam
