#pragma once

// Fixed-cycle drilling (G81 / G83).
//
// A hole that fits the drill is drilled, not milled: a Ø3.5 hole cannot be cut by
// a Ø6 end mill at all (the tool is larger than the hole), and even when the cutter
// fits, orbiting it round a hole is dozens of moves where one cycle does the job.
//
// This module turns the holes found in the STEP model into a drilling cycle:
//
//   G81  Z.. R.. F..     drilling, retract at feed - shallow holes
//   G83  Z.. R.. Q.. F.. peck drilling  - deep holes, breaks the chip
//
// and emits one block per hole afterwards, which is how a fixed cycle is written:
//
//   G81 Z-18.0 R2.0 F100
//   X19.0 Y-12.5
//   X-19.0 Y-12.5
//   G80
//
// The choice between G81 and G83 is by depth relative to drill diameter: past about
// three diameters the swarf cannot escape and the drill must peck.

#include <string>
#include <vector>

#include "geometry/StepImporter.h"
#include "model/Tool.h"

namespace cam {

enum class DrillCycle
{
    G81,   // plain drilling
    G83    // peck drilling
};

struct DrillParams
{
    double spindleSpeed = 3000.0;   // rpm
    double feedRate     = 100.0;    // mm/min
    double safeZ        = 20.0;     // clearance plane

    // Retract plane: the drill re-enters fast from here instead of from safeZ.
    // Must be above the part top.
    double retractZ = 2.0;

    // Depth past the bottom of a THROUGH hole so the point clears the surface.
    // A blind hole stops at the hole bottom instead.
    double throughOverTravel = 2.0;

    // Peck depth for G83, per peck. 0 means "use 1.5 x drill diameter".
    double peckDepth = 0.0;

    // Depth/diameter ratio past which peck drilling is used.
    double peckThresholdRatio = 3.0;

    bool useG54 = true;

    // Emit only the cycle and the positioning blocks, without the program header,
    // tool change, spindle commands or M30.
    //
    // A merged multi-tool program writes those once for the whole program; emitting
    // them here too would put a second T/M06 in the middle of the program, which on
    // a machine with a non-randomised tool changer re-selects a tool already in use.
    bool motionOnly = false;
};

struct DrillResult
{
    bool        ok = false;
    std::string error;

    // The G-code blocks, without the surrounding program header/footer.
    std::string code;

    DrillCycle  cycle = DrillCycle::G81;
    int         holeCount = 0;
    double      drillDepth = 0.0;      // Z reached, measured downward from top
    double      peckDepthUsed = 0.0;
    int         skippedTooSmall = 0;    // holes smaller than the tool could drill
    int         skippedNotVertical = 0;

    // Holes actually drilled, for the preview.
    AnnotatedToolpath path;
};

// Builds the drilling cycle for `holes` using `drill`.
//
// `partTopZ` is the surface the drill enters from; a hole whose top is above it is
// clamped to it so the retract plane stays valid.
DrillResult generateDrilling(const std::vector<HoleInfo>& holes,
                             const Tool&                  drill,
                             const DrillParams&           params,
                             double                       partTopZ);

} // namespace cam