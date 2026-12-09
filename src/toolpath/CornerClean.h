#pragma once

// Corner cleaning (rest machining) for pockets.
//
// A pocket cut with a Ø6 cutter leaves a fixed amount of material in every inside
// corner: the cutter's centre stops one radius from both walls, so the square corner
// beyond its disc is unreachable no matter how the loops are ordered. On a 100x60 pocket
// that is roughly 6 % of the area, and every bit of it is a corner.
//
// The fix is the one a machinist makes: come back with a smaller cutter and follow the
// corner. This module produces that pass.
//
// Input is the leftover geometry from the roughing pass (see LeftoverCheck); output is a
// toolpath that traces the boundary of each leftover region, inset by the small tool's
// radius so the cutter's edge grazes the wall.
//
// The pass deliberately does NOT try to clear wide leftover areas - that would need full
// re-pathing. It targets the thin corner slivers that a radius-limited roughing pass
// always leaves, which is what "clean the corners" means in practice.

#include <string>
#include <vector>

#include "model/Tool.h"
#include "toolpath/LeftoverCheck.h"

namespace cam {

struct CornerCleanParams
{
    // Radius of the small tool, taken from Tool::radius().
    // Kept as a parameter so the implied depth can be validated before running.

    double cutDepth = 1.0;    // mm per pass; the leftover is only in the corners, so light

    // Step over for any secondary loops around a wide sliver. Fraction of the small
    // tool's diameter.
    double stepOverRatio = 0.5;

    // Safety clearance, same meaning as elsewhere.
    double safeZ = 20.0;
};

struct CornerCleanResult
{
    bool        ok = false;
    std::string error;

    AnnotatedToolpath path;

    int    regionsCleaned = 0;
    int    loops = 0;
    double longestLoop = 0.0;   // mm, for reporting
};

// Builds a corner-cleaning pass for `leftover` using `tool`.
//
// Only regions classified as RadiusLimited are cleaned: a region marked Missed means the
// roughing path skipped an area outright, and tracing a thin corner loop around it would
// just skim its edge. Those need re-machining, not corner work, so they are reported and
// left alone.
CornerCleanResult generateCornerClean(const LeftoverReport&  leftover,
                                      const Tool&            tool,
                                      const MachiningParams& params,
                                      const CornerCleanParams& clean);

} // namespace cam