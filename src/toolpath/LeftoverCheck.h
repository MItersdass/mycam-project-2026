#pragma once

// Uncut-material detection.
//
// The question this answers: after running the generated toolpath, is any part of
// the pocket left un-machined? A pocket that misses a corner produces a scrap part
// that looks correct in a preview, so this check is what makes a program safe to
// send to a machine.
//
// Model
//   target  = the region the operator intends to remove
//             (pocket interior, or the contour band for outline milling,
//              minus every hole)
//   swept   = every point the cutter body passes through, i.e. the union of a
//             capsule of radius = tool radius around every cutting segment
//   leftover = target minus swept
//
// Only CUT moves sweep material. Rapids and plunges are excluded: a rapid between
// two loops crosses already-cleared space, and counting it would hide real misses.
//
// Everything is computed with Clipper2; without it the check reports that it is
// unavailable rather than guessing.

#include <string>
#include <vector>

#include "model/Tool.h"

namespace cam {

// Why a leftover region exists. The distinction matters: one is a property of the
// cutter, the other is a mistake in the path.
enum class LeftoverKind
{
    // The region is within one tool diameter of material the cutter did reach.
    // A pocket corner is the archetype: the cutter sits one radius in from both
    // walls, so the square corner beyond its disc cannot be touched by ANY path
    // with this tool. Reported for information; clearing it needs a smaller tool.
    RadiusLimited,

    // The region is further than one tool diameter from anything the path swept.
    // No amount of tool radius explains it - the path genuinely skipped an area.
    Missed
};

struct LeftoverRegion
{
    Contour      outline;   // closed CCW boundary of the uncut area
    double       area = 0.0; // square millimetres
    Point2       centroid{0.0, 0.0};
    LeftoverKind kind = LeftoverKind::RadiusLimited;
};

struct LeftoverReport
{
    bool   available = false;   // false when built without Clipper2
    bool   ok = false;          // false when the check could not run
    std::string error;

    double targetArea   = 0.0;  // area that should be removed
    double sweptArea    = 0.0;  // area actually covered by the cutter
    double leftoverArea = 0.0;  // target - swept (never negative)

    // Split of leftoverArea by cause.
    double radiusLimitedArea = 0.0;
    double missedArea        = 0.0;

    // Regions larger than the caller's threshold, largest first.
    std::vector<LeftoverRegion> regions;

    // Fraction of the target left uncut, 0..1.
    double leftoverFraction = 0.0;

    // True when nothing meaningful is left: leftoverFraction <= tolerance.
    bool clean = false;

    // True when every reported region is explained by the tool radius. This is the
    // condition that makes a program safe to run: nothing was missed, the cutter
    // simply cannot reach into a corner.
    bool onlyRadiusLimited = false;

    // Number of regions classified as Missed.
    int missedRegionCount = 0;
};

struct LeftoverOptions
{
    // Regions smaller than this are ignored: a few square micrometres of numerical
    // sliver is not a machining defect.
    double minRegionArea = 0.05;   // mm^2

    // Leftover fraction (0..1) below which the pocket counts as fully machined.
    double toleranceFraction = 0.001;   // 0.1 %
};

// Checks `annotated` against `target` for the given tool.
//
// `target` is the region that ought to be removed - typically the pocket interior
// with the holes already subtracted (see ContourToolpath::subtractIslands).
LeftoverReport findLeftover(const AnnotatedToolpath&  annotated,
                            const std::vector<Contour>& target,
                            const Tool&               tool,
                            const LeftoverOptions&    options = LeftoverOptions{});

// Convenience: builds the target from a pocket outline and its holes.
//
// Subtracts each hole inflated by the tool radius, because the cutter cannot reach
// within its own radius of a hole wall - that band is not a defect.
LeftoverReport findPocketLeftover(const AnnotatedToolpath&    annotated,
                                  const Contour&              pocket,
                                  const std::vector<Contour>& holes,
                                  const Tool&                 tool,
                                  const LeftoverOptions&      options = LeftoverOptions{});

} // namespace cam