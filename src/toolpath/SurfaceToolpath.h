#pragma once

// Toolpaths over a free-form surface.
//
// Two strategies, both of which take a SurfaceGrid and produce an AnnotatedToolpath:
//
//   Isoparametric - walk along the surface's own u lines, stepping in v. The simplest
//                   thing that works, and the right choice on a face whose parameter
//                   lines already run the way the cut should go.
//
//   Constant scallop - place each line so the height of the leftover ridge between two
//                    passes stays at a chosen limit. On a curved face the spacing cannot
//                    be constant in parameter space: it has to close up where the surface
//                    bends. This is what makes the finish even.
//
// The tool axis is the surface normal at each point, optionally tilted by a lead angle.
// On a flat face that is straight up and the path is an ordinary three-axis one - the
// normal stays what a three-axis machine assumes, so nothing about the existing output
// changes when a surface happens to be flat.

#include <string>
#include <vector>

#include "geometry/Surface.h"
#include "model/Tool.h"

namespace cam {

struct SurfacePathParams
{
    double feedRate   = 500.0;   // cutting feed
    double plungeFeed = 200.0;   // approach feed
    double safeZ      = 25.0;

    // Lead angle: tilt the tool this many degrees away from the surface normal, towards
    // the direction of travel. Zero keeps the axis on the normal. A few degrees of lead
    // is the usual advice for a ball nose cutter so the tool is not cutting with its very
    // tip, which leaves a poor finish.
    double leadAngle = 0.0;

    // Constant-scallop only: the height of the ridge left between two passes.
    double scallopHeight = 0.01;   // mm
};

struct SurfacePathResult
{
    bool        ok = false;
    std::string error;

    AnnotatedToolpath path;

    // The direction of the tool axis at each point, parallel to `path`.
    std::vector<Vector3> axes;

    int lineCount = 0;      // number of u lines (or scallop lines) generated
    double lineSpacing = 0.0;   // average spacing between lines, mm
};

// Walks the surface along u lines, stepping in v.
SurfacePathResult generateSurfacePathIsoparametric(const SurfaceGrid& surface,
                                                   const Tool& tool,
                                                   const SurfacePathParams& params);

// Places lines so the scallop between them stays at `params.scallopHeight`.
SurfacePathResult generateSurfacePathScallop(const SurfaceGrid& surface,
                                             const Tool& tool,
                                             const SurfacePathParams& params);

} // namespace cam