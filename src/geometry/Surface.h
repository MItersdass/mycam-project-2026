#pragma once

// Free-form surfaces and the toolpaths they need.
//
// Everything else in the project works on a 2.5D shape: a contour in XY and a depth in Z.
// That covers pockets, outlines, holes and the 3+2 tilt - but not the reason a five-axis
// machine exists: a curved face whose normal points somewhere other than straight up.
//
// A surface is represented as a height field over a rectangular (u, v) domain. That is
// enough for the kinds of face this project can actually reach from a STEP file today -
// a single face whose parameters run in two directions - and it keeps the sampling and
// the toolpath code free of OpenCASCADE: the geometry library is only needed at the
// moment a STEP file is read.
//
// Each sample carries the surface point, the unit normal there, and the local curvature.
// The normal is what makes the tool tilt; the curvature is what says how dense the toolpath
// has to be to stay within the scallop height the operator asked for.

#include <string>
#include <vector>

#include "model/Tool.h"

namespace cam {

// One point on the surface.
struct SurfaceSample
{
    Point3  pos;          // point on the surface
    Vector3 normal;       // unit normal, pointing away from the material
    double  kMin = 0.0;   // principal curvature, minimum (1/mm)
    double  kMax = 0.0;   // principal curvature, maximum (1/mm)
    double  u = 0.0;      // parameter along u (0..1)
    double  v = 0.0;      // parameter along v (0..1)
};

// A rectangular grid of samples over the surface's parameter domain.
struct SurfaceGrid
{
    int nu = 0;   // samples along u
    int nv = 0;   // samples along v

    std::vector<SurfaceSample> samples;   // row-major: index = iv * nu + iu

    bool empty() const { return nu <= 0 || nv <= 0 || samples.empty(); }

    const SurfaceSample& at(int iu, int iv) const
    {
        return samples[static_cast<std::size_t>(iv) * static_cast<std::size_t>(nu) +
                       static_cast<std::size_t>(iu)];
    }
};

// What is known about the surface as a whole.
struct SurfaceInfo
{
    bool   valid = false;
    double uMin = 0.0, uMax = 1.0;
    double vMin = 0.0, vMax = 1.0;

    double minZ = 0.0, maxZ = 0.0;
    double minX = 0.0, maxX = 0.0;
    double minY = 0.0, maxY = 0.0;

    // Largest principal curvature in the grid (1/mm). Zero means flat.
    double maxCurvature = 0.0;

    // Largest deviation of the normal from vertical, in degrees. 0 means "all flat, up".
    double maxTilt = 0.0;
};

} // namespace cam