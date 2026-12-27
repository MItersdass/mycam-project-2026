#pragma once

// Reads the free-form surfaces out of a STEP file.
//
// StepImporter takes the flat cross-section: it finds the plane-parallel faces and the
// cylindrical holes and turns them into 2D contours. That is everything a 2.5D job needs
// and nothing a five-axis job needs.
//
// This is the other half: it walks the same solid looking for faces that are neither flat
// nor vertical cylinders, evaluates their normals and curvature, and returns a grid of
// samples over each. The grid is the input to the surface toolpath generators.
//
// Like StepImporter this file needs OpenCASCADE to compile: it is built into the
// application and not into the test project, which is why the grid type lives in
// Surface.h where the tests can use it without OCCT.

#include <string>
#include <vector>

#include "geometry/Surface.h"

namespace cam {

struct SurfaceImportResult
{
    bool                     ok = false;
    std::string              error;

    // One grid per free-form face, in the order the faces appear in the solid.
    std::vector<SurfaceGrid> grids;
    std::vector<SurfaceInfo> infos;
};

class StepSurfaceImporter
{
public:
    StepSurfaceImporter();
    ~StepSurfaceImporter();

    // Reads `filePath` and samples every free-form face.
    //
    // `uCount` and `vCount` are the number of samples along each surface parameter; the
    // default gives roughly a point every 2 mm on a typical 80 mm face. `minSize` skips
    // faces smaller than this (in mm) - a fillet the size of a few hundredths is not
    // something the toolpath can usefully follow.
    SurfaceImportResult import(const std::string& filePath,
                               int uCount = 41,
                               int vCount = 41,
                               double minSize = 1.0);

private:
    struct Impl;
    Impl* m_impl = nullptr;
};

} // namespace cam