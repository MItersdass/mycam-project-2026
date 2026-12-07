#pragma once

// STEP file import for the 2.5D contour milling workflow.
//
// Converts a 3D solid into 2D contours lying in a horizontal plane:
//
//   STEP file -> STEPControl_Reader -> TopoDS_Shape
//             -> faces whose normal is +Z (the top surfaces)
//             -> outer wire of each face
//             -> discretised polyline
//             -> cam::Contour
//
// Only OpenCASCADE types are used internally; the public interface exposes
// plain cam data so the rest of the application stays OCCT-free.

#include <string>
#include <vector>

#include "model/Tool.h"

namespace cam {

// One contour extracted from the model.
struct ContourLoop
{
    Contour points;
    bool    isOuter = true;     // outer boundary (true) or a hole (false)
    double  area    = 0.0;      // absolute area in mm^2
};

// A cylindrical hole found in the solid.
//
// Drilling needs three facts that a 2D contour cannot supply: where the hole is,
// how big it is, and how deep. All three come straight from the cylinder face:
// its axis gives the position and the drilling direction, its radius gives the
// diameter, and its extent along Z gives the depth.
struct HoleInfo
{
    Point2 center{0.0, 0.0};   // axis position (XY)
    double diameter = 0.0;      // mm
    double topZ     = 0.0;      // highest point of the cylinder
    double bottomZ  = 0.0;      // lowest point of the cylinder

    // True when the cylinder spans the whole part thickness, i.e. it breaks
    // through. A through hole is drilled past the bottom so the tool clears it.
    bool through = false;

    // True when the axis is vertical (parallel to Z). Only such holes can be
    // drilled from above with a 3-axis setup.
    bool vertical = false;

    // Depth measured downward from the top of the cylinder.
    double depth() const { return topZ - bottomZ; }
};

struct StepImportResult
{
    bool                     ok = false;
    std::string              error;
    std::vector<ContourLoop> loops;      // all closed loops found on the plane
    std::vector<HoleInfo>    holes;      // vertical cylindrical holes, largest first
    double                   minZ = 0.0; // model bounding box
    double                   maxZ = 0.0;
    int                      faceCount = 0;   // faces in the whole solid
    int                      planeFaceCount = 0; // faces parallel to XY
};

class StepImporter
{
public:
    StepImporter();
    ~StepImporter();

    StepImporter(const StepImporter&) = delete;
    StepImporter& operator=(const StepImporter&) = delete;

    // Reads a STEP file and extracts every closed contour on the plane at
    // `zPlane` whose normal points +Z (i.e. the top surface of the part).
    //
    // zPlane : the Z height to cut at. The nearest planar face within
    //          `zTolerance` is used.
    // deflection : polyline approximation tolerance in mm (smaller = finer).
    StepImportResult import(const std::string& filePath,
                            double zPlane = 0.0,
                            double zTolerance = 0.1,
                            double deflection = 0.05);

    // The Z range of the loaded model; useful for suggesting a depth.
    void boundingZRange(double* minZ, double* maxZ) const;

private:
    struct Impl;
    Impl* m_impl = nullptr;
};

} // namespace cam