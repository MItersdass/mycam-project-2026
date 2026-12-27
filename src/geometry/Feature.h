#pragma once

// Machining features: the shapes in a solid that a machinist would name.
//
// A STEP file is a bag of faces. A machinist does not see faces - they see "a pocket, a
// boss, four holes, a chamfer". The difference is the whole of automated process planning:
// which operation, which tool and which strategy all follow from the feature, not from
// the face.
//
// What this module recognises is the set a 2.5D/3+2 shop actually meets:
//
//   Hole          - a vertical (or tilted) cylindrical bore, through or blind
//   Pocket        - a flat-bottomed recessed region
//   Boss          - a raised flat-topped region
//   Slot          - a long pocket whose length is many times its width
//   Face          - a flat face that is neither recessed nor raised (top face / datum)
//   Chamfer       - a narrow sloped face on an edge
//   FreeForm      - a curved face; the surface toolpaths work on these
//
// The classification is deliberately conservative: a shape this code cannot name with
// confidence is left as a face rather than guessed at, because a wrong feature leads to a
// wrong operation and the mistake only shows up on the machine.

#include <string>
#include <vector>

#include "model/Tool.h"

namespace cam {

enum class FeatureType
{
    Hole,        // cylindrical bore
    Pocket,      // recessed, flat bottom
    Boss,        // raised, flat top
    Slot,        // long narrow pocket
    Face,        // plain flat face (top / datum)
    Chamfer,     // narrow slope on an edge
    FreeForm     // curved; handled by the surface toolpaths
};

// One recognised feature.
struct Feature
{
    FeatureType type = FeatureType::Face;

    // Bounding box of the feature.
    double minX = 0.0, maxX = 0.0;
    double minY = 0.0, maxY = 0.0;
    double minZ = 0.0, maxZ = 0.0;

    // For a hole.
    double diameter = 0.0;
    bool   through  = false;

    // For a pocket / boss / slot: the depth below the top face.
    double depth = 0.0;

    // For a slot: length and width.
    double length = 0.0;
    double width  = 0.0;

    // The planar outline for a pocket / boss (empty for the others).
    Contour outline;

    // How many faces went into this feature.
    int faceCount = 0;

    // Position tolerance: features closer than this belong together.
    double tolerance = 0.0;

    // Human-readable name, for the UI and for the operation list.
    std::string label() const;
};

// Everything found in one solid.
struct FeatureSet
{
    std::vector<Feature> features;

    double minX = 0.0, maxX = 0.0;
    double minY = 0.0, maxY = 0.0;
    double minZ = 0.0, maxZ = 0.0;

    // Short summary for the status bar: "2 pockets, 4 holes, 1 boss".
    std::string summary() const;
};

const char* featureTypeName(FeatureType t);

// Tolerance used to decide "these faces belong to the same feature".
constexpr double kFeatureTol = 0.05;

} // namespace cam