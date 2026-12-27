#pragma once

// Turns the faces of a solid into named machining features.
//
// This is the step between "here is a bag of faces" and "here is what to machine". It is
// rule-based rather than trained: every decision is an explicit geometric test, so the
// answer can be explained and the code can be read. That is the right shape for a tool
// that has to be trusted with a real part - a misidentified pocket is a wrong toolpath,
// and a rule that says why is easier to fix than a weight that says nothing.
//
// How a feature is decided
//
//   holes     cylindrical faces whose axis is (within tolerance) vertical; grouped by
//             centre and diameter so a bore made of two half-cylinders is one hole
//   pockets   flat faces below the top face, grouped by height
//   bosses    flat faces above the top face, grouped by height
//   slots     pockets whose bounding box is much longer than it is wide
//   faces     flat faces at the top: the datum
//   chamfers  narrow faces whose normal is between horizontal and vertical
//   free-form faces left over: cones, spheres, tori, BSplines
//
// The tests need OpenCASCADE; the result type does not, so the feature list can be used
// (and tested) without linking the geometry library.

#include <string>
#include <vector>

#include "geometry/Feature.h"

namespace cam {

class FeatureRecognizer
{
public:
    FeatureRecognizer();
    ~FeatureRecognizer();

    // Reads the STEP file and recognises the features.
    //
    // `tolerance` is the flatness / axis test tolerance, in millimetres.
    FeatureSet recognise(const std::string& filePath, double tolerance = 0.05);

private:
    struct Impl;
    Impl* m_impl = nullptr;
};

} // namespace cam