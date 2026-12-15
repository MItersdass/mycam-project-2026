#pragma once

// Compares a program read back from disk against the toolpath it was generated from.
//
// "The exported file matches the preview" is the claim a machine operator is really making
// when they hand a program to a control, and until now nothing checked it: the file is a
// text artefact and the preview is a drawing, and a writer bug, a rounding problem or a
// hand edit in Notepad could separate the two without either looking wrong on its own.
//
// Both sides are reduced to the sequence of points a tool travels through, then matched
// point by point. A difference in length, a point out of place, or a move that changed
// between rapid and feed is reported with the program line it belongs to.

#include <string>
#include <vector>

#include "gcode/GCodeReader.h"
#include "model/Tool.h"

namespace cam {

struct RunoffMismatch
{
    int         index = 0;        // the point's position in the sequence
    int         line  = 0;        // program line, when known
    std::string what;             // what differs
    Point3      expected;
    Point3      actual;
};

struct RunoffReport
{
    bool ok = true;

    std::size_t expectedPoints = 0;
    std::size_t actualPoints   = 0;

    // Largest distance between corresponding points.
    double worstDeviation = 0.0;

    // Moves whose motion type changed (rapid vs feed).
    int motionMismatches = 0;

    std::vector<RunoffMismatch> mismatches;
    std::string summary;
};

// Compares the toolpath the program was built from with what the reader reconstructs.
//
// `tolerance` is the distance a corresponding point may differ by; it should cover the
// rounding the writer applies to coordinates (two decimals).
RunoffReport compareRunoff(const AnnotatedToolpath& expected,
                           const GCodeReadResult&   actual,
                           double                   tolerance);

} // namespace cam