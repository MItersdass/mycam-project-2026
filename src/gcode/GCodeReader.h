#pragma once

// Reads a G-code program back into a toolpath.
//
// The generated file is the thing that actually reaches the machine, so the meaningful
// question is not "did the toolpath solve correctly" but "does the file still describe that
// toolpath". This parses the program the way a control would - tracking modal state, absolute
// coordinates, tool changes and canned cycles - and produces the moves it contains.
//
// Only the dialect MyCAM writes is accepted: G00/G01/G02/G03 in absolute XY Z, G80/G81/G83
// cycles, G90/G17/G54/G43, T/M06/M03/M05/M08/M09/M30. Anything else is reported as an issue
// rather than guessed at, because a reader that silently ignores the codes it does not know
// would happily confirm a file the machine would reject.

#include <string>
#include <vector>

#include "model/Tool.h"

namespace cam {

// One move reconstructed from the file.
struct ReadMove
{
    int      line = 0;          // 1-based line number it came from
    Point3   pos;
    Motion   motion = Motion::Rapid;
    double   feed   = 0.0;      // modal F at the time of the move, 0 if unset
    int      tool   = -1;       // tool number active for this move
};

struct ReadIssue
{
    int         line = 0;
    std::string message;
};

struct GCodeReadResult
{
    bool                   ok = true;
    std::vector<ReadMove>  moves;
    std::vector<ReadIssue> issues;

    // What the header reported, for cross-checking against the modal state.
    int toolsChanged = 0;
    int cycleCount   = 0;
    bool sawProgramEnd = false;

    // Bounding box of every move.
    double minX = 0.0, maxX = 0.0;
    double minY = 0.0, maxY = 0.0;
    double minZ = 0.0, maxZ = 0.0;
};

// Parses `program` and returns the moves it describes.
GCodeReadResult readGCode(const std::string& program);

} // namespace cam