#pragma once

// Per-operation settings used by the editable operation list.
//
// Program.h::Operation already carries everything buildProgram() needs. What it does not
// carry is anything the UI has to remember between edits: it is a value struct that the
// caller assembles from the controls each time. This type is the UI's copy - one entry per
// row of the list - so that switching between rows does not lose what was typed on the
// previous one.

#include <string>
#include <vector>

#include "gcode/Program.h"
#include "model/Tool.h"

namespace cam {

// One row of the operation list.
struct OperationItem
{
    OperationType type = OperationType::Pocket;

    // ---- tool ----
    int    toolNumber = 1;
    double diameter   = 6.0;

    // ---- speeds ----
    double spindleSpeed = 6000.0;
    double feedRate     = 500.0;
    double plungeFeed   = 200.0;

    // ---- depth ----
    double safeZ     = 26.0;
    double stockTopZ = 0.0;
    double finalZ    = 0.0;
    double cutDepth  = 2.0;

    // ---- pocket / contour ----
    //
    // The outline for this operation when a process plan produced one; empty means the
    // part outline is used, as before.
    std::vector<Contour> loops;

    double stepOverPercent = 70.0;
    bool   climbMilling    = true;
    bool   useArcs         = true;
    bool   continuousPocket = true;
    bool   avoidHoles      = false;

    // ---- drill ----
    // ---- 3+2 tilt ----
    //
    // Fixed tool-axis rotation, in degrees, for this row. Zero = the tool stays vertical.
    double tiltA = 0.0;
    double tiltB = 0.0;

    double retractZ          = 2.0;
    double throughOverTravel = 2.0;

    // Short description for the list row, e.g. "挖腔 Ø6.00 (T1)".
    std::string summary() const;

    // Converts to the structure buildProgram() expects.
    Operation toOperation() const;
};

// A sensible default for a newly added operation of the given type.
OperationItem makeDefaultOperation(OperationType type);

} // namespace cam
