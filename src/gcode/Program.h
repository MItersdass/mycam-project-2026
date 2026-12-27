#pragma once

// Multi-operation programs.
//
// A real part is not made with one tool. The reference part needs a Ø3.5 drill for
// its four holes and a Ø6 end mill to clear the pocket; emitting those as two
// separate programs forces the operator to load one, run it, load the other, and
// keep the tool changes straight by hand.
//
// This module turns an ordered list of operations into ONE program:
//
//   T1 M06 -> drill cycle -> M05
//   T2 M06 -> pocket path -> M05 -> M30
//
// The same Tool number may appear more than once, in which case the second block
// reuses the tool already in the spindle and no M06 is emitted. Repeating a change
// to the tool that is already loaded is a common source of crashes on machines
// whose tool changer is not randomised.
//
// Ordering rule: drill BEFORE milling. A hole drilled into an already-cleared
// pocket has nothing to start in, and a milling pass after drilling can run
// straight through the open holes instead of orbiting them.

#include <string>
#include <vector>

#include "geometry/StepImporter.h"
#include "model/Tool.h"
#include "toolpath/Drilling.h"
#include "gcode/GCodeWriter.h"
    #include "gcode/GCodeWriter.h"

namespace cam {

enum class OperationType
{
    Drill,       // fixed cycle over the model's holes
    Pocket,      // concentric clearing
    Contour,     // follow the outline
    CornerClean  // small cutter following the corners a pocket could not reach
};

const char* operationTypeName(OperationType t);

// Everything one operation needs. Only the fields matching its type are read.
struct Operation
{
    OperationType type = OperationType::Pocket;

    Tool tool;                        // number + diameter

    // ---- common ----
    double spindleSpeed = 8000.0;
    double feedRate     = 800.0;
    double plungeFeed   = 300.0;
    double safeZ        = 25.0;
    double stockTopZ    = 0.0;
    double finalZ       = -5.0;

    // ---- pocket / contour ----
    //
    // The outline for THIS operation. Empty means "use the part outline" - the behaviour
    // every program had before features existed. A planned operation for one pocket carries
    // the pocket's own outline, so a program can machine several pockets each with its
    // own shape instead of the whole part boundary over and over.
    std::vector<Contour> loops;

    double cutDepth        = 2.0;
    double stepOverRatio   = 0.7;
    double radialAllowance = 0.0;
    bool   climbMilling    = true;
    bool   useArcs         = true;
    bool   continuousPocket = true;
    bool   avoidHoles      = false;

    // ---- drill ----
    double retractZ          = 2.0;
    double throughOverTravel = 2.0;
    double peckDepth         = 0.0;

    // ---- 3+2 (indexed five-axis) orientation ----
    //
    // The tool axis is tilted by A (around X) and B (around Y) and then FIXED for the whole
    // operation. This is "3+2" - the machine indexes to an angle and then does an ordinary
    // three-axis job - as opposed to true simultaneous five-axis, where the axis changes
    // continuously through the cut.
    //
    // Zero means the tool stays vertical, which is exactly what a three-axis machine does,
    // so a program built from an operation with both angles zero is unchanged.
    double tiltA = 0.0;   // degrees, rotation about X
    double tiltB = 0.0;   // degrees, rotation about Y

    // True when the operation needs the rotary axes.
    bool indexed() const { return tiltA != 0.0 || tiltB != 0.0; }

    // Human-readable label for the UI, e.g. "钻孔 Ø3.5 (T1)".
    std::string label() const;
};

struct ProgramOptions
{
    bool useG54     = true;
    int  programNo  = 1000;

    // Five-axis output style. Off = three-axis (default).
    FiveAxisPost fiveAxis = FiveAxisPost::Off;

    // Rotary axes actually present on the machine. Used to reject a tilt the machine
    // cannot reach: a program with a 45 degree tilt sent to a three-axis machine runs as
    // if the tilt did not exist, and the part is wrong rather than the program failing.
    bool hasAxisA = false;
    bool hasAxisB = false;
    bool hasAxisC = false;
};

struct ProgramResult
{
    bool        ok = false;
    std::string error;

    std::string code;          // the complete program
    int         lineCount = 0;

    // Per-operation outcome, for reporting which one failed.
    struct Step
    {
        int         index = 0;
        std::string label;
        bool        ok = false;
        std::string error;

        // True when the operation had nothing to do and was left out of the program - a
        // drill pass on a model with no holes, for example. Counts as success (the
        // program is still valid) but is reported separately, so the summary does not
        // suggest the drill actually ran.
        bool        skipped = false;
        std::string skipReason;
    };
    std::vector<Step> steps;

    // The combined path for the preview, in program order.
    AnnotatedToolpath preview;

    // Line number in `code` of the block that performs each preview move, so the G-code
    // pane can follow the simulation. Same length as `preview`; a negative value means the
    // point has no matching block (a rapid the writer folded into a previous line).
    //
    // Recorded while the program is assembled rather than reconstructed afterwards: the
    // writer formats coordinates with its own rounding, and matching them back by value
    // would silently drift on a near-equal coordinate.
    std::vector<int> previewLine;
};

// Builds the complete program.
//
// `holes` and `contour`/`holeLoops` describe the part; each operation picks what it
// needs. A failure in any operation aborts the whole program rather than emitting
// half of it, because half a program is worse than none: the operator may not notice
// that the second tool never ran.
ProgramResult buildProgram(const std::vector<Operation>& operations,
                           const std::vector<HoleInfo>&   holes,
                           const Contour&                 contour,
                           const std::vector<Contour>&    holeLoops,
                           const ProgramOptions&          options);

} // namespace cam
