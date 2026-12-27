#pragma once

// G-code output for Fanuc-compatible machining centres.
//
// Only linear moves (G00/G01) are emitted: the toolpath is already a polyline,
// so no arc interpolation (G02/G03) is required. This keeps the post-processor
// portable across Fanuc / Mitsubishi / HNC controllers, which all handle G01
// identically.

#include <string>
#include <vector>

#include "model/Tool.h"

namespace cam {

// Post-processor settings.
// How much of a program to emit.
//
// A merged multi-tool program needs each operation's MOTION only: the tool change,
// spindle start, work offset and program delimiters are written once for the whole
// program. Cutting those lines out of a complete program afterwards is fragile -
// the header carries an O number, comments, G21/G90/G40 G49, T/M06, S/M03 and a
// G91 G28 Z0 footer, and missing any one of them leaves duplicate or stray lines in
// the middle of the program. Emitting the body directly is the reliable way.
enum class GCodeScope
{
    FullProgram,   // delimiters, header, tool change, footer, M30
    MotionOnly     // rapids, feeds and the final retract; nothing else
};

// How a machine is told to index to a tilted orientation (3+2).
//
// The three controls express the same idea in completely different words, and getting the
// words wrong is a syntax error at best and a crash at worst:
//
//   Fanuc   G68.2 P1 Q.. X.. Y.. Z.. I.. J.. K..  then  G53.1
//   Siemens CYCLE800(...)  or  TRAORI
//   Haas    G268 / G254 (Haas has no G68.2)
//
// Off means: a three-axis program, which is what every program was before five-axis
// support existed. Nothing is emitted.
enum class FiveAxisPost
{
    Off = 0,      // no rotary axes in the output
    Fanuc = 1,    // G68.2 tilted work plane, G53.1 tool axis
    Siemens = 2   // CYCLE800
};

struct GCodeOptions
{
    int  programNumber   = 1000;   // program number (O)
    bool useG54          = true;   // emit G54 work offset
    bool useG21          = true;   // G21 metric (true) or G20 inch (false)
    bool useG90          = true;   // absolute coordinates
    bool useG43          = true;   // emit G43 H<n> tool length compensation
    bool emitLineNumbers = true;   // emit N10 / N20 sequence numbers
    int  lineNumberStep  = 10;     // sequence number increment
    bool emitComments    = true;   // emit ( ... ) comments
    GCodeScope scope     = GCodeScope::FullProgram;

    // ---- five-axis (3+2) ----
    //
    // Which rotary axes the machine has, and how it is told to go there.
    // The angles themselves come from the operation; these fields only say how to express
    // them. With all angles zero nothing changes: the program is a plain three-axis one.
    FiveAxisPost fiveAxis = FiveAxisPost::Off;
    int  rotaryAxisA = 0;        // machine A axis index, used in comment and check
    int  rotaryAxisB = 0;
};

class GCodeWriter
{
public:
    GCodeWriter() = default;

    // Builds a complete program for the given toolpath.
    //
    // The generated program has the shape:
    //   O1000 / header / G90 G54 G21
    //   T1 M06 / S6000 M03
    //   G43 H1 Z<safeZ>
    //   G00 X.. Y.. Z..   per pass: position, plunge, loop, retract
    //   M05 / ...
    //   G00 Z<safeZ> / M30
    std::string build(const Toolpath&        path,
                      const Tool&            tool,
                      const MachiningParams& params,
                      const GCodeOptions&    options = GCodeOptions()) const;

    // Preferred overload: the motion type of every point is authoritative, so a
    // traverse between two contours is emitted as G00 instead of being guessed
    // from the geometry (a move at constant Z between contours looks exactly
    // like a cutting move to the geometric heuristic).
    std::string build(const AnnotatedToolpath& path,
                      const Tool&              tool,
                      const MachiningParams&   params,
                      const GCodeOptions&      options = GCodeOptions()) const;

private:
    // Emits only the motion of `path` (GCodeScope::MotionOnly). Used when this
    // operation is one block of a larger multi-tool program.
    std::string buildMotionOnly(const AnnotatedToolpath& path,
                                const MachiningParams&   params,
                                const GCodeOptions&      options) const;

    // Appends one block, adding the line number prefix when enabled.
    //
    // NOTE: this cannot be called "emit": Qt defines `emit` as an empty macro
    // in qobjectdefs.h, which would strip the name and break this declaration.
    void appendBlock(std::string& out, int& lineNo, const GCodeOptions& opts,
                     const std::string& block) const;

    // Formats a coordinate value with 3 decimals and no trailing zeros.
    static std::string coord(double v);
};

} // namespace cam
