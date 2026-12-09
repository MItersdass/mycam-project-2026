#pragma once

// Toolpath playback.
//
// Without a machine, playback is the only way to see what the program does: which
// move touches the part, whether a rapid dives through material, and where each
// tool change happens. A static preview shows the whole path at once, which hides
// ordering mistakes - the path can look correct as a picture and still cut the wrong
// way round.
//
// The model here is deliberately simple and driveable from a timer:
//   - a cursor (index into the annotated path, fractional for smooth motion)
//   - per-STEP advancing, scaled by a speed factor
//   - the tool position at the cursor
//
// It does NOT simulate material removal. A true removal simulation needs a Z-buffer
// or voxel grid; what this answers is "where is the tool, in what order", which is
// where the dangerous mistakes live.

#include <string>
#include <vector>

#include "model/Tool.h"

namespace cam {

struct PlaybackState
{
    // Position along the path, in points. 0 = start, size-1 = end.
    double cursor = 0.0;

    bool playing = false;

    // Playback rate multiplier applied to the advance per tick.
    double speed = 1.0;

    // Moves advanced per second at speed 1.0.
    //
    // Lowered from 20 so the default playback is readable. A pocket path is hundreds of
    // short moves, and at twenty per second the whole simulation finished before the eye
    // could follow which loop was being cut. The multipliers are relative to this, so a
    // user who wants the old pace selects 5×.
    double movesPerSecond = 6.0;
};

struct ToolPosition
{
    double x = 0.0;
    double y = 0.0;
    double z = 0.0;

    // Motion type of the move that REACHED this position.
    Motion motion = Motion::Rapid;

    // Index of the point at or before the cursor.
    std::size_t index = 0;

    // For an interpolated position, how far between index and index+1 (0..1).
    double fraction = 0.0;
};

class Playback
{
public:
    Playback() = default;

    // Attaches a path. Resets the cursor to the start.
    void setPath(const AnnotatedToolpath& path);

    const AnnotatedToolpath& path() const { return m_path; }
    bool empty() const { return m_path.empty(); }

    // ---- driving ----
    void play()   { m_state.playing = true; }
    void pause()  { m_state.playing = false; }
    void toggle();

    // Returns to the start and stops.
    void reset();

    // Jumps to a fraction (0..1) of the path, for a scrubbing slider.
    void seekFraction(double f);

    // Advances by `dtSeconds` of wall time. Returns true when the cursor moved.
    bool advance(double dtSeconds);

    // True once the cursor has reached the end.
    bool finished() const;

    double progressFraction() const;

    // Current tool position, interpolated between points.
    ToolPosition toolPosition() const;

    // The moves already traversed, clipped at the cursor. Used to paint the part of
    // the path that has "already happened".
    AnnotatedToolpath traversed() const;

    PlaybackState&       state()       { return m_state; }
    const PlaybackState& state() const { return m_state; }

private:
    AnnotatedToolpath m_path;
    PlaybackState     m_state;
};

} // namespace cam