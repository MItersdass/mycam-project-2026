#pragma once

// Recognising circular runs in a polyline and converting them back to arcs.
//
// Why this exists
//   STEP files describe holes as exact circles, but StepImporter discretises
//   every edge to get a polyline. Writing those 16..64 segments back out as G01
//   produces long programs and forces the machine to stop/start at every
//   vertex. Detecting "these N consecutive points lie on one circle" lets the
//   writer emit a single G02/G03 instead.
//
// The check is deliberately conservative: a run only becomes an arc when every
// intermediate point is within `tolerance` of the fitted circle AND the sweep is
// monotonic, so a wrong fit can never change the machined shape by more than the
// tolerance.

#include <vector>

#include "model/Tool.h"

namespace cam {

struct ArcFitOptions
{
    // Maximum allowed deviation of any point from the fitted circle.
    double tolerance = 0.002;

    // Fewest consecutive points that may qualify. A quarter circle discretised
    // to 16 segments per turn has 5 points, so 4 is a safe floor.
    int minPoints = 4;

    // Longest arc to emit in one block, in degrees. Fanuc handles a full circle
    // (start == end) badly, so a full turn is split into two 180-degree moves.
    double maxSweepDegrees = 180.0;
};

// One detected arc: the polyline indices it spans, plus the fitted circle.
struct ArcSpan
{
    std::size_t begin = 0;              // index of the arc START point
    std::size_t end   = 0;              // index of the arc END point
    Point2      center{0.0, 0.0};
    double      radius = 0.0;
    bool        clockwise = false;      // in the traversal direction
    double      sweepDegrees = 0.0;     // total signed travel, 0..360
};

// Finds maximal circular runs in `points` (all assumed to share one Z plane).
//
// Points are first projected to 2D. A run is grown greedily: start from a
// candidate circle through points i, i+1, i+2, extend while the next point lies
// on that circle within tolerance and the direction of travel is consistent, and
// only accept the run once it covers at least minPoints points and at least a
// few degrees of sweep.
std::vector<ArcSpan> findArcs(const std::vector<Point3>& points,
                              const ArcFitOptions&       options);

// Circle through three 2D points. Returns false when they are collinear or
// coincident (no unique circle).
bool circleThrough3(const Point2& a, const Point2& b, const Point2& c,
                    Point2* center, double* radius);

} // namespace cam