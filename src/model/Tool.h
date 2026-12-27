#pragma once

// Basic data model for machining parameters.
// Header-only and dependency-free so every module can include it.


#include <cmath>
#include <vector>

namespace cam {

// A 3D point (millimeters).
struct Point3
{
    double x = 0.0;
    double y = 0.0;
    double z = 0.0;
};

// A direction in space. Unit length when it comes from a surface normal; may be any
// length when it is a plain vector being added or scaled.
struct Vector3
{
    double x = 0.0;
    double y = 0.0;
    double z = 0.0;

    double length() const
    {
        return std::sqrt(x * x + y * y + z * z);
    }

    // The same direction with length 1. A zero vector is returned unchanged.
    Vector3 normalised() const
    {
        const double l = length();
        if (l < 1e-12)
            return Vector3{0.0, 0.0, 1.0};
        return Vector3{x / l, y / l, z / l};
    }
};


// A 2D point on the machining plane (XY), used for contour offsetting.
struct Point2
{
    double x = 0.0;
    double y = 0.0;
};

inline Point2 operator+(const Point2& a, const Point2& b) { return {a.x + b.x, a.y + b.y}; }
inline Point2 operator-(const Point2& a, const Point2& b) { return {a.x - b.x, a.y - b.y}; }
inline Point2 operator*(const Point2& a, double s)          { return {a.x * s, a.y * s}; }

inline double dot(const Point2& a, const Point2& b)   { return a.x * b.x + a.y * b.y; }
inline double cross(const Point2& a, const Point2& b) { return a.x * b.y - a.y * b.x; }
inline double length(const Point2& a)                 { return std::sqrt(dot(a, a)); }

// Unit vector of a, or {0,0} for a degenerate (zero-length) vector.
inline Point2 normalized(const Point2& a)
{
    const double len = length(a);
    return (len > 1e-12) ? Point2{a.x / len, a.y / len} : Point2{0.0, 0.0};
}

// A closed 2D contour on the machining plane.
//
// Convention: the polyline is treated as IMPLICITLY CLOSED, so the last point
// is not repeated at the start. The winding must be COUNTER-CLOCKWISE (CCW);
// modules that build contours are responsible for producing CCW input.
using Contour = std::vector<Point2>;

// A toolpath: an ordered list of 3D points that the tool must follow.
using Toolpath = std::vector<Point3>;

// Kind of motion that produced a toolpath point.
//
// The preview needs this to tell a cutting move from a rapid: a rapid between
// two contours is a straight line in G-code, but in a 2D top view it must not be
// drawn as if it cut across the part.
enum class Motion
{
    Rapid,    // G00: traverse, no material removed
    Plunge,   // G01 downward, at the plunge feed
    Cut       // G01 in XY at the cutting feed
};

// Shape of the move that REACHES a toolpath point.
//
// Linear is the default and covers almost everything. Arc is used when a run of
// points describes a circular arc accurately enough to be worth emitting as
// G02/G03: a 32-segment circle becomes a single line of G-code, the machine runs
// at constant feed, and the surface has no faceting.
//
// An arc is stored the way G-code stores it: the point's own `pos` is the arc
// END and `center` is the arc centre in X,Y. The tool travels from the PREVIOUS
// point to this one. `clockwise` selects G02 (true) or G03 (false).
struct ArcSpec
{
    Point2 center{0.0, 0.0};
    bool   clockwise = false;
};

// One toolpath point together with the motion that reaches it.
struct PathPoint
{
    Point3  pos;
    Motion  motion = Motion::Cut;
    bool    isArc  = false;   // when true, `arc` describes the move into `pos`
    ArcSpec arc;
};

// A toolpath with motion types, used by the preview.
using AnnotatedToolpath = std::vector<PathPoint>;

// Geometric tolerance (mm). Segments shorter than this are dropped.
constexpr double kEps = 1e-9;

// ---------------------------------------------------------------------------
// Contour helpers
// ---------------------------------------------------------------------------

// Twice the signed area of a closed polygon (>0 means counter-clockwise).
inline double signedArea2(const Contour& c)
{
    double area2 = 0.0;
    const std::size_t n = c.size();
    for (std::size_t i = 0; i < n; ++i)
    {
        const Point2& p = c[i];
        const Point2& q = c[(i + 1) % n];
        area2 += p.x * q.y - q.x * p.y;
    }
    return area2;
}

// Returns a copy of the contour with counter-clockwise winding.
// Reverses the point order when the input is clockwise.
inline Contour makeCounterClockwise(const Contour& c)
{
    if (signedArea2(c) < 0.0)
        return Contour(c.rbegin(), c.rend());
    return c;
}

// ---------------------------------------------------------------------------
// Point-in-polygon and segment tests
//
// Used by pocket milling to keep the tool centre out of holes.
// ---------------------------------------------------------------------------

// True when point p lies strictly inside the closed polygon.
// Uses the even-odd ray casting rule; points exactly on an edge are treated as
// outside (callers inflate their test polygons slightly if they care).
inline bool pointInPolygon(const Point2& p, const Contour& poly)
{
    const std::size_t n = poly.size();
    if (n < 3)
        return false;

    bool inside = false;
    for (std::size_t i = 0, j = n - 1; i < n; j = i++)
    {
        const Point2& a = poly[i];
        const Point2& b = poly[j];

        const bool straddles = ((a.y > p.y) != (b.y > p.y));
        if (!straddles)
            continue;

        // x coordinate of the edge at height p.y
        const double xCross = a.x + (p.y - a.y) * (b.x - a.x) / (b.y - a.y);
        if (p.x < xCross)
            inside = !inside;
    }
    return inside;
}

// True when the open segment a-b intersects the closed polygon's edges.
inline bool segmentHitsPolygon(const Point2& a, const Point2& b, const Contour& poly)
{
    const std::size_t n = poly.size();
    if (n < 3)
        return false;

    const Point2 r = b - a;

    for (std::size_t i = 0; i < n; ++i)
    {
        const Point2& c = poly[i];
        const Point2& d = poly[(i + 1) % n];
        const Point2 s = d - c;

        const double denom = cross(r, s);
        if (std::fabs(denom) < 1e-12)
            continue;   // parallel

        const double t = cross(c - a, s) / denom;   // along a-b
        const double u = cross(c - a, r) / denom;   // along c-d

        if (t > 1e-9 && t < 1.0 - 1e-9 && u > 1e-9 && u < 1.0 - 1e-9)
            return true;
    }
    return false;
}

// Removes consecutive duplicate points, including a duplicated closing point.
inline Contour removeDuplicates(const Contour& in)
{
    Contour out;
    out.reserve(in.size());
    for (const Point2& p : in)
    {
        if (out.empty() || length(p - out.back()) > kEps)
            out.push_back(p);
    }
    // Drop a closing point that repeats the first one.
    while (out.size() > 1 && length(out.front() - out.back()) <= kEps)
        out.pop_back();
    return out;
}

// ---------------------------------------------------------------------------
// Tool
// ---------------------------------------------------------------------------

// Flat end mill definition (most common for contour milling on a machining center).
struct Tool
{
    int    number       = 1;     // T number, e.g. T1
    double diameter     = 6.0;   // mm
    double fluteLength  = 20.0;  // mm (optional, for future collision checks)
    double cornerRadius = 0.0;   // mm, 0 = flat end mill

    double radius() const { return diameter * 0.5; }
};

// ---------------------------------------------------------------------------
// Machining parameters
// ---------------------------------------------------------------------------

// Cutting parameters used to build the toolpath and G-code.
struct MachiningParams
{
    double safeZ        = 5.0;   // mm, rapid/clearance plane above stock
    double cutDepth     = 2.0;   // mm, depth of cut per pass (Z step down)
    double stockTopZ    = 0.0;   // mm, Z of stock top surface
    double finalZ       = -5.0;  // mm, final bottom Z
    double feedRate     = 500.0; // mm/min, cutting feed (F)
    double plungeFeed   = 200.0; // mm/min, vertical plunge feed
    double spindleSpeed = 6000;  // rpm (S)
    bool   climbMilling = true;  // true = climb (conventional = false)

    // ---- 3+2 (indexed five-axis) ----
    //
    // Tool axis tilted by A (about X) and B (about Y), in degrees, fixed for the whole
    // operation. Zero is the normal three-axis behaviour.
    double tiltA = 0.0;
    double tiltB = 0.0;

    // Extra clearance added to safeZ when the tool retreats between passes.
    double retractClearance = 1.0; // mm

    // If > 0, the cutter is kept this far from the contour on top of the
    // tool radius (roughing allowance). Usually 0 for a finish pass.
    double radialAllowance = 0.0; // mm

    // ---- arc output ----

    // Emit G02/G03 for runs of points that lie on a circle within arcTolerance,
    // instead of one G01 per segment. Turns a discretised hole into one block.
    bool   useArcs      = true;
    double arcTolerance = 0.002; // mm, max deviation allowed by a fitted arc

    // ---- pocket entry strategy ----

    // true  : stay at depth between concentric loops, feeding straight across
    //         the (at most one step-over wide) gap. One plunge and one retract
    //         per Z level instead of two per loop.
    // false : retract to the clearance plane between every loop.
    //
    // Continuous is faster and is safe because adjacent loops are one step over
    // apart - never more than the tool diameter - so the cutter cannot be asked
    // to cross uncleared material wider than itself.
    bool continuousPocket = true;

};

// ---------------------------------------------------------------------------
// Z pass planning
// ---------------------------------------------------------------------------

// Plans the Z levels (from stockTopZ down to finalZ) using cutDepth steps.
//
// The final level always equals finalZ exactly. For example
// stockTopZ = 0, finalZ = -5, cutDepth = 2 gives {-2, -4, -5}: an uneven
// remainder is removed on the last pass instead of overshooting the bottom.
//
// Returns an empty vector when the depth range is invalid (cutDepth <= 0,
// or finalZ not below stockTopZ).
inline std::vector<double> planZLevels(const MachiningParams& mp)
{
    std::vector<double> levels;
    if (mp.cutDepth <= kEps || mp.finalZ >= mp.stockTopZ - kEps)
        return levels;

    const double total = mp.stockTopZ - mp.finalZ;
    const int    fullPasses = static_cast<int>(std::floor(total / mp.cutDepth + 1e-9));

    for (int i = 1; i <= fullPasses; ++i)
    {
        const double z = mp.stockTopZ - mp.cutDepth * i;
        if (z - mp.finalZ > kEps)          // skip a pass that would land on finalZ
            levels.push_back(z);
    }
    levels.push_back(mp.finalZ);           // last pass is always exact
    return levels;
}

} // namespace cam
