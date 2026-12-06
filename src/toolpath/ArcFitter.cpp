#include "toolpath/ArcFitter.h"

#include <algorithm>
#include <cmath>

namespace cam {

namespace {

constexpr double kPi = 3.14159265358979323846;

double toDegrees(double radians) { return radians * 180.0 / kPi; }

// Normalises an angle to [0, 2pi).
double wrapTwoPi(double a)
{
    while (a < 0.0)             a += 2.0 * kPi;
    while (a >= 2.0 * kPi)      a -= 2.0 * kPi;
    return a;
}

// Signed angle from vector u to vector v in (-pi, pi].
double signedAngle(const Point2& u, const Point2& v)
{
    return std::atan2(cross(u, v), dot(u, v));
}

} // namespace

bool circleThrough3(const Point2& a, const Point2& b, const Point2& c,
                    Point2* center, double* radius)
{
    const double d = 2.0 * (a.x * (b.y - c.y) + b.x * (c.y - a.y) + c.x * (a.y - b.y));
    if (std::fabs(d) < 1e-12)
        return false;   // collinear

    const double a2 = a.x * a.x + a.y * a.y;
    const double b2 = b.x * b.x + b.y * b.y;
    const double c2 = c.x * c.x + c.y * c.y;

    const double ux = (a2 * (b.y - c.y) + b2 * (c.y - a.y) + c2 * (a.y - b.y)) / d;
    const double uy = (a2 * (c.x - b.x) + b2 * (a.x - c.x) + c2 * (b.x - a.x)) / d;

    *center = Point2{ux, uy};
    *radius = length(Point2{a.x - ux, a.y - uy});
    return *radius > 1e-9;
}

std::vector<ArcSpan> findArcs(const std::vector<Point3>& points,
                              const ArcFitOptions&       options)
{
    std::vector<ArcSpan> arcs;

    const std::size_t n = points.size();
    if (n < static_cast<std::size_t>(options.minPoints))
        return arcs;

    const double tol = std::max(options.tolerance, 1e-9);

    // A run must cover a meaningful sweep. A nearly straight stretch of points
    // fits a huge circle to within any tolerance, and accepting it would turn a
    // straight edge into a bogus G02/G03.
    constexpr double kMinSweepDeg = 8.0;

    // Chord-to-point spacing sanity: for a genuine arc the segment length is
    // roughly delta * radius, so a run whose segments are long compared with the
    // radius is a polygon (rectangle corners), not an arc.
    constexpr double kMaxChordToRadius = 1.2;   // a hexagon-ish limit

    // Polygon-offset jitter is proportional to the radius, so the radial test
    // window is widened to this fraction of it (see the extension loop below).
    constexpr double kRelativeTolerance = 0.002;   // 0.2 % of the radius

    std::size_t i = 0;
    while (i + 2 < n)
    {
        Point2 center;
        double radius = 0.0;
        const Point2 p0{points[i].x,     points[i].y};
        const Point2 p1{points[i + 1].x, points[i + 1].y};
        const Point2 p2{points[i + 2].x, points[i + 2].y};

        // Reject collinear triples: circleThrough3 already refuses an exactly
        // straight line, but nearly-collinear points give a numerically
        // meaningless huge radius, so bound the radius relative to the geometry.
        const double chord = std::max(length(p1 - p0), length(p2 - p1));
        if (chord < 1e-9)
        {
            ++i;
            continue;
        }

        if (!circleThrough3(p0, p1, p2, &center, &radius) ||
            radius < chord * 0.3 ||                  // can't be sharper than a 3-point arc
            radius > chord * 1.0e4)                  // effectively a straight line
        {
            ++i;
            continue;
        }

        // Every point of a real arc is roughly equally spaced, so the chord must
        // be a small fraction of the radius.
        if (chord / radius > kMaxChordToRadius)
        {
            ++i;
            continue;
        }

        // Direction of travel on the first segment decides the arc sense.
        const double firstTurn = signedAngle(p1 - p0, p2 - p1);
        if (std::fabs(firstTurn) < 1e-9)
        {
            ++i;
            continue;
        }
        const bool clockwise = firstTurn < 0.0;

        // Extend while points stay on the circle.
        //
        // The tolerance has to absorb the numeric jitter that a polygon offset
        // leaves behind. Offsetting a discretised circle with Clipper2 moves each
        // vertex along its own miter direction, so the resulting radii differ by
        // a few micrometres even for a perfect input circle: on a 32-segment
        // circle of radius 13 the spread reaches ~0.007 mm. A fixed 0.002 mm
        // window therefore chops the run into unrelated fragments.
        //
        // The effective window is the larger of the requested tolerance and a
        // small fraction of the radius. The fraction is small enough that a real
        // polygon (whose corners deviate by percent-level amounts) is still
        // rejected by the chord/radius gate above.
        const double effectiveTol = std::max(tol, radius * kRelativeTolerance);

        std::size_t j = i + 2;
        while (j + 1 < n)
        {
            const Point2 q{points[j + 1].x, points[j + 1].y};

            // Radial deviation test: the only geometric requirement. Direction
            // consistency is enforced later by the sweep accumulation, which
            // rejects a run whose angles do not advance monotonically.
            if (std::fabs(length(q - center) - radius) > effectiveTol)
                break;

            ++j;
        }

        // Total sweep over the accepted run.
        const Point2 start{points[i].x, points[i].y};

        const double a0 = std::atan2(start.y - center.y, start.x - center.x);
        double acc = 0.0;
        double prevAngle = a0;
        double maxBacktrack = 0.0;
        for (std::size_t k = i + 1; k <= j; ++k)
        {
            const Point2 pk{points[k].x, points[k].y};
            const double ak = std::atan2(pk.y - center.y, pk.x - center.x);

            // Wrap the step into (-pi, pi]. Points are adjacent samples of a
            // discretised curve, so consecutive samples are much less than a
            // half-turn apart; anything larger is the atan2 branch cut.
            double step = std::atan2(std::sin(ak - prevAngle), std::cos(ak - prevAngle));

            // A step in the opposite sense to the arc is a backtrack, i.e. the
            // run is not a single monotonic sweep.
            const double forward = clockwise ? -step : step;
            if (forward < -1e-9)
                maxBacktrack = std::max(maxBacktrack, -forward);

            acc += step;
            prevAngle = ak;
        }
        const double sweep = std::fabs(toDegrees(acc));

        const std::size_t count = j - i + 1;
        const bool monotonic = (maxBacktrack < 1e-6);
        if (count >= static_cast<std::size_t>(options.minPoints) &&
            sweep >= kMinSweepDeg &&
            monotonic)
        {
            // Fanuc (and every other control) cannot express an arc of 180 degrees
            // or more in a single G02/G03 block: from start and end alone, plus the
            // centre, the sense of travel is ambiguous past a half turn, and a
            // full turn has start == end, which is not a valid arc at all.
            //
            // So a long sweep is split into chunks of at most maxSweepDegrees by
            // cutting the accepted run into consecutive sub-runs. Each chunk keeps
            // the same centre; only the endpoints change.
            const double maxSweep = std::clamp(options.maxSweepDegrees, 1.0, 179.9);

            std::size_t chunkStart = i;
            double chunkSweep = 0.0;
            double prevAngle2 = a0;

            for (std::size_t k = i + 1; k <= j; ++k)
            {
                const Point2 pk{points[k].x, points[k].y};
                const double ak = std::atan2(pk.y - center.y, pk.x - center.x);
                const double step = std::atan2(std::sin(ak - prevAngle2),
                                               std::cos(ak - prevAngle2));
                chunkSweep += std::fabs(toDegrees(step));
                prevAngle2 = ak;

                const bool lastPoint = (k == j);
                if (chunkSweep >= maxSweep || lastPoint)
                {
                    // A trailing sliver smaller than kMinSweepDeg is folded into
                    // the previous chunk instead of being emitted on its own.
                    if (chunkSweep >= kMinSweepDeg ||
                        arcs.empty() ||
                        arcs.back().end != chunkStart)
                    {
                        ArcSpan part;
                        part.begin        = chunkStart;
                        part.end          = k;
                        part.center       = center;
                        part.radius       = radius;
                        part.clockwise    = clockwise;
                        part.sweepDegrees = chunkSweep;
                        arcs.push_back(part);
                    }

                    chunkStart = k;
                    chunkSweep = 0.0;
                }
            }

            i = j;   // continue after the accepted run
        }
        else
        {
            ++i;
        }
    }

    return arcs;
}

} // namespace cam