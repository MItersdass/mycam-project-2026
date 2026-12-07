#include "toolpath/LeftoverCheck.h"

#include <algorithm>
#include <cmath>

#ifdef MYCAM_HAS_CLIPPER2
#include <clipper2/clipper.h>
#endif

namespace cam {

#ifdef MYCAM_HAS_CLIPPER2

namespace {

// Clipper2's PathsD overload takes a PRECISION (decimal digits), not a scale.
// 4 digits is 0.1 micrometre - far below machine accuracy and small enough to
// avoid the integer conversion overflowing.
constexpr int kPrecision = 4;

Clipper2Lib::PathD toClipper(const Contour& c)
{
    Clipper2Lib::PathD p;
    p.reserve(c.size());
    for (const Point2& pt : c)
        p.emplace_back(pt.x, pt.y);
    return p;
}

Contour fromClipper(const Clipper2Lib::PathD& p)
{
    Contour c;
    c.reserve(p.size());
    for (const Clipper2Lib::PointD& pt : p)
        c.push_back(Point2{pt.x, pt.y});

    c = removeDuplicates(c);
    return makeCounterClockwise(c);
}

double polygonArea(const Contour& c)
{
    return std::fabs(signedArea2(c)) * 0.5;
}

// Area of a set of Clipper2 paths, interpreting the winding correctly: outer
// boundaries contribute positively, holes negatively.
double pathsAreaSigned(const Clipper2Lib::PathsD& paths)
{
    double total = 0.0;
    for (const Clipper2Lib::PathD& p : paths)
    {
        // Clipper2 Area() returns a signed value: positive for CCW.
        total += Clipper2Lib::Area(p);
    }
    return total;
}

Point2 polygonCentroid(const Contour& c)
{
    double a = 0.0, cx = 0.0, cy = 0.0;
    for (std::size_t i = 0; i < c.size(); ++i)
    {
        const Point2& p = c[i];
        const Point2& q = c[(i + 1) % c.size()];
        const double cr = p.x * q.y - q.x * p.y;
        a  += cr;
        cx += (p.x + q.x) * cr;
        cy += (p.y + q.y) * cr;
    }
    if (std::fabs(a) < 1e-12)
        return c.empty() ? Point2{0, 0} : c.front();

    a *= 0.5;
    return Point2{cx / (6.0 * a), cy / (6.0 * a)};
}

} // namespace

// ---------------------------------------------------------------------------
LeftoverReport findLeftover(const AnnotatedToolpath&    annotated,
                            const std::vector<Contour>& target,
                            const Tool&                 tool,
                            const LeftoverOptions&      options)
{
    LeftoverReport rep;
    rep.available = true;

    if (tool.diameter <= 0.0)
    {
        rep.error = "tool diameter must be positive";
        return rep;
    }
    if (target.empty())
    {
        rep.error = "no target region given";
        return rep;
    }

    // ---- target region ----
    Clipper2Lib::PathsD targetPaths;
    for (const Contour& c : target)
    {
        const Contour clean = removeDuplicates(makeCounterClockwise(c));
        if (clean.size() >= 3)
            targetPaths.push_back(toClipper(clean));
    }

    if (targetPaths.empty())
    {
        rep.error = "target region is degenerate";
        return rep;
    }

    // Union first so overlapping pieces are not counted twice.
    targetPaths = Clipper2Lib::Union(targetPaths, Clipper2Lib::FillRule::NonZero,
                                     kPrecision);

    rep.targetArea = std::fabs(pathsAreaSigned(targetPaths));
    if (rep.targetArea < 1e-9)
    {
        rep.error = "target region has zero area";
        return rep;
    }

    // ---- swept region ----
    //
    // Each cutting SEGMENT sweeps a capsule: a rectangle of the segment's length
    // and the tool diameter, with a half-disc at each end. Clipper2 has no capsule
    // primitive, so the capsule is built as the union of
    //   - a rectangle along the segment, and
    //   - a disc at each endpoint.
    // The discs are polygonised with `arcSteps` segments.
    const double r = tool.radius() * 1.000001;   // tiny pad against rounding
    constexpr int kArcSteps = 16;                // 4.5 degrees per step

    auto disc = [&](const Point2& c) -> Clipper2Lib::PathD
    {
        Clipper2Lib::PathD p;
        p.reserve(static_cast<std::size_t>(kArcSteps));
        for (int i = 0; i < kArcSteps; ++i)
        {
            const double a = 2.0 * 3.14159265358979323846 * i / kArcSteps;
            p.emplace_back(c.x + r * std::cos(a), c.y + r * std::sin(a));
        }
        return p;
    };

    Clipper2Lib::PathsD sweptPieces;
    sweptPieces.reserve(annotated.size() * 2);

    std::size_t segmentCount = 0;

    for (std::size_t i = 1; i < annotated.size(); ++i)
    {
        // Only cutting moves remove material.
        if (annotated[i].motion != Motion::Cut)
            continue;

        const Point3& a = annotated[i - 1].pos;
        const Point3& b = annotated[i].pos;

        const Point2 pa{a.x, a.y};
        const Point2 pb{b.x, b.y};
        const double len = length(pb - pa);

        // A zero-length cut (a plunge that slipped through) contributes only its
        // disc; handled by the endpoint discs below.
        if (len > 1e-9)
        {
            const Point2 dir = (pb - pa) * (1.0 / len);
            const Point2 nrm{-dir.y, dir.x};

            const Point2 off = nrm * r;
            Clipper2Lib::PathD rect;
            rect.emplace_back(pa.x + off.x, pa.y + off.y);
            rect.emplace_back(pb.x + off.x, pb.y + off.y);
            rect.emplace_back(pb.x - off.x, pb.y - off.y);
            rect.emplace_back(pa.x - off.x, pa.y - off.y);
            sweptPieces.push_back(std::move(rect));

            sweptPieces.push_back(disc(pa));
            sweptPieces.push_back(disc(pb));
            ++segmentCount;
        }
    }

    if (sweptPieces.empty())
    {
        rep.error = "toolpath contains no cutting moves";
        rep.sweptArea = 0.0;
        rep.leftoverArea = rep.targetArea;
        rep.leftoverFraction = 1.0;
        rep.ok = true;
        rep.clean = false;
        return rep;
    }

    const Clipper2Lib::PathsD swept =
        Clipper2Lib::Union(sweptPieces, Clipper2Lib::FillRule::NonZero, kPrecision);

    rep.sweptArea = std::fabs(pathsAreaSigned(swept));

    // ---- leftover = target - swept ----
    const Clipper2Lib::PathsD diff =
        Clipper2Lib::Difference(targetPaths, swept, Clipper2Lib::FillRule::NonZero,
                                kPrecision);

    // Keep only the outer boundaries of each leftover island: Clipper2 returns an
    // island that contains a void as an outer loop plus hole loops. The AREA of the
    // region must account for the voids, which is why it is taken from Area()
    // rather than from summing the polygonised loops.
    for (const Clipper2Lib::PathD& p : diff)
    {
        const double signedArea = Clipper2Lib::Area(p);

        // Holes in the leftover are traversed clockwise by Clipper2, so they come
        // with a negative area. They are part of the region, not separate islands.
        if (signedArea <= 0.0)
            continue;

        Contour outline = fromClipper(p);
        const double area = polygonArea(outline);

        if (area < options.minRegionArea)
            continue;

        LeftoverRegion reg;
        reg.outline  = outline;
        reg.area     = area;
        reg.centroid = polygonCentroid(outline);
        rep.regions.push_back(reg);
    }

    // ---- classify each region: tool-radius artefact vs real miss ----
    //
    // A region is "radius limited" when it lies within one tool diameter of the
    // swept area. Every point of a pocket corner satisfies that: the cutter came
    // within a radius of it along both walls, so the corner is unreachable simply
    // because of the tool shape.
    //
    // Inflating the swept region by one diameter and keeping whatever of it still
    // intersects each leftover island is exactly that test, done once for all
    // regions instead of per point.
    if (!rep.regions.empty())
    {
        const Clipper2Lib::PathsD reachable = Clipper2Lib::InflatePaths(
            swept, tool.diameter, Clipper2Lib::JoinType::Round,
            Clipper2Lib::EndType::Polygon, 2.0, 4);

        for (LeftoverRegion& reg : rep.regions)
        {
            const Clipper2Lib::PathsD island{ toClipper(reg.outline) };
            const Clipper2Lib::PathsD overlap = Clipper2Lib::Intersect(
                island, reachable, Clipper2Lib::FillRule::NonZero, kPrecision);

            const double covered = std::fabs(pathsAreaSigned(overlap));

            // Nearly all of the island is within reach of a swept point -> the
            // tool simply could not get in. Anything less means part of the island
            // is beyond ANY influence of the path.
            reg.kind = (covered >= reg.area * 0.98)
                           ? LeftoverKind::RadiusLimited
                           : LeftoverKind::Missed;
        }
    }

    std::sort(rep.regions.begin(), rep.regions.end(),
              [](const LeftoverRegion& a, const LeftoverRegion& b)
              { return a.area > b.area; });

    rep.leftoverArea      = 0.0;
    rep.radiusLimitedArea = 0.0;
    rep.missedArea        = 0.0;
    rep.missedRegionCount = 0;

    for (const LeftoverRegion& reg : rep.regions)
    {
        rep.leftoverArea += reg.area;
        if (reg.kind == LeftoverKind::Missed)
        {
            rep.missedArea += reg.area;
            ++rep.missedRegionCount;
        }
        else
        {
            rep.radiusLimitedArea += reg.area;
        }
    }

    rep.leftoverArea     = std::min(rep.leftoverArea, rep.targetArea);
    rep.leftoverFraction = rep.leftoverArea / rep.targetArea;
    rep.clean            = (rep.leftoverFraction <= options.toleranceFraction);
    rep.onlyRadiusLimited = (rep.missedRegionCount == 0);
    rep.ok               = true;

    (void)segmentCount;
    return rep;
}

// ---------------------------------------------------------------------------
LeftoverReport findPocketLeftover(const AnnotatedToolpath&    annotated,
                                  const Contour&              pocket,
                                  const std::vector<Contour>& holes,
                                  const Tool&                 tool,
                                  const LeftoverOptions&      options)
{
    LeftoverReport rep;

    if (tool.diameter <= 0.0)
    {
        rep.available = true;
        rep.error = "tool diameter must be positive";
        return rep;
    }

    Clipper2Lib::PathsD holePaths;

    // The cutter cannot reach within its own radius of a hole wall, nor within its
    // radius of the pocket wall. Inflating both by the tool radius makes those
    // unreachable bands part of the "not expected to be cut" area instead of being
    // reported as leftover.
    const double r = tool.radius() * 1.0001;

    for (const Contour& h : holes)
    {
        const Contour clean = removeDuplicates(makeCounterClockwise(h));
        if (clean.size() < 3)
            continue;

        Clipper2Lib::PathsD grown =
            Clipper2Lib::InflatePaths({ toClipper(clean) }, r,
                                      Clipper2Lib::JoinType::Round,
                                      Clipper2Lib::EndType::Polygon,
                                      2.0, 3);
        for (const auto& p : grown)
            holePaths.push_back(p);
    }

    // Inflate the holes and shrink the pocket, then difference.
    Clipper2Lib::PathsD pocketPaths = Clipper2Lib::InflatePaths(
        { toClipper(removeDuplicates(makeCounterClockwise(pocket))) }, -r,
        Clipper2Lib::JoinType::Miter, Clipper2Lib::EndType::Polygon, 2.0, 3);

    if (pocketPaths.empty())
    {
        rep.available = true;
        rep.error = "tool does not fit inside the pocket";
        return rep;
    }

    Clipper2Lib::PathsD target = pocketPaths;
    if (!holePaths.empty())
    {
        target = Clipper2Lib::Difference(pocketPaths, holePaths,
                                         Clipper2Lib::FillRule::NonZero, kPrecision);
    }

    // `target` is now a set of paths whose WINDING encodes material and voids:
    // outer boundaries counter-clockwise, hole boundaries clockwise. Converting
    // them to Contour would normalise every loop to CCW and lose that distinction,
    // so targetArea would count the voids as material. Measure the area straight
    // from Clipper2, where Area() is signed.
    rep.targetArea = std::fabs(pathsAreaSigned(target));
    if (rep.targetArea < 1e-9)
    {
        rep.available = true;
        rep.error = "target region has zero area";
        return rep;
    }

    // ---- swept region: same construction as findLeftover ----
    const double rr = tool.radius() * 1.000001;
    constexpr int kArcSteps = 16;

    auto disc = [&](const Point2& c) -> Clipper2Lib::PathD
    {
        Clipper2Lib::PathD p;
        p.reserve(static_cast<std::size_t>(kArcSteps));
        for (int i = 0; i < kArcSteps; ++i)
        {
            const double a = 2.0 * 3.14159265358979323846 * i / kArcSteps;
            p.emplace_back(c.x + rr * std::cos(a), c.y + rr * std::sin(a));
        }
        return p;
    };

    Clipper2Lib::PathsD sweptPieces;
    sweptPieces.reserve(annotated.size() * 2);

    for (std::size_t i = 1; i < annotated.size(); ++i)
    {
        if (annotated[i].motion != Motion::Cut)
            continue;

        const Point2 pa{annotated[i - 1].pos.x, annotated[i - 1].pos.y};
        const Point2 pb{annotated[i].pos.x,     annotated[i].pos.y};
        const double len = length(pb - pa);
        if (len <= 1e-9)
            continue;

        const Point2 dir = (pb - pa) * (1.0 / len);
        const Point2 nrm{-dir.y, dir.x};
        const Point2 off = nrm * rr;

        Clipper2Lib::PathD rect;
        rect.emplace_back(pa.x + off.x, pa.y + off.y);
        rect.emplace_back(pb.x + off.x, pb.y + off.y);
        rect.emplace_back(pb.x - off.x, pb.y - off.y);
        rect.emplace_back(pa.x - off.x, pa.y - off.y);
        sweptPieces.push_back(std::move(rect));

        sweptPieces.push_back(disc(pa));
        sweptPieces.push_back(disc(pb));
    }

    if (sweptPieces.empty())
    {
        rep.available     = true;
        rep.ok            = true;
        rep.sweptArea     = 0.0;
        rep.leftoverArea  = rep.targetArea;
        rep.leftoverFraction = 1.0;
        rep.clean         = false;
        return rep;
    }

    const Clipper2Lib::PathsD swept =
        Clipper2Lib::Union(sweptPieces, Clipper2Lib::FillRule::NonZero, kPrecision);
    rep.sweptArea = std::fabs(pathsAreaSigned(swept));

    // ---- leftover = target - swept ----
    const Clipper2Lib::PathsD diff =
        Clipper2Lib::Difference(target, swept, Clipper2Lib::FillRule::NonZero,
                                kPrecision);

    for (const Clipper2Lib::PathD& p : diff)
    {
        // Only outer boundaries of leftover islands are reported; voids inside them
        // come back clockwise with a negative Area().
        if (Clipper2Lib::Area(p) <= 0.0)
            continue;

        Contour outline = fromClipper(p);
        const double area = polygonArea(outline);
        if (area < options.minRegionArea)
            continue;

        LeftoverRegion reg;
        reg.outline  = outline;
        reg.area     = area;
        reg.centroid = polygonCentroid(outline);
        rep.regions.push_back(reg);
    }

    // ---- classify: tool-radius artefact vs real miss ----
    //
    // Same test as in findLeftover: a region within one tool diameter of the swept
    // area is explained by the cutter's shape (a pocket corner), anything beyond
    // that was genuinely skipped by the path.
    if (!rep.regions.empty())
    {
        const Clipper2Lib::PathsD reachable = Clipper2Lib::InflatePaths(
            swept, tool.diameter, Clipper2Lib::JoinType::Round,
            Clipper2Lib::EndType::Polygon, 2.0, 4);

        for (LeftoverRegion& reg2 : rep.regions)
        {
            const Clipper2Lib::PathsD island{ toClipper(reg2.outline) };
            const Clipper2Lib::PathsD overlap = Clipper2Lib::Intersect(
                island, reachable, Clipper2Lib::FillRule::NonZero, kPrecision);

            const double covered = std::fabs(pathsAreaSigned(overlap));

            reg2.kind = (covered >= reg2.area * 0.98)
                            ? LeftoverKind::RadiusLimited
                            : LeftoverKind::Missed;
        }
    }

    std::sort(rep.regions.begin(), rep.regions.end(),
              [](const LeftoverRegion& a, const LeftoverRegion& b)
              { return a.area > b.area; });

    rep.leftoverArea      = 0.0;
    rep.radiusLimitedArea = 0.0;
    rep.missedArea        = 0.0;
    rep.missedRegionCount = 0;

    for (const LeftoverRegion& reg3 : rep.regions)
    {
        rep.leftoverArea += reg3.area;
        if (reg3.kind == LeftoverKind::Missed)
        {
            rep.missedArea += reg3.area;
            ++rep.missedRegionCount;
        }
        else
        {
            rep.radiusLimitedArea += reg3.area;
        }
    }

    rep.leftoverArea     = std::min(rep.leftoverArea, rep.targetArea);
    rep.leftoverFraction = rep.targetArea > 0.0
                               ? rep.leftoverArea / rep.targetArea
                               : 0.0;
    rep.clean             = (rep.leftoverFraction <= options.toleranceFraction);
    rep.onlyRadiusLimited = (rep.missedRegionCount == 0);
    rep.ok                = true;
    rep.available         = true;
    return rep;
}

#else  // !MYCAM_HAS_CLIPPER2

LeftoverReport findLeftover(const AnnotatedToolpath&,
                            const std::vector<Contour>&,
                            const Tool&,
                            const LeftoverOptions&)
{
    LeftoverReport rep;
    rep.available = false;
    rep.error = "leftover checking requires Clipper2 (rebuild with "
                "-DMYCAM_ENABLE_CLIPPER2=ON)";
    return rep;
}

LeftoverReport findPocketLeftover(const AnnotatedToolpath&,
                                  const Contour&,
                                  const std::vector<Contour>&,
                                  const Tool&,
                                  const LeftoverOptions&)
{
    LeftoverReport rep;
    rep.available = false;
    rep.error = "leftover checking requires Clipper2";
    return rep;
}

#endif // MYCAM_HAS_CLIPPER2

} // namespace cam