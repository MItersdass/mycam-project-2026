#include "toolpath/ContourToolpath.h"
#include "toolpath/ArcFitter.h"

#include <algorithm>
#include <cmath>
#include <cstdio>
#include <cstring>

#ifdef MYCAM_HAS_CLIPPER2
#include <clipper2/clipper.h>
#endif

namespace cam {
namespace {

// 计算顶点的 2D 法向量（指向轮廓外侧，假设轮廓为 CCW）。
// 对相邻两条边的法向量取平均后归一化；角度过大时按斜接（miter）处理，
// 并限制斜接长度，避免尖角处产生极长的偏移点。
Point2 outwardNormal(const Point2& prev, const Point2& cur, const Point2& next)
{
    const Point2 d1 = normalized(cur - prev);
    const Point2 d2 = normalized(next - cur);

    // 边的左法向量（CCW 多边形的外侧在右，这里统一取右法向的外侧方向）
    auto edgeRightNormal = [](const Point2& d) { return Point2{d.y, -d.x}; };

    const Point2 n1 = edgeRightNormal(d1);
    const Point2 n2 = edgeRightNormal(d2);

    Point2 n = normalized(n1 + n2);
    if (length(n) < 0.5)
    {
        // 180 度回折边，退化情况，直接使用前一条边的法向
        n = n1;
    }

    // 斜接长度补偿：1/cos(theta/2)
    const double cosHalf = std::max(dot(n, n1), 0.2); // 限制在 ~78 度以内
    const double miter   = 1.0 / cosHalf;
    return n * miter;
}

void appendPoint(Toolpath& path, double x, double y, double z)
{
    path.push_back(Point3{x, y, z});
}

} // namespace

// ---------------------------------------------------------------------------
// 轮廓偏置
// ---------------------------------------------------------------------------

#ifdef MYCAM_HAS_CLIPPER2

namespace {

// Converts cam geometry to Clipper2 and back.
//
// Clipper2's PathsD overload takes a "precision" argument: the number of decimal
// digits preserved when it converts to 64-bit integers internally. 4 digits is
// 0.1 micrometre, well beyond machine accuracy, and avoids the integer overflow
// that a huge scale would cause.

Clipper2Lib::PathD toClipper(const Contour& c)
{
    Clipper2Lib::PathD path;
    path.reserve(c.size());
    for (const Point2& p : c)
        path.emplace_back(p.x, p.y);
    return path;
}

// Converts a Clipper2 path to a cam contour WITHOUT touching its winding.
//
// Boolean results use winding to distinguish material from holes: outer loops
// come back counter-clockwise (positive area), holes clockwise (negative area).
// Callers that need to know which is which must look at signedArea2().
Contour fromClipperKeepWinding(const Clipper2Lib::PathD& path)
{
    Contour c;
    c.reserve(path.size());
    for (const Clipper2Lib::PointD& p : path)
        c.push_back(Point2{p.x, p.y});

    return removeDuplicates(c);
}

Contour fromClipper(const Clipper2Lib::PathD& path)
{
    return makeCounterClockwise(fromClipperKeepWinding(path));
}

// Largest-first ordering, used everywhere pieces are returned.
void sortByAreaDesc(std::vector<Contour>& pieces)
{
    std::stable_sort(pieces.begin(), pieces.end(),
                     [](const Contour& a, const Contour& b)
                     { return std::fabs(signedArea2(a)) > std::fabs(signedArea2(b)); });
}

} // namespace

std::vector<Contour> ContourToolpath::offsetContourMulti(const Contour& contour,
                                                         double         distance)
{
    std::vector<Contour> result;

    const Contour clean = removeDuplicates(makeCounterClockwise(contour));
    if (clean.size() < 3 || std::fabs(distance) < 1e-9)
    {
        if (!clean.empty())
            result.push_back(clean);
        return result;
    }

    const Clipper2Lib::PathsD in{ toClipper(clean) };

    // JoinType::Miter keeps sharp corners sharp, matching what a real cutter
    // does; EndType::Polygon closes the loop.
    //
    // A Round join was tried for INWARD offsets to sweep the corner triangle a
    // square loop leaves, and it did not change the leftover at all: Clipper2 only
    // rounds CONVEX corners, and an inward offset turns every corner of a convex
    // pocket into a concave one. Sweeping those triangles needs a corner-wrapping
    // move along the toolpath, which is a different feature.
    //
    // Precision is the number of DECIMAL DIGITS kept by the integer conversion,
    // not a scale factor: 4 gives 0.1 micrometre resolution.
    const Clipper2Lib::PathsD offset =
        Clipper2Lib::InflatePaths(in, distance,
                                  Clipper2Lib::JoinType::Miter,
                                  Clipper2Lib::EndType::Polygon,
                                  2.0,   // miter limit
                                  4);    // precision: 4 decimal digits

    for (const Clipper2Lib::PathD& p : offset)
    {
        Contour piece = fromClipper(p);
        if (piece.size() >= 3 && std::fabs(signedArea2(piece)) > 1e-6)
            result.push_back(piece);
    }

    sortByAreaDesc(result);
    return result;
}

std::vector<Contour> ContourToolpath::subtractIslands(const Contour&              contour,
                                                      const std::vector<Contour>& islands)
{
    std::vector<Contour> result;

    const Contour subject = removeDuplicates(makeCounterClockwise(contour));
    if (subject.size() < 3)
        return result;

    Clipper2Lib::PathsD subj{ toClipper(subject) };

    Clipper2Lib::PathsD clip;
    for (const Contour& isl : islands)
    {
        const Contour clean = removeDuplicates(makeCounterClockwise(isl));
        if (clean.size() >= 3)
            clip.push_back(toClipper(clean));
    }

    if (clip.empty())
    {
        result.push_back(subject);
        return result;
    }

    const Clipper2Lib::PathsD diff =
        Clipper2Lib::Difference(subj, clip, Clipper2Lib::FillRule::NonZero);

    // Only the OUTER boundaries are material to be cut.
    //
    // Difference() returns a surviving region as its outer boundary (wound
    // counter-clockwise) plus one inner boundary per hole (wound clockwise). Taking the
    // absolute area treated both as toolpath, so the cutter was told to trace around the
    // inside of every island - which on a pocket with four holes produced four extra
    // circles through empty air, and made the leftover report claim 100 % of the pocket
    // was uncut.
    //
    // A point inside a hole is not a place to cut: it is empty.
    for (const Clipper2Lib::PathD& p : diff)
    {
        // Keep the winding: fromClipper() normalises every loop to CCW, which would
        // erase the very distinction this loop is testing for.
        Contour piece = fromClipperKeepWinding(p);

        if (piece.size() >= 3 && signedArea2(piece) > 1e-6)
            result.push_back(piece);
    }

    // Order the fragments so the cutter visits them in the shortest hop order.
    //
    // A single offset loop cut by four holes arrives as four fragments whose
    // order from Clipper2 is arbitrary. Emitting them in that order makes the
    // transition between two fragments cross the part, which shows up in the
    // preview as a diagonal line and in G-code as a full-width cut at depth.
    //
    // Greedy nearest-neighbour from the first fragment: cheap, deterministic,
    // and good enough because the fragments of one loop are seconds apart at
    // worst.
    std::vector<Contour> ordered;
    ordered.reserve(result.size());

    if (!result.empty())
    {
        ordered.push_back(result.front());
        result.erase(result.begin());

        while (!result.empty())
        {
            const Point2& tail = ordered.back().back();

            std::size_t best = 0;
            double bestDist = 1e18;

            for (std::size_t i = 0; i < result.size(); ++i)
            {
                // Distance from where the cutter is to either end of the candidate.
                const double dHead = length(result[i].front() - tail);
                const double dTail = length(result[i].back()  - tail);
                const double d = std::min(dHead, dTail);
                if (d < bestDist)
                {
                    bestDist = d;
                    best = i;
                }
            }

            // Enter the chosen fragment from whichever end is closer.
            Contour chosen = result[best];
            if (length(chosen.back() - tail) < length(chosen.front() - tail))
                std::reverse(chosen.begin(), chosen.end());

            ordered.push_back(chosen);
            result.erase(result.begin() + static_cast<std::ptrdiff_t>(best));
        }
    }

    return ordered;
}

bool ContourToolpath::hasClipper2()
{
    return true;
}

// Legacy single-contour offset backed by Clipper2: keeps the largest piece.
Contour ContourToolpath::offsetContour(const Contour& contour, double distance)
{
    const std::vector<Contour> pieces = offsetContourMulti(contour, distance);
    return pieces.empty() ? Contour{} : pieces.front();
}

#else  // !MYCAM_HAS_CLIPPER2

namespace {

// 计算顶点的 2D 法向量（指向轮廓外侧，假设轮廓为 CCW）。
Point2 outwardNormalFallback(const Point2& prev, const Point2& cur, const Point2& next)
{
    const Point2 d1 = normalized(cur - prev);
    const Point2 d2 = normalized(next - cur);

    auto edgeRightNormal = [](const Point2& d) { return Point2{d.y, -d.x}; };

    const Point2 n1 = edgeRightNormal(d1);
    const Point2 n2 = edgeRightNormal(d2);

    Point2 n = normalized(n1 + n2);
    if (length(n) < 0.5)
        n = n1;

    const double cosHalf = std::max(dot(n, n1), 0.2);
    const double miter   = 1.0 / cosHalf;
    return n * miter;
}

} // namespace

std::vector<Contour> ContourToolpath::offsetContourMulti(const Contour& contour,
                                                         double         distance)
{
    const Contour c = removeDuplicates(contour);
    if (c.size() < 3)
        return {};

    const std::size_t n = c.size();
    Contour out;
    out.reserve(n);

    for (std::size_t i = 0; i < n; ++i)
    {
        const Point2& prev = c[(i + n - 1) % n];
        const Point2& cur  = c[i];
        const Point2& next = c[(i + 1) % n];

        const Point2 nrm = outwardNormalFallback(prev, cur, next);
        out.push_back(cur + nrm * distance);
    }

    const double area = signedArea2(out);
    if (std::fabs(area) < 1e-6 || area * signedArea2(c) <= 0.0)
        return {};

    return { out };
}

std::vector<Contour> ContourToolpath::subtractIslands(const Contour&              contour,
                                                      const std::vector<Contour>& islands)
{
    // Coarse fallback: drop the whole contour when it touches an island.
    for (const Contour& isl : islands)
    {
        for (const Point2& p : contour)
        {
            if (pointInPolygon(p, isl))
                return {};
        }
        for (std::size_t i = 0; i < contour.size(); ++i)
        {
            if (segmentHitsPolygon(contour[i], contour[(i + 1) % contour.size()], isl))
                return {};
        }
    }
    return { contour };
}

bool ContourToolpath::hasClipper2()
{
    return false;
}

Contour ContourToolpath::offsetContour(const Contour& contour, double distance)
{
    const std::vector<Contour> pieces = offsetContourMulti(contour, distance);
    return pieces.empty() ? Contour{} : pieces.front();
}

#endif // MYCAM_HAS_CLIPPER2

namespace {

// 判断两条线段 a1-a2 与 b1-b2 是否真正相交（不含共享端点的相邻边）
bool segmentsIntersect(const Point2& a1, const Point2& a2,
                       const Point2& b1, const Point2& b2)
{
    const Point2 r = a2 - a1;
    const Point2 s = b2 - b1;
    const double denom = cross(r, s);
    if (std::fabs(denom) < 1e-12)
        return false;                       // 平行或共线，忽略

    const double t = cross(b1 - a1, s) / denom;
    const double u = cross(b1 - a1, r) / denom;

    const double tol = 1e-9;
    return (t > tol && t < 1.0 - tol && u > tol && u < 1.0 - tol);
}

} // namespace

bool ContourToolpath::offsetIsSimple(const Contour& contour)
{
    const Contour c = removeDuplicates(contour);
    const std::size_t n = c.size();
    if (n < 3)
        return false;

    for (std::size_t i = 0; i < n; ++i)
    {
        const Point2& a1 = c[i];
        const Point2& a2 = c[(i + 1) % n];

        for (std::size_t j = i + 1; j < n; ++j)
        {
            // 相邻边共享端点，跳过自身与相邻的那条
            if (j == i)
                continue;
            if (j == (i + 1) % n || i == (j + 1) % n)
                continue;

            const Point2& b1 = c[j];
            const Point2& b2 = c[(j + 1) % n];

            if (segmentsIntersect(a1, a2, b1, b2))
                return false;
        }
    }
    return true;
}

bool ContourToolpath::isUsable(const Contour& c)
{
    if (c.size() < 3)
        return false;

    for (const Point2& p : c)
    {
        if (!std::isfinite(p.x) || !std::isfinite(p.y))
            return false;
    }
    return std::fabs(signedArea2(c)) > 1e-9;
}

// ---------------------------------------------------------------------------
// 刀路生成
// ---------------------------------------------------------------------------
ToolpathResult ContourToolpath::generate(const Contour&         contour,
                                         const Tool&            tool,
                                         const MachiningParams& params,
                                         TrimSide               side) const
{
    ToolpathResult result;

    // ---- 输入校验 ----
    const Contour clean = removeDuplicates(makeCounterClockwise(contour));
    if (!isUsable(clean))
    {
        std::snprintf(result.error, sizeof(result.error),
                      "contour is degenerate (need >=3 distinct points)");
        return result;
    }

    if (tool.diameter <= 0.0)
    {
        std::snprintf(result.error, sizeof(result.error), "tool diameter must be > 0");
        return result;
    }

    const std::vector<double> levels = planZLevels(params);
    if (levels.empty())
    {
        std::snprintf(result.error, sizeof(result.error),
                      "invalid Z range (cutDepth=%.3f, stockTopZ=%.3f, finalZ=%.3f)",
                      params.cutDepth, params.stockTopZ, params.finalZ);
        return result;
    }

    // ---- 刀具半径 + 余量 ----
    const double offsetDist = tool.radius() + params.radialAllowance;

    // The cutter CENTRE always sits one radius inside the contour, whether the
    // contour is the part outline or a hole:
    //
    //   outer boundary  - material is inside, so the centre runs just inside
    //   hole boundary   - material is outside, so the centre runs just inside too,
    //                     i.e. inside the VOID. Orbit outside and the cutter widens
    //                     the hole by two radii.
    //
    // The two cases differ only in which side of the path the material lies on,
    // which is what TrimSide controls - not in the direction of the offset.
    //
    // A negative offset collapses as soon as the cutter is wider than the contour,
    // which is the check that refuses to cut a Ø3.5 hole with a Ø6 end mill.
    const double signedOffset = -offsetDist;
    (void)side;

    const Contour centerPath = offsetContour(clean, signedOffset);
    if (centerPath.empty())
    {
        std::snprintf(result.error, sizeof(result.error),
                      "tool diameter %.2f does not fit in this contour", tool.diameter);
        return result;
    }

    // ---- 生成逐层刀路 ----
    // 安全高度必须高于毛坯顶面，否则刀具会在材料内部做快速移动。
    // 如果用户把 safeZ 设得低于 stockTopZ（例如顶面 10、安全高度 5），
    // 抬刀点仍然要高于材料，取两者较大值再加退刀余量。
    const double rapidZ = std::max(params.safeZ, params.stockTopZ) + params.retractClearance;
    const Point2 start  = centerPath.front();
    const std::size_t m = centerPath.size();

    // 每层 5 个点：定位起点上方 → 下刀 → 走轮廓（含闭合回起点）→ 抬刀
    // 首层的「定位起点上方」由前一层抬刀覆盖，因此总点数为 5 * 层数 + 0。
    result.points.reserve(levels.size() * (m + 3));
    result.annotated.reserve(levels.size() * (m + 3));

    auto add = [&result](double x, double y, double z, Motion motion)
    {
        result.points.push_back(Point3{x, y, z});
        result.annotated.push_back(PathPoint{Point3{x, y, z}, motion});
    };

    // Same as add(), but marks the move into this point as an arc so the G-code
    // writer can emit G02/G03 instead of a run of G01 blocks.
    auto addArc = [&result](double x, double y, double z, Motion motion,
                            const Point2& center, bool clockwise)
    {
        result.points.push_back(Point3{x, y, z});

        PathPoint p;
        p.pos       = Point3{x, y, z};
        p.motion    = motion;
        p.isArc     = true;
        p.arc.center    = center;
        p.arc.clockwise = clockwise;
        result.annotated.push_back(p);
    };

    bool firstPass = true;

    // Recognise circular runs once per layer: the same contour geometry repeats
    // on every Z level, so the fit only has to be done a single time.
    std::vector<ArcSpan> arcs;
    if (params.useArcs && m >= 4)
    {
        // Fit directly on the 2D centre path; the fit is independent of Z.
        std::vector<Point3> flat;
        flat.reserve(m + 1);
        for (const Point2& p : centerPath)
            flat.push_back(Point3{p.x, p.y, 0.0});
        flat.push_back(Point3{start.x, start.y, 0.0});   // closing point

        ArcFitOptions opts;
        opts.tolerance = std::max(params.arcTolerance, 1e-6);
        arcs = findArcs(flat, opts);
    }

    // Maps an index to the arc span that STARTS at it, if any.
    // findArcs() returns spans over the closed polyline (indices 0..m), where
    // index m is the closing point equal to index 0.
    auto arcStartingAt = [&arcs](std::size_t idx) -> const ArcSpan*
    {
        for (const ArcSpan& s : arcs)
        {
            if (s.begin == idx)
                return &s;
        }
        return nullptr;
    };

    // Point on the closed centre path for index k in [0, m].
    auto pointAt = [&centerPath, &start, m](std::size_t k) -> Point2
    {
        return (k < m) ? centerPath[k] : start;
    };

    for (double z : levels)
    {
        // 1) 快速移动到起点上方（首层需要；后续层已在起点上方）
        if (firstPass)
        {
            add(start.x, start.y, rapidZ, Motion::Rapid);
            firstPass = false;
        }

        // 2) 下刀到当前层
        add(start.x, start.y, z, Motion::Plunge);

        // 3) 走一圈：遇到圆弧 span 就整段输出成一条 G02/G03，其余点逐段输出。
        //
        // Walking by span start (rather than checking every index for "is this
        // the last point of an arc") handles the common cases directly:
        //   - one span covering the whole loop (a circular hole -> two half arcs)
        //   - several spans separated by straight edges
        //   - the loop starting or ending in the middle of a straight edge
        std::size_t k = 0;
        while (k < m)
        {
            if (const ArcSpan* s = arcStartingAt(k))
            {
                const std::size_t endIdx = s->end;
                const Point2 endPt = pointAt(endIdx);
                addArc(endPt.x, endPt.y, z, Motion::Cut, s->center, s->clockwise);
                k = endIdx;
                continue;
            }

            const std::size_t next = k + 1;
            const Point2 p = pointAt(next);
            add(p.x, p.y, z, Motion::Cut);
            k = next;
        }

        // 4) 抬刀回安全高度
        add(start.x, start.y, rapidZ, Motion::Rapid);
    }

    result.ok     = true;
    result.passes = static_cast<int>(levels.size());
    result.loops  = 1;
    return result;
}

// ---------------------------------------------------------------------------
// Outer contour + holes
// ---------------------------------------------------------------------------
MultiToolpathResult ContourToolpath::generateOuterAndHoles(const Contour&              outer,
                                                           const std::vector<Contour>& holes,
                                                           const Tool&                 tool,
                                                           const MachiningParams&      params) const
{
    MultiToolpathResult out;

    // Outer boundary first: the part is the material inside it.
    const ToolpathResult outerRes = generate(outer, tool, params, TrimSide::Outside);
    if (!outerRes.ok)
    {
        out.error = outerRes.error;
        return out;
    }

    out.points.insert(out.points.end(), outerRes.points.begin(), outerRes.points.end());
    out.annotated.insert(out.annotated.end(), outerRes.annotated.begin(), outerRes.annotated.end());
    out.passes   += outerRes.passes;
    out.contours  = 1;

    // Then each hole, cut from inside.
    for (const Contour& hole : holes)
    {
        const ToolpathResult holeRes = generate(hole, tool, params, TrimSide::Inside);

        if (!holeRes.ok)
        {
            // A hole smaller than the cutter cannot be machined: skip it rather
            // than aborting the whole program.
            ++out.emptyHoles;
            continue;
        }

        out.points.insert(out.points.end(), holeRes.points.begin(), holeRes.points.end());
        out.annotated.insert(out.annotated.end(), holeRes.annotated.begin(), holeRes.annotated.end());
        out.passes += holeRes.passes;
        ++out.contours;
    }

    out.ok = true;
    return out;
}

// ---------------------------------------------------------------------------
// Pocket milling: concentric offset loops
// ---------------------------------------------------------------------------

namespace {

// Sanitises the step-over ratio: 0.2 .. 1.0 of the tool diameter.
double clampStepOver(double ratio)
{
    if (!(ratio > 0.0))          // also catches NaN
        ratio = 0.7;
    if (ratio < 0.2) ratio = 0.2;
    if (ratio > 1.0) ratio = 1.0;
    return ratio;
}

// Builds the centre-cleanup passes for a pocket whose concentric loops have collapsed.
//
// Concentric loops stop as soon as the innermost one is shorter than twice the inset, so a
// band down the middle of the pocket is never covered: the innermost loop sits one step
// over from the edge, and the cutter only reaches its own radius beyond that. On a 100x60
// pocket with a Ø6 cutter at 70 % step over that residual is about 5 % of the area - a rib
// left standing in the middle of the part.
//
// Passes run along the LONG axis of the innermost loop and step across the short one, each
// clipped to that loop, so no pass reaches outside the area the loops already cleared. Every
// point of the band then lies within one tool radius of some pass.
//
// Shared by generatePocket() and generatePocketAvoiding(): the avoiding version used to
// have no centre cleanup at all, which left the middle of every pocket uncut whenever a
// hole forced the loops to stop early.
//
// Returns an empty vector when there is nothing to clean.
std::vector<Contour> buildCentrePasses(const Contour& inner,
                                       double         toolRadius,
                                       double         stepOver)
{
    std::vector<Contour> passes;
    if (inner.size() < 3)
        return passes;

    double minX = inner.front().x, maxX = inner.front().x;
    double minY = inner.front().y, maxY = inner.front().y;
    for (const Point2& p : inner)
    {
        minX = std::min(minX, p.x); maxX = std::max(maxX, p.x);
        minY = std::min(minY, p.y); maxY = std::max(maxY, p.y);
    }

    const double width  = maxX - minX;
    const double height = maxY - minY;

    if (std::min(width, height) <= 1e-6)
        return passes;

    const bool alongX = (width >= height);

    const double lo    = alongX ? minY : minX;
    const double hi    = alongX ? maxY : maxX;
    const double lenLo = alongX ? minX : minY;
    const double lenHi = alongX ? maxX : maxY;
    const double r     = toolRadius;

    // A pass covers 2r across and may sit at most r inside each edge.
    const double usableLo = lo + r;
    const double usableHi = hi - r;

    std::vector<double> ats;

    if (usableHi <= usableLo + 1e-9)
    {
        ats.push_back(0.5 * (lo + hi));
    }
    else
    {
        const double usable = usableHi - usableLo;
        int count = static_cast<int>(std::floor(usable / std::max(stepOver, 1e-6))) + 1;
        count = std::min(count, 2000);

        for (int k = 0; k < count; ++k)
            ats.push_back(usableLo + k * stepOver);

        // Close the band rather than overshoot it: the last pass is pulled back to the far
        // edge. Without this the final sliver between the last pass's reach and the far
        // wall stayed uncut - on a 39.4x7.4 centre band with a Ø6 cutter, one pass covers
        // 6 mm and leaves 1.4 mm, which showed up as a 47 mm^2 uncut patch right in the
        // middle of the part.
        if (!ats.empty() && ats.back() < usableHi - 1e-9)
        {
            // Add the far pass unless the previous one already reaches it.
            if (usableHi - ats.back() > 1e-6)
                ats.push_back(usableHi);
        }
    }

    for (double at : ats)
    {
        // Clip the pass to the innermost loop: intersect the scan line with its edges.
        double a = lenLo;
        double b = lenHi;

        bool   found = false;
        double lo2 = lenLo, hi2 = lenHi;

        for (std::size_t i = 0; i < inner.size(); ++i)
        {
            const Point2& p = inner[i];
            const Point2& q = inner[(i + 1) % inner.size()];

            const double across0 = alongX ? p.y : p.x;
            const double across1 = alongX ? q.y : q.x;

            if (at < std::min(across0, across1) - 1e-9 ||
                at > std::max(across0, across1) + 1e-9)
                continue;

            const double along0 = alongX ? p.x : p.y;
            const double along1 = alongX ? q.x : q.y;

            if (std::fabs(across1 - across0) < 1e-9)
            {
                lo2 = std::min(lo2, std::min(along0, along1));
                hi2 = std::max(hi2, std::max(along0, along1));
                found = true;
                continue;
            }

            const double t = (at - across0) / (across1 - across0);
            const double v = along0 + t * (along1 - along0);
            lo2 = std::min(lo2, v);
            hi2 = std::max(hi2, v);
            found = true;
        }

        if (found)
        {
            a = std::max(lenLo, lo2);
            b = std::min(lenHi, hi2);
        }

        if (b - a <= 1e-9)
            continue;

        Contour pass;
        if (alongX)
        {
            pass.push_back(Point2{a, at});
            pass.push_back(Point2{b, at});
        }
        else
        {
            pass.push_back(Point2{at, a});
            pass.push_back(Point2{at, b});
        }
        passes.push_back(pass);
    }

    return passes;
}

} // namespace

int ContourToolpath::countPocketLoops(const Contour&         contour,
                                      const Tool&            tool,
                                      const MachiningParams& params,
                                      double                 stepOverRatio)
{
    if (tool.diameter <= 0.0)
        return 0;

    Contour cur = removeDuplicates(makeCounterClockwise(contour));
    if (cur.size() < 3)
        return 0;

    const double ratio    = clampStepOver(stepOverRatio);
    const double wallDist = tool.radius() + params.radialAllowance;
    const double stepOver = tool.diameter * ratio;

    const Contour base = cur;

    int loops = 0;

    // Count the loops without chaining the offsets.
    //
    // Offsetting each loop from the previous one accumulates the offsetter's per-vertex
    // rounding; after several loops a rectangle is visibly skewed. Offsetting the base
    // contour by an increasing distance gives the same geometry without the drift - this
    // function only needs the count, but it must agree with the generator that does.
    for (int i = 0; i < 5000; ++i)
    {
        const Contour next = offsetContour(base, -(wallDist + i * stepOver));
        if (next.empty())
            break;
        ++loops;
    }

    return loops;
}

MultiToolpathResult ContourToolpath::generatePocket(const Contour&         contour,
                                                    const Tool&            tool,
                                                    const MachiningParams& params,
                                                    double                 stepOverRatio) const
{
    MultiToolpathResult out;

    const Contour base = removeDuplicates(makeCounterClockwise(contour));
    if (!isUsable(base))
    {
        out.error = "pocket contour is degenerate (need >= 3 distinct points)";
        return out;
    }

    if (tool.diameter <= 0.0)
    {
        out.error = "tool diameter must be > 0";
        return out;
    }

    const std::vector<double> levels = planZLevels(params);
    if (levels.empty())
    {
        out.error = "invalid Z range";
        return out;
    }

    const double ratio    = clampStepOver(stepOverRatio);
    const double wallDist = tool.radius() + params.radialAllowance;
    const double stepOver = tool.diameter * ratio;
    const double rapidZ   = std::max(params.safeZ, params.stockTopZ) + params.retractClearance;

    // Build the concentric loops first, then emit the path.
    //
    // Every loop is offset from the ORIGINAL contour, never from the previous loop.
    //
    // Offsetting a pointer in the original design looked equivalent - each loop is one
    // step over inside the last - but the offsetter rounds every vertex it produces, so
    // the error accumulates: by the eighth loop a 100x60 rectangle came out visibly
    // skewed, a parallelogram rather than a smaller rectangle. Offsetting the base
    // contour by (wall + i * stepOver) has exactly the same geometry with no accumulation,
    // and also keeps the loop count and the corners exact.
    std::vector<Contour> loops;

    const int kMaxLoops = 5000;

    for (int i = 0; i < kMaxLoops; ++i)
    {
        const Contour next = offsetContour(base, -(wallDist + i * stepOver));
        if (next.empty())
            break;

        loops.push_back(next);
    }

    if (loops.empty())
    {
        out.error = "tool does not fit inside the pocket";
        return out;
    }

    // ---- centre cleanup ----
    //
    // The concentric loops above stop as soon as the innermost one collapses, which
    // leaves a band down the middle of the pocket uncut. buildCentrePasses() covers it;
    // see the comment there for the geometry.
    if (!loops.empty())
    {
        const std::vector<Contour> centre =
            buildCentrePasses(loops.back(), tool.radius(), stepOver);
        for (const Contour& pass : centre)
            loops.push_back(pass);
    }


    // NOTE on loop transitions
    //
    // Consecutive loops ARE joined by a short diagonal feed move, and that is
    // deliberate. In a rectangular pocket each inset loop is a smaller concentric
    // rectangle, so its corner is offset from the outer loop's corner by the step
    // over (4.2 mm on each axis here). Reversing alternate loops and anchoring them
    // at one corner does not remove that offset - the corners still differ - so a
    // connecting move of about one step over remains no matter how the loops are
    // rotated.
    //
    // Removing it entirely would require either retracting between loops (one
    // plunge and retract per loop instead of per Z level) or a true spiral path.
    // Both were rejected: the diagonal is only one step over long and runs inside
    // material that is already cleared, so it neither overloads the cutter nor
    // marks the part.
    //
    // Emit the path: for every Z level, every loop.
    auto add = [&out](double x, double y, double z, Motion motion)
    {
        out.points.push_back(Point3{x, y, z});
        out.annotated.push_back(PathPoint{Point3{x, y, z}, motion});
    };

    // Outermost loop first, so a continuous entry always steps from cleared
    // material inward.
    //
    // The sort puts the centre-cleanup pass (a two-point line with zero area) back
    // at the END: it must run after every loop that clears around it, and sorting
    // by area would otherwise float it to the front.
    std::stable_sort(loops.begin(), loops.end(),
                     [](const Contour& a, const Contour& b)
                     {
                         return std::fabs(signedArea2(a)) > std::fabs(signedArea2(b));
                     });

    std::stable_partition(loops.begin(), loops.end(),
                          [](const Contour& c) { return c.size() >= 3; });

    // Rotate every loop so its entry point is the one nearest the previous loop's exit.
    //
    // A loop is a closed path, so any vertex can be its first one. Left as produced by
    // the offsetter, each loop started at an arbitrary vertex, and in continuous mode the
    // connecting move ran from wherever the previous loop ended to wherever the next one
    // happened to begin - measured on a pocket that was a diagonal right across the part,
    // cutting through material that had not been cleared yet. Choosing the nearest vertex
    // makes the connecting move about one step over, which is what the design (and the
    // comment below) assumes.
    {
        Point2 anchor = loops.empty() ? Point2{0.0, 0.0} : loops.front().front();
        bool first = true;

        for (Contour& loop : loops)
        {
            if (loop.size() < 2)
                continue;

            if (first)
            {
                // Keep the outer loop's own entry; it follows a plunge from clear air.
                anchor = loop.front();
                first = false;
                continue;
            }

            std::size_t best = 0;
            double bestDist = -1.0;
            for (std::size_t i = 0; i < loop.size(); ++i)
            {
                const double d = length(loop[i] - anchor);
                if (bestDist < 0.0 || d < bestDist)
                {
                    bestDist = d;
                    best = i;
                }
            }

            if (best != 0)
                std::rotate(loop.begin(),
                            loop.begin() + static_cast<std::ptrdiff_t>(best),
                            loop.end());

            // After a loop is traced it is CLOSED, so the cutter is back at its FIRST
            // point - not at its last. Using back() here pointed the anchor at a corner
            // the tool never occupied, and the next loop then entered from the opposite
            // side: a diagonal right across the part.
            anchor = loop.front();
        }
    }

    for (double z : levels)
    {
        bool firstLoop = true;

        // Where the cutter physically stops, which is NOT always a loop's first point:
        // a closed loop ends back at its start, but a two-point centre pass is left open
        // and ends at its far end. Tracking the real position here is what makes the
        // retract happen where the tool is, instead of at a point it never reached.
        Point2 lastPos{0.0, 0.0};
        bool haveLastPos = false;

        for (const Contour& loop : loops)
        {
            // Two points are allowed: the centre-cleanup pass is a single straight
            // move across the residual band, emitted as a degenerate open path.
            if (loop.size() < 2)
                continue;

            const bool isCentrePass = (loop.size() == 2);

            const Point2 start = loop.front();
            const std::size_t m = loop.size();

            if (firstLoop || !params.continuousPocket)
            {
                // Position above the loop start, then plunge.
                add(start.x, start.y, rapidZ, Motion::Rapid);
                add(start.x, start.y, z, Motion::Plunge);
                firstLoop = false;
            }
            else
            {
                // Stay at depth: the next loop is one step over away and the
                // material between them is already cleared.
                add(start.x, start.y, z, Motion::Cut);
            }

            for (std::size_t i = 1; i < m; ++i)
                add(loop[i].x, loop[i].y, z, Motion::Cut);

            // Close the loop, except for the centre pass: a two-point path has no
            // area to close, and returning to its start would cut the same line
            // twice.
            if (!isCentrePass)
            {
                add(start.x, start.y, z, Motion::Cut);
                lastPos = start;
            }
            else
            {
                // Open pass: the tool stops at its far end.
                lastPos = loop.back();
            }
            haveLastPos = true;

            if (!params.continuousPocket)
                add(start.x, start.y, rapidZ, Motion::Rapid);
        }

        // One retract per level in continuous mode, from where the tool actually is.
        if (params.continuousPocket && haveLastPos)
            add(lastPos.x, lastPos.y, rapidZ, Motion::Rapid);
    }

    out.ok        = true;
    out.passes    = static_cast<int>(levels.size());
    out.contours  = static_cast<int>(loops.size());
    out.emptyHoles = 0;
    return out;
}

// ---------------------------------------------------------------------------
// Pocket milling that avoids islands (holes)
// ---------------------------------------------------------------------------

namespace {

// True when the point is inside any island (islands are already inflated by the
// tool radius, so this tests the cutter body, not just its centre).
bool insideAnyIsland(const Point2& p, const std::vector<Contour>& islands)
{
    for (const Contour& isl : islands)
    {
        if (pointInPolygon(p, isl))
            return true;
    }
    return false;
}

// True when the segment crosses an island boundary.
bool hitsAnyIsland(const Point2& a, const Point2& b, const std::vector<Contour>& islands)
{
    for (const Contour& isl : islands)
    {
        if (segmentHitsPolygon(a, b, isl))
            return true;
    }
    return false;
}

// Splits one closed loop into the sub-paths that stay clear of every island.
//
// The loop is walked point by point. A segment is kept while neither endpoint is
// inside an island and the segment does not cross an island boundary; otherwise
// the current sub-path is closed and a new one starts at the next clear point.
std::vector<Contour> clipLoopAgainstIslands(const Contour&              loop,
                                            const std::vector<Contour>& islands)
{
    std::vector<Contour> pieces;

    const std::size_t m = loop.size();
    if (m < 3)
        return pieces;

    if (islands.empty())
    {
        pieces.push_back(loop);
        return pieces;
    }

    Contour current;

    auto flush = [&pieces, &current]()
    {
        if (current.size() >= 3)
            pieces.push_back(current);
        current.clear();
    };

    // Walk the loop, then wrap around to close it.
    for (std::size_t step = 0; step < m; ++step)
    {
        const Point2& a = loop[step];
        const Point2& b = loop[(step + 1) % m];

        const bool aClear = !insideAnyIsland(a, islands);
        const bool bClear = !insideAnyIsland(b, islands);

        if (aClear && bClear && !hitsAnyIsland(a, b, islands))
        {
            if (current.empty())
                current.push_back(a);
            current.push_back(b);
        }
        else
        {
            // Blocked: close the run that ended at `a`.
            flush();
            if (aClear)
                current.push_back(a);
        }
    }

    flush();

    // A run that wrapped around the loop start is already contiguous, but the
    // first and last pieces may actually belong together; joining them would be
    // an optimisation, not a correctness issue, so they stay split.
    return pieces;
}

} // namespace

MultiToolpathResult ContourToolpath::generatePocketAvoiding(const Contour&              contour,
                                                            const std::vector<Contour>& islands,
                                                            const Tool&                 tool,
                                                            const MachiningParams&      params,
                                                            double                      stepOverRatio) const
{
    MultiToolpathResult out;

    const Contour base = removeDuplicates(makeCounterClockwise(contour));
    if (!isUsable(base))
    {
        out.error = "pocket contour is degenerate (need >= 3 distinct points)";
        return out;
    }

    if (tool.diameter <= 0.0)
    {
        out.error = "tool diameter must be > 0";
        return out;
    }

    const std::vector<double> levels = planZLevels(params);
    if (levels.empty())
    {
        out.error = "invalid Z range";
        return out;
    }

    const double ratio    = clampStepOver(stepOverRatio);
    const double wallDist = tool.radius() + params.radialAllowance;
    const double stepOver = tool.diameter * ratio;
    const double rapidZ   = std::max(params.safeZ, params.stockTopZ) + params.retractClearance;

    // Inflate the islands by the tool radius: clipping against the inflated
    // shape keeps the whole cutter out, not only its centre.
    std::vector<Contour> inflatedIslands;
    inflatedIslands.reserve(islands.size());
    for (const Contour& isl : islands)
    {
        const Contour clean = removeDuplicates(makeCounterClockwise(isl));
        if (clean.size() < 3)
            continue;

        // Growing a hole means offsetting its CCW outline outward, which is a
        // positive distance for offsetContour().
        const std::vector<Contour> grown = offsetContourMulti(clean, tool.radius());
        if (grown.empty())
            inflatedIslands.push_back(clean);   // hole smaller than the tool
        else
            inflatedIslands.push_back(grown.front());
    }

    // Concentric loops, each clipped against the islands.
    //
    // Kept grouped per loop: all fragments of one offset loop are contiguous in
    // the outer vector. That grouping is what keeps the cutter on one loop until
    // it is finished - a flat list would let the ordering mix fragments of
    // different loops, which turns every transition into a cut across the pocket.
    std::vector<std::vector<Contour>> loopsWithPieces;

    // The first loop may itself split into several pieces (for example when the
    // pocket is a thin ring around an island).
    std::vector<Contour> firstLoops = offsetContourMulti(base, -wallDist);
    if (firstLoops.empty())
    {
        out.error = "tool does not fit inside the pocket";
        return out;
    }

    for (const Contour& loop : firstLoops)
    {
#ifdef MYCAM_HAS_CLIPPER2
        // True boolean difference: the loop is cut open where it meets an
        // island and the remaining pieces are returned.
        const std::vector<Contour> clipped = subtractIslands(loop, inflatedIslands);
#else
        const std::vector<Contour> clipped = clipLoopAgainstIslands(loop, inflatedIslands);
#endif
        if (!clipped.empty())
            loopsWithPieces.push_back(clipped);
    }

    // Further loops step inward, each offset from the ORIGINAL first loop rather than
    // from the previous one.
    //
    // Chaining the offsets accumulates the offsetter's per-vertex rounding: after several
    // loops a rectangle comes out skewed into a parallelogram. Offsetting the same base by
    // an increasing distance has identical geometry and no drift.
    const Contour loopBase = firstLoops.front();

    const int kMaxLoops = 5000;
    for (int loopCount = 1; loopCount < kMaxLoops; ++loopCount)
    {
        // firstLoops.front() is already inset by wallDist, so the additional inset is
        // one step over for the second loop, two for the third, and so on.
        const Contour next = offsetContour(loopBase, -(loopCount * stepOver));
        if (next.empty())
            break;

#ifdef MYCAM_HAS_CLIPPER2
        const std::vector<Contour> clipped = subtractIslands(next, inflatedIslands);
#else
        const std::vector<Contour> clipped = clipLoopAgainstIslands(next, inflatedIslands);
#endif
        if (!clipped.empty())
            loopsWithPieces.push_back(clipped);
    }

    if (loopsWithPieces.empty())
    {
        out.error = "every pocket loop is blocked by the islands";
        return out;
    }

    // ---- centre cleanup ----
    //
    // The loops above stop where the offset collapses, exactly as in the island-free case,
    // and this function used to have no centre cleanup at all - so any pocket with a hole
    // in it was left with an uncut band down the middle. That is what made the corner
    // check report dozens of leftover regions on the real part.
    //
    // Each pass is clipped against the islands: a pass that would run through a hole is
    // cut into the pieces either side of it, which is why the result is pushed per piece
    // rather than as one contour.
    if (!loopsWithPieces.empty())
    {
        // The band to cover is the region inside the LAST concentric loop. That loop is
        // not usable as a boundary here: the islands cut it into open fragments, each only
        // a few vertices long, and buildCentrePasses() needs a closed contour.
        //
        // The last loop offset is reconstructed instead - it is the innermost closed shape
        // the loops were derived from, minus one more step over.
        const int lastOffset = static_cast<int>(loopsWithPieces.size());

        // The innermost loop, used as the region the centre passes must cover.
        //
        // The loops are numbered 1..N where loop i is offset i*stepOver inside loopBase.
        // The innermost one is therefore offset N, and the passes must cover its interior -
        // nothing inside it was cut by any loop, because the loops stopped there.
        //
        // Getting this off by one used to make the passes cover the sliver one step
        // further in, which on a 79x47 pocket was 39.4x7.4 while the real untouched band
        // was 64.6x32.6 - the middle of the part stayed uncut.
        const int bandOffset = lastOffset;

        Contour band = offsetContour(loopBase, -(bandOffset * stepOver));

        // If exactly that offset collapsed, step one out; the innermost surviving loop is
        // then lastOffset-1 and its interior is still what needs covering.
        if (band.size() < 3 && bandOffset > 1)
            band = offsetContour(loopBase, -((bandOffset - 1) * stepOver));

        const std::vector<Contour> centre =
            (band.size() >= 3) ? buildCentrePasses(band, tool.radius(), stepOver)
                               : std::vector<Contour>{};


        for (const Contour& pass : centre)
        {
#ifdef MYCAM_HAS_CLIPPER2
            // A two-point pass is not a polygon; give it a little width so the boolean can
            // split it where it crosses a hole.
            Contour thick;
            const double w = 0.01;
            const Point2& p0 = pass.front();
            const Point2& p1 = pass.back();
            const double dx = p1.x - p0.x, dy = p1.y - p0.y;
            const double len = std::sqrt(dx * dx + dy * dy);
            if (len > 1e-9)
            {
                const double nx = -dy / len * w;
                const double ny = dx / len * w;
                thick.push_back(Point2{p0.x + nx, p0.y + ny});
                thick.push_back(Point2{p1.x + nx, p1.y + ny});
                thick.push_back(Point2{p1.x - nx, p1.y - ny});
                thick.push_back(Point2{p0.x - nx, p0.y - ny});
            }

            if (thick.size() < 3)
                continue;

            if (inflatedIslands.empty())
            {
                loopsWithPieces.push_back({pass});
                continue;
            }

            // The centre pass thickened into a sliver, minus the inflated holes: what comes
            // back is the pieces either side of any hole it crossed.
            const std::vector<Contour> bands = subtractIslands(thick, inflatedIslands);

            for (const Contour& piece : bands)
            {
                if (piece.size() < 3)
                    continue;

                // Project the surviving piece back onto the original pass direction and emit the
                // segment it spans. The piece is a thin band around the pass line, so its
                // projected extent IS the part of the pass that was not blocked.
                double t0 = 1e18, t1 = -1e18;
                for (const Point2& v : piece)
                {
                    const double t = ((v.x - p0.x) * dx + (v.y - p0.y) * dy) / (len * len);
                    t0 = std::min(t0, t);
                    t1 = std::max(t1, t);
                }

                if (t1 - t0 > 1e-9)
                {
                    Contour seg;
                    seg.push_back(Point2{p0.x + t0 * dx, p0.y + t0 * dy});
                    seg.push_back(Point2{p0.x + t1 * dx, p0.y + t1 * dy});
                    loopsWithPieces.push_back({seg});
                }
            }
#else
            loopsWithPieces.push_back({pass});
#endif
        }
    }

    // Emit the path.
    auto add = [&out](double x, double y, double z, Motion motion)
    {
        out.points.push_back(Point3{x, y, z});
        out.annotated.push_back(PathPoint{Point3{x, y, z}, motion});
    };

    int pieceCount = 0;
    for (const auto& group : loopsWithPieces)
        pieceCount += static_cast<int>(group.size());

    for (double z : levels)
    {
        bool   firstPiece = true;
        Point2 cursor{0.0, 0.0};

        for (const std::vector<Contour>& group : loopsWithPieces)
        {
            // Visit the fragments of THIS loop in the order that keeps the hops
            // shortest, starting from wherever the cutter currently is. Fragments
            // of one loop are a step over apart, so after this the transition
            // between loops is a short move instead of a cut across the pocket.
            std::vector<Contour> pending;
            pending.reserve(group.size());
            for (const Contour& c : group)
            {
                if (c.size() >= 3)
                    pending.push_back(c);
            }

            while (!pending.empty())
            {
                // Pick the fragment whose nearest vertex is closest to the cursor.
                std::size_t bestIdx = 0;
                std::size_t bestVertex = 0;
                double bestDist = 1e18;

                if (firstPiece)
                {
                    // No cursor yet: start from the largest fragment, entered at
                    // its first vertex.
                    double bestArea = -1.0;
                    for (std::size_t i = 0; i < pending.size(); ++i)
                    {
                        const double a = std::fabs(signedArea2(pending[i]));
                        if (a > bestArea)
                        {
                            bestArea = a;
                            bestIdx = i;
                        }
                    }
                    bestVertex = 0;
                }
                else
                {
                    for (std::size_t i = 0; i < pending.size(); ++i)
                    {
                        for (std::size_t v = 0; v < pending[i].size(); ++v)
                        {
                            const double d = length(pending[i][v] - cursor);
                            if (d < bestDist)
                            {
                                bestDist = d;
                                bestIdx = i;
                                bestVertex = v;
                            }
                        }
                    }
                }

                Contour piece = pending[bestIdx];
                pending.erase(pending.begin() + static_cast<std::ptrdiff_t>(bestIdx));

                if (bestVertex != 0)
                    std::rotate(piece.begin(),
                                piece.begin() + static_cast<std::ptrdiff_t>(bestVertex),
                                piece.end());

                const Point2 start = piece.front();
                const std::size_t m = piece.size();

                if (firstPiece || !params.continuousPocket)
                {
                    // Fresh entry: rapid above the start, then plunge.
                    add(start.x, start.y, rapidZ, Motion::Rapid);
                    add(start.x, start.y, z, Motion::Plunge);
                    firstPiece = false;
                }
                else
                {
                    // Continuous: stay at depth and feed to the next fragment.
                    add(start.x, start.y, z, Motion::Cut);
                }

                for (std::size_t i = 1; i < m; ++i)
                    add(piece[i].x, piece[i].y, z, Motion::Cut);

                // Close the sub-path back to its own start.
                add(start.x, start.y, z, Motion::Cut);

                cursor = start;

                if (!params.continuousPocket)
                    add(start.x, start.y, rapidZ, Motion::Rapid);
            }
        }

        // One retract per level in continuous mode.
        if (params.continuousPocket && !firstPiece)
            add(cursor.x, cursor.y, rapidZ, Motion::Rapid);
    }

    out.ok         = true;
    out.passes     = static_cast<int>(levels.size());
    out.contours   = pieceCount;
    out.emptyHoles = 0;
    return out;
}

} // namespace cam
