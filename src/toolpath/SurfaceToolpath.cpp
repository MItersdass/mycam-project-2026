#include "toolpath/SurfaceToolpath.h"

#include <algorithm>
#include <cmath>

namespace cam {

namespace {

// Space between two passes for a given scallop height, on a tool of radius R and a
// surface with curvature k.
//
// The standard relation: for two parallel passes a distance s apart, the ridge left
// between them is
//
//     h = s^2 / (8 R)            (flat surface, ball nose)
//
// so for a required h the spacing is
//
//     s = sqrt(8 R h)
//
// On a curved surface the effective radius is 1/(1/R - k) - the surface curves away from
// the tool on a convex face, so the same spacing leaves a taller ridge and the passes have
// to close up. With that substituted, the formula becomes the one used here.
double scallopSpacing(double toolRadius, double curvature, double scallopHeight)
{
    if (toolRadius <= 0.0 || scallopHeight <= 0.0)
        return 0.0;

    // Effective radius. Clamp the curvature term: at |k| >= 1/R the surface curves more
    // tightly than the tool and no spacing satisfies the request - the caller gets the
    // smallest spacing it is willing to use instead of a negative number.
    double effective = toolRadius;
    if (curvature > 0.0)
    {
        const double denom = 1.0 - curvature * toolRadius;
        effective = denom > 0.05 ? toolRadius / denom : toolRadius * 20.0;
    }
    else if (curvature < 0.0)
    {
        effective = toolRadius / (1.0 - curvature * toolRadius);
    }

    const double s = std::sqrt(8.0 * effective * scallopHeight);

    // Never tighter than a tenth of the tool and never wider than the tool itself: a
    // spacing a tiny fraction of the tool produces endless lines, and one wider than the
    // tool cuts nothing between passes.
    return std::clamp(s, toolRadius * 0.2, toolRadius * 2.0);
}

// The tool axis at a point: the surface normal, optionally leaned `leadAngle` degrees
// towards the travel direction.
Vector3 toolAxisAt(const SurfaceSample& s, const Vector3& travel, double leadAngleDeg)
{
    Vector3 n = s.normal.normalised();

    if (leadAngleDeg == 0.0)
        return n;

    // Build an orthonormal pair: t along the travel, b across it, and lean from n
    // towards t about b.
    const Vector3 t = travel.normalised();

    const double dotNT = n.x * t.x + n.y * t.y + n.z * t.z;
    if (std::fabs(dotNT) > 0.999)
        return n;   // degenerate: the normal is along the travel

    // u = t - n (n . t), normalised
    Vector3 u{t.x - n.x * dotNT, t.y - n.y * dotNT, t.z - n.z * dotNT};
    u = u.normalised();

    const double a = leadAngleDeg * 3.14159265358979323846 / 180.0;
    const double ca = std::cos(a);
    const double sa = std::sin(a);

    return Vector3{n.x * ca + u.x * sa,
                   n.y * ca + u.y * sa,
                   n.z * ca + u.z * sa}.normalised();
}

// Appends the line at v = param(iv): one corner -> the other, alternating direction so the
// tool does not have to run back across the face at height.
void appendLine(SurfaceGrid const& surface,
                int iv,
                bool forward,
                const Tool& tool,
                const SurfacePathParams& params,
                SurfacePathResult& out)
{
    const int nu = surface.nu;

    // Collect the row (or its reverse) first, so travel direction is known for the lead.
    std::vector<const SurfaceSample*> row;
    row.reserve(static_cast<std::size_t>(nu));
    for (int k = 0; k < nu; ++k)
    {
        const int iu = forward ? k : nu - 1 - k;
        row.push_back(&surface.at(iu, iv));
    }

    // path and axes are kept the same length: every point gets an axis, including the
    // approach and the retract. A toolpath whose axis list is shorter than its point list
    // cannot be written out as five-axis code.
    auto add = [&out](const Point3& p, Motion m, const Vector3& axis)
    {
        PathPoint pt;
        pt.pos = p;
        pt.motion = m;
        out.path.push_back(pt);
        out.axes.push_back(axis);
    };

    const Point3 start = row.front()->pos;

    // Approach and plunge hold the first point's axis: the tool arrives already oriented.
    const Vector3 firstAxis = row.front()->normal.normalised();

    add(Point3{start.x, start.y, params.safeZ}, Motion::Rapid, firstAxis);
    add(start, Motion::Plunge, firstAxis);

    double lineLen = 0.0;

    for (std::size_t k = 0; k < row.size(); ++k)
    {
        const SurfaceSample& s = *row[k];

        Vector3 travel{0, 0, 0};
        if (k + 1 < row.size())
        {
            const Point3& a = row[k]->pos;
            const Point3& b = row[k + 1]->pos;
            travel = Vector3{b.x - a.x, b.y - a.y, b.z - a.z};
            lineLen += travel.length();
        }

        const Vector3 axis = toolAxisAt(s, travel, params.leadAngle);

        if (k > 0)
            add(s.pos, Motion::Cut, axis);
    }

    const Point3 end = row.back()->pos;
    add(Point3{end.x, end.y, params.safeZ}, Motion::Rapid,
        row.back()->normal.normalised());

    (void)tool;
    ++out.lineCount;
    out.lineSpacing = out.lineCount > 1
                          ? lineLen / static_cast<double>(std::max(1, out.lineCount - 1))
                          : lineLen;
}

} // namespace

// ---------------------------------------------------------------------------

SurfacePathResult generateSurfacePathIsoparametric(const SurfaceGrid& surface,
                                                   const Tool& tool,
                                                   const SurfacePathParams& params)
{
    SurfacePathResult out;

    if (surface.empty() || surface.nu < 2 || surface.nv < 2)
    {
        out.error = "曲面网格为空";
        return out;
    }

    if (params.safeZ <= 0.0)
    {
        out.error = "安全高度无效";
        return out;
    }

    // A line every few degrees of the surface's own parameter. The default sample grid is
    // 41 by 41, so using every other row gives about a point every 4 mm - fine for a face
    // the size of a part.
    const int stride = std::max(1, surface.nv / 20);

    for (int iv = 0; iv < surface.nv; iv += stride)
    {
        const bool forward = ((iv / stride) % 2) == 0;
        appendLine(surface, iv, forward, tool, params, out);
    }

    // The last line always: the surface ends at v = 1 and leaving it out means the last
    // strip of the face never gets cut.
    if ((surface.nv - 1) % stride != 0)
        appendLine(surface, surface.nv - 1, true, tool, params, out);

    out.ok = true;
    return out;
}

// ---------------------------------------------------------------------------

SurfacePathResult generateSurfacePathScallop(const SurfaceGrid& surface,
                                             const Tool& tool,
                                             const SurfacePathParams& params)
{
    SurfacePathResult out;

    if (surface.empty() || surface.nu < 2 || surface.nv < 2)
    {
        out.error = "曲面网格为空";
        return out;
    }

    if (params.safeZ <= 0.0)
    {
        out.error = "安全高度无效";
        return out;
    }

    const double radius = tool.radius();

    if (radius <= 0.0)
    {
        out.error = "刀具半径无效";
        return out;
    }

    // Walk v from 0 to 1, deciding the next row from the curvature measured at the
    // current one. The spacing is a step in v, obtained by converting the physical
    // spacing (scallopSpacing) through the row's arc length.
    int iv = 0;
    int lineIndex = 0;

    while (iv < surface.nv)
    {
        const bool forward = (lineIndex % 2) == 0;
        appendLine(surface, iv, forward, tool, params, out);

        // Measure the row: its average curvature and its length in v units.
        double sumK = 0.0;
        double rowLength = 0.0;
        for (int iu = 0; iu < surface.nu; ++iu)
        {
            const SurfaceSample& s = surface.at(iu, iv);
            sumK += std::fabs(s.kMax);

            if (iu > 0)
            {
                const Point3& a = surface.at(iu - 1, iv).pos;
                const Point3& b = s.pos;
                rowLength += std::sqrt((b.x - a.x) * (b.x - a.x) +
                                       (b.y - a.y) * (b.y - a.y) +
                                       (b.z - a.z) * (b.z - a.z));
            }
        }

        const double avgK = sumK / surface.nu;
        const double spacing = scallopSpacing(radius, avgK, params.scallopHeight);

        // Distance between this row and the next one, measured along the surface.
        double dv = 1.0;
        if (iv + 1 < surface.nv)
        {
            double dist = 0.0;
            for (int iu = 0; iu < surface.nu; ++iu)
            {
                const Point3& a = surface.at(iu, iv).pos;
                const Point3& b = surface.at(iu, iv + 1).pos;
                dist += std::sqrt((b.x - a.x) * (b.x - a.x) +
                                  (b.y - a.y) * (b.y - a.y) +
                                  (b.z - a.z) * (b.z - a.z));
            }
            const double rowDist = dist / surface.nu;

            if (rowDist > 1e-9)
                dv = spacing / rowDist;

            // Never step less than one row and never skip more than a quarter of the grid.
            dv = std::clamp(dv, 1.0, static_cast<double>(surface.nv) / 4.0);
        }

        const int next = iv + std::max(1, static_cast<int>(std::lround(dv)));

        if (next >= surface.nv)
            break;

        iv = next;
        ++lineIndex;
    }

    out.ok = true;
    return out;
}

} // namespace cam