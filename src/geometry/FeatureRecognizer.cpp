#include "geometry/FeatureRecognizer.h"

#include <algorithm>
#include <cmath>
#include <sstream>

#include <BRepAdaptor_Surface.hxx>
#include <BRepBndLib.hxx>
#include <BRepTools.hxx>
#include <BRepTools_WireExplorer.hxx>
#include <BRepAdaptor_Curve.hxx>
#include <GCPnts_QuasiUniformDeflection.hxx>
#include <Bnd_Box.hxx>
#include <GeomAbs_SurfaceType.hxx>
#include <IFSelect_ReturnStatus.hxx>
#include <STEPControl_Reader.hxx>
#include <TopAbs.hxx>
#include <TopExp_Explorer.hxx>
#include <TopoDS.hxx>
#include <TopoDS_Face.hxx>
#include <TopoDS_Wire.hxx>
#include <gp_Ax1.hxx>
#include <gp_Cylinder.hxx>
#include <gp_Dir.hxx>
#include <gp_Pnt.hxx>
#include <gp_Pln.hxx>
namespace cam {

namespace {

// Axis of a cylinder is vertical within this (radians).
constexpr double kAxisTol = 0.02;

// Discretises one wire into a 2D polyline, the same way StepImporter does: the edges
// of a wire are walked in connection order (BRepTools_WireExplorer), which gives a clean
// polygon, where the storage order of TopExp_Explorer would cross itself.
Contour discretizeWire(const TopoDS_Wire& wire, double deflection)
{
    Contour result;

    for (BRepTools_WireExplorer wx(wire); wx.More(); wx.Next())
    {
        const TopoDS_Edge& edge = wx.Current();

        BRepAdaptor_Curve curve(edge);
        GCPnts_QuasiUniformDeflection sampler(curve, deflection);

        if (!sampler.IsDone() || sampler.NbPoints() < 2)
            continue;

        const bool reversed = (edge.Orientation() == TopAbs_REVERSED);
        const int  n        = sampler.NbPoints();

        // The first point of a segment repeats the last of the previous one;
        // skipping it keeps the polyline free of zero-length segments.
        for (int k = 0; k < n; ++k)
        {
            const int idx = reversed ? (n - 1 - k) : k;
            const gp_Pnt p = sampler.Value(idx + 1);

            if (!result.empty())
            {
                const Point2& last = result.back();
                if (std::fabs(last.x - p.X()) < 1e-9 &&
                    std::fabs(last.y - p.Y()) < 1e-9)
                    continue;
            }

            result.push_back(Point2{p.X(), p.Y()});
        }
    }

    return result;
}


double toDeg(double r)
{
    return r * 180.0 / 3.14159265358979323846;
}

} // namespace

struct FeatureRecognizer::Impl
{
    double tolerance = 0.05;

    // Faces seen so far, in a form the second pass can use.
    struct FaceInfo
    {
        TopoDS_Face face;
        GeomAbs_SurfaceType type;
        double xmin, xmax, ymin, ymax, zmin, zmax;
        double nx, ny, nz;       // plane normal (planes only)
        double area = 0.0;
    };
};

FeatureRecognizer::FeatureRecognizer() : m_impl(new Impl) {}
FeatureRecognizer::~FeatureRecognizer() { delete m_impl; }

FeatureSet FeatureRecognizer::recognise(const std::string& filePath, double tolerance)
{
    FeatureSet out;
    m_impl->tolerance = tolerance;

    STEPControl_Reader reader;
    if (reader.ReadFile(filePath.c_str()) != IFSelect_RetDone)
        return out;

    reader.TransferRoots();
    const TopoDS_Shape shape = reader.OneShape();

    if (shape.IsNull())
        return out;

    std::vector<Impl::FaceInfo> faces;

    // ---- pass 1: collect every face with its type and bounds ----
    for (TopExp_Explorer exp(shape, TopAbs_FACE); exp.More(); exp.Next())
    {
        const TopoDS_Face face = TopoDS::Face(exp.Current());
        BRepAdaptor_Surface surf(face);

        Impl::FaceInfo fi;
        fi.face = face;
        fi.type = surf.GetType();

        Bnd_Box box;
        BRepBndLib::Add(face, box);
        if (box.IsVoid())
            continue;

        box.Get(fi.xmin, fi.ymin, fi.zmin, fi.xmax, fi.ymax, fi.zmax);

        if (fi.type == GeomAbs_Plane)
        {
            const gp_Pln pl = surf.Plane();
            const gp_Dir n = pl.Axis().Direction();
            fi.nx = n.X();
            fi.ny = n.Y();
            fi.nz = n.Z();
        }

        faces.push_back(fi);
    }

    // Overall bounds.
    bool first = true;
    for (const Impl::FaceInfo& f : faces)
    {
        if (first)
        {
            out.minX = f.xmin; out.maxX = f.xmax;
            out.minY = f.ymin; out.maxY = f.ymax;
            out.minZ = f.zmin; out.maxZ = f.zmax;
            first = false;
        }
        else
        {
            out.minX = std::min(out.minX, f.xmin); out.maxX = std::max(out.maxX, f.xmax);
            out.minY = std::min(out.minY, f.ymin); out.maxY = std::max(out.maxY, f.ymax);
            out.minZ = std::min(out.minZ, f.zmin); out.maxZ = std::max(out.maxZ, f.zmax);
        }
    }

    const double topZ = out.maxZ;

    // ---- pass 2: classify ----
    //
    // Holes first: a cylinder is the one feature a machine tool meets most often and the
    // only one whose geometry gives an exact diameter.
    {
        struct Cyl
        {
            double cx, cy;      // centre (average of the bounding box)
            double radius;
            double zmin, zmax;
            int count = 0;
        };

        std::vector<Cyl> cyls;

        for (const Impl::FaceInfo& f : faces)
        {
            if (f.type != GeomAbs_Cylinder)
                continue;

            BRepAdaptor_Surface surf(f.face);
            const gp_Cylinder cyl = surf.Cylinder();

            const gp_Dir axis = cyl.Axis().Direction();

            // Vertical within tolerance: the cylinder is a hole in the Z direction.
            if (std::fabs(axis.Z()) < 1.0 - kAxisTol)
                continue;

            const gp_Pnt p = cyl.Location();

            // Match an existing cylinder with the same centre and radius.
            bool merged = false;
            for (Cyl& c : cyls)
            {
                const double dx = c.cx - p.X();
                const double dy = c.cy - p.Y();
                if (dx * dx + dy * dy < 1e-4 &&
                    std::fabs(c.radius - cyl.Radius()) < 0.01)
                {
                    c.zmin = std::min(c.zmin, f.zmin);
                    c.zmax = std::max(c.zmax, f.zmax);
                    ++c.count;
                    merged = true;
                    break;
                }
            }

            if (!merged)
            {
                Cyl c;
                c.cx = p.X();
                c.cy = p.Y();
                c.radius = cyl.Radius();
                c.zmin = f.zmin;
                c.zmax = f.zmax;
                c.count = 1;
                cyls.push_back(c);
            }
        }

        for (const Cyl& c : cyls)
        {
            if (c.radius <= 0.0)
                continue;

            Feature hole;
            hole.type = FeatureType::Hole;
            hole.diameter = c.radius * 2.0;
            hole.minX = c.cx - c.radius; hole.maxX = c.cx + c.radius;
            hole.minY = c.cy - c.radius; hole.maxY = c.cy + c.radius;
            hole.minZ = c.zmin;          hole.maxZ = c.zmax;

            // Through when the bore spans the whole solid height.
            hole.through = (c.zmin <= out.minZ + tolerance) &&
                           (c.zmax >= out.maxZ - tolerance);

            hole.faceCount = c.count;
            out.features.push_back(hole);
        }
    }

    // ---- flats: faces that are not the top datum ----
    {
        std::vector<double> heights;

        for (const Impl::FaceInfo& f : faces)
        {
            if (f.type != GeomAbs_Plane)
                continue;

            // Horizontal face (normal up or down), not the top datum.
            if (std::fabs(f.nz) < 0.99)
                continue;

            const double z = f.zmin;   // horizontal face: zmin == zmax

            if (std::fabs(z - topZ) < tolerance)
                continue;   // top face

            // The bottom of the part is the floor, not a pocket: a face at the lowest
            // Z that spans the whole outline is where the stock sits, not a recess to
            // machine. Without this every part gets a "pocket" the size of the part.
            if (std::fabs(z - out.minZ) < tolerance)
                continue;

            bool seen = false;
            for (double h : heights)
                if (std::fabs(h - z) < tolerance)
                    seen = true;

            if (!seen)
                heights.push_back(z);
        }

        // One feature per height: the faces at that height belong together.
        for (double h : heights)
        {
            std::vector<const Impl::FaceInfo*> faceIndices;

            Feature feat;
            feat.minX = 1e9; feat.maxX = -1e9;
            feat.minY = 1e9; feat.maxY = -1e9;
            feat.minZ = h;    feat.maxZ = h;
            feat.faceCount = 0;

            for (const Impl::FaceInfo& f : faces)
            {
                if (f.type != GeomAbs_Plane)
                    continue;
                if (std::fabs(f.nz) < 0.99)
                    continue;
                if (std::fabs(f.zmin - h) > tolerance)
                    continue;

                feat.minX = std::min(feat.minX, f.xmin);
                feat.maxX = std::max(feat.maxX, f.xmax);
                feat.minY = std::min(feat.minY, f.ymin);
                feat.maxY = std::max(feat.maxY, f.ymax);
                ++feat.faceCount;

                // Remember the face: the outline of the feature comes from its outer
                // boundary, and a pocket that is only a bounding box cannot be machined.
                faceIndices.push_back(&f);
            }

            if (feat.faceCount == 0)
                continue;

            const double w = feat.maxX - feat.minX;
            const double d = feat.maxY - feat.minY;
            const double ratio = (std::min(w, d) > 1e-9) ? (std::max(w, d) / std::min(w, d)) : 1.0;

            if (h < topZ)
            {
                // Below the top: a pocket, or a slot when it is long and narrow.
                feat.type = (ratio > 3.0) ? FeatureType::Slot : FeatureType::Pocket;
                feat.depth = topZ - h;

                if (feat.type == FeatureType::Slot)
                {
                    feat.length = std::max(w, d);
                    feat.width = std::min(w, d);
                }
            }
            else
            {
                // Above: a boss.
                feat.type = FeatureType::Boss;
                feat.depth = h - topZ;
            }

            // ---- outline ----
            //
            // The outline is the outer boundary of the largest face at this height. A
            // pocket is machined by following its outline, so a feature without one is
            // only a box to look at - this is the field the process planner and the
            // toolpath generators need.
            if (!faceIndices.empty())
            {
                const Impl::FaceInfo* biggest = faceIndices.front();
                double bestArea = 0.0;

                for (const Impl::FaceInfo* fi : faceIndices)
                {
                    const double area = (fi->xmax - fi->xmin) * (fi->ymax - fi->ymin);
                    if (area > bestArea)
                    {
                        bestArea = area;
                        biggest = fi;
                    }
                }

                const TopoDS_Wire outer = BRepTools::OuterWire(biggest->face);
                Contour outline = discretizeWire(outer, 0.05);

                if (outline.size() >= 3)
                    feat.outline = std::move(outline);
            }

            out.features.push_back(feat);
        }
    }

    // ---- free-form faces: one feature per face ----
    for (const Impl::FaceInfo& f : faces)
    {
        if (f.type == GeomAbs_Plane || f.type == GeomAbs_Cylinder)
            continue;

        // A narrow tilted face is a chamfer; anything else is a free-form surface.
        const bool tilted = std::fabs(f.nz) < 0.99 && f.type == GeomAbs_Plane;

        Feature feat;
        feat.type = tilted ? FeatureType::Chamfer : FeatureType::FreeForm;
        feat.minX = f.xmin; feat.maxX = f.xmax;
        feat.minY = f.ymin; feat.maxY = f.ymax;
        feat.minZ = f.zmin; feat.maxZ = f.zmax;
        feat.faceCount = 1;
        out.features.push_back(feat);
    }

    return out;
}

} // namespace cam
