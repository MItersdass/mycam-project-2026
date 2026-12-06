#include "geometry/StepImporter.h"

#include <algorithm>
#include <cmath>
#include <sstream>

// OpenCASCADE
#include <BRepAdaptor_Curve.hxx>
#include <BRepAdaptor_Surface.hxx>
#include <BRepBndLib.hxx>
#include <BRepTools.hxx>
#include <BRepTools_WireExplorer.hxx>
#include <BRep_Builder.hxx>
#include <Bnd_Box.hxx>
#include <GCPnts_QuasiUniformDeflection.hxx>
#include <IFSelect_ReturnStatus.hxx>
#include <STEPControl_Reader.hxx>
#include <TopAbs.hxx>
#include <TopExp_Explorer.hxx>
#include <TopoDS.hxx>
#include <TopoDS_Edge.hxx>
#include <TopoDS_Face.hxx>
#include <TopoDS_Wire.hxx>
#include <gp_Dir.hxx>
#include <gp_Pln.hxx>
#include <gp_Pnt.hxx>

namespace cam {

// ---------------------------------------------------------------------------
// Implementation
// ---------------------------------------------------------------------------
struct StepImporter::Impl
{
    STEPControl_Reader reader;
    bool               loaded = false;

    double minZ = 0.0;
    double maxZ = 0.0;
};

StepImporter::StepImporter()
    : m_impl(new Impl())
{
}

StepImporter::~StepImporter()
{
    delete m_impl;
}

// ---------------------------------------------------------------------------
// Helpers
// ---------------------------------------------------------------------------

namespace {

// Discretises one wire into a 2D polyline.
//
// IMPORTANT: the edges of a wire must be visited in *connection* order, not in
// storage order. TopExp_Explorer returns edges in arbitrary order, which
// produces a self-crossing polyline. BRepTools_WireExplorer walks the wire
// following the topological connection instead, and honours each edge's
// orientation, so reversed edges are appended back to front.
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

        // Skip the first sample of every edge except the first one: it repeats
        // the previous edge's last point.
        const int first = result.empty() ? 1 : 2;

        if (!reversed)
        {
            for (int i = first; i <= n; ++i)
            {
                const gp_Pnt p = sampler.Value(i);
                result.push_back(Point2{p.X(), p.Y()});
            }
        }
        else
        {
            // Walk the edge backwards so the point order follows the wire.
            const int last = result.empty() ? n : n - 1;
            for (int i = last; i >= 1; --i)
            {
                const gp_Pnt p = sampler.Value(i);
                result.push_back(Point2{p.X(), p.Y()});
            }
        }
    }

    // Drop the duplicated closing point; Contour is implicitly closed.
    while (result.size() > 1)
    {
        const Point2& a = result.front();
        const Point2& b = result.back();
        if (std::fabs(a.x - b.x) < 1e-9 && std::fabs(a.y - b.y) < 1e-9)
            result.pop_back();
        else
            break;
    }

    return removeDuplicates(result);
}

// True when the planar face is parallel to XY (normal along +/-Z).
bool isHorizontalFace(const TopoDS_Face& face)
{
    BRepAdaptor_Surface surf(face);
    if (surf.GetType() != GeomAbs_Plane)
        return false;

    const gp_Dir n = surf.Plane().Axis().Direction();
    return std::fabs(std::fabs(n.Z()) - 1.0) < 1e-6;
}

// The Z height of a horizontal planar face.
double faceZ(const TopoDS_Face& face)
{
    BRepAdaptor_Surface surf(face);
    return surf.Plane().Location().Z();
}

} // namespace

// ---------------------------------------------------------------------------
// Import
// ---------------------------------------------------------------------------
StepImportResult StepImporter::import(const std::string& filePath,
                                      double zPlane,
                                      double zTolerance,
                                      double deflection)
{
    StepImportResult res;

    if (!m_impl)
    {
        res.error = "importer not initialised";
        return res;
    }

    // ---- read the file ----
    //
    // A fresh reader per call is required. STEPControl_Reader keeps session and
    // model state from the previous ReadFile(), and calling ReadFile() twice on
    // the same reader mixes the two models: the second TransferRoots() then walks
    // dangling handles and the process crashes inside OCCT.
    //
    // The UI relies on this: it retries the import at a different Z plane when the
    // first attempt finds no face, so two calls on one importer are normal.
    m_impl->reader = STEPControl_Reader();
    m_impl->loaded = false;

    const IFSelect_ReturnStatus status = m_impl->reader.ReadFile(filePath.c_str());
    if (status != IFSelect_RetDone)
    {
        std::ostringstream os;
        os << "STEPControl_Reader::ReadFile failed with status " << static_cast<int>(status)
           << " (1=RetVoid 2=RetFail 3=RetStop). "
           << "Check that the path exists and the file is a valid STEP document.";
        res.error = os.str();
        return res;
    }

    const Standard_Integer nRoots = m_impl->reader.NbRootsForTransfer();
    if (nRoots <= 0)
    {
        res.error = "STEP file contains no transferable roots";
        return res;
    }

    m_impl->reader.TransferRoots();
    const TopoDS_Shape shape = m_impl->reader.OneShape();
    m_impl->loaded = true;

    if (shape.IsNull())
    {
        res.error = "STEP transfer produced a null shape";
        return res;
    }

    // ---- bounding box ----
    {
        Bnd_Box box;
        BRepBndLib::Add(shape, box);
        if (!box.IsVoid())
        {
            double xmin, ymin, zmin, xmax, ymax, zmax;
            box.Get(xmin, ymin, zmin, xmax, ymax, zmax);
            m_impl->minZ = zmin;
            m_impl->maxZ = zmax;
        }
        res.minZ = m_impl->minZ;
        res.maxZ = m_impl->maxZ;
    }

    // ---- locate the horizontal plane to cut at ----
    double bestZ = 0.0;
    bool   found = false;

    for (TopExp_Explorer ex(shape, TopAbs_FACE); ex.More(); ex.Next())
    {
        ++res.faceCount;
        const TopoDS_Face& face = TopoDS::Face(ex.Current());

        if (!isHorizontalFace(face))
            continue;

        ++res.planeFaceCount;
        const double z = faceZ(face);
        if (std::fabs(z - zPlane) <= zTolerance)
        {
            if (!found || z > bestZ)
            {
                bestZ = z;
                found = true;
            }
        }
    }

    if (!found)
    {
        std::ostringstream os;
        os << "no horizontal planar face found near Z=" << zPlane
           << " (model Z range " << m_impl->minZ << " .. " << m_impl->maxZ
           << ", " << res.planeFaceCount << " horizontal faces present)";
        res.error = os.str();
        return res;
    }

    // ---- extract loops from the faces at bestZ ----
    for (TopExp_Explorer ex(shape, TopAbs_FACE); ex.More(); ex.Next())
    {
        const TopoDS_Face& face = TopoDS::Face(ex.Current());
        if (!isHorizontalFace(face))
            continue;
        if (std::fabs(faceZ(face) - bestZ) > zTolerance)
            continue;

        const TopoDS_Wire outer = BRepTools::OuterWire(face);

        ContourLoop loop;
        loop.points  = discretizeWire(outer, deflection);
        loop.isOuter = true;
        if (loop.points.size() >= 3)
        {
            loop.area = std::fabs(signedArea2(loop.points)) * 0.5;
            res.loops.push_back(loop);
        }

        // Inner boundaries (holes): every wire except the outer one.
        for (TopExp_Explorer wex(face, TopAbs_WIRE); wex.More(); wex.Next())
        {
            const TopoDS_Wire& w = TopoDS::Wire(wex.Current());
            if (w.IsSame(outer))
                continue;

            ContourLoop hole;
            hole.points  = discretizeWire(w, deflection);
            hole.isOuter = false;
            if (hole.points.size() >= 3)
            {
                hole.area = std::fabs(signedArea2(hole.points)) * 0.5;
                res.loops.push_back(hole);
            }
        }
    }

    if (res.loops.empty())
    {
        res.error = "horizontal face found but no usable contour could be extracted";
        return res;
    }

    // Largest outer loop first: that is what the operator usually wants.
    std::stable_sort(res.loops.begin(), res.loops.end(),
                     [](const ContourLoop& a, const ContourLoop& b) { return a.area > b.area; });

    res.ok = true;
    return res;
}

void StepImporter::boundingZRange(double* minZ, double* maxZ) const
{
    if (minZ) *minZ = m_impl ? m_impl->minZ : 0.0;
    if (maxZ) *maxZ = m_impl ? m_impl->maxZ : 0.0;
}

} // namespace cam