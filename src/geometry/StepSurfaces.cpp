#include "geometry/StepSurfaces.h"

#include <algorithm>
#include <cmath>
#include <cstdio>

#include <BRepAdaptor_Surface.hxx>
#include <BRepLProp_SLProps.hxx>
#include <BRepBndLib.hxx>
#include <Bnd_Box.hxx>
#include <GeomAbs_SurfaceType.hxx>
#include <IFSelect_ReturnStatus.hxx>
#include <STEPControl_Reader.hxx>
#include <TopAbs.hxx>
#include <TopExp_Explorer.hxx>
#include <TopoDS.hxx>
#include <TopoDS_Face.hxx>
#include <gp_Dir.hxx>
#include <gp_Pnt.hxx>
#include <gp_Vec.hxx>

namespace cam {

namespace {

// True for the surface types 2.5D already handles - a plane at some height, or a vertical
// cylinder. A five-axis face is everything else: cone, sphere, torus, some general
// BSpline or surface of revolution.
bool isFreeForm(const BRepAdaptor_Surface& surf)
{
    switch (surf.GetType())
    {
    case GeomAbs_Plane:
    case GeomAbs_Cylinder:
        return false;
    default:
        return true;
    }
}

} // namespace

// ---------------------------------------------------------------------------
// OpenCASCADE is only touched here, inside the implementation. The public header
// stays clean so the surface types can be used by the test project, which does not
// link OCCT.
// ---------------------------------------------------------------------------

struct StepSurfaceImporter::Impl
{
    int uCount = 41;
    int vCount = 41;
    double minSize = 1.0;
};

StepSurfaceImporter::StepSurfaceImporter() : m_impl(new Impl) {}
StepSurfaceImporter::~StepSurfaceImporter() { delete m_impl; }

SurfaceImportResult StepSurfaceImporter::import(const std::string& filePath,
                                                int uCount,
                                                int vCount,
                                                double minSize)
{
    SurfaceImportResult res;

    if (uCount < 2 || vCount < 2)
    {
        res.error = "采样数至少 2";
        return res;
    }

    m_impl->uCount = uCount;
    m_impl->vCount = vCount;
    m_impl->minSize = minSize;

    STEPControl_Reader reader;
    const IFSelect_ReturnStatus status = reader.ReadFile(filePath.c_str());

    if (status != IFSelect_RetDone)
    {
        res.error = "无法读取 STEP 文件：" + filePath;
        return res;
    }

    reader.TransferRoots();
    const TopoDS_Shape shape = reader.OneShape();

    if (shape.IsNull())
    {
        res.error = "STEP 文件中没有几何体";
        return res;
    }

    // ---- walk every face ----
    for (TopExp_Explorer exp(shape, TopAbs_FACE); exp.More(); exp.Next())
    {
        const TopoDS_Face face = TopoDS::Face(exp.Current());

        BRepAdaptor_Surface surf(face);

        if (!isFreeForm(surf))
            continue;

        // Size gate: skip a face too small to matter. A fillet a few hundredths across is
        // geometry the toolpath cannot follow anyway.
        {
            Bnd_Box box;
            BRepBndLib::Add(face, box);

            if (box.IsVoid())
                continue;

            double xa, ya, za, xb, yb, zb;
            box.Get(xa, ya, za, xb, yb, zb);

            const double size = std::max({xb - xa, yb - ya, zb - za});
            if (size < m_impl->minSize)
                continue;
        }

        const double uFirst = surf.FirstUParameter();
        const double uLast  = surf.LastUParameter();
        const double vFirst = surf.FirstVParameter();
        const double vLast  = surf.LastVParameter();

        if (!(uLast > uFirst) || !(vLast > vFirst))
            continue;

        SurfaceGrid grid;
        grid.nu = m_impl->uCount;
        grid.nv = m_impl->vCount;
        grid.samples.reserve(static_cast<std::size_t>(grid.nu) *
                             static_cast<std::size_t>(grid.nv));

        SurfaceInfo info;
        info.valid = true;
        info.uMin = uFirst;  info.uMax = uLast;
        info.vMin = vFirst;  info.vMax = vLast;

        bool firstPoint = true;

        for (int iv = 0; iv < grid.nv; ++iv)
        {
            const double tv = static_cast<double>(iv) / (grid.nv - 1);
            const double v = vFirst + (vLast - vFirst) * tv;

            for (int iu = 0; iu < grid.nu; ++iu)
            {
                const double tu = static_cast<double>(iu) / (grid.nu - 1);
                const double u = uFirst + (uLast - uFirst) * tu;

                gp_Pnt p;
                gp_Vec du, dv;
                surf.D1(u, v, p, du, dv);

                SurfaceSample s;
                s.pos = Point3{p.X(), p.Y(), p.Z()};
                s.u = tu;
                s.v = tv;

                // Normal: the cross product of the two parameter derivatives, oriented so
                // it points "up" (positive Z). The surface's own orientation flag is not
                // enough here: a face imported from STEP may be reversed, and a toolpath
                // built from an inverted normal would tilt the tool into the material.
                gp_Vec n = du ^ dv;
                if (n.Magnitude() < 1e-12)
                    n = gp_Vec(0, 0, 1);
                n.Normalize();
                if (n.Z() < 0)
                    n.Reverse();

                s.normal = Vector3{n.X(), n.Y(), n.Z()}.normalised();

                // Curvature: the two principal curvatures at this point, from OpenCASCADE's
                // local-properties evaluator. The larger absolute value decides how dense
                // the toolpath has to be for the scallop height the operator asked for, so
                // that is the number the caller uses.
                double k1 = 0.0, k2 = 0.0;
                try
                {
                    // The face, u, v and a small tolerance - the evaluator computes both
                    // principal directions and both curvatures.
                    BRepLProp_SLProps props(surf, u, v, 2, 1e-6);
                    if (props.IsCurvatureDefined())
                    {
                        k1 = props.MinCurvature();
                        k2 = props.MaxCurvature();
                    }
                }
                catch (...)
                {
                    // A degenerate point (a pole of a sphere, an edge) has no defined
                    // curvature; a flat answer is a safe one.
                }

                s.kMin = std::min(k1, k2);
                s.kMax = std::max(k1, k2);

                grid.samples.push_back(s);

                if (firstPoint)
                {
                    firstPoint = false;
                    info.minX = info.maxX = s.pos.x;
                    info.minY = info.maxY = s.pos.y;
                    info.minZ = info.maxZ = s.pos.z;
                }
                else
                {
                    info.minX = std::min(info.minX, s.pos.x);
                    info.maxX = std::max(info.maxX, s.pos.x);
                    info.minY = std::min(info.minY, s.pos.y);
                    info.maxY = std::max(info.maxY, s.pos.y);
                    info.minZ = std::min(info.minZ, s.pos.z);
                    info.maxZ = std::max(info.maxZ, s.pos.z);
                }

                // Largest tilt of the normal from vertical, in degrees.
                const double tilt =
                    std::acos(std::clamp(s.normal.z, -1.0, 1.0)) * 180.0 / 3.14159265358979323846;
                info.maxTilt = std::max(info.maxTilt, tilt);
                info.maxCurvature = std::max(info.maxCurvature, std::fabs(s.kMax));
            }
        }

        if (grid.samples.empty())
            continue;

        res.grids.push_back(std::move(grid));
        res.infos.push_back(info);
    }

    res.ok = true;
    return res;
}

} // namespace cam