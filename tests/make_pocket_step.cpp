// Generates a small STEP file with a pocket and a hole, to test feature outlines.

#include <BRepPrimAPI_MakeBox.hxx>
#include <BRepPrimAPI_MakeCylinder.hxx>
#include <BRepAlgoAPI_Cut.hxx>
#include <BRepBuilderAPI_MakeFace.hxx>
#include <BRep_Tool.hxx>
#include <STEPControl_Writer.hxx>
#include <gp_Ax2.hxx>
#include <gp_Pnt.hxx>
#include <gp_Dir.hxx>
#include <TopoDS_Shape.hxx>

#include <cstdio>

int main(int argc, char* argv[])
{
    const char* out = argc > 1 ? argv[1] : "pocket_part.stp";

    // 80 x 50 x 16 block.
    TopoDS_Shape block = BRepPrimAPI_MakeBox(gp_Pnt(-40, -25, 0), 80, 50, 16).Shape();

    // Pocket 30 x 20, 5 deep, at the top.
    TopoDS_Shape pocket = BRepPrimAPI_MakeBox(gp_Pnt(-15, -10, 11), 30, 20, 6).Shape();
    block = BRepAlgoAPI_Cut(block, pocket).Shape();

    // A 4 mm through hole.
    const gp_Ax2 axis(gp_Pnt(25, 15, -1), gp_Dir(0, 0, 1));
    TopoDS_Shape hole = BRepPrimAPI_MakeCylinder(axis, 2.0, 20.0).Shape();
    block = BRepAlgoAPI_Cut(block, hole).Shape();

    STEPControl_Writer writer;
    writer.Transfer(block, STEPControl_AsIs);

    if (writer.Write(out) != IFSelect_RetDone)
    {
        std::fprintf(stderr, "write failed\n");
        return 1;
    }

    std::printf("wrote %s\n", out);
    return 0;
}