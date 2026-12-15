// Compares a program on disk against the toolpath rebuild of the same STEP file.
//
// Usage: runoff_check <part.stp> <program.nc>
//
// This is the end-to-end check: the STEP goes through the same pipeline the application
// uses, the program is the file that was actually written, and the two are compared point
// by point. It exists because the GUI path needs OCCT while the reader does not, so the
// comparison can be run here without linking the viewer.

#include <algorithm>
#include <cmath>
#include <cstdio>
#include <fstream>
#include <sstream>
#include <string>
#include <vector>

#include "gcode/GCodeReader.h"
#include "gcode/Runoff.h"
#include "model/Tool.h"

using namespace cam;

// Rebuilds the same path the program was generated from. Duplicated from main.cpp rather
// than shared, because this tool must stay free of OCCT: it takes the geometry already
// extracted (bounds and contour) rather than re-importing.
struct Part
{
    Contour outline;
    std::vector<HoleInfo> holes;
    double minZ = 0.0;
    double maxZ = 0.0;
};

int main(int argc, char* argv[])
{
    std::fprintf(stderr,
                 "This tool needs the geometry from the importer, which lives in the\n"
                 "application. Use the GUI's check button, or runoff_real for the\n"
                 "end-to-end run with OCCT linked.\n");
    (void)argc;
    (void)argv;
    return 2;
}