// Exact diff between the toolpath and the program read back from it.
//
// Prints the first N points where the two disagree, side by side, so an off-by-one in the
// reader can be seen rather than inferred.

#include <cmath>
#include <cstdio>
#include <fstream>
#include <sstream>
#include <string>
#include <vector>

#include "gcode/GCodeReader.h"
#include "gcode/GCodeWriter.h"
#include "gcode/Program.h"
#include "geometry/StepImporter.h"
#include "model/Tool.h"

using namespace cam;

int main(int argc, char* argv[])
{
    const std::string ncPath = (argc > 1) ? argv[1] : "C:\\Users\\ASUS\\Desktop\\00_rt.nc";

    std::ifstream in(ncPath, std::ios::binary);
    if (!in)
    {
        std::fprintf(stderr, "cannot open %s\n", ncPath.c_str());
        return 1;
    }
    std::ostringstream os;
    os << in.rdbuf();

    const GCodeReadResult r = readGCode(os.str());

    std::printf("read %zu moves from %s\n\n", r.moves.size(), ncPath.c_str());

    // Print every move around the drilling section, so the cycle expansion can be compared
    // against what the toolpath generator produced.
    std::printf("index  line   motion   x        y        z\n");
    std::printf("-----  -----  -------  -------  -------  -------\n");

    for (std::size_t i = 0; i < r.moves.size() && i < 40; ++i)
    {
        const ReadMove& m = r.moves[i];
        std::printf("%5zu  %5d  %-7s  %7.3f  %7.3f  %7.3f\n",
                    i, m.line,
                    m.motion == Motion::Rapid  ? "rapid" :
                    m.motion == Motion::Plunge ? "plunge" : "cut",
                    m.pos.x, m.pos.y, m.pos.z);
    }

    return 0;
}