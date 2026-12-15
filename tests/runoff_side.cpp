// Prints the reader's moves and the toolpath points side by side around a given index.
//
// Usage: runoff_side <file.nc> <startIndex> <count>
//
// Built as a debug aid: the first mismatch of a round trip is found by number, and this
// shows the neighbourhood so the cause is visible rather than guessed.

#include <cstdio>
#include <fstream>
#include <sstream>
#include <string>

#include "gcode/GCodeReader.h"

using namespace cam;

int main(int argc, char* argv[])
{
    if (argc < 2)
    {
        std::fprintf(stderr, "usage: runoff_side <file.nc> [start] [count]\n");
        return 2;
    }

    std::ifstream in(argv[1], std::ios::binary);
    if (!in)
    {
        std::fprintf(stderr, "cannot open %s\n", argv[1]);
        return 1;
    }

    std::ostringstream os;
    os << in.rdbuf();

    const int start = (argc > 2) ? std::atoi(argv[2]) : 0;
    const int count = (argc > 3) ? std::atoi(argv[3]) : 20;

    const GCodeReadResult r = readGCode(os.str());

    std::printf("index  line   motion   x        y        z\n");
    std::printf("-----  -----  -------  -------  -------  -------\n");

    for (int i = start; i < start + count && i < static_cast<int>(r.moves.size()); ++i)
    {
        const ReadMove& m = r.moves[static_cast<std::size_t>(i)];
        std::printf("%5d  %5d  %-7s  %7.3f  %7.3f  %7.3f\n",
                    i, m.line,
                    m.motion == Motion::Rapid  ? "rapid" :
                    m.motion == Motion::Plunge ? "plunge" : "cut",
                    m.pos.x, m.pos.y, m.pos.z);
    }

    return 0;
}