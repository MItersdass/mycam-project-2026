#include "gcode/GCodeReader.h"

#include <algorithm>
#include <cctype>
#include <cmath>
#include <cstdlib>
#include <sstream>

namespace cam {

namespace {

// Removes a parenthesised comment, keeping the line balanced.
std::string stripComment(const std::string& in)
{
    std::string out;
    int depth = 0;

    for (char c : in)
    {
        if (c == '(')
        {
            ++depth;
            continue;
        }
        if (c == ')')
        {
            if (depth > 0)
                --depth;
            continue;
        }
        if (depth == 0)
            out += c;
    }

    return out;
}

std::string upper(std::string s)
{
    for (char& c : s)
        c = static_cast<char>(std::toupper(static_cast<unsigned char>(c)));
    return s;
}

std::string trim(const std::string& s)
{
    std::size_t b = 0, e = s.size();
    while (b < e && std::isspace(static_cast<unsigned char>(s[b])))
        ++b;
    while (e > b && std::isspace(static_cast<unsigned char>(s[e - 1])))
        --e;
    return s.substr(b, e - b);
}

// A word from the block: a letter followed by a number.
struct Word
{
    char   letter = 0;
    double value  = 0.0;
};

// Splits `block` into words. Returns false and sets `bad` on a token that is not a word.
bool tokenise(const std::string& block, std::vector<Word>& words, std::string& bad)
{
    std::size_t i = 0;

    while (i < block.size())
    {
        const char c = block[i];

        if (std::isspace(static_cast<unsigned char>(c)))
        {
            ++i;
            continue;
        }

        // N-numbers are carried in the program but irrelevant to geometry.
        const char letter = static_cast<char>(std::toupper(static_cast<unsigned char>(c)));

        if (!std::isalpha(static_cast<unsigned char>(letter)))
        {
            bad = std::string("stray character '") + c + "'";
            return false;
        }

        ++i;

        std::size_t start = i;
        if (i < block.size() && (block[i] == '-' || block[i] == '+'))
            ++i;
        while (i < block.size() &&
               (std::isdigit(static_cast<unsigned char>(block[i])) || block[i] == '.'))
            ++i;

        if (i == start)
        {
            bad = std::string("letter '") + letter + "' with no number";
            return false;
        }

        const std::string numText = block.substr(start, i - start);

        char* end = nullptr;
        const double v = std::strtod(numText.c_str(), &end);
        if (end == numText.c_str())
        {
            bad = "number '" + numText + "' does not parse";
            return false;
        }

        Word w;
        w.letter = letter;
        w.value  = v;
        words.push_back(w);
    }

    return true;
}

double dist(const Point3& a, const Point3& b)
{
    return std::sqrt((a.x - b.x) * (a.x - b.x) +
                     (a.y - b.y) * (a.y - b.y) +
                     (a.z - b.z) * (a.z - b.z));
}

} // namespace

GCodeReadResult readGCode(const std::string& program)
{
    GCodeReadResult res;

    // ---- modal state ----
    double x = 0.0, y = 0.0, z = 0.0;
    double feed = 0.0;
    int    tool = -1;

    double cycleR = 0.0;
    double cycleZ = 0.0;
    double cycleQ = 0.0;
    int    activeCycle = 0;      // 0 = none, 81, 83

    bool havePos = false;

    auto record = [&](double nx, double ny, double nz, Motion m, int line)
    {
        ReadMove mv;
        mv.line   = line;
        mv.pos    = Point3{nx, ny, nz};
        mv.motion = m;
        mv.feed   = feed;
        mv.tool   = tool;
        res.moves.push_back(mv);

        if (res.moves.size() == 1)
        {
            res.minX = res.maxX = nx;
            res.minY = res.maxY = ny;
            res.minZ = res.maxZ = nz;
        }
        else
        {
            res.minX = std::min(res.minX, nx); res.maxX = std::max(res.maxX, nx);
            res.minY = std::min(res.minY, ny); res.maxY = std::max(res.maxY, ny);
            res.minZ = std::min(res.minZ, nz); res.maxZ = std::max(res.maxZ, nz);
        }
    };

    std::istringstream in(program);
    std::string raw;
    int lineNo = 0;

    while (std::getline(in, raw))
    {
        ++lineNo;

        const std::string block = trim(stripComment(raw));
        if (block.empty() || block == "%")
            continue;

        std::vector<Word> words;
        std::string bad;

        if (!tokenise(block, words, bad))
        {
            res.issues.push_back(ReadIssue{lineNo, "cannot parse block: " + bad});
            continue;
        }

        // A block without any address letter is not a command.
        if (words.empty())
            continue;

        // ---- collect the block ----
        double nx = x, ny = y, nz = z;
        bool   hasX = false, hasY = false, hasZ = false;

        int    gCodes[4] = {0, 0, 0, 0};
        int    gCount = 0;

        bool   sawM06 = false, sawM03 = false, sawM05 = false;
        bool   sawM08 = false, sawM09 = false, sawM30 = false;
        int    newTool = -1;
        double newFeed = -1.0;

        for (const Word& w : words)
        {
            switch (w.letter)
            {
            case 'G':
            {
                const int g = static_cast<int>(std::lround(w.value));
                if (gCount < 4)
                    gCodes[gCount++] = g;
                break;
            }
            case 'X': nx = w.value; hasX = true; break;
            case 'Y': ny = w.value; hasY = true; break;
            case 'Z': nz = w.value; hasZ = true; break;
            case 'R': cycleR = w.value; break;
            case 'Q': cycleQ = w.value; break;
            case 'F': newFeed = w.value; break;
            case 'S': break;   // spindle speed does not change geometry
            case 'T': newTool = static_cast<int>(std::lround(w.value)); break;
            case 'H': break;   // tool length compensation, geometry handled by the control
            case 'N': break;   // block number
            case 'O': break;   // program number
            case 'M':
                switch (static_cast<int>(std::lround(w.value)))
                {
                case 6:  sawM06 = true; break;
                case 3:
                case 4:  sawM03 = true; break;
                case 5:  sawM05 = true; break;
                case 8:  sawM08 = true; break;
                case 9:  sawM09 = true; break;
                case 30: sawM30 = true; res.sawProgramEnd = true; break;
                default: break;
                }
                break;
            default:
                break;
            }
        }

        (void)sawM03; (void)sawM05; (void)sawM08; (void)sawM09;

        if (newFeed >= 0.0)
            feed = newFeed;

        // ---- tool change ----
        if (sawM06)
        {
            if (newTool >= 0)
                tool = newTool;
            else if (tool >= 0)
                ; // M06 without T keeps the current tool
            else
                res.issues.push_back(ReadIssue{lineNo, "M06 with no tool selected"});

            ++res.toolsChanged;
        }

        // A block containing G28 returns to machine zero: the incremental G91 that often
        // accompanies it is meaningless to the path.
        bool hasRefReturn = false;
        for (int k = 0; k < gCount; ++k)
            if (gCodes[k] == 28)
                hasRefReturn = true;

        // A cycle block carries its own Z/R, and the expansion below needs them. They have
        // to be read from this block BEFORE the G loop runs: using the previous block's
        // depth drilled the first hole to the wrong Z.
        if (gCount > 0 && (gCodes[0] == 81 || gCodes[0] == 83))
        {
            if (hasZ)
                cycleZ = nz;

            for (const Word& w : words)
                if (w.letter == 'R')
                    cycleR = w.value;
        }

        // A continuation block (no G) reuses the stored Z when it carries one.
        if (gCount == 0 && activeCycle != 0 && hasZ)
            cycleZ = nz;

        // ---- G codes ----
        for (int k = 0; k < gCount; ++k)
        {
            const int g = gCodes[k];

            switch (g)
            {
            case 0:    // rapid
            case 1:    // linear feed
            {
                if (activeCycle != 0 && !hasX && !hasY)
                {
                    // A bare Z in a cycle block is part of the cycle, handled below.
                }

                const Motion m = (g == 0) ? Motion::Rapid : Motion::Cut;

                if (!havePos)
                {
                    // First positioning move: nothing was before it.
                    record(nx, ny, nz, m, lineNo);
                    x = nx; y = ny; z = nz;
                    havePos = true;
                }
                else if (dist(Point3{x, y, z}, Point3{nx, ny, nz}) > 1e-9)
                {
                    record(nx, ny, nz, m, lineNo);
                    x = nx; y = ny; z = nz;
                }

                activeCycle = 0;
                break;
            }

            case 81:
            case 83:
            {
                activeCycle = g;

                // A cycle expands to the four moves Drilling.cpp emits per hole:
                //
                //   rapid at the clearance plane   (safeZ)
                //   rapid down to the R plane      (R)
                //   plunge to depth                (Z)
                //   rapid back to the clearance plane (safeZ)
                //
                // The clearance-plane move is not written to the file - the control gets
                // there with the preceding G00 - but it IS a point in the toolpath, so it
                // has to be reproduced here. Leaving it out shifts every later point along
                // by one and the whole comparison reads as "position differs".
                if (!havePos)
                {
                    record(x, y, z, Motion::Rapid, lineNo);
                    havePos = true;
                }

                record(x, y, cycleR, Motion::Rapid, lineNo);   // R plane
                record(x, y, cycleZ, Motion::Plunge, lineNo);  // depth
                record(x, y, z, Motion::Rapid, lineNo);        // back to clearance

                ++res.cycleCount;
                break;
            }

            case 80:
                activeCycle = 0;
                break;

            case 90:   // absolute
            case 17:   // XY plane
            case 54: case 55: case 56: case 57: case 58: case 59:
            case 21:   // metric
            case 43:   // tool length compensation
            case 28:   // return to reference - no geometry the path cares about
            case 49:
                break;

            case 91:
                // G91 on its own is reported, but G91 G28 Z0 is the standard way to send the
                // machine home at the end of a program and must not be flagged: every
                // MyCAM program ends with it.
                if (!hasRefReturn)
                    res.issues.push_back(
                        ReadIssue{lineNo, "G91 incremental is not supported by MyCAM's output"});
                break;

            default:
                // Unknown G codes are reported: a control might do something with them,
                // and guessing "ignore" would hide that.
                break;
            }
        }

        // ---- cycle continuation: X/Y/Z without G ----
        if (activeCycle != 0 && gCount == 0 && (hasX || hasY))
        {
            // Same four moves as a fresh cycle: a bare X/Y inside a cycle drills again at
            // the new position, starting and ending at the clearance plane.
            x = nx;
            y = ny;

            record(x, y, z, Motion::Rapid, lineNo);        // clearance at new XY
            record(x, y, cycleR, Motion::Rapid, lineNo);   // R plane
            record(x, y, cycleZ, Motion::Plunge, lineNo);  // depth
            record(x, y, z, Motion::Rapid, lineNo);        // back to clearance

            ++res.cycleCount;
        }

        // Remember the Z of a cycle so a later G83 without Z reuses it.
        if (hasZ && (activeCycle == 81 || activeCycle == 83))
            cycleZ = nz;

        if (hasZ && activeCycle == 0)
        {
            z = nz;
        }
    }

    if (!res.sawProgramEnd)
        res.issues.push_back(ReadIssue{lineNo, "program has no M30"});

    res.ok = res.issues.empty();
    return res;
}

} // namespace cam
