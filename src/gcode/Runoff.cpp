#include "gcode/Runoff.h"

#include <cmath>
#include <cstdio>
#include <algorithm>

namespace cam {

namespace {

double dist(const Point3& a, const Point3& b)
{
    return std::sqrt((a.x - b.x) * (a.x - b.x) +
                     (a.y - b.y) * (a.y - b.y) +
                     (a.z - b.z) * (a.z - b.z));
}

} // namespace

RunoffReport compareRunoff(const AnnotatedToolpath& expected,
                           const GCodeReadResult&   actual,
                           double                   tolerance)
{
    RunoffReport rep;

    // The path includes its start point; the reader's move list does too, because the first
    // positioning move is recorded.
    rep.expectedPoints = expected.size();
    rep.actualPoints   = actual.moves.size();

    if (expected.size() != actual.moves.size())
    {
        rep.ok = false;

        RunoffMismatch m;
        m.what = "number of moves differs";
        rep.mismatches.push_back(m);
    }

    const std::size_t n = std::min(expected.size(), actual.moves.size());

    for (std::size_t i = 0; i < n; ++i)
    {
        const PathPoint& e = expected[i];
        const ReadMove&  a = actual.moves[i];

        const double d = dist(e.pos, a.pos);
        rep.worstDeviation = std::max(rep.worstDeviation, d);

        if (d > tolerance)
        {
            RunoffMismatch m;
            m.index    = static_cast<int>(i);
            m.line     = a.line;
            m.what     = "position differs";
            m.expected = e.pos;
            m.actual   = a.pos;
            rep.mismatches.push_back(m);

            if (rep.mismatches.size() >= 50)
                break;
        }

        // A move that changed between rapid and feed changes what the machine does even when
        // the points agree: a cut promoted to a rapid flies through material, and a rapid
        // demoted to a cut drags at feed rate through air.
        const bool eRapid = (e.motion == Motion::Rapid);
        const bool aRapid = (a.motion == Motion::Rapid);

        if (i > 0 && eRapid != aRapid)
        {
            ++rep.motionMismatches;

            RunoffMismatch m;
            m.index    = static_cast<int>(i);
            m.line     = a.line;
            m.what     = eRapid ? "expected rapid, program has a feed move"
                                : "expected feed, program has a rapid";
            m.expected = e.pos;
            m.actual   = a.pos;
            rep.mismatches.push_back(m);
        }
    }

    if (!rep.mismatches.empty())
        rep.ok = false;

    // ---- summary ----
    char buf[512];

    if (rep.ok)
    {
        std::snprintf(buf, sizeof(buf),
                      "%zu 个移动点全部一致，最大偏差 %.3f mm",
                      rep.expectedPoints, rep.worstDeviation);
    }
    else
    {
        std::snprintf(buf, sizeof(buf),
                      "%zu 处差异（刀路 %zu 点，文件 %zu 点，最大偏差 %.3f mm，"
                      "%d 处运动类型改变）",
                      rep.mismatches.size(), rep.expectedPoints, rep.actualPoints,
                      rep.worstDeviation, rep.motionMismatches);
    }

    rep.summary = buf;
    return rep;
}

} // namespace cam