#include "toolpath/Playback.h"

#include <algorithm>
#include <cmath>

namespace cam {

void Playback::setPath(const AnnotatedToolpath& path)
{
    m_path = path;
    m_state.cursor  = 0.0;
    m_state.playing = false;
}

void Playback::toggle()
{
    m_state.playing = !m_state.playing;
}

void Playback::reset()
{
    m_state.cursor  = 0.0;
    m_state.playing = false;
}

void Playback::seekFraction(double f)
{
    if (m_path.size() < 2)
    {
        m_state.cursor = 0.0;
        return;
    }

    f = std::min(1.0, std::max(0.0, f));
    m_state.cursor = f * static_cast<double>(m_path.size() - 1);
}

bool Playback::finished() const
{
    if (m_path.size() < 2)
        return true;
    return m_state.cursor >= static_cast<double>(m_path.size() - 1) - 1e-9;
}

double Playback::progressFraction() const
{
    if (m_path.size() < 2)
        return 1.0;
    return m_state.cursor / static_cast<double>(m_path.size() - 1);
}

bool Playback::advance(double dtSeconds)
{
    if (!m_state.playing || m_path.size() < 2 || dtSeconds <= 0.0)
        return false;

    const double before = m_state.cursor;

    // Advance by points, not by distance: the path mixes long rapids and short
    // cutting moves, and a distance-based rate would crawl through the useful part
    // and flash past the rapids.
    m_state.cursor += dtSeconds * m_state.movesPerSecond * m_state.speed;

    const double last = static_cast<double>(m_path.size() - 1);
    if (m_state.cursor >= last)
    {
        m_state.cursor  = last;
        m_state.playing = false;    // stop at the end rather than looping
    }

    return std::fabs(m_state.cursor - before) > 1e-12;
}

ToolPosition Playback::toolPosition() const
{
    ToolPosition tp;

    if (m_path.empty())
        return tp;

    if (m_path.size() == 1)
    {
        tp.x = m_path.front().pos.x;
        tp.y = m_path.front().pos.y;
        tp.z = m_path.front().pos.z;
        tp.motion = m_path.front().motion;
        return tp;
    }

    const double last = static_cast<double>(m_path.size() - 1);
    const double c    = std::min(std::max(m_state.cursor, 0.0), last);

    const std::size_t i = static_cast<std::size_t>(std::floor(c));
    const double frac   = c - static_cast<double>(i);

    tp.index    = i;
    tp.fraction = frac;
    tp.motion   = m_path[i].motion;

    if (i + 1 >= m_path.size())
    {
        tp.x = m_path[i].pos.x;
        tp.y = m_path[i].pos.y;
        tp.z = m_path[i].pos.z;
        return tp;
    }

    // Linear interpolation between consecutive points. Sufficient for a position
    // readout; the drawn path itself uses the exact points.
    const Point3& a = m_path[i].pos;
    const Point3& b = m_path[i + 1].pos;

    tp.x = a.x + (b.x - a.x) * frac;
    tp.y = a.y + (b.y - a.y) * frac;
    tp.z = a.z + (b.z - a.z) * frac;

    return tp;
}

AnnotatedToolpath Playback::traversed() const
{
    AnnotatedToolpath out;

    if (m_path.empty())
        return out;

    const double c = std::min(m_state.cursor, static_cast<double>(m_path.size() - 1));
    const std::size_t upto = static_cast<std::size_t>(std::floor(c));

    out.reserve(upto + 2);
    for (std::size_t i = 0; i <= upto && i < m_path.size(); ++i)
        out.push_back(m_path[i]);

    // Include the interpolated position so the drawn colour changes smoothly
    // instead of jumping one whole segment at a time.
    const ToolPosition tp = toolPosition();
    if (tp.fraction > 1e-6 && upto + 1 < m_path.size())
    {
        PathPoint pp = m_path[upto + 1];
        pp.pos = Point3{tp.x, tp.y, tp.z};
        out.push_back(pp);
    }

    return out;
}

} // namespace cam