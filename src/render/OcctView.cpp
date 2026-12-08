#include "render/OcctView.h"

#include <QMouseEvent>
#include <QPainter>
#include <QPainterPath>
#include <QWheelEvent>

#include <algorithm>
#include <cmath>

namespace {
constexpr double kPi = 3.14159265358979323846;
} // namespace

namespace cam {

ContourPreview::ContourPreview(QWidget* parent)
    : QWidget(parent)
{
    setMinimumSize(420, 320);
    setMouseTracking(true);
    setFocusPolicy(Qt::WheelFocus);
    setAutoFillBackground(true);

    QPalette pal = palette();
    pal.setColor(QPalette::Window, QColor(28, 30, 34));
    setPalette(pal);
}

void ContourPreview::setContour(const Contour& contour)
{
    m_contour.clear();
    m_contour.reserve(static_cast<int>(contour.size()));
    for (const Point2& p : contour)
        m_contour.append(QPointF(p.x, p.y));

    computeBounds();
    fitToData();
    update();
}

void ContourPreview::setHoles(const std::vector<Contour>& holes)
{
    m_holes.clear();
    m_holes.reserve(static_cast<int>(holes.size()));

    for (const Contour& h : holes)
    {
        QVector<QPointF> loop;
        loop.reserve(static_cast<int>(h.size()));
        for (const Point2& p : h)
            loop.append(QPointF(p.x, p.y));
        if (loop.size() >= 2)
            m_holes.append(loop);
    }

    computeBounds();
    fitToData();
    update();
}

void ContourPreview::setHolesVisible(bool visible)
{
    if (m_holesVisible == visible)
        return;
    m_holesVisible = visible;
    update();
}

void ContourPreview::setToolpath(const Toolpath& path)
{
    // Without motion information every segment is treated as a cut. Callers that
    // know better should use setAnnotatedToolpath().
    AnnotatedToolpath annotated;
    annotated.reserve(path.size());
    for (const Point3& p : path)
        annotated.push_back(PathPoint{p, Motion::Cut});

    setAnnotatedToolpath(annotated);
}

void ContourPreview::setAnnotatedToolpath(const AnnotatedToolpath& path)
{
    m_path.clear();
    m_rapids.clear();
    m_segmentIsRapid.clear();

    if (path.empty())
    {
        computeBounds();
        fitToData();
        update();
        return;
    }

    m_path.reserve(static_cast<int>(path.size()));

    // Collapse consecutive duplicate XY positions so the preview does not show
    // vertical plunge/retract moves as stacked points.
    //
    // m_segmentIsRapid is kept at exactly the same length as m_path, holding for
    // each point whether the move that REACHED it was a rapid. The first point
    // has no incoming move and is marked false. Keeping the two arrays in step is
    // what makes the drawing loop below able to look up m_segmentIsRapid[i]
    // directly; an off-by-one here silently paints rapids as if they were cuts.
    m_path.append(QPointF(path.front().pos.x, path.front().pos.y));
    m_segmentIsRapid.append(false);

    for (std::size_t i = 0; i < path.size(); ++i)
    {
        const PathPoint& pp = path[i];
        const QPointF q(pp.pos.x, pp.pos.y);

        if (i == 0)
            continue;

        const PathPoint& prev = path[i - 1];
        const QPointF prevQ(prev.pos.x, prev.pos.y);
        const double d = std::hypot(q.x() - prevQ.x(), q.y() - prevQ.y());

        // A pure vertical move (plunge / retract) has no XY extent: the preview
        // cannot show it, so it contributes nothing. It is dropped here rather
        // than appended with a flag, because a point with no XY extent would draw
        // a zero-length line at the current position.
        if (d < 1e-9)
            continue;

        // An arc move must be drawn as a curve. Adding only its endpoint would
        // show a circular hole as a coarse polygon, which is exactly what the
        // G02/G03 output was meant to avoid.
        if (pp.isArc)
        {
            const double cx = pp.arc.center.x;
            const double cy = pp.arc.center.y;

            double a0 = std::atan2(prevQ.y() - cy, prevQ.x() - cx);
            double a1 = std::atan2(q.y() - cy, q.x() - cx);

            // Signed sweep in the arc's own direction.
            double sweep = a1 - a0;
            if (pp.arc.clockwise)
            {
                while (sweep > 0.0)         sweep -= 2.0 * kPi;
                while (sweep <= -2.0 * kPi) sweep += 2.0 * kPi;
            }
            else
            {
                while (sweep < 0.0)         sweep += 2.0 * kPi;
                while (sweep >= 2.0 * kPi)  sweep -= 2.0 * kPi;
            }

            const double radius = std::hypot(prevQ.x() - cx, prevQ.y() - cy);

            // ~4 degrees per display segment: smooth at any zoom the preview uses.
            const int steps = std::max(4, static_cast<int>(std::fabs(sweep) / (kPi / 45.0)));
            for (int s = 1; s < steps; ++s)
            {
                const double a = a0 + sweep * s / steps;
                m_path.append(QPointF(cx + radius * std::cos(a),
                                      cy + radius * std::sin(a)));
                m_segmentIsRapid.append(false);
            }

            m_path.append(q);
            m_segmentIsRapid.append(false);
            continue;
        }

        m_path.append(q);
        m_segmentIsRapid.append(pp.motion == Motion::Rapid);
    }

    // Invariant: the two arrays must stay index-aligned. A mismatch would make
    // the drawing loop read the wrong flag and paint rapids as cuts.
    Q_ASSERT(m_path.size() == m_segmentIsRapid.size());
    if (m_path.size() != m_segmentIsRapid.size())
    {
        qWarning("ContourPreview: path/flag size mismatch (%lld vs %lld)",
                 static_cast<long long>(m_path.size()),
                 static_cast<long long>(m_segmentIsRapid.size()));
        m_segmentIsRapid.resize(m_path.size());
    }

    computeBounds();
    fitToData();
    update();
}

void ContourPreview::setRapidsVisible(bool visible)
{
    if (m_rapidsVisible == visible)
        return;
    m_rapidsVisible = visible;
    update();
}

// ---------------------------------------------------------------------------
// Playback overlay
// ---------------------------------------------------------------------------
void ContourPreview::setSimulationOverlay(const AnnotatedToolpath& traversed,
                                          bool                     showTool,
                                          double                   toolX,
                                          double                   toolY,
                                          double                   toolZ,
                                          double                   toolRadius)
{
    m_simTraversed.clear();
    m_simTraversed.reserve(static_cast<int>(traversed.size()));
    m_simSegIsRapid.clear();
    m_simSegIsRapid.reserve(static_cast<int>(traversed.size()));

    // The first point has no incoming move.
    m_simTraversed.append(QPointF(traversed.empty() ? 0.0 : traversed.front().pos.x,
                                  traversed.empty() ? 0.0 : traversed.front().pos.y));
    m_simSegIsRapid.append(false);

    for (std::size_t i = 1; i < traversed.size(); ++i)
    {
        m_simTraversed.append(QPointF(traversed[i].pos.x, traversed[i].pos.y));
        m_simSegIsRapid.append(traversed[i].motion == Motion::Rapid);
    }

    Q_ASSERT(m_simTraversed.size() == m_simSegIsRapid.size());

    m_simShowTool   = showTool;
    m_simToolX      = toolX;
    m_simToolY      = toolY;
    m_simToolZ      = toolZ;
    m_simToolRadius = toolRadius;

    update();
}

void ContourPreview::clearSimulationOverlay()
{
    m_simTraversed.clear();
    m_simShowTool = false;
    update();
}

void ContourPreview::setLeftoverRegions(const std::vector<Contour>& regions)
{
    m_leftover.clear();
    m_leftover.reserve(static_cast<int>(regions.size()));

    for (const Contour& c : regions)
    {
        if (c.size() < 3)
            continue;

        QVector<QPointF> poly;
        poly.reserve(static_cast<int>(c.size()));
        for (const Point2& p : c)
            poly.append(QPointF(p.x, p.y));

        m_leftover.append(poly);
    }

    update();
}

void ContourPreview::setLeftoverVisible(bool visible)
{
    if (m_leftoverVisible == visible)
        return;
    m_leftoverVisible = visible;
    update();
}

void ContourPreview::computeBounds()
{
    m_hasData = false;

    auto extend = [this](const QVector<QPointF>& pts)
    {
        for (const QPointF& p : pts)
        {
            if (!m_hasData)
            {
                m_minX = m_maxX = p.x();
                m_minY = m_maxY = p.y();
                m_hasData = true;
            }
            else
            {
                m_minX = std::min(m_minX, p.x());
                m_maxX = std::max(m_maxX, p.x());
                m_minY = std::min(m_minY, p.y());
                m_maxY = std::max(m_maxY, p.y());
            }
        }
    };

    extend(m_contour);
    for (const QVector<QPointF>& loop : m_holes)
        extend(loop);
    extend(m_path);

    if (m_hasData && (m_maxX - m_minX) < 1e-9 && (m_maxY - m_minY) < 1e-9)
    {
        m_minX -= 10.0; m_maxX += 10.0;
        m_minY -= 10.0; m_maxY += 10.0;
    }
}

void ContourPreview::fitToData()
{
    if (!m_hasData || width() <= 0 || height() <= 0)
        return;

    const double w = std::max(m_maxX - m_minX, 1e-6);
    const double h = std::max(m_maxY - m_minY, 1e-6);

    const double margin = 40.0;
    const double sx = (width()  - margin) / w;
    const double sy = (height() - margin) / h;

    m_scale  = std::min(sx, sy);
    m_origin = QPointF((m_minX + m_maxX) * 0.5, (m_minY + m_maxY) * 0.5);
}

QPointF ContourPreview::toScreen(const QPointF& world) const
{
    // Y is flipped: world Y up, screen Y down.
    const double cx = width()  * 0.5;
    const double cy = height() * 0.5;
    return QPointF(cx + (world.x() - m_origin.x()) * m_scale,
                   cy - (world.y() - m_origin.y()) * m_scale);
}

QPointF ContourPreview::toWorld(const QPointF& screen) const
{
    const double cx = width()  * 0.5;
    const double cy = height() * 0.5;
    return QPointF(m_origin.x() + (screen.x() - cx) / m_scale,
                   m_origin.y() - (screen.y() - cy) / m_scale);
}

void ContourPreview::paintEvent(QPaintEvent* /*event*/)
{
    // Nothing to paint while this widget is not the visible page.
    //
    // paintEvent can still be delivered (or the widget still be mapped) while the
    // stacked widget shows the 3D page. This widget's first act is a full-rectangle
    // fill, and the 3D page is a NATIVE window that Qt does not clip sibling painting
    // against - so one stray repaint here paints 2D content straight over the OCCT
    // view. Bailing out early is what keeps the two from fighting over the same
    // pixels.
    if (!isVisible())
        return;

    QPainter p(this);
    p.setRenderHint(QPainter::Antialiasing, true);
    p.fillRect(rect(), QColor(28, 30, 34));

    // ---- grid every 10 mm ----
    if (m_hasData)
    {
        const double stepWorld = 10.0;
        const double left  = toWorld(QPointF(0, 0)).x();
        const double right = toWorld(QPointF(width(), 0)).x();
        const double top   = toWorld(QPointF(0, 0)).y();
        const double bot   = toWorld(QPointF(0, height())).y();

        p.setPen(QPen(QColor(48, 52, 58), 1.0));
        for (double x = std::floor(left / stepWorld) * stepWorld; x <= right; x += stepWorld)
        {
            const QPointF a = toScreen(QPointF(x, 0));
            p.drawLine(QPointF(a.x(), 0), QPointF(a.x(), height()));
        }
        for (double y = std::floor(bot / stepWorld) * stepWorld; y <= top; y += stepWorld)
        {
            const QPointF a = toScreen(QPointF(0, y));
            p.drawLine(QPointF(0, a.y()), QPointF(width(), a.y()));
        }

        // ---- axes at world origin ----
        p.setPen(QPen(QColor(80, 86, 96), 1.4));
        const QPointF o = toScreen(QPointF(0, 0));
        p.drawLine(QPointF(0, o.y()), QPointF(width(), o.y()));
        p.drawLine(QPointF(o.x(), 0), QPointF(o.x(), height()));
    }

    // ---- holes: drawn as dashed loops, and punched out of the filled area ----
    if (m_holesVisible && !m_holes.isEmpty())
    {
        // Build every hole as a path so the fill of the part can be subtracted.
        QVector<QPainterPath> holePaths;
        holePaths.reserve(m_holes.size());

        for (const QVector<QPointF>& loop : m_holes)
        {
            if (loop.size() < 2)
                continue;

            QPainterPath hp;
            hp.moveTo(toScreen(loop.front()));
            for (int i = 1; i < loop.size(); ++i)
                hp.lineTo(toScreen(loop[i]));
            hp.closeSubpath();
            holePaths.append(hp);
        }

        // Dashed outline: an unmachined hole should read as "not cut yet".
        p.setBrush(Qt::NoBrush);
        QPen dashPen(QColor(232, 160, 72), 1.5, Qt::DashLine);
        dashPen.setDashPattern({5.0, 4.0});
        p.setPen(dashPen);
        for (const QPainterPath& hp : holePaths)
            p.drawPath(hp);
    }

    // ---- part contour ----
    if (m_contour.size() >= 2)
    {
        QPainterPath path;
        path.moveTo(toScreen(m_contour.front()));
        for (int i = 1; i < m_contour.size(); ++i)
            path.lineTo(toScreen(m_contour[i]));
        path.closeSubpath();

        // filled area hint, with holes subtracted via the even-odd rule
        QPainterPath filled = path;
        if (m_holesVisible)
        {
            for (const QVector<QPointF>& loop : m_holes)
            {
                if (loop.size() < 2)
                    continue;
                QPainterPath hp;
                hp.moveTo(toScreen(loop.front()));
                for (int i = 1; i < loop.size(); ++i)
                    hp.lineTo(toScreen(loop[i]));
                hp.closeSubpath();
                filled = filled.subtracted(hp);
            }
        }

        p.setPen(Qt::NoPen);
        p.setBrush(QColor(120, 128, 140, 40));
        p.drawPath(filled);

        p.setBrush(Qt::NoBrush);
        p.setPen(QPen(QColor(190, 196, 206), 2.0));
        p.drawPath(path);
    }

    // ---- uncut material ----
    //
    // Drawn before the toolpath so the path stays readable on top. A hatched red
    // fill reads as "danger" without hiding the geometry underneath.
    if (m_leftoverVisible && !m_leftover.isEmpty())
    {
        for (const QVector<QPointF>& poly : m_leftover)
        {
            if (poly.size() < 3)
                continue;

            QPainterPath pp;
            pp.moveTo(toScreen(poly.front()));
            for (int i = 1; i < poly.size(); ++i)
                pp.lineTo(toScreen(poly[i]));
            pp.closeSubpath();

            p.setPen(QPen(QColor(230, 80, 70), 1.2));
            p.setBrush(QBrush(QColor(230, 80, 70, 90), Qt::BDiagPattern));
            p.drawPath(pp);
        }
        p.setBrush(Qt::NoBrush);
    }

    // ---- tool centre path ----
    if (m_path.size() >= 2)
    {
        // Draw cuts and rapids with different styles.
        //
        // Each segment is drawn independently. A single QPainterPath would join
        // a cut that ends at one contour with a cut that starts at the next one,
        // because the intervening rapid is not part of the cut path: the
        // painter would connect the two cut end points with a spurious line.
        p.setBrush(Qt::NoBrush);

        QPen cutPen(QColor(64, 196, 232), 1.8, Qt::SolidLine,
                    Qt::RoundCap, Qt::RoundJoin);

        QPen rapidPen(QColor(150, 150, 150), 1.0, Qt::DashLine);
        rapidPen.setDashPattern({4.0, 5.0});

        for (int i = 1; i < m_path.size(); ++i)
        {
            // m_segmentIsRapid is index-aligned with m_path, so the flag for the
            // segment entering point i lives at i.
            const bool isRapid = (i < m_segmentIsRapid.size())
                                     ? m_segmentIsRapid[i]
                                     : false;

            if (isRapid && !m_rapidsVisible)
                continue;

            p.setPen(isRapid ? rapidPen : cutPen);
            p.drawLine(toScreen(m_path[i - 1]), toScreen(m_path[i]));
        }

        // start marker
        const QPointF s = toScreen(m_path.front());
        p.setPen(Qt::NoPen);
        p.setBrush(QColor(120, 240, 140));
        p.drawEllipse(s, 4.5, 4.5);
    }

    // ---- playback overlay ----
    //
    // Drawn on top of the full path: the traversed portion in a spent colour and the
    // tool as a filled disc at the interpolated position. The tool disc uses the real
    // cutter radius, so an approach that overlaps the part is visible as such.
    if (!m_simTraversed.isEmpty())
    {
        QPen cutPen(QColor(90, 170, 255), 2.4);

        QPen airPen(QColor(140, 190, 255), 1.2, Qt::DashLine);
        airPen.setDashPattern({3.0, 4.0});

        p.setBrush(Qt::NoBrush);

        for (int i = 1; i < m_simTraversed.size(); ++i)
        {
            const bool rapid = (i < m_simSegIsRapid.size()) ? m_simSegIsRapid[i] : false;
            p.setPen(rapid ? airPen : cutPen);
            p.drawLine(toScreen(m_simTraversed[i - 1]), toScreen(m_simTraversed[i]));
        }
    }

    if (m_simShowTool)
    {
        const QPointF t = toScreen(QPointF(m_simToolX, m_simToolY));
        const double r = std::max(3.0, m_simToolRadius * m_scale);

        p.setPen(QPen(QColor(255, 90, 60), 1.6));
        p.setBrush(QColor(255, 90, 60, 60));
        p.drawEllipse(t, r, r);

        // Cross-hair through the centre makes the exact centre obvious.
        p.setPen(QPen(QColor(255, 90, 60), 1.0));
        p.drawLine(QPointF(t.x() - r * 1.25, t.y()), QPointF(t.x() + r * 1.25, t.y()));
        p.drawLine(QPointF(t.x(), t.y() - r * 1.25), QPointF(t.x(), t.y() + r * 1.25));

        // Z readout next to the tool.
        p.setPen(QColor(255, 150, 120));
        QFont zf = font();
        zf.setPointSize(9);
        zf.setBold(true);
        p.setFont(zf);
        p.drawText(QPointF(t.x() + r + 6.0, t.y() - r - 2.0),
                   QStringLiteral("Z%1").arg(m_simToolZ, 0, 'f', 2));
        p.setFont(font());
    }

    // ---- overlay text ----
    p.setPen(QColor(150, 156, 166));
    QFont f = font();
    f.setPointSize(9);
    p.setFont(f);

    QString info;
    if (m_hasData)
    {
        info = QStringLiteral("轮廓 %1 点").arg(m_contour.size());
        if (!m_holes.isEmpty())
            info += QStringLiteral("   孔 %1 个%2").arg(m_holes.size())
                        .arg(m_holesVisible ? QString() : QStringLiteral("（已隐藏）"));
        info += QStringLiteral("   刀路 %1 点   滚轮缩放 / 左键拖动平移").arg(m_path.size());
    }
    else
    {
        info = QStringLiteral("暂无数据");
    }

    p.drawText(rect().adjusted(10, 8, -10, -10), Qt::AlignLeft | Qt::AlignTop, info);
}

void ContourPreview::clearData()
{
    m_contour.clear();
    m_holes.clear();
    m_path.clear();
    m_rapids.clear();
    m_segmentIsRapid.clear();
    m_leftover.clear();
    m_simTraversed.clear();
    m_simShowTool = false;
    m_hasData = false;
    update();
}

void ContourPreview::wheelEvent(QWheelEvent* event)
{
    const int delta = event->angleDelta().y();
    if (delta == 0)
        return;

    // Zoom around the cursor position.
    const QPointF mousePos = event->position();
    const QPointF before   = toWorld(mousePos);

    m_scale *= (delta > 0) ? 1.15 : 1.0 / 1.15;
    m_scale = std::clamp(m_scale, 0.05, 500.0);

    const QPointF after = toWorld(mousePos);
    m_origin += before - after;

    update();
    event->accept();
}

void ContourPreview::mousePressEvent(QMouseEvent* event)
{
    if (event->button() == Qt::LeftButton)
    {
        m_panning   = true;
        m_lastMouse = event->pos();
        setCursor(Qt::ClosedHandCursor);
    }
}

void ContourPreview::mouseMoveEvent(QMouseEvent* event)
{
    if (m_panning)
    {
        const QPoint delta = event->pos() - m_lastMouse;
        m_lastMouse = event->pos();

        m_origin.setX(m_origin.x() - delta.x() / m_scale);
        m_origin.setY(m_origin.y() + delta.y() / m_scale);

        update();
    }
}

void ContourPreview::mouseReleaseEvent(QMouseEvent* event)
{
    if (event->button() == Qt::LeftButton)
    {
        m_panning = false;
        unsetCursor();
    }
}

} // namespace cam