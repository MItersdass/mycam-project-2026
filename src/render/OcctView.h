#pragma once

// 2D contour preview widget.
//
// Draws the part contour (grey), any holes (dashed), and the generated tool
// centre path (cyan) in the XY plane, with a grid and auto-fit.
//
// Naming note: the file is called OcctView.* for historical reasons (it will be
// replaced by the real OCCT 3D view in a later milestone), but the widget it
// currently provides is a plain QWidget that shows the toolpath in 2D.

#include <QWidget>
#include <QVector>
#include <QPointF>

#include "model/Tool.h"

namespace cam {

class ContourPreview : public QWidget
{
    Q_OBJECT

public:
    explicit ContourPreview(QWidget* parent = nullptr);

    // Part contour (implicitly closed, CCW).
    void setContour(const Contour& contour);

    // Holes inside the part (each implicitly closed, CCW).
    void setHoles(const std::vector<Contour>& holes);

    // Tool centre path. Only cutting segments are drawn; rapids are omitted
    // because in a top view a traverse between two contours looks like the tool
    // cutting straight across the part.
    void setToolpath(const Toolpath& path);

    // Preferred setter: keeps the motion type, so chamfers can be drawn as
    // thin dashed guides (toggle with setRapidsVisible) while cuts stay solid.
    void setAnnotatedToolpath(const AnnotatedToolpath& path);

    // Show or hide the holes.
    void setHolesVisible(bool visible);
    bool holesVisible() const { return m_holesVisible; }

    // Show or hide rapids (G00 traverses).
    void setRapidsVisible(bool visible);
    bool rapidsVisible() const { return m_rapidsVisible; }

    // Regions of uncut material, drawn as a red hatch so a missed corner is
    // obvious at a glance. Pass an empty list to clear.
    void setLeftoverRegions(const std::vector<Contour>& regions);
    void setLeftoverVisible(bool visible);
    bool leftoverVisible() const { return m_leftoverVisible; }

    void clearData();

protected:
    void paintEvent(QPaintEvent* event) override;
    void wheelEvent(QWheelEvent* event) override;
    void mousePressEvent(QMouseEvent* event) override;
    void mouseMoveEvent(QMouseEvent* event) override;
    void mouseReleaseEvent(QMouseEvent* event) override;

private:
    void fitToData();
    QPointF toScreen(const QPointF& world) const;
    QPointF toWorld(const QPointF& screen) const;
    void computeBounds();

    QVector<QPointF>              m_contour;   // part outline
    QVector<QVector<QPointF>>     m_holes;     // inner loops
    QVector<QPointF>              m_path;      // tool centre path (cutting only)
    QVector<QPointF>              m_rapids;    // G00 traverses, drawn dashed
    QVector<bool>                 m_segmentIsRapid; // per segment of m_path
    QVector<QVector<QPointF>>     m_leftover;  // uncut regions, drawn in red

    bool m_holesVisible    = true;
    bool m_rapidsVisible   = false;
    bool m_leftoverVisible = true;

    // view transform
    double m_scale      = 2.0;    // pixels per millimetre
    QPointF m_origin{0.0, 0.0};   // world coordinate at widget centre

    // mouse panning
    bool   m_panning   = false;
    QPoint m_lastMouse;

    // data bounds
    double m_minX = 0.0, m_maxX = 100.0;
    double m_minY = 0.0, m_maxY = 100.0;
    bool   m_hasData = false;
};

} // namespace cam