#pragma once

// 3D view for the part model and the toolpath, rendered with OpenCASCADE.
//
// Architecture
// ------------
// OCCT owns this widget's window: it creates its own OpenGL context through
// OpenGl_GraphicDriver and paints directly into the native window handle.
//
// This is deliberately NOT a QOpenGLWidget. QOpenGLWidget renders into an
// offscreen framebuffer that Qt then blits to the screen, which would overwrite
// everything OCCT drew. A plain QWidget with WA_PaintOnScreen + WA_NativeWindow
// gives OCCT an untouched window to draw into.
//
// Interaction
//   left drag    : rotate
//   middle drag  : pan
//   wheel        : zoom
//   double click : fit all
//
// Only compiled when OpenCASCADE is available.

#include <QWidget>
#include <QImage>

#include <memory>
#include <vector>

namespace cam {

class OcctViewer : public QWidget
{
    Q_OBJECT

public:
    explicit OcctViewer(QWidget* parent = nullptr);
    ~OcctViewer() override;

    // True once the OCCT viewer is bound to a valid window.
    bool isReady() const;

    // Loads a STEP file and displays its solids. Returns an error string, or an
    // empty string on success.
    QString loadStep(const QString& filePath);

    // One straight toolpath move.
    struct PathSegment
    {
        double x1, y1, z1;
        double x2, y2, z2;
        bool   rapid;
    };

    // Displays a toolpath as 3D lines: cuts solid cyan, rapids dashed grey.
    void setToolpath(const std::vector<PathSegment>& segments);

    // ---- playback ----
    //
    // Draws the cutter as a solid cylinder at (x, y, z), where z is the TIP of the
    // tool. The body extends upward from the tip, so in an isometric view the tool
    // visibly lifts clear of the part before a traverse - the fact a 2D projection
    // throws away, which is why an air move across the part looks like a cut there.
    //
    // `radius` is the cutter radius; `length` is how far the body is drawn upward.
    void setToolPosition(double x, double y, double z, double radius, double length);
    void hideTool();
    bool toolVisible() const { return m_toolVisible; }

    // Highlights the already-traversed portion of the path in a brighter colour.
    void setTraversedPath(const std::vector<PathSegment>& segments);
    void clearTraversedPath();

    // Show or hide the G00 traverses. Hidden by default, because a traverse
    // between two contours looks like the tool cutting across the part.
    void setRapidsVisible(bool visible);
    bool rapidsVisible() const { return m_showRapids; }

    void clearAll();
    void fitAll();

    // Standard views.
    void viewTop();
    void viewFront();
    void viewRight();
    void viewIsometric();

protected:
    void paintEvent(QPaintEvent* event) override;
    void resizeEvent(QResizeEvent* event) override;
    void showEvent(QShowEvent* event) override;

    void mousePressEvent(QMouseEvent* event) override;
    void mouseMoveEvent(QMouseEvent* event) override;
    void mouseReleaseEvent(QMouseEvent* event) override;
    void wheelEvent(QWheelEvent* event) override;
    void mouseDoubleClickEvent(QMouseEvent* event) override;
    void keyPressEvent(QKeyEvent* event) override;

private:
    // Creates the OCCT viewer/view and binds them to this window. Idempotent.
    void ensureInitialized();
    void redraw();

    // Rasterises the current view into m_frame. This widget has no native window for
    // OCCT to draw into, so every redraw produces an image that paintEvent() blits.
    void renderToImage();

    // Last rendered frame, at device pixel resolution.
    QImage m_frame;

    // Re-entry guard for redraw(): ToPixMap() drives its own Redraw, and a nested call
    // can leave the off-screen buffer incomplete.
    bool m_rendering = false;

    // Render statistics, so a persistent failure is diagnosable instead of just
    // appearing as a black view.
    int m_renderFailures  = 0;
    int m_renderSuccesses = 0;

    // Coalesces the burst of resize events Qt sends during a layout pass into one
    // deferred render.
    bool m_refreshPending = false;

    // STEP file last loaded, so resetContext() can restore it after a rebuild.
    QString m_pendingStep;

    // Tears the OCCT stack down and rebuilds it on the next event loop turn. Used when
    // rendering fails repeatedly, which means the context is wedged rather than the
    // single call having missed.
    void resetContext();

    struct Impl;
    std::unique_ptr<Impl> m_impl;

    bool m_showRapids = false;

    // Playback overlay: the cutter body and the traversed path are separate AIS
    // objects, kept so they can be removed and re-added without rebuilding the
    // whole scene (which is what setToolpath does).
    bool m_toolVisible = false;

    // Last widget size pushed into the OCCT window. Guarding on it keeps
    // MustBeResized() out of the per-frame path.
    int m_syncedWidth  = -1;
    int m_syncedHeight = -1;
};

} // namespace cam