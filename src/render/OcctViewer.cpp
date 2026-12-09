#include "render/OcctViewer.h"

#include <QFile>
#include <QMouseEvent>
#include <QTextStream>
#include <QTimer>
#include <QPainter>
#include <QPaintEvent>
#include <QResizeEvent>
#include <QShowEvent>
#include <QWheelEvent>

#include <cmath>

// OpenCASCADE
#include <AIS_InteractiveContext.hxx>
#include <AIS_Shape.hxx>
#include <Aspect_DisplayConnection.hxx>
#include <Aspect_NeutralWindow.hxx>
#include <Aspect_TypeOfLine.hxx>
#include <Aspect_TypeOfResize.hxx>
#include <Image_AlienPixMap.hxx>
#include <Image_PixMap.hxx>
#include <BRepPrimAPI_MakeCylinder.hxx>
#include <BRepBuilderAPI_MakeEdge.hxx>
#include <BRep_Builder.hxx>
#include <gp_Ax2.hxx>
#include <gp_Dir.hxx>
#include <IFSelect_ReturnStatus.hxx>
#include <OpenGl_GraphicDriver.hxx>
#include <Prs3d_Drawer.hxx>
#include <Prs3d_LineAspect.hxx>
#include <Quantity_Color.hxx>
#include <STEPControl_Reader.hxx>
#include <TopoDS_Compound.hxx>
#include <TopoDS_Edge.hxx>
#include <TopoDS_Shape.hxx>
#include <V3d_TypeOfOrientation.hxx>
#include <V3d_View.hxx>
#include <V3d_Viewer.hxx>
#include <Graphic3d_ZLayerId.hxx>
#include <gp_Pnt.hxx>

namespace cam {

// ---------------------------------------------------------------------------
// A neutral window that reports an honest resize result.
//
// Aspect_NeutralWindow::DoResize() returns Aspect_TOR_UNKNOWN, and OCCT responds to
// UNKNOWN by keeping the view's previous aspect ratio - which is why the 3D viewport
// stayed square inside a tall widget and left an unpainted band at the top right.
//
// Returning Aspect_TOR_NO_BORDER tells OCCT the whole rectangle is client area with
// no border to compensate for, so the viewport is stretched to exactly the widget.
// ---------------------------------------------------------------------------
class MyCamWindow : public Aspect_NeutralWindow
{
public:
    Aspect_TypeOfResize DoResize() override { return Aspect_TOR_NO_BORDER; }
};

// ---------------------------------------------------------------------------
struct OcctViewer::Impl
{
    Handle(AIS_InteractiveContext) context;
    Handle(V3d_View)               view;
    Handle(V3d_Viewer)             viewer;
    Handle(MyCamWindow)            window;

    bool initialized = false;

    Handle(AIS_Shape) modelShape;
    Handle(AIS_Shape) toolpathCut;
    Handle(AIS_Shape) toolpathRapid;

    // Playback objects, rebuilt on every frame. A cylinder plus a few hundred edges
    // is cheap enough, and rebuilding avoids stale presentations accumulating.
    Handle(AIS_Shape) toolBody;
    Handle(AIS_Shape) traversedPath;

    // interaction state
    int    lastX   = 0;
    int    lastY   = 0;
    bool   rotating = false;
    bool   panning  = false;
};

// ---------------------------------------------------------------------------
OcctViewer::OcctViewer(QWidget* parent)
    : QWidget(parent)
    , m_impl(new Impl())
{
    setMinimumSize(320, 240);
    setFocusPolicy(Qt::StrongFocus);
    setMouseTracking(true);
    setAutoFillBackground(false);

    // Off-screen rendering.
    //
    // This widget is a NORMAL Qt widget: OCCT renders into its own framebuffer and the
    // result is copied into a QImage which paintEvent() blits. It deliberately does NOT
    // use WA_NativeWindow / WA_PaintOnScreen.
    //
    // A native child window made OCCT paint into a region Qt does not clip against its
    // siblings, and inside the main window that produced two failures that could not be
    // fixed from the outside: any focus change re-showed the 2D page over it, and every
    // repaint of a neighbouring widget landed on top of the 3D image. Rendering to an
    // image makes the 3D view an ordinary widget that the layout, the stacked page and
    // the painting system all handle correctly.
    setAttribute(Qt::WA_OpaquePaintEvent, true);
}

OcctViewer::~OcctViewer() = default;

bool OcctViewer::isReady() const
{
    return m_impl && m_impl->initialized;
}

// ---------------------------------------------------------------------------
// Context recovery
// ---------------------------------------------------------------------------
void OcctViewer::resetContext()
{
    // Tear the whole OCCT stack down. The next ensureInitialized() rebuilds it and the
    // model is reloaded from m_pendingStep, so the user sees the view come back rather
    // than a dead pane.
    m_renderFailures = 0;

    m_impl->toolBody.Nullify();
    m_impl->traversedPath.Nullify();
    m_impl->toolpathCut.Nullify();
    m_impl->toolpathRapid.Nullify();
    m_impl->modelShape.Nullify();

    if (!m_impl->context.IsNull())
        m_impl->context->RemoveAll(Standard_False);

    m_impl->context.Nullify();
    m_impl->view.Nullify();
    m_impl->viewer.Nullify();
    m_impl->window.Nullify();
    m_impl->initialized = false;

    m_syncedWidth  = -1;
    m_syncedHeight = -1;
    m_toolVisible  = false;

    // Schedule a rebuild rather than doing it here: this runs from inside a render
    // attempt, and re-creating the driver mid-call would recurse.
    QTimer::singleShot(0, this, [this]()
    {
        ensureInitialized();
        if (m_impl->initialized)
        {
            if (!m_pendingStep.isEmpty())
                loadStep(m_pendingStep);
            redraw();
        }
    });
}

// ---------------------------------------------------------------------------
// Off-screen rendering
// ---------------------------------------------------------------------------
void OcctViewer::renderToImage()
{
    if (!m_impl->initialized || m_impl->view.IsNull())
        return;

    const int w = width();
    const int h = height();
    if (w <= 0 || h <= 0)
        return;

    // Rasterise at the display's device pixel ratio so the image is sharp on a scaled
    // monitor; paintEvent draws it back into the widget's logical rect.
    const double dpr = devicePixelRatioF();
    const int pw = std::max(1, static_cast<int>(w * dpr));
    const int ph = std::max(1, static_cast<int>(h * dpr));

    Image_AlienPixMap pix;

    // ToPixMap can fail transiently: it drives its own Redraw on an off-screen buffer,
    // and right after a resize, a page switch or a context loss the buffer may not be
    // ready yet. A single failure used to leave the previous frame on screen - or a
    // black widget if there had never been a good one. Retrying once covers the
    // transient case, and the failure is counted so a persistent problem is visible
    // rather than silent.
    //
    // theToAdjustAspect is FALSE on purpose. With the default (true) every call
    // overrides the view's aspect ratio with the requested pixel ratio, so consecutive
    // frames with slightly different target sizes fight over the projection - and a
    // frame rendered while the ratio is in transition comes out empty, which is the
    // intermittent black view. The window is already kept in step with the widget in
    // redraw(), so the ratio is correct without being re-imposed here.
    bool ok = m_impl->view->ToPixMap(pix, pw, ph,
                                     Graphic3d_BT_RGB,   // colour buffer
                                     false);             // do not adjust the aspect

    if (!ok)
    {
        m_impl->view->MustBeResized();
        ok = m_impl->view->ToPixMap(pix, pw, ph, Graphic3d_BT_RGB, false);
    }

    if (!ok)
    {
        ++m_renderFailures;

        // A run of failures means the context itself is in a bad state, not that this
        // one call happened to miss. Tearing it down forces the next redraw to
        // re-create the driver and view from scratch, which recovers instead of
        // leaving the user with a permanently black pane.
        if (m_renderFailures >= 8)
            resetContext();

        return;
    }

    if (pix.SizeX() == 0 || pix.SizeY() == 0 || pix.Data() == nullptr)
    {
        ++m_renderFailures;

        if (m_renderFailures >= 8)
            resetContext();

        return;
    }

    const QImage img(reinterpret_cast<const uchar*>(pix.Data()),
                     static_cast<int>(pix.SizeX()),
                     static_cast<int>(pix.SizeY()),
                     static_cast<int>(pix.SizeRowBytes()),
                     QImage::Format_RGB32);

    // Deep copy: the pixmap's buffer belongs to OCCT and is reused next frame.
    m_frame = img.copy();
    ++m_renderSuccesses;
}

// ---------------------------------------------------------------------------
// Initialisation
// ---------------------------------------------------------------------------
void OcctViewer::ensureInitialized()
{
    if (m_impl->initialized)
        return;

    if (width() <= 0 || height() <= 0)
        return;

    // Its own window must be on screen before an OpenGL context can be created.
    if (!isVisible() || !window() || !window()->isVisible())
        return;

    Handle(Aspect_DisplayConnection) disp = new Aspect_DisplayConnection();

    Handle(OpenGl_GraphicDriver) driver = new OpenGl_GraphicDriver(disp);
    driver->SetBuffersNoSwap(Standard_False);

    m_impl->viewer = new V3d_Viewer(driver);
    m_impl->viewer->SetDefaultLights();
    m_impl->viewer->SetLightOn();

    m_impl->context = new AIS_InteractiveContext(m_impl->viewer);
    m_impl->view = m_impl->viewer->CreateView();

    m_impl->window = new MyCamWindow();
    m_impl->window->SetNativeHandle(
        reinterpret_cast<Aspect_Drawable>(winId()));

    // Size AND position, in DEVICE pixels.
    //
    // OCCT's Aspect_Window is expressed in physical pixels and it drives glViewport
    // directly. Qt reports logical pixels here, so on a display with scaling above
    // 100 % the OCCT window ends up smaller than the widget by exactly the scale
    // factor - the viewport covers only the top-left corner and the rest stays
    // unpainted, which reads as a black band on the right and bottom.
    const double dpr = devicePixelRatioF();
    m_impl->window->SetPosition(0, 0);
    m_impl->window->SetSize(static_cast<int>(width() * dpr),
                            static_cast<int>(height() * dpr));

    if (!m_impl->window->IsMapped())
        m_impl->window->Map();

    m_impl->view->SetWindow(m_impl->window);

    m_impl->view->SetBackgroundColor(
        Quantity_Color(0.11, 0.12, 0.13, Quantity_TOC_RGB));
    m_impl->view->TriedronDisplay(Aspect_TOTP_LEFT_LOWER,
                                  Quantity_NOC_GRAY70, 0.08, V3d_ZBUFFER);
    m_impl->view->SetProj(V3d_XposYnegZpos);

    m_impl->initialized = true;

    m_impl->view->MustBeResized();
    m_impl->view->Redraw();
}

void OcctViewer::redraw()
{
    if (!m_impl->initialized || m_impl->view.IsNull())
        return;

    // Guard against re-entry.
    //
    // ToPixMap() internally calls Redraw() on its off-screen buffer, and OCCT may post
    // events that come back here. Without this flag a redraw triggered by the render
    // itself can leave the buffer half-written - which shows up as an intermittent
    // black frame.
    if (m_rendering)
        return;

    m_rendering = true;

    // Keep the OCCT window in step with the widget before every frame, but only when
    // the size actually changed: MustBeResized() rebuilds the viewport and doing it
    // thirty times a second would waste the whole frame budget.
    if (!m_impl->window.IsNull())
    {
        const double dpr = devicePixelRatioF();
        const int w = static_cast<int>(width() * dpr);
        const int h = static_cast<int>(height() * dpr);

        if (w > 0 && h > 0 && (w != m_syncedWidth || h != m_syncedHeight))
        {
            m_impl->window->SetPosition(0, 0);
            m_impl->window->SetSize(w, h);
            m_impl->view->MustBeResized();
            m_syncedWidth  = w;
            m_syncedHeight = h;
        }
    }

    // Render off screen, then ask Qt to blit the result. Drawing directly with
    // view->Redraw() is impossible here: there is no native window for OCCT to paint
    // into any more.
    renderToImage();

    m_rendering = false;

    update();
}

// ---------------------------------------------------------------------------
// Qt events
// ---------------------------------------------------------------------------
void OcctViewer::showEvent(QShowEvent* event)
{
    QWidget::showEvent(event);

    // Try now, and again once the window is mapped.
    //
    // For a top-level window Qt may deliver showEvent before the native handle is
    // usable for an OpenGL context, so the first attempt can no-op. The deferred retry
    // runs after the window manager has mapped it, when the driver can bind safely.
    ensureInitialized();

    // Always render on show, initialised or not.
    //
    // A stacked page is hidden and re-shown every time the user switches views, and an
    // off-screen view produces nothing unless asked. Without the explicit render the
    // page would come back showing whatever frame was current when it was hidden - or
    // black if that frame had been cleared.
    QTimer::singleShot(0, this, [this]()
    {
        if (!m_impl->initialized)
            ensureInitialized();
        redraw();
    });
}

void OcctViewer::paintEvent(QPaintEvent* event)
{
    Q_UNUSED(event);

    QPainter p(this);

    // Never rasterise from inside a paint event.
    //
    // ToPixMap drives an OCCT Redraw on an off-screen buffer, and doing that while Qt
    // is mid-paint can produce an empty buffer or re-enter this function - which is the
    // intermittent black view. Frames are produced by redraw() (on a timer, on input
    // and after a resize); this function only blits whatever is current.
    //
    // The one exception is the first paint, where there is no frame at all yet: the
    // widget now has a size, so the context can be created and a frame requested for
    // the next cycle.
    if (!m_impl->initialized)
    {
        p.fillRect(rect(), QColor(0x1c, 0x1e, 0x22));
        ensureInitialized();

        if (m_impl->initialized)
        {
            // Defer: producing the frame here would render inside the paint event.
            QTimer::singleShot(0, this, [this]() { redraw(); });
        }
        return;
    }

    if (m_frame.isNull())
    {
        // The view exists but has produced no frame yet; ask for one and paint the
        // background for this cycle.
        p.fillRect(rect(), QColor(0x1c, 0x1e, 0x22));
        QTimer::singleShot(0, this, [this]() { redraw(); });
        return;
    }

    // The frame was rasterised at the device pixel ratio; scale it back into the
    // widget's logical rect. Smooth transform keeps it from looking blocky on a
    // scaled display.
    p.setRenderHint(QPainter::SmoothPixmapTransform, true);
    p.drawImage(rect(), m_frame);
}

void OcctViewer::resizeEvent(QResizeEvent* event)
{
    QWidget::resizeEvent(event);

    if (!m_impl->initialized)
    {
        ensureInitialized();
        return;
    }

    // Push the widget's NEW size in DEVICE pixels - see ensureInitialized() for why
    // the device pixel ratio matters here.
    const double dpr = devicePixelRatioF();
    const int w = static_cast<int>(event->size().width() * dpr);
    const int h = static_cast<int>(event->size().height() * dpr);

    if (!m_impl->window.IsNull() && w > 0 && h > 0)
    {
        m_impl->window->SetPosition(0, 0);
        m_impl->window->SetSize(w, h);
        m_syncedWidth  = w;
        m_syncedHeight = h;
    }
    if (!m_impl->view.IsNull())
    {
        m_impl->view->MustBeResized();
    }

    // Re-render at the new size once Qt has finished laying out.
    //
    // Resizing during a layout pass is a bad moment to drive an off-screen render: the
    // widget can be resized several times in a row, and rendering each time wastes the
    // frame budget and can catch OCCT mid-resize. Deferring coalesces the burst into a
    // single frame at the final size.
    if (!m_refreshPending)
    {
        m_refreshPending = true;
        QTimer::singleShot(0, this, [this]()
        {
            m_refreshPending = false;
            redraw();
        });
    }
}

// ---------------------------------------------------------------------------
// Model loading
// ---------------------------------------------------------------------------
QString OcctViewer::loadStep(const QString& filePath)
{
    // Remember the file: resetContext() reloads it after rebuilding the OCCT stack.
    m_pendingStep = filePath;

    ensureInitialized();
    if (!m_impl->initialized)
        return QStringLiteral("3D 视图尚未初始化（窗口尺寸为 0）");

    STEPControl_Reader reader;
    const IFSelect_ReturnStatus st = reader.ReadFile(filePath.toUtf8().constData());
    if (st != IFSelect_RetDone)
        return QStringLiteral("STEP 读取失败（状态码 %1）").arg(static_cast<int>(st));

    reader.TransferRoots();
    const TopoDS_Shape shape = reader.OneShape();
    if (shape.IsNull())
        return QStringLiteral("STEP 转换为空模型");

    if (!m_impl->modelShape.IsNull())
    {
        m_impl->context->Remove(m_impl->modelShape, Standard_False);
        m_impl->modelShape.Nullify();
    }

    m_impl->modelShape = new AIS_Shape(shape);
    m_impl->modelShape->SetColor(
        Quantity_Color(0.72, 0.74, 0.78, Quantity_TOC_RGB));

    Handle(Prs3d_Drawer) drawer = m_impl->modelShape->Attributes();
    if (!drawer.IsNull())
    {
        drawer->SetFaceBoundaryDraw(Standard_True);
        drawer->FaceBoundaryAspect()->SetColor(
            Quantity_Color(0.20, 0.23, 0.27, Quantity_TOC_RGB));
        drawer->FaceBoundaryAspect()->SetWidth(1.0);
    }

    m_impl->context->Display(m_impl->modelShape, AIS_Shaded, -1, Standard_False);

    fitAll();
    return QString();
}

void OcctViewer::setToolpath(const std::vector<PathSegment>& segments)
{
    ensureInitialized();
    if (!m_impl->initialized)
        return;

    // Rebuild the model and the two toolpath compounds.
    //
    // This removes ONLY the objects it owns. A blanket RemoveAll would also delete
    // the playback overlay (the tool body and the traversed highlight), which is
    // redrawn on a timer and must survive a toolpath refresh - clearing the scene
    // wholesale was why the 3D view went blank as soon as a new path was generated
    // while a simulation was loaded.
    const auto removeIfShown = [this](Handle(AIS_Shape)& obj)
    {
        if (!obj.IsNull())
        {
            m_impl->context->Remove(obj, Standard_False);
            obj.Nullify();
        }
    };

    removeIfShown(m_impl->toolpathCut);
    removeIfShown(m_impl->toolpathRapid);

    if (!m_impl->modelShape.IsNull())
        m_impl->context->Display(m_impl->modelShape, AIS_Shaded, -1, Standard_False);

    TopoDS_Compound cutComp;
    BRep_Builder cutBuilder;
    cutBuilder.MakeCompound(cutComp);

    TopoDS_Compound rapidComp;
    BRep_Builder rapidBuilder;
    rapidBuilder.MakeCompound(rapidComp);

    int cutCount   = 0;
    int rapidCount = 0;

    for (const PathSegment& s : segments)
    {
        const double dx = s.x2 - s.x1;
        const double dy = s.y2 - s.y1;
        const double dz = s.z2 - s.z1;
        if (std::sqrt(dx * dx + dy * dy + dz * dz) < 1e-9)
            continue;

        const TopoDS_Edge edge =
            BRepBuilderAPI_MakeEdge(gp_Pnt(s.x1, s.y1, s.z1),
                                    gp_Pnt(s.x2, s.y2, s.z2)).Edge();

        if (s.rapid)
        {
            rapidBuilder.Add(rapidComp, edge);
            ++rapidCount;
        }
        else
        {
            cutBuilder.Add(cutComp, edge);
            ++cutCount;
        }
    }

    if (cutCount > 0)
    {
        Handle(AIS_Shape) obj = new AIS_Shape(cutComp);
        obj->SetColor(Quantity_Color(0.10, 0.85, 1.00, Quantity_TOC_RGB));
        obj->SetDisplayMode(AIS_WireFrame);
        obj->Attributes()->LineAspect()->SetWidth(2.5);

        // Draw the toolpath on top of the model: without this the lines are
        // hidden inside the solid wherever their Z coincides with a face.
        obj->SetZLayer(Graphic3d_ZLayerId_Topmost);

        m_impl->context->Display(obj, Standard_False);
        m_impl->toolpathCut = obj;
    }

    if (rapidCount > 0)
    {
        Handle(AIS_Shape) obj = new AIS_Shape(rapidComp);
        obj->SetColor(Quantity_Color(0.55, 0.58, 0.62, Quantity_TOC_RGB));
        obj->SetDisplayMode(AIS_WireFrame);
        obj->Attributes()->LineAspect()->SetWidth(1.0);
        obj->Attributes()->LineAspect()->SetTypeOfLine(Aspect_TOL_DASH);
        obj->SetZLayer(Graphic3d_ZLayerId_Topmost);

        // Rapids are created but hidden by default: a traverse between two
        // contours reads as the tool cutting across the part, which it is not.
        // The 2D preview makes the same choice.
        obj->SetTransparency(0.0);
        if (m_showRapids)
        {
            m_impl->context->Display(obj, Standard_False);
        }
        else
        {
            m_impl->context->Display(obj, Standard_False);
            m_impl->context->Erase(obj, Standard_False);
        }

        m_impl->toolpathRapid = obj;
    }

    redraw();
}

void OcctViewer::setRapidsVisible(bool visible)
{
    if (m_showRapids == visible)
        return;

    m_showRapids = visible;

    if (!m_impl->initialized || m_impl->toolpathRapid.IsNull())
        return;

    if (visible)
        m_impl->context->Display(m_impl->toolpathRapid, Standard_False);
    else
        m_impl->context->Erase(m_impl->toolpathRapid, Standard_False);

    redraw();
}

void OcctViewer::clearAll()
{
    if (!m_impl->initialized)
        return;

    m_impl->context->RemoveAll(Standard_False);
    m_impl->modelShape.Nullify();
    m_impl->toolpathCut.Nullify();
    m_impl->toolpathRapid.Nullify();
    m_impl->toolBody.Nullify();
    m_impl->traversedPath.Nullify();
    m_toolVisible = false;
    redraw();
}

// ---------------------------------------------------------------------------
// Playback
// ---------------------------------------------------------------------------
void OcctViewer::setToolPosition(double x, double y, double z,
                                 double radius, double length)
{
    ensureInitialized();
    if (!m_impl->initialized)
        return;

    // Remove the previous body first: the tool moves every frame and leaving old
    // copies behind would draw a solid trail of cylinders.
    if (!m_impl->toolBody.IsNull())
    {
        m_impl->context->Remove(m_impl->toolBody, Standard_False);
        m_impl->toolBody.Nullify();
    }

    if (radius <= 0.0 || length <= 0.0)
        return;

    // A cylinder standing on the tool tip: base at (x,y,z), top `length` above. The
    // tip is what touches the part, so the body must grow UPWARD from it.
    const gp_Ax2 axis(gp_Pnt(x, y, z), gp_Dir(0.0, 0.0, 1.0));
    const TopoDS_Shape cyl =
        BRepPrimAPI_MakeCylinder(axis, radius, length).Shape();

    Handle(AIS_Shape) obj = new AIS_Shape(cyl);
    obj->SetColor(Quantity_Color(0.95, 0.35, 0.20, Quantity_TOC_RGB));
    obj->SetDisplayMode(AIS_Shaded);

    // Transparent so the cutter does not hide the geometry under it.
    obj->SetTransparency(0.35);

    // Draw on top: the tool must stay visible inside a pocket.
    obj->SetZLayer(Graphic3d_ZLayerId_Topmost);

    m_impl->context->Display(obj, Standard_False);
    m_impl->toolBody   = obj;
    m_toolVisible      = true;

    redraw();
}

void OcctViewer::hideTool()
{
    if (!m_impl->initialized)
        return;

    if (!m_impl->toolBody.IsNull())
    {
        m_impl->context->Remove(m_impl->toolBody, Standard_False);
        m_impl->toolBody.Nullify();
    }

    m_toolVisible = false;
    redraw();
}

void OcctViewer::setTraversedPath(const std::vector<PathSegment>& segments)
{
    ensureInitialized();
    if (!m_impl->initialized)
        return;

    if (!m_impl->traversedPath.IsNull())
    {
        m_impl->context->Remove(m_impl->traversedPath, Standard_False);
        m_impl->traversedPath.Nullify();
    }

    if (segments.empty())
    {
        redraw();
        return;
    }

    TopoDS_Compound comp;
    BRep_Builder builder;
    builder.MakeCompound(comp);

    int count = 0;
    for (const PathSegment& s : segments)
    {
        const double dx = s.x2 - s.x1;
        const double dy = s.y2 - s.y1;
        const double dz = s.z2 - s.z1;
        if (std::sqrt(dx * dx + dy * dy + dz * dz) < 1e-9)
            continue;

        builder.Add(comp, BRepBuilderAPI_MakeEdge(
                              gp_Pnt(s.x1, s.y1, s.z1),
                              gp_Pnt(s.x2, s.y2, s.z2)).Edge());
        ++count;
    }

    if (count == 0)
    {
        redraw();
        return;
    }

    Handle(AIS_Shape) obj = new AIS_Shape(comp);

    // Brighter than the planned path so the traversed part stands out.
    obj->SetColor(Quantity_Color(0.25, 0.95, 0.45, Quantity_TOC_RGB));
    obj->SetDisplayMode(AIS_WireFrame);
    obj->Attributes()->LineAspect()->SetWidth(3.0);
    obj->SetZLayer(Graphic3d_ZLayerId_Topmost);

    m_impl->context->Display(obj, Standard_False);
    m_impl->traversedPath = obj;

    redraw();
}

void OcctViewer::clearTraversedPath()
{
    if (!m_impl->initialized)
        return;

    if (!m_impl->traversedPath.IsNull())
    {
        m_impl->context->Remove(m_impl->traversedPath, Standard_False);
        m_impl->traversedPath.Nullify();
    }

    redraw();
}

void OcctViewer::fitAll()
{
    if (!m_impl->initialized || m_impl->view.IsNull())
        return;

    m_impl->view->FitAll(0.01, Standard_False);
    m_impl->view->ZFitAll();
    m_impl->view->Redraw();
}

// ---------------------------------------------------------------------------
// Standard views
// ---------------------------------------------------------------------------
void OcctViewer::viewTop()       { if (m_impl->initialized) { m_impl->view->SetProj(V3d_Zpos);         fitAll(); } }
void OcctViewer::viewFront()     { if (m_impl->initialized) { m_impl->view->SetProj(V3d_Yneg);         fitAll(); } }
void OcctViewer::viewRight()     { if (m_impl->initialized) { m_impl->view->SetProj(V3d_Xpos);         fitAll(); } }
void OcctViewer::viewIsometric() { if (m_impl->initialized) { m_impl->view->SetProj(V3d_XposYnegZpos);  fitAll(); } }

// ---------------------------------------------------------------------------
// Interaction
// ---------------------------------------------------------------------------
void OcctViewer::mousePressEvent(QMouseEvent* event)
{
    if (!m_impl->initialized)
    {
        QWidget::mousePressEvent(event);
        return;
    }

    m_impl->lastX = static_cast<int>(event->position().x());
    m_impl->lastY = static_cast<int>(event->position().y());

    if (event->button() == Qt::LeftButton)
    {
        m_impl->rotating = true;

        // Pin the pivot at the point the user grabbed.
        //
        // V3d_View::Rotation(x, y) takes ABSOLUTE screen coordinates and rotates about
        // the view's look-at point, so the angular step grows with the distance from
        // the centre: a drag near the edge spins the model far faster than one near
        // the middle, and it easily leaves the viewport. StartRotation records where
        // the drag began so the following Rotation() calls are interpreted relative to
        // it.
        //
        // The threshold tells OCCT to rotate about the screen X/Y axes inside the
        // central disk and about the Z axis outside it - the turntable behaviour users
        // expect from a CAD viewer.
        m_impl->view->StartRotation(m_impl->lastX,
                                    m_impl->lastY,
                                    0.4);
    }
    else if (event->button() == Qt::MiddleButton ||
             event->button() == Qt::RightButton)
    {
        // Right drag pans too: many laptops have no middle button at all.
        m_impl->panning = true;
    }
}

void OcctViewer::mouseMoveEvent(QMouseEvent* event)
{
    if (!m_impl->initialized)
        return;

    const int x = static_cast<int>(event->position().x());
    const int y = static_cast<int>(event->position().y());

    if (m_impl->rotating)
    {
        m_impl->view->Rotation(x, y);
        redraw();
    }
    else if (m_impl->panning)
    {
        m_impl->view->Pan(x - m_impl->lastX, m_impl->lastY - y);
        m_impl->lastX = x;
        m_impl->lastY = y;
        redraw();
    }
}

void OcctViewer::mouseReleaseEvent(QMouseEvent* event)
{
    Q_UNUSED(event);
    m_impl->rotating = false;
    m_impl->panning  = false;
}

void OcctViewer::wheelEvent(QWheelEvent* event)
{
    if (!m_impl->initialized)
        return;

    const int delta = event->angleDelta().y();
    if (delta == 0)
    {
        event->ignore();
        return;
    }

    // Zoom about the cursor: the point under the mouse stays put, which makes
    // approaching a detail predictable. ZoomAtPoint works from a start pixel, so it
    // is handed the same point twice with a fractional nudge that encodes the wheel
    // direction.
    const int cx = static_cast<int>(event->position().x());
    const int cy = static_cast<int>(event->position().y());

    m_impl->view->StartZoomAtPoint(cx, cy);

    // The distance between the two points drives the zoom; a few pixels per notch is
    // a comfortable rate.
    const int step = (delta > 0) ? 40 : -40;
    m_impl->view->ZoomAtPoint(cx, cy, cx, cy + step);

    redraw();
    event->accept();
}

void OcctViewer::mouseDoubleClickEvent(QMouseEvent* event)
{
    Q_UNUSED(event);
    fitAll();
}

// ---------------------------------------------------------------------------
// Keyboard: view presets
//
// Free rotation is good for exploring a part but poor for returning to a known
// orientation. A machinist checks a setup in specific views - top to compare against
// the drawing, isometric to judge clearance - so number keys make those repeatable.
// ---------------------------------------------------------------------------
void OcctViewer::keyPressEvent(QKeyEvent* event)
{
    if (!m_impl->initialized)
    {
        QWidget::keyPressEvent(event);
        return;
    }

    switch (event->key())
    {
    case Qt::Key_1: viewTop();       event->accept(); return;
    case Qt::Key_2: viewFront();     event->accept(); return;
    case Qt::Key_3: viewRight();     event->accept(); return;
    case Qt::Key_0: viewIsometric(); event->accept(); return;
    case Qt::Key_F: fitAll();        event->accept(); return;
    default: break;
    }

    QWidget::keyPressEvent(event);
}

} // namespace cam
