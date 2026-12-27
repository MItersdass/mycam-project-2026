#include "app/MainWindow.h"
#include "geometry/FeatureRecognizer.h"
#include "plan/ProcessPlanner.h"
#include "app/ToolLibrary.h"
#include "gcode/GCodeReader.h"
#include "gcode/Runoff.h"

#include <QAction>
#include <QApplication>
#include <QCheckBox>
#include <QScreen>
#include <QMoveEvent>
#include <QResizeEvent>
#include <algorithm>
#include <filesystem>
#include <QComboBox>
#include <QDesktopServices>
#include <QDir>
#include <QDoubleSpinBox>
#include <QEvent>
#include <QFile>
#include <QFileDialog>
#include <QFileInfo>
#include <QFormLayout>
#include <QGroupBox>
#include <QHBoxLayout>
#include <QHeaderView>
#include <QInputDialog>
#include <QShortcut>
#include <QTextDocument>
#include <QListWidget>
#include <QLabel>
#include <QScrollBar>
#include <QTextEdit>
#include <QLineEdit>
#include <QMenuBar>
#include <QMessageBox>
#include <QPlainTextEdit>
#include <QPushButton>
#include <QScrollArea>
#include <QSignalBlocker>
#include <QSpinBox>
#include <QSplitter>
#include <QStandardPaths>
#include <QStackedWidget>
#include <QStatusBar>
#include <QTextStream>
#include <QSlider>
#include <QTimer>
#include <QToolButton>
#include <QUrl>
#include <QVBoxLayout>

#include "app/GCodeHighlighter.h"
#include "gcode/GCodeValidator.h"
#include "gcode/ParamCheck.h"
#include "gcode/Program.h"
#include "toolpath/LeftoverCheck.h"
#include "gcode/GCodeWriter.h"
#include "model/Tool.h"
#include "render/OcctView.h"
#include "toolpath/ContourToolpath.h"

#ifdef MYCAM_HAS_OCCT
#include "geometry/ContourExtractor.h"
#include "geometry/StepImporter.h"
#include "render/OcctViewer.h"
#endif

#include <cmath>

namespace cam {

namespace {

// 默认轮廓：100 x 60 矩形（与自测程序一致，便于对照）
Contour defaultContour()
{
    return Contour{
        Point2{0.0,  0.0},
        Point2{100.0, 0.0},
        Point2{100.0, 60.0},
        Point2{0.0, 60.0}
    };
}

// Keeps the mouse wheel from changing a value just because the cursor passed over it.
//
// Qt gives QAbstractSpinBox and QComboBox wheel behaviour by default: scrolling the
// parameter panel would silently raise or lower whatever field happened to be under the
// pointer, and every such change triggers a toolpath regeneration. The value must only
// change when the user deliberately edits it, so wheel events are swallowed and left
// unhandled - the enclosing scroll area then scrolls the panel as the user intended.
class WheelGuard : public QObject
{
public:
    explicit WheelGuard(QObject* parent = nullptr) : QObject(parent) {}

protected:
    bool eventFilter(QObject* watched, QEvent* event) override
    {
        if (event->type() == QEvent::Wheel)
        {
            event->ignore();
            return true;   // not for us: do not let the widget act on it
        }
        return QObject::eventFilter(watched, event);
    }
};

// Installs the guard on a widget. Kept in one place so every numeric field in the
// parameter panel behaves the same way.
void guardWheel(QWidget* w)
{
    static WheelGuard guard;
    w->setFocusPolicy(Qt::StrongFocus);   // still focusable by click / Tab
    w->installEventFilter(&guard);

    // Give numeric fields the arrow buttons and a size the buttons fit in.
    //
    // Two things had to be fixed together:
    //   - the platform style drew a clipped single chevron, so both symbols are
    //     requested explicitly and Fusion (set in main()) draws the pair;
    //   - inside a QFormLayout a field is stretched to the row width, and the step
    //     buttons sit at its RIGHT edge. In a narrow panel that edge can land past the
    //     visible area, which looks exactly like a plain text field with no buttons.
    if (auto* spin = qobject_cast<QAbstractSpinBox*>(w))
    {
        spin->setButtonSymbols(QAbstractSpinBox::UpDownArrows);
        spin->setAccelerated(true);          // holding an arrow repeats
        spin->setCorrectionMode(QAbstractSpinBox::CorrectToNearestValue);
    }

    // A fixed height keeps the two step buttons from being clipped.
    //
    // The maximum width that used to be set here was there to stop a form layout from
    // stretching a field until its buttons sat on the panel's edge. With the panel now able
    // to scroll horizontally and to be dragged wider, a hard cap only means the fields stay
    // narrow when there is room to spare - so the cap is gone and a minimum keeps them
    // usable when the panel is squeezed.
    if (w->minimumWidth() <= 0)
        w->setMinimumWidth(120);

    w->setFixedHeight(28);
}

QDoubleSpinBox* makeDoubleSpin(QWidget* parent, double min, double max,
                               double step, int decimals, const QString& suffix)
{
    auto* box = new QDoubleSpinBox(parent);
    box->setRange(min, max);
    box->setSingleStep(step);
    box->setDecimals(decimals);
    box->setSuffix(suffix);
    box->setKeyboardTracking(false);
    guardWheel(box);
    return box;
}

// std::string holding UTF-8 -> QString.
//
// Uses the explicit length rather than c_str(): QString::fromUtf8(const char*)
// stops at the first embedded NUL and also assumes the buffer is a C string. All
// text that crosses the Qt boundary in this file is UTF-8, never the local code
// page, so this is the only conversion that may be used for it.
QString utf8ToQString(const std::string& s)
{
    return QString::fromUtf8(s.data(), static_cast<int>(s.size()));
}

// Bounding box of a contour, grown by `margin` on every side.
ValidationBounds contourBounds(const Contour& contour, double margin)
{
    ValidationBounds b;

    if (contour.empty())
        return b;

    double minX = contour.front().x, maxX = contour.front().x;
    double minY = contour.front().y, maxY = contour.front().y;

    for (const Point2& p : contour)
    {
        minX = std::min(minX, p.x); maxX = std::max(maxX, p.x);
        minY = std::min(minY, p.y); maxY = std::max(maxY, p.y);
    }

    b.minX = minX - margin;
    b.maxX = maxX + margin;
    b.minY = minY - margin;
    b.maxY = maxY + margin;
    return b;
}

QSpinBox* makeSpin(QWidget* parent, int min, int max, int step, const QString& suffix)
{
    auto* box = new QSpinBox(parent);
    box->setRange(min, max);
    box->setSingleStep(step);
    if (!suffix.isEmpty())
        box->setSuffix(suffix);
    guardWheel(box);
    return box;
}

} // namespace

MainWindow::MainWindow(QWidget* parent)
    : QMainWindow(parent)
{
    setWindowTitle(QStringLiteral("MyCAM - 2.5D 轮廓铣"));
    resize(1440, 860);

    buildUi();          // creates widgets and calls loadParametersIntoUi()
    buildMenu();        // needs menuBar(), independent of parameters

    // Populate the preset list from disk once the widgets exist.
    refreshPresetList();

    // Start with the default rectangle and generate immediately so the window
    // opens with a usable preview and G-code instead of an empty view.
    m_contour       = defaultContour();
    m_contourSource = QStringLiteral("默认矩形 100x60");

    if (m_contourLabel)
        m_contourLabel->setText(QStringLiteral("当前轮廓：%1").arg(m_contourSource));

    regenerate(false);
}

MainWindow::~MainWindow() = default;

// ---------------------------------------------------------------------------
// UI construction
// ---------------------------------------------------------------------------
void MainWindow::buildUi()
{
    // ---- left: parameter form ----
    auto* paramPanel = new QWidget(this);
    auto* paramLayout = new QVBoxLayout(paramPanel);
    paramLayout->setContentsMargins(10, 10, 10, 10);
    paramLayout->setSpacing(10);

    // Tool group
    {
        auto* box = new QGroupBox(QStringLiteral("刀具"), paramPanel);
        auto* form = new QFormLayout(box);
        // Keep fields at their natural width. With the default stretching, a spin box
        // is widened until its step buttons are pushed past the panel's right edge -
        // which reads as a plain text field with no way to nudge the value.
        form->setFieldGrowthPolicy(QFormLayout::AllNonFixedFieldsGrow);
        form->setRowWrapPolicy(QFormLayout::DontWrapRows);

        m_toolNumber   = makeSpin(box, 0, 999, 1, QString());
        m_toolDiameter = makeDoubleSpin(box, 0.1, 200.0, 0.5, 2, QStringLiteral(" mm"));

        form->addRow(QStringLiteral("刀号 T"), m_toolNumber);
        form->addRow(QStringLiteral("直径"), m_toolDiameter);
        paramLayout->addWidget(box);
    }

    // Cutting group
    {
        auto* box = new QGroupBox(QStringLiteral("切削参数"), paramPanel);
        auto* form = new QFormLayout(box);
        // Keep fields at their natural width. With the default stretching, a spin box
        // is widened until its step buttons are pushed past the panel's right edge -
        // which reads as a plain text field with no way to nudge the value.
        form->setFieldGrowthPolicy(QFormLayout::AllNonFixedFieldsGrow);
        form->setRowWrapPolicy(QFormLayout::DontWrapRows);

        m_spindleSpeed = makeSpin(box, 0, 60000, 500, QStringLiteral(" rpm"));
        m_feedRate     = makeDoubleSpin(box, 1.0, 20000.0, 50.0, 1, QStringLiteral(" mm/min"));
        m_plungeFeed   = makeDoubleSpin(box, 1.0, 10000.0, 25.0, 1, QStringLiteral(" mm/min"));
        m_safeZ        = makeDoubleSpin(box, -100.0, 500.0, 1.0, 2, QStringLiteral(" mm"));

        form->addRow(QStringLiteral("主轴转速 S"), m_spindleSpeed);
        form->addRow(QStringLiteral("切削进给 F"), m_feedRate);
        form->addRow(QStringLiteral("下刀进给"), m_plungeFeed);
        form->addRow(QStringLiteral("安全高度 Z"), m_safeZ);

        m_climbMilling = new QCheckBox(QStringLiteral("顺铣"), box);
        form->addRow(QString(), m_climbMilling);

        // Material drives the parameter advisories (depth of cut, cutting speed,
        // chip load). It never changes the toolpath itself.
        m_material = new QComboBox(box);
         guardWheel(m_material);
        {
            const std::vector<Material> mats = allMaterials();
            for (std::size_t i = 0; i < mats.size(); ++i)
            {
                m_material->addItem(QString::fromUtf8(materialName(mats[i])),
                                    static_cast<int>(i));
            }
            m_material->setCurrentIndex(0);   // 铝
        }
        m_material->setToolTip(
            QStringLiteral("工件材料。只影响参数建议（每刀深度、转速、进给），"
                           "不改变刀路本身。"));
        form->addRow(QStringLiteral("材料"), m_material);

        paramLayout->addWidget(box);
    }

    // Depth group
    {
        auto* box = new QGroupBox(QStringLiteral("分层"), paramPanel);
        auto* form = new QFormLayout(box);
        // Keep fields at their natural width. With the default stretching, a spin box
        // is widened until its step buttons are pushed past the panel's right edge -
        // which reads as a plain text field with no way to nudge the value.
        form->setFieldGrowthPolicy(QFormLayout::AllNonFixedFieldsGrow);
        form->setRowWrapPolicy(QFormLayout::DontWrapRows);

        m_stockTopZ = makeDoubleSpin(box, -500.0, 500.0, 1.0, 2, QStringLiteral(" mm"));
        m_finalZ    = makeDoubleSpin(box, -500.0, 500.0, 1.0, 2, QStringLiteral(" mm"));
        m_cutDepth  = makeDoubleSpin(box, 0.01, 200.0, 0.5, 2, QStringLiteral(" mm"));
        m_allowance = makeDoubleSpin(box, -20.0, 20.0, 0.1, 2, QStringLiteral(" mm"));

        form->addRow(QStringLiteral("毛坯顶面 Z"), m_stockTopZ);
        form->addRow(QStringLiteral("加工底面 Z"), m_finalZ);
        form->addRow(QStringLiteral("每刀深度"), m_cutDepth);
        form->addRow(QStringLiteral("径向余量"), m_allowance);

        paramLayout->addWidget(box);
    }

    // Strategy group
    {
        auto* box = new QGroupBox(QStringLiteral("加工策略"), paramPanel);
        auto* form = new QFormLayout(box);
        // Keep fields at their natural width. With the default stretching, a spin box
        // is widened until its step buttons are pushed past the panel's right edge -
        // which reads as a plain text field with no way to nudge the value.
        form->setFieldGrowthPolicy(QFormLayout::AllNonFixedFieldsGrow);
        form->setRowWrapPolicy(QFormLayout::DontWrapRows);

        m_strategy = new QComboBox(box);
         guardWheel(m_strategy);
        m_strategy->addItem(QStringLiteral("轮廓铣（只切边）"), 0);
        m_strategy->addItem(QStringLiteral("挖腔（掏空内部）"), 1);
        m_strategy->addItem(QStringLiteral("钻孔（G81/G83 固定循环）"), 2);

        m_stepOver = makeDoubleSpin(box, 20.0, 100.0, 5.0, 0, QStringLiteral(" % 直径"));
        m_stepOver->setValue(70.0);

        m_useArcs = new QCheckBox(QStringLiteral("圆孔用 G02/G03 圆弧输出"), box);
        m_useArcs->setChecked(true);
        m_useArcs->setToolTip(
            QStringLiteral("把离散成折线的圆孔识别为圆弧，输出 G02/G03。\n"
                           "G 代码更短，机床走圆弧更平滑。\n"
                           "关闭后按折线逐段输出 G01。"));

        m_continuous = new QCheckBox(QStringLiteral("挖腔连续下刀（不逐圈抬刀）"), box);
        m_continuous->setChecked(true);
        m_continuous->setToolTip(
            QStringLiteral("相邻圈之间保持深度直接过渡，每层只下刀、抬刀一次。\n"
                           "下刀次数从「圈数 × 层数」降到「层数」，效率更高。\n"
                           "关闭后每圈单独下刀抬刀。"));

        m_pocketAvoidHoles = new QCheckBox(QStringLiteral("挖腔绕开孔"), box);
        m_pocketAvoidHoles->setChecked(false);
        m_pocketAvoidHoles->setToolTip(
            QStringLiteral("勾选：刀具绕开孔，路径在孔处断开（适合盲孔、台阶孔）。\n"
                           "不勾选：刀具直接穿过孔（适合通孔）。\n\n"
                           "通孔里本来就是空的，穿过不切任何材料，路径干净得多。"));

        form->addRow(QStringLiteral("方式"), m_strategy);
        form->addRow(QStringLiteral("步距"), m_stepOver);
        form->addRow(QString(), m_useArcs);
        form->addRow(QString(), m_continuous);
        form->addRow(QString(), m_pocketAvoidHoles);

        paramLayout->addWidget(box);

        // Step-over only matters for pockets.
        auto syncStepOver = [this]()
        {
            if (m_stepOver && m_strategy)
                m_stepOver->setEnabled(m_strategy->currentData().toInt() == 1);
        };
        connect(m_strategy, &QComboBox::currentIndexChanged,
                this, [syncStepOver](int) { syncStepOver(); });
        syncStepOver();
    }

    // Preset group
    {
        auto* box = new QGroupBox(QStringLiteral("参数预设"), paramPanel);
        auto* form = new QFormLayout(box);
        // Keep fields at their natural width. With the default stretching, a spin box
        // is widened until its step buttons are pushed past the panel's right edge -
        // which reads as a plain text field with no way to nudge the value.
        form->setFieldGrowthPolicy(QFormLayout::AllNonFixedFieldsGrow);
        form->setRowWrapPolicy(QFormLayout::DontWrapRows);

        m_presetBox = new QComboBox(box);
         guardWheel(m_presetBox);
        m_presetBox->setMinimumWidth(150);

        m_presetSave = new QPushButton(QStringLiteral("另存为..."), box);
        m_presetDelete = new QPushButton(QStringLiteral("删除"), box);
        auto* m_presetOpenDir = new QPushButton(QStringLiteral("打开目录"), box);
        m_presetOpenDir->setToolTip(
            QStringLiteral("在资源管理器中打开预设文件夹，可以看到并手工编辑 .ini 文件。"));

        auto* row = new QHBoxLayout();
        row->addWidget(m_presetSave);
        row->addWidget(m_presetDelete);

        form->addRow(QStringLiteral("预设"), m_presetBox);
        form->addRow(QString(), row);
        form->addRow(QString(), m_presetOpenDir);

        paramLayout->addWidget(box);

        connect(m_presetOpenDir, &QPushButton::clicked, this, [this]()
        {
            const QString dir = presetDirectory();
            QDir().mkpath(dir);
            QDesktopServices::openUrl(QUrl::fromLocalFile(dir));
        });

        // activated() fires when the USER picks an entry, including re-picking the one
    // already shown. currentIndexChanged() would not fire in that case, so a user
    // who edited the parameters after loading a preset could not restore them by
    // selecting the same preset again - which is exactly the common case.
    connect(m_presetBox, &QComboBox::activated,
            this, &MainWindow::onPresetSelected);
        connect(m_presetSave, &QPushButton::clicked,
                this, &MainWindow::onPresetSaveAs);
        connect(m_presetDelete, &QPushButton::clicked,
                this, &MainWindow::onPresetDelete);
    }

    // Output group
    {
        auto* box = new QGroupBox(QStringLiteral("输出"), paramPanel);
        auto* form = new QFormLayout(box);
        // Keep fields at their natural width. With the default stretching, a spin box
        // is widened until its step buttons are pushed past the panel's right edge -
        // which reads as a plain text field with no way to nudge the value.
        form->setFieldGrowthPolicy(QFormLayout::AllNonFixedFieldsGrow);
        form->setRowWrapPolicy(QFormLayout::DontWrapRows);

        m_programNo = makeSpin(box, 1, 9999, 1, QString());
        m_useG54    = new QCheckBox(QStringLiteral("使用 G54"), box);
        // ---- five-axis output ----
        //
        // "三轴" keeps the program exactly as it always was. The other two make the
        // machine index to a tilt before cutting, using the dialect that control
        // understands - and only when an operation actually asks for a tilt.
        m_fiveAxisPost = new QComboBox(box);
        guardWheel(m_fiveAxisPost);
        m_fiveAxisPost->addItem(QStringLiteral("三轴（不倾斜）"), static_cast<int>(FiveAxisPost::Off));
        m_fiveAxisPost->addItem(QStringLiteral("Fanuc（G68.2 / G53.1）"), static_cast<int>(FiveAxisPost::Fanuc));
        m_fiveAxisPost->addItem(QStringLiteral("Siemens（CYCLE800）"), static_cast<int>(FiveAxisPost::Siemens));
        m_fiveAxisPost->setToolTip(
            QStringLiteral("五轴机型与后处理。三轴时即使工序填了倾斜角也会报错，不会悄悄忽略。"));

        // Which rotary axes this machine actually has. A tilt that needs a missing axis is
        // refused rather than silently dropped.
        auto* axisRow = new QHBoxLayout();
        m_hasAxisA = new QCheckBox(QStringLiteral("A 轴"), box);
        m_hasAxisB = new QCheckBox(QStringLiteral("B 轴"), box);
        axisRow->addWidget(m_hasAxisA);
        axisRow->addWidget(m_hasAxisB);
        axisRow->addStretch(1);

        form->addRow(QStringLiteral("五轴"), m_fiveAxisPost);
        form->addRow(QStringLiteral("旋转轴"), axisRow);

        m_useG54->setChecked(true);

        form->addRow(QStringLiteral("程序号 O"), m_programNo);
        form->addRow(QString(), m_useG54);

        paramLayout->addWidget(box);
    }

    // Buttons
    // Two rows of two: four buttons of this length do not fit the parameter panel at any
    // sane width, and the layout used to push the last one outside it.
    auto* btnRow = new QHBoxLayout();
    auto* btnGen    = new QPushButton(QStringLiteral("生成刀路 & G 代码"), paramPanel);
    auto* btnSave   = new QPushButton(QStringLiteral("保存 G 代码"), paramPanel);
    auto* btnRect   = new QPushButton(QStringLiteral("重置为矩形"), paramPanel);
    auto* btnCheck  = new QPushButton(QStringLiteral("校验 G 代码"), paramPanel);
    btnGen->setDefault(true);

    btnRow->addWidget(btnGen);
    btnRow->addWidget(btnSave);
    paramLayout->addLayout(btnRow);

    auto* btnRow2 = new QHBoxLayout();
    btnRow2->addWidget(btnCheck);
    btnRow2->addWidget(btnRect);
    paramLayout->addLayout(btnRow2);

    // Open the separate 3D window.
    {
        auto* row3d = new QHBoxLayout();

        m_view3dBtn = new QToolButton(paramPanel);
        m_view3dBtn->setText(QStringLiteral("打开 3D 视图"));
        m_view3dBtn->setToolTip(
            QStringLiteral("在独立窗口中显示 3D 模型和刀路。\n"
                           "独立窗口是为了避免 OCCT 原生窗口与主界面的绘制冲突。"));
        m_view3dBtn->setMinimumHeight(28);
        connect(m_view3dBtn, &QToolButton::clicked, this, [this]() { show3DWindow(); });

        row3d->addWidget(m_view3dBtn, 1);
        paramLayout->addLayout(row3d);

#ifdef MYCAM_HAS_OCCT
        // Nothing to open without OCCT.
#else
        m_view3dBtn->setEnabled(false);
        m_view3dBtn->setToolTip(QStringLiteral("本次构建未启用 OpenCASCADE"));
#endif
    }

    // ---- multi-operation program ----
    //
    // One program that changes tools, instead of two programs the operator has to
    // run in order. The operations are built from the current settings: a drill for
    // every hole in the model, then a pocket or contour with the tool on screen.
    //
    // ---- operation list ----
    //
    // Replaces the fixed "drill then mill" pair. Each row is one operation; the buttons
    // add, remove and reorder them, and selecting a row shows that operation's own tool,
    // speeds and depths below the list. A program of four or five passes is normal on a
    // real part - rough, semi-finish, finish, clean the corners - and a fixed sequence
    // cannot express that.
    {
        auto* box = new QGroupBox(QStringLiteral("工序列表"), paramPanel);
        auto* vbox = new QVBoxLayout(box);

        m_opsList = new QListWidget(box);
        m_opsList->setMinimumHeight(110);
        m_opsList->setSelectionMode(QAbstractItemView::SingleSelection);
        vbox->addWidget(m_opsList);

        auto* buttons = new QHBoxLayout();
        buttons->setSpacing(4);

        m_opAddBtn    = new QToolButton(box);
        m_opRemoveBtn = new QToolButton(box);
        m_opUpBtn     = new QToolButton(box);
        m_opDownBtn   = new QToolButton(box);

        m_opAddBtn->setText(QStringLiteral("+ 添加"));
        m_opRemoveBtn->setText(QStringLiteral("− 删除"));
        m_opUpBtn->setText(QStringLiteral("↑ 上移"));
        m_opDownBtn->setText(QStringLiteral("↓ 下移"));

        m_opAddBtn->setToolTip(QStringLiteral("在选中行之后插入一道工序"));
        m_opRemoveBtn->setToolTip(QStringLiteral("删除选中的工序"));
        m_opUpBtn->setToolTip(QStringLiteral("上移选中的工序"));
        m_opDownBtn->setToolTip(QStringLiteral("下移选中的工序"));

        buttons->addWidget(m_opAddBtn);
        buttons->addWidget(m_opRemoveBtn);
        buttons->addWidget(m_opUpBtn);
        buttons->addWidget(m_opDownBtn);

        // One click turns the recognised features into an ordered plan: which tool,
        // which strategy, which speeds. The alternative is that every part is planned
        // by hand, which is where the mistakes come from.
        m_opAutoPlanBtn = new QToolButton(box);
        m_opAutoPlanBtn->setText(QStringLiteral("自动规划"));
        m_opAutoPlanBtn->setToolTip(
            QStringLiteral("从当前 STEP 的特征自动生成工序列表（刀具、转速、进给、顺序）"));
        buttons->addWidget(m_opAutoPlanBtn);

        buttons->addStretch(1);
        vbox->addLayout(buttons);

        // ---- editor for the selected row ----
        m_opEditor = new QWidget(box);
        {
            auto* form = new QFormLayout(m_opEditor);
            form->setFieldGrowthPolicy(QFormLayout::AllNonFixedFieldsGrow);
            form->setRowWrapPolicy(QFormLayout::DontWrapRows);

            m_opType = new QComboBox(m_opEditor);
            guardWheel(m_opType);
            m_opType->addItem(QStringLiteral("钻孔"), static_cast<int>(OperationType::Drill));
            m_opType->addItem(QStringLiteral("挖腔"), static_cast<int>(OperationType::Pocket));
            m_opType->addItem(QStringLiteral("轮廓铣"), static_cast<int>(OperationType::Contour));
            m_opType->addItem(QStringLiteral("清角"),
                              static_cast<int>(OperationType::CornerClean));

            m_opToolNumber = new QSpinBox(m_opEditor);
            guardWheel(m_opToolNumber);
            m_opToolNumber->setRange(1, 99);

            m_opDiameter = makeDoubleSpin(m_opEditor, 0.1, 100.0, 0.5, 2,
                                          QStringLiteral(" mm"));
            m_opSpeed = makeSpin(m_opEditor, 100, 40000, 500, QStringLiteral(" rpm"));
            m_opFeed  = makeDoubleSpin(m_opEditor, 1.0, 10000.0, 10.0, 0,
                                       QStringLiteral(" mm/min"));
            m_opPlunge = makeDoubleSpin(m_opEditor, 1.0, 10000.0, 10.0, 0,
                                        QStringLiteral(" mm/min"));
            m_opCutDepth = makeDoubleSpin(m_opEditor, 0.05, 50.0, 0.1, 2,
                                          QStringLiteral(" mm"));
            m_opStepOver = makeDoubleSpin(m_opEditor, 20.0, 100.0, 5.0, 0,
                                          QStringLiteral(" % 直径"));

            form->addRow(QStringLiteral("类型"), m_opType);
            form->addRow(QStringLiteral("刀号"), m_opToolNumber);
            form->addRow(QStringLiteral("直径"), m_opDiameter);
            form->addRow(QStringLiteral("转速"), m_opSpeed);
            form->addRow(QStringLiteral("进给"), m_opFeed);
            form->addRow(QStringLiteral("下刀进给"), m_opPlunge);
            form->addRow(QStringLiteral("每刀深度"), m_opCutDepth);
            form->addRow(QStringLiteral("步距"), m_opStepOver);

            // 3+2 tilt. Left at 0 (the default) the operation is an ordinary
            // three-axis one and the program is bit-for-bit what it used to be.
            //
            // Only shown as a row in the form; whether the machine CAN tilt is a
            // property of its configuration, checked when the program is built.
            m_opTiltA = makeDoubleSpin(m_opEditor, -90.0, 90.0, 1.0, 1, QStringLiteral(" °"));
            m_opTiltA->setToolTip(QStringLiteral("绕 X 轴倾斜（A 轴）。0 = 垂直。最大 ±90°"));

            m_opTiltB = makeDoubleSpin(m_opEditor, -90.0, 90.0, 1.0, 1, QStringLiteral(" °"));
            m_opTiltB->setToolTip(QStringLiteral("绕 Y 轴倾斜（B 轴）。0 = 垂直。最大 ±90°"));

            form->addRow(QStringLiteral("A 倾斜"), m_opTiltA);
            form->addRow(QStringLiteral("B 倾斜"), m_opTiltB);
        }
        vbox->addWidget(m_opEditor);

        // ---- tool library ----
        //
        // Apply a saved cutter to the selected row in one click. Without this the same six
        // numbers have to be retyped for every operation using that tool, and the mistake
        // that matters - aluminium speeds on a steel part - is one slipped digit away.
        // Two rows rather than one: the parameter panel is about 330 px wide, and a
        // label, a combo box and two buttons on one line pushed "存为刀具" past the right
        // edge, where it could not be clicked.
        {
            auto* labelRow = new QHBoxLayout();
            labelRow->setSpacing(4);

            auto* libLabel = new QLabel(QStringLiteral("刀具库"), box);
            m_toolLibBox = new QComboBox(box);
            guardWheel(m_toolLibBox);
            m_toolLibBox->setToolTip(QStringLiteral("选择刀具后点「应用到当前工序」"));

            labelRow->addWidget(libLabel);
            labelRow->addWidget(m_toolLibBox, 1);
            vbox->addLayout(labelRow);

            auto* btnRow = new QHBoxLayout();
            btnRow->setSpacing(4);

            m_toolLibApply = new QToolButton(box);
            m_toolLibApply->setText(QStringLiteral("应用到当前工序"));
            m_toolLibApply->setToolTip(QStringLiteral("把选中的刀具参数填入当前选中的工序"));

            m_toolLibSave = new QToolButton(box);
            m_toolLibSave->setText(QStringLiteral("存为刀具"));
            m_toolLibSave->setToolTip(
                QStringLiteral("把当前工序的刀号/直径/转速/进给存进刀具库"));

            btnRow->addWidget(m_toolLibApply, 1);
            btnRow->addWidget(m_toolLibSave, 1);
            vbox->addLayout(btnRow);
        }

        auto* hint = new QLabel(
            QStringLiteral("按从上到下的顺序执行，自动插入换刀。\n"
                           "清角必须排在挖腔之后。"),
            box);
        hint->setWordWrap(true);
        hint->setStyleSheet(QStringLiteral("color:#555c66; font-size:11px;"));
        vbox->addWidget(hint);

        // ---- list behaviour ----
        connect(m_opsList, &QListWidget::currentRowChanged, this, [this](int row)
        {
            loadOperationEditor(row);
        });

        connect(m_toolLibApply, &QToolButton::clicked, this,
                [this]() { applySelectedTool(); });
        connect(m_toolLibSave, &QToolButton::clicked, this,
                [this]() { saveCurrentToolToLibrary(); });

        reloadToolLibrary();

        // Any edit is written straight through to the model, then the row text is
        // refreshed so the summary always matches what the operation will do.
        auto applyEditor = [this]()
        {
            const int row = m_opsList ? m_opsList->currentRow() : -1;
            if (row < 0)
                return;
            storeOperationEditor(row);
            refreshOperationList();
        };

        connect(m_opType, &QComboBox::currentIndexChanged, this, [this](int)
        {
            // Changing the type replaces the row with that type's defaults: keeping the
            // old speeds when switching from drilling to milling would carry a drill's
            // 3000 rpm into an end mill.
            const int row = m_opsList ? m_opsList->currentRow() : -1;
            if (row < 0)
                return;

            const auto type = static_cast<OperationType>(m_opType->currentData().toInt());
            if (m_operations[static_cast<std::size_t>(row)].type != type)
            {
                m_operations[static_cast<std::size_t>(row)] = makeDefaultOperation(type);
                syncOperationsToModel();
                refreshOperationList();
                loadOperationEditor(row);
            }
        });

        connect(m_opToolNumber, &QSpinBox::valueChanged, this, [applyEditor](int)
        { applyEditor(); });
        connect(m_opDiameter, &QDoubleSpinBox::valueChanged, this, [applyEditor](double)
        { applyEditor(); });
        connect(m_opSpeed, &QSpinBox::valueChanged, this, [applyEditor](int)
        { applyEditor(); });
        connect(m_opFeed, &QDoubleSpinBox::valueChanged, this, [applyEditor](double)
        { applyEditor(); });
        connect(m_opPlunge, &QDoubleSpinBox::valueChanged, this, [applyEditor](double)
        { applyEditor(); });
        connect(m_opCutDepth, &QDoubleSpinBox::valueChanged, this, [applyEditor](double)
        { applyEditor(); });
        connect(m_opStepOver, &QDoubleSpinBox::valueChanged, this, [applyEditor](double)
        { applyEditor(); });

        connect(m_opAutoPlanBtn, &QToolButton::clicked, this,
                [this]() { onAutoPlan(); });

        connect(m_opAddBtn, &QToolButton::clicked, this, [this]()
        {
            const int at = (m_opsList && m_opsList->currentRow() >= 0)
                               ? m_opsList->currentRow() + 1
                               : static_cast<int>(m_operations.size());

            // Default to whichever type is not already present, so a second "add" is
            // useful instead of duplicating the row above.
            OperationType type = OperationType::Pocket;
            if (!m_operations.empty())
                type = m_operations.back().type == OperationType::Pocket
                           ? OperationType::Contour
                           : OperationType::Pocket;

            m_operations.insert(m_operations.begin() + at, makeDefaultOperation(type));

            // Give the new row the model's Z range, like the others. Without this a
            // freshly added operation kept stockTopZ = 0 and cut nothing.
            syncOperationsToModel();

            refreshOperationList();
            if (m_opsList)
                m_opsList->setCurrentRow(at);
        });

        connect(m_opRemoveBtn, &QToolButton::clicked, this, [this]()
        {
            const int row = m_opsList ? m_opsList->currentRow() : -1;
            if (row < 0 || row >= static_cast<int>(m_operations.size()))
                return;

            m_operations.erase(m_operations.begin() + row);

            refreshOperationList();
            loadOperationEditor(m_opsList ? m_opsList->currentRow() : -1);
        });

        connect(m_opUpBtn, &QToolButton::clicked, this, [this]()
        {
            const int row = m_opsList ? m_opsList->currentRow() : -1;
            if (row <= 0 || row >= static_cast<int>(m_operations.size()))
                return;

            std::swap(m_operations[static_cast<std::size_t>(row)],
                      m_operations[static_cast<std::size_t>(row - 1)]);

            refreshOperationList();
            if (m_opsList)
                m_opsList->setCurrentRow(row - 1);
        });

        connect(m_opDownBtn, &QToolButton::clicked, this, [this]()
        {
            const int row = m_opsList ? m_opsList->currentRow() : -1;
            if (row < 0 || row + 1 >= static_cast<int>(m_operations.size()))
                return;

            std::swap(m_operations[static_cast<std::size_t>(row)],
                      m_operations[static_cast<std::size_t>(row + 1)]);

            refreshOperationList();
            if (m_opsList)
                m_opsList->setCurrentRow(row + 1);
        });

        // Build the default list with the model's Z range already applied.
        //
        // makeDefaultOperation() cannot know the model, and its stockTopZ = 0 default made
        // every drill pass compute a depth of 2 mm from a part whose top is at Z=16. That
        // depth is what decides G81 versus G83, so the program asked for a plain drilling
        // cycle on an 18 mm deep Ø3.5 hole - a drill that would break.
        m_operations.clear();
        m_operations.push_back(makeDefaultOperation(OperationType::Drill));
        m_operations.push_back(makeDefaultOperation(OperationType::Pocket));
        m_operations.push_back(makeDefaultOperation(OperationType::CornerClean));

        syncOperationsToModel();

        refreshOperationList();
        m_opsList->setCurrentRow(0);

        paramLayout->addWidget(box);
    }

    // Generate the program from the operation list above.
    {
        m_buildProgramBtn = new QPushButton(QStringLiteral("按工序列表生成程序"), paramPanel);
        m_buildProgramBtn->setToolTip(
            QStringLiteral("按列表顺序生成包含换刀的完整 G 代码。需要先导入 STEP 模型。"));
        connect(m_buildProgramBtn, &QPushButton::clicked,
                this, [this]() { onBuildProgram(); });
        paramLayout->addWidget(m_buildProgramBtn);
    }
    m_validationLabel = new QLabel(paramPanel);
    m_validationLabel->setWordWrap(true);
    m_validationLabel->setTextInteractionFlags(Qt::TextSelectableByMouse);
    m_validationLabel->setStyleSheet(
        QStringLiteral("color:#2c7a5c; font-family:Consolas,monospace; font-size:11px;"));
    paramLayout->addWidget(m_validationLabel);

    m_summary = new QLabel(paramPanel);
    m_summary->setWordWrap(true);
    m_summary->setStyleSheet(QStringLiteral("color:#555c66;"));
    paramLayout->addWidget(m_summary);

    m_contourLabel = new QLabel(paramPanel);
    m_contourLabel->setWordWrap(true);
    m_contourLabel->setStyleSheet(QStringLiteral("color:#2c7a5c; font-weight:bold;"));
    paramLayout->addWidget(m_contourLabel);

    paramLayout->addStretch(1);

    auto* paramScroll = new QScrollArea(this);
    paramScroll->setWidget(paramPanel);
    paramScroll->setWidgetResizable(true);

    // Horizontal scrolling ON, and a generous maximum width.
    //
    // The panel used to be capped at 380 px with the horizontal bar disabled, which does
    // not make the content fit - it makes whatever overflows disappear past the right
    // edge. Buttons in the preset row and the generate row were simply not reachable.
    //
    // Keeping the bar available means a narrow window degrades to "scroll a little"
    // instead of "some controls are gone", and raising the cap lets the user drag the
    // splitter wider when they would rather see everything at once.
    paramScroll->setHorizontalScrollBarPolicy(Qt::ScrollBarAsNeeded);
    paramScroll->setMinimumWidth(300);
    paramScroll->setMaximumWidth(QWIDGETSIZE_MAX);

    // ---- centre: 2D preview + 3D view in tabs ----
    m_preview = new ContourPreview(this);
    m_preview->setMinimumWidth(260);

    // The 2D preview goes directly in its tab; the playback strip is added BELOW the
    // tab widget so it controls BOTH views.
    //
    // Putting the strip inside the 2D tab made it disappear as soon as the user
    // switched to the 3D tab, which is exactly when playback is most useful - the
    // 3D view is the one that shows whether a move actually clears the part.
    auto* previewTab = m_preview;

    // Ticker for the simulation. It only runs while playing, so an idle window does
    // not repaint thirty times a second.
    m_playTimer = new QTimer(this);
    m_playTimer->setInterval(33);   // ~30 fps
    connect(m_playTimer, &QTimer::timeout, this, [this]() { onPlaybackTick(); });

    // ---- shared playback strip ----
    auto* playStrip = new QWidget(this);
    {
        auto* bar = new QHBoxLayout(playStrip);
        bar->setContentsMargins(4, 2, 4, 4);

        m_playBtn = new QToolButton(playStrip);
        m_playBtn->setText(QStringLiteral("▶ 播放"));
        m_playBtn->setToolTip(QStringLiteral("播放 / 暂停刀路仿真（2D 和 3D 同步）"));
        m_playBtn->setMinimumWidth(76);

        m_playResetBtn = new QToolButton(playStrip);
        m_playResetBtn->setText(QStringLiteral("⟲"));
        m_playResetBtn->setToolTip(QStringLiteral("回到起点"));

        m_playSlider = new QSlider(Qt::Horizontal, playStrip);
        m_playSlider->setRange(0, 1000);
        m_playSlider->setValue(0);
        m_playSlider->setToolTip(QStringLiteral("拖动查看任意位置的刀具位置"));

        m_playSpeed = new QComboBox(playStrip);
        // The listed values multiply PlaybackState::movesPerSecond. 1x is the default
        // and is deliberately slow enough to follow; the faster entries are there for
        // skimming a long program.
        m_playSpeed->addItem(QStringLiteral("0.25×"), 0.25);
        m_playSpeed->addItem(QStringLiteral("0.5×"), 0.5);
        m_playSpeed->addItem(QStringLiteral("1×"), 1.0);
        m_playSpeed->addItem(QStringLiteral("2×"), 2.0);
        m_playSpeed->addItem(QStringLiteral("5×"), 5.0);
        m_playSpeed->addItem(QStringLiteral("20×"), 20.0);
        m_playSpeed->setCurrentIndex(2);   // 1x
        m_playSpeed->setToolTip(QStringLiteral("仿真速度"));

        m_playInfo = new QLabel(QStringLiteral("—"), playStrip);
        m_playInfo->setMinimumWidth(120);
        m_playInfo->setStyleSheet(
            QStringLiteral("color:#555c66; font-family:Consolas,monospace; font-size:11px;"));

        bar->addWidget(m_playBtn);
        bar->addWidget(m_playResetBtn);
        bar->addWidget(m_playSlider, 1);
        bar->addWidget(m_playSpeed);
        bar->addWidget(m_playInfo);
    }

    connect(m_playBtn, &QToolButton::clicked, this, [this]()
    {
        if (m_playback.empty())
            return;
        m_playback.toggle();
        updatePlaybackUi();
    });

    connect(m_playResetBtn, &QToolButton::clicked, this, [this]()
    {
        m_playback.reset();
        m_playTimer->stop();
        applyPlaybackFrame();
        updatePlaybackUi();
    });

    connect(m_playSlider, &QSlider::sliderMoved, this, [this](int v)
    {
        if (m_playback.empty())
            return;
        m_playback.seekFraction(static_cast<double>(v) / 1000.0);
        applyPlaybackFrame();
        updatePlaybackUi();
    });

    connect(m_playSpeed, &QComboBox::currentIndexChanged, this, [this](int)
    {
        m_playback.state().speed =
            m_playSpeed->currentData().toDouble();
    });

    // ---- centre column: 2D preview + playback strip ----
    //
    // The 3D view is NOT in this layout. It lives in its own top-level window.
    //
    // Reason: OcctViewer is a WA_NativeWindow widget that OCCT paints into directly.
    // Placed inside the main window's layout it fought Qt over the same pixels -
    // QTabWidget and QStackedWidget both ended up re-showing the 2D page whenever a
    // sibling took focus, and neither currentChanged, setUpdatesEnabled nor a Show-event
    // filter prevented it. A separate top-level window sidesteps the whole class of
    // problem: the two views share no parent, no layout and no paint region.
    auto* viewColumn = new QWidget(this);
    {
        auto* v = new QVBoxLayout(viewColumn);
        v->setContentsMargins(0, 0, 0, 0);
        v->setSpacing(0);
        v->addWidget(previewTab, 1);
        v->addWidget(playStrip);
        viewColumn->setMinimumWidth(260);
    }

    // ---- 3D window ----
    //
    // Created lazily on first use so a 2D-only session never pays for an OCCT context.
    // The menu action and the toolbar button both call show3DWindow().
    m_view3dBtn = nullptr;

    // ---- right: G-code ----
    //
    // Wrapped in a container with a find bar. QPlainTextEdit has no built-in search, and
    // a read-only code pane without Ctrl+F is close to unusable: locating the start of one
    // operation in a four-thousand-line file meant scrolling.
    auto* gcodeBox = new QWidget(this);
    {
        auto* gv = new QVBoxLayout(gcodeBox);
        gv->setContentsMargins(0, 0, 0, 0);
        gv->setSpacing(0);

        // ---- find bar (hidden until Ctrl+F) ----
        m_findBar = new QWidget(gcodeBox);
        {
            auto* fh = new QHBoxLayout(m_findBar);
            fh->setContentsMargins(4, 2, 4, 2);
            fh->setSpacing(4);

            auto* label = new QLabel(QStringLiteral("查找"), m_findBar);

            m_findEdit = new QLineEdit(m_findBar);
            m_findEdit->setPlaceholderText(QStringLiteral("输入要查找的内容，回车跳到下一个"));
            m_findEdit->setClearButtonEnabled(true);

            m_findNextBtn = new QToolButton(m_findBar);
            m_findNextBtn->setText(QStringLiteral("↓"));
            m_findNextBtn->setToolTip(QStringLiteral("下一个 (Enter)"));

            m_findPrevBtn = new QToolButton(m_findBar);
            m_findPrevBtn->setText(QStringLiteral("↑"));
            m_findPrevBtn->setToolTip(QStringLiteral("上一个 (Shift+Enter)"));

            m_findCloseBtn = new QToolButton(m_findBar);
            m_findCloseBtn->setText(QStringLiteral("×"));
            m_findCloseBtn->setToolTip(QStringLiteral("关闭 (Esc)"));

            m_findInfo = new QLabel(m_findBar);
            m_findInfo->setMinimumWidth(80);
            m_findInfo->setStyleSheet(QStringLiteral("color:#c0392b; font-size:11px;"));

            fh->addWidget(label);
            fh->addWidget(m_findEdit, 1);
            fh->addWidget(m_findPrevBtn);
            fh->addWidget(m_findNextBtn);
            fh->addWidget(m_findCloseBtn);
            fh->addWidget(m_findInfo);
        }
        m_findBar->setVisible(false);
        gv->addWidget(m_findBar);

        // Always-visible toggle, so the feature does not depend on a shortcut at all.
        auto* topRow = new QWidget(gcodeBox);
        {
            auto* th = new QHBoxLayout(topRow);
            th->setContentsMargins(4, 2, 4, 2);
            th->setSpacing(4);

            // Status of the pane: "generated" or "edited by hand".
            //
            // The pane is read-only by default because the program is derived from the
            // toolpath, and text that no longer matches the path is the most dangerous kind
            // of file: it looks fine, runs, and cuts somewhere else. Editing is allowed, but
            // it has to be a deliberate act and it has to be visible afterwards.
            m_gcodeEditedLabel = new QLabel(topRow);
            m_gcodeEditedLabel->setStyleSheet(
                QStringLiteral("color:#c0392b; font-size:11px; font-weight:bold;"));

            m_gcodeEditBtn = new QToolButton(topRow);
            m_gcodeEditBtn->setText(QStringLiteral("编辑"));
            m_gcodeEditBtn->setCheckable(true);
            m_gcodeEditBtn->setToolTip(
                QStringLiteral("解锁 G 代码编辑。手动修改后需要点「校验 G 代码」确认没有改坏。"));

            auto* findToggle = new QToolButton(topRow);
            findToggle->setText(QStringLiteral("查找 (Ctrl+F)"));
            findToggle->setToolTip(QStringLiteral("在 G 代码中查找"));

            th->addWidget(m_gcodeEditedLabel);
            th->addStretch(1);
            th->addWidget(m_gcodeEditBtn);
            th->addWidget(findToggle);

            connect(findToggle, &QToolButton::clicked, this, [this]()
            {
                m_findBar->setVisible(true);
                m_findEdit->setFocus();
                m_findEdit->selectAll();
            });

            connect(m_gcodeEditBtn, &QToolButton::toggled, this, [this](bool on)
            {
                m_gcode->setReadOnly(!on);

                if (on)
                {
                    m_gcodeEditBtn->setText(QStringLiteral("编辑中…"));
                    m_gcode->setStyleSheet(
                        QStringLiteral("QPlainTextEdit { background:#fff8e7; }"));
                    m_gcode->setFocus();
                    statusBar()->showMessage(
                        QStringLiteral("G 代码已解锁，可以直接修改。改完请点「校验 G 代码」。"),
                        6000);
                }
                else
                {
                    m_gcodeEditBtn->setText(QStringLiteral("编辑"));
                    m_gcode->setStyleSheet(QString());
                }
            });

        }
        gv->addWidget(topRow);

    m_gcode = new QPlainTextEdit(gcodeBox);
    gv->addWidget(m_gcode, 1);

    // Any edit made while unlocked marks the text as hand-modified.
    //
    // The flag distinguishes "the generator produced this" from "someone typed in this",
    // and it decides how the validation result is read: after an edit a round-trip
    // difference is the expected outcome, not a bug.
    //
    // Connected AFTER the widget exists. The earlier attempt hooked the signal while
    // m_gcode was still null, and connect() against a null sender fails silently - the
    // marker simply never appeared.
    connect(m_gcode, &QPlainTextEdit::textChanged, this, [this]()
    {
        if (m_gcode->isReadOnly())
            return;      // programmatic setPlainText

        m_gcodeEdited = true;

        if (m_gcodeEditedLabel)
            m_gcodeEditedLabel->setText(
                QStringLiteral("✎ 已手动修改，与刀路不再保证一致"));
    });

        connect(m_findEdit, &QLineEdit::textChanged, this, [this](const QString& t)
        {
            if (!t.isEmpty())
                findInGCode(t);
        });
        connect(m_findEdit, &QLineEdit::returnPressed, this,
                [this]() { findInGCode(m_findEdit->text(), true); });
        connect(m_findNextBtn, &QToolButton::clicked, this,
                [this]() { findInGCode(m_findEdit->text(), true); });
        connect(m_findPrevBtn, &QToolButton::clicked, this,
                [this]() { findInGCode(m_findEdit->text(), false); });
        connect(m_findCloseBtn, &QToolButton::clicked, this,
                [this]() { m_findBar->setVisible(false); m_gcode->setFocus(); });
    }

    m_gcode->setReadOnly(true);
    m_gcode->setLineWrapMode(QPlainTextEdit::NoWrap);
    m_gcode->setMinimumWidth(260);
    m_gcode->setPlaceholderText(QStringLiteral("点击「生成刀路 && G 代码」后在这里显示"));

    // Ctrl+F opens the find bar.
    //
    // Bound to the WINDOW, not to the code pane. A QShortcut parented to a widget only
    // fires while that widget has focus, and after pressing "生成完整程序" the focus is on
    // the button - so Ctrl+F did nothing unless the user first clicked inside the code.
    // WindowShortcut context makes it work from anywhere in the main window.
    auto* findShortcut = new QShortcut(QKeySequence::Find, this);
    findShortcut->setContext(Qt::WindowShortcut);
    connect(findShortcut, &QShortcut::activated, this, [this]()
    {
        m_findBar->setVisible(true);
        m_findEdit->setFocus();
        m_findEdit->selectAll();
    });

    auto* escShortcut = new QShortcut(QKeySequence(Qt::Key_Escape), m_findBar);
    connect(escShortcut, &QShortcut::activated, this, [this]()
    {
        m_findBar->setVisible(false);
        m_gcode->setFocus();
    });

    QFont mono(QStringLiteral("Consolas"));
    mono.setStyleHint(QFont::Monospace);
    mono.setPointSize(10);
    m_gcode->setFont(mono);

    // G-code syntax highlighting.
    m_highlighter = new GCodeHighlighter(m_gcode->document());

    // ---- assemble ----
    // Give the preview and the G-code pane equal stretch so neither is squeezed
    // out when the window is narrow.
    auto* splitter = new QSplitter(Qt::Horizontal, this);
    splitter->addWidget(paramScroll);
    splitter->addWidget(viewColumn);
    splitter->addWidget(gcodeBox);
    splitter->setStretchFactor(0, 0);
    splitter->setStretchFactor(1, 1);
    splitter->setStretchFactor(2, 1);
    splitter->setChildrenCollapsible(false);
    // A wider initial panel: the operation list, its editor and the tool library all live
    // here, and 330 px cut the buttons off.
    splitter->setSizes({400, 460, 400});

    setCentralWidget(splitter);
    statusBar()->showMessage(QStringLiteral("就绪"));

    connect(btnGen,  &QPushButton::clicked, this, &MainWindow::onGenerate);
    connect(btnSave, &QPushButton::clicked, this, &MainWindow::onSaveGCode);
    connect(btnCheck, &QPushButton::clicked, this, &MainWindow::onValidate);
    connect(btnRect, &QPushButton::clicked, this, &MainWindow::onResetToRectangle);

    // Parameter changes regenerate automatically (debounced).
    m_debounce = new QTimer(this);
    m_debounce->setSingleShot(true);
    m_debounce->setInterval(350);
    connect(m_debounce, &QTimer::timeout, this, &MainWindow::onAutoRegenerate);
    connectAutoUpdate();

    loadParametersIntoUi();
}

void MainWindow::connectAutoUpdate()
{
    // Spin boxes: valueChanged fires while typing / spinning.
    for (QDoubleSpinBox* box : {m_toolDiameter, m_feedRate, m_plungeFeed, m_safeZ,
                                m_stockTopZ, m_finalZ, m_cutDepth, m_allowance,
                                m_stepOver})
    {
        if (box)
            connect(box, &QDoubleSpinBox::valueChanged, this, &MainWindow::scheduleRegenerate);
    }
    for (QSpinBox* box : {m_toolNumber, m_spindleSpeed})
    {
        connect(box, &QSpinBox::valueChanged, this, &MainWindow::scheduleRegenerate);
    }

    // Program number only affects the header, but regenerating is cheap enough.
    connect(m_programNo, &QSpinBox::valueChanged, this, &MainWindow::scheduleRegenerate);

    connect(m_climbMilling, &QCheckBox::toggled, this, &MainWindow::scheduleRegenerate);
    connect(m_useG54,       &QCheckBox::toggled, this, &MainWindow::scheduleRegenerate);

    // Switching between contour milling and pocket milling changes the whole
    // toolpath, so it must regenerate too.
    if (m_strategy)
    {
        connect(m_strategy, &QComboBox::currentIndexChanged,
                this, &MainWindow::scheduleRegenerate);
    }

    // Arc output changes the G-code text (and the annotated path), so it must
    // regenerate as well.
    if (m_useArcs)
    {
        connect(m_useArcs, &QCheckBox::toggled,
                this, &MainWindow::scheduleRegenerate);
    }

    // The pocket entry strategy changes the toolpath itself.
    if (m_continuous)
    {
        connect(m_continuous, &QCheckBox::toggled,
                this, &MainWindow::scheduleRegenerate);
    }

    // Avoiding the holes changes the toolpath entirely.
    if (m_pocketAvoidHoles)
    {
        connect(m_pocketAvoidHoles, &QCheckBox::toggled,
                this, &MainWindow::scheduleRegenerate);
    }
}

void MainWindow::scheduleRegenerate()
{
    if (m_suppressAutoUpdate || !m_debounce)
        return;
    m_debounce->start();   // restart: waits until the user stops changing values
}

void MainWindow::onAutoRegenerate()
{
    if (m_contour.size() < 3)
        return;

    // Do not silently overwrite a multi-operation program.
    //
    // Once the user has pressed "按工序列表生成程序", the preview and the G-code pane
    // hold that program. Auto-regenerating on a parameter change replaced them with a
    // single-operation toolpath, while the summary underneath still described the
    // four-operation program - so the pane and the summary disagreed about what was on
    // screen. Instead, note that the program is stale and let the user rebuild it.
    if (!m_gcodeMultiOperation)
    {
        regenerate(false);
        return;
    }

    if (m_summary)
    {
        m_summary->setText(
            m_summary->text() +
            QStringLiteral("<br><span style='color:#c0392b;'>"
                           "⚠ 参数已修改，请重新点「按工序列表生成程序」</span>"));
    }
}

void MainWindow::buildMenu()
{
    QMenu* fileMenu = menuBar()->addMenu(QStringLiteral("文件(&F)"));

    QAction* actLoad = fileMenu->addAction(QStringLiteral("打开轮廓(&O)..."));
    actLoad->setShortcut(QKeySequence::Open);
    connect(actLoad, &QAction::triggered, this, &MainWindow::onLoadContour);

    QAction* actStep = fileMenu->addAction(QStringLiteral("导入 STEP 模型(&I)..."));
    actStep->setShortcut(QKeySequence(QStringLiteral("Ctrl+Shift+O")));
#ifdef MYCAM_HAS_OCCT
    connect(actStep, &QAction::triggered, this, &MainWindow::onLoadStep);
#else
    actStep->setEnabled(false);
    actStep->setToolTip(QStringLiteral("本次构建未启用 OpenCASCADE"));
#endif

    QAction* actSave = fileMenu->addAction(QStringLiteral("保存 G 代码(&S)..."));
    actSave->setShortcut(QKeySequence::Save);
    connect(actSave, &QAction::triggered, this, &MainWindow::onSaveGCode);

    fileMenu->addSeparator();
    QAction* actQuit = fileMenu->addAction(QStringLiteral("退出(&Q)"));
    actQuit->setShortcut(QKeySequence::Quit);
    connect(actQuit, &QAction::triggered, this, &QWidget::close);

    QMenu* viewMenu = menuBar()->addMenu(QStringLiteral("视图(&V)"));
    {
        QAction* actRapids = viewMenu->addAction(QStringLiteral("显示快速移动 (G00)"));
        actRapids->setCheckable(true);
        actRapids->setChecked(false);
        actRapids->setToolTip(
            QStringLiteral("勾选后，2D 预览用灰色虚线画出 G00 空行程。\n"
                           "用于区分「刀具真的斜穿了工件」和「只是层间抬刀定位」。"));
        connect(actRapids, &QAction::toggled, this, [this](bool on)
        {
            if (m_preview)
                m_preview->setRapidsVisible(on);
#ifdef MYCAM_HAS_OCCT
            if (m_viewer3d)
                m_viewer3d->setRapidsVisible(on);
#endif
        });
    }

#ifdef MYCAM_HAS_OCCT
    viewMenu->addSeparator();

    // View presets. Free rotation is good for exploring a part but poor for returning
    // to a known orientation, and checking a setup means looking at specific views:
    // top to compare against the drawing, isometric to judge clearance.
    {
        auto addViewAction = [this, viewMenu](const QString& text,
                                              const QKeySequence& key,
                                              void (OcctViewer::*fn)())
        {
            QAction* act = viewMenu->addAction(text);
            act->setShortcut(key);

            connect(act, &QAction::triggered, this, [this, fn]()
            {
                // Open the 3D window first, otherwise the change lands in a window the
                // user cannot see.
                show3DWindow();

                if (!m_viewer3d)
                    return;

                (m_viewer3d->*fn)();
            });
        };

        // Ctrl+digit, not a bare digit: a bare 1/2/3 shortcut would fire while the user
        // is typing a diameter into a spin box. The 3D widget itself also accepts bare
        // digits once it has focus (see OcctViewer::keyPressEvent), which is the fast
        // path for someone already working in that view.
        addViewAction(QStringLiteral("3D 顶视(&T)"),
                      QKeySequence(QStringLiteral("Ctrl+1")), &OcctViewer::viewTop);
        addViewAction(QStringLiteral("3D 前视(&F)"),
                      QKeySequence(QStringLiteral("Ctrl+2")), &OcctViewer::viewFront);
        addViewAction(QStringLiteral("3D 右视(&R)"),
                      QKeySequence(QStringLiteral("Ctrl+3")), &OcctViewer::viewRight);
        addViewAction(QStringLiteral("3D 轴测(&I)"),
                      QKeySequence(QStringLiteral("Ctrl+0")), &OcctViewer::viewIsometric);
        addViewAction(QStringLiteral("3D 适应窗口(&A)"),
                      QKeySequence(QStringLiteral("Ctrl+F")), &OcctViewer::fitAll);
    }
#endif

    QMenu* helpMenu = menuBar()->addMenu(QStringLiteral("帮助(&H)"));
    QAction* actAbout = helpMenu->addAction(QStringLiteral("关于(&A)"));
    connect(actAbout, &QAction::triggered, this, [this]()
    {
        QMessageBox::about(this, QStringLiteral("关于 MyCAM"),
                           QStringLiteral("<b>MyCAM 0.2.0</b><br><br>"
                                          "2.5D 轮廓铣 CAM（学习项目）<br>"
                                          "Qt 6 + OpenCASCADE<br><br>"
                                          "轮廓偏置、分层刀路、G 代码输出、STEP 轮廓提取。"));
    });
}

// ---------------------------------------------------------------------------
// Parameter sync
// ---------------------------------------------------------------------------
void MainWindow::loadParametersIntoUi()
{
    // Values are loaded from the defaults in model/Tool.h so the UI and the
    // algorithm always agree on defaults.
    const Tool defaultTool;
    const MachiningParams defaultParams;

    // Writing values fires valueChanged; suppress the auto-update while doing so.
    m_suppressAutoUpdate = true;

    m_toolNumber->setValue(defaultTool.number);
    m_toolDiameter->setValue(defaultTool.diameter);

    m_spindleSpeed->setValue(static_cast<int>(defaultParams.spindleSpeed));
    m_feedRate->setValue(defaultParams.feedRate);
    m_plungeFeed->setValue(defaultParams.plungeFeed);
    m_safeZ->setValue(defaultParams.safeZ);

    m_stockTopZ->setValue(defaultParams.stockTopZ);
    m_finalZ->setValue(defaultParams.finalZ);
    m_cutDepth->setValue(defaultParams.cutDepth);
    m_allowance->setValue(defaultParams.radialAllowance);

    m_climbMilling->setChecked(defaultParams.climbMilling);

    m_programNo->setValue(1000);
    m_useG54->setChecked(true);

    m_suppressAutoUpdate = false;
}

// ---------------------------------------------------------------------------
// Parameter access
// ---------------------------------------------------------------------------
Tool MainWindow::currentTool() const
{
    Tool tool;
    tool.number   = m_toolNumber->value();
    tool.diameter = m_toolDiameter->value();
    return tool;
}

Material MainWindow::currentMaterial() const
{
    if (!m_material)
        return Material::Unknown;

    const int idx = m_material->currentData().toInt();
    const std::vector<Material> all = allMaterials();
    if (idx >= 0 && idx < static_cast<int>(all.size()))
        return all[static_cast<std::size_t>(idx)];

    return Material::Unknown;
}

MachiningParams MainWindow::currentParams() const
{
    MachiningParams params;
    params.spindleSpeed    = m_spindleSpeed->value();
    params.feedRate        = m_feedRate->value();
    params.plungeFeed      = m_plungeFeed->value();
    params.safeZ           = m_safeZ->value();
    params.stockTopZ       = m_stockTopZ->value();
    params.finalZ          = m_finalZ->value();
    params.cutDepth        = m_cutDepth->value();
    params.radialAllowance = m_allowance->value();
    params.climbMilling    = m_climbMilling->isChecked();
    params.useArcs         = m_useArcs ? m_useArcs->isChecked() : false;
    params.continuousPocket = m_continuous ? m_continuous->isChecked() : false;
    return params;
}

// ---------------------------------------------------------------------------
// 3D window
// ---------------------------------------------------------------------------
void MainWindow::show3DWindow()
{
#ifdef MYCAM_HAS_OCCT
    if (!m_viewer3d)
    {
        // Lazy creation: an OCCT graphic driver plus OpenGL context is heavy, and a
        // 2D-only session never needs it.
        auto* win = new QWidget(nullptr, Qt::Window);
        win->setWindowTitle(QStringLiteral("MyCAM - 3D 视图"));
        win->setAttribute(Qt::WA_DeleteOnClose, false);

        // Follow the main window until the user moves this one by hand.
        //
        // The point of a separate 3D window is to compare it against the 2D view, and
        // that only works if they stay side by side: a floating window that the main
        // window creeps under while it is being dragged or resized defeats the purpose.
        m_dock3d = true;
        m_view3dWindow = win;
        win->installEventFilter(this);

        auto* lay = new QVBoxLayout(win);
        lay->setContentsMargins(0, 0, 0, 0);
        lay->setSpacing(0);

        m_viewer3d = new OcctViewer(win);
        lay->addWidget(m_viewer3d, 1);

        // ---- playback strip for the 3D window ----
        //
        // The strip in the main window drives the same Playback object, but with the
        // views in separate windows the user is looking at this one - having to reach
        // back to the main window to start a simulation defeats the point of a
        // dedicated 3D window. Both strips stay in sync through updatePlaybackUi().
        auto* bar3d = new QWidget(win);
        {
            auto* h = new QHBoxLayout(bar3d);
            h->setContentsMargins(6, 4, 6, 4);
            h->setSpacing(4);

            m_play3dBtn = new QToolButton(bar3d);
            m_play3dBtn->setText(QStringLiteral("▶ 播放"));
            m_play3dBtn->setMinimumWidth(76);
            m_play3dBtn->setToolTip(QStringLiteral("播放 / 暂停刀路仿真"));

            m_play3dResetBtn = new QToolButton(bar3d);
            m_play3dResetBtn->setText(QStringLiteral("⟲"));
            m_play3dResetBtn->setToolTip(QStringLiteral("回到起点"));

            m_play3dSlider = new QSlider(Qt::Horizontal, bar3d);
            m_play3dSlider->setRange(0, 1000);

            m_play3dSpeed = new QComboBox(bar3d);
            m_play3dSpeed->addItem(QStringLiteral("0.25×"), 0.25);
            m_play3dSpeed->addItem(QStringLiteral("0.5×"), 0.5);
            m_play3dSpeed->addItem(QStringLiteral("1×"), 1.0);
            m_play3dSpeed->addItem(QStringLiteral("2×"), 2.0);
            m_play3dSpeed->addItem(QStringLiteral("5×"), 5.0);
            m_play3dSpeed->addItem(QStringLiteral("20×"), 20.0);
            m_play3dSpeed->setCurrentIndex(2);   // 1x, matching the main strip
            guardWheel(m_play3dSpeed);

            m_play3dInfo = new QLabel(QStringLiteral("—"), bar3d);
            m_play3dInfo->setMinimumWidth(120);
            m_play3dInfo->setStyleSheet(
                QStringLiteral("color:#555c66; font-family:Consolas,monospace; font-size:11px;"));

            h->addWidget(m_play3dBtn);
            h->addWidget(m_play3dResetBtn);
            h->addWidget(m_play3dSlider, 1);
            h->addWidget(m_play3dSpeed);
            h->addWidget(m_play3dInfo);
        }
        lay->addWidget(bar3d);

        connect(m_play3dBtn, &QToolButton::clicked, this, [this]()
        {
            if (m_playback.empty())
                return;
            m_playback.toggle();
            updatePlaybackUi();
        });

        connect(m_play3dResetBtn, &QToolButton::clicked, this, [this]()
        {
            m_playback.reset();
            m_playTimer->stop();
            applyPlaybackFrame();
            updatePlaybackUi();
        });

        connect(m_play3dSlider, &QSlider::sliderMoved, this, [this](int v)
        {
            if (m_playback.empty())
                return;
            m_playback.seekFraction(static_cast<double>(v) / 1000.0);
            applyPlaybackFrame();
            updatePlaybackUi();
        });

        connect(m_play3dSpeed, &QComboBox::currentIndexChanged, this, [this](int)
        {
            m_playback.state().speed = m_play3dSpeed->currentData().toDouble();
        });

        auto* hint = new QLabel(
            QStringLiteral("左键拖动旋转  ·  右键拖动平移  ·  滚轮缩放  ·  "
                           "双击适应窗口  ·  1 顶视  2 前视  3 右视  0 轴测"),
            win);
        hint->setStyleSheet(
            QStringLiteral("color:#666; font-size:11px; padding:4px; background:#eee;"));
        lay->addWidget(hint);

        m_view3dWindow = win;
    }

    m_view3dWindow->show();

    // Place it next to the main window on first show, otherwise keep whatever position
    // the user chose.
    if (m_dock3d)
        dock3DWindow();

    m_view3dWindow->raise();
    m_view3dWindow->activateWindow();

    // Load the model only once the view is live.
    //
    // loadStep() needs an initialised OCCT context, and inside a top-level window that
    // context exists only after the window has been mapped. Loading at construction
    // time silently did nothing, which is why the new window came up black. Deferring
    // to the next event loop tick gives ensureInitialized() its chance first.
    QTimer::singleShot(0, this, [this]()
    {
        if (!m_viewer3d || !m_view3dWindow || !m_view3dWindow->isVisible())
            return;

        if (m_loadedInto3D != m_stepPath && !m_stepPath.isEmpty() &&
            m_viewer3d->isReady())
        {
            if (m_viewer3d->loadStep(m_stepPath).isEmpty())
                m_loadedInto3D = m_stepPath;
        }

        if (m_viewer3d->isReady())
            applyPlaybackFrame();
    });

    m_view3dWindow->setWindowState(m_view3dWindow->windowState() & ~Qt::WindowMinimized);
#else
    QMessageBox::information(this, QStringLiteral("3D 视图"),
                             QStringLiteral("本次构建未启用 OpenCASCADE。"));
#endif
}

// ---------------------------------------------------------------------------
// Docking the 3D window beside the main one
// ---------------------------------------------------------------------------
void MainWindow::dock3DWindow()
{
    if (!m_view3dWindow || !m_dock3d)
        return;

    QScreen* screen = this->screen();
    if (!screen)
        return;

    const QRect avail = screen->availableGeometry();
    const QRect mainRect = frameGeometry();

    // Preferred size: as tall as the main window, about as wide as the main window is
    // tall (a square-ish view reads well for 3D).
    int w = std::min(900, std::max(420, mainRect.height()));
    int h = mainRect.height();

    // Right side first.
    int x = mainRect.right() + 1;
    int y = mainRect.top();

    if (x + w > avail.right())
    {
        // Not enough room on the right: try the left.
        x = mainRect.left() - w;

        if (x < avail.left())
        {
            // Still not enough: put it below, sharing the width.
            x = mainRect.left();
            y = mainRect.bottom() + 1;
            w = mainRect.width();

            if (y + h > avail.bottom())
            {
                // Nowhere free: overlap the right edge of the screen rather than
                // dropping the window off it entirely.
                y = avail.top();
                h = avail.height();
            }
        }
    }

    // Clamp into the available area so the title bar is always reachable.
    w = std::min(w, avail.width());
    h = std::min(h, avail.height());
    x = std::clamp(x, avail.left(), std::max(avail.left(), avail.right() - w + 1));
    y = std::clamp(y, avail.top(), std::max(avail.top(), avail.bottom() - h + 1));

    m_view3dWindow->setGeometry(x, y, w, h);
}

// ---------------------------------------------------------------------------
// View page guard / window dock tracking
// ---------------------------------------------------------------------------
bool MainWindow::eventFilter(QObject* watched, QEvent* event)
{
    // The 3D window stopped being docked once the user moves or resizes it themselves:
    // continuing to chase the main window after that would fight the user.
    if (m_view3dWindow && watched == m_view3dWindow)
    {
        switch (event->type())
        {
        case QEvent::Move:
        case QEvent::Resize:
            if (!m_dock3dUpdate)
                m_dock3d = false;
            break;
        case QEvent::Close:
            m_dock3d = true;   // re-dock the next time it is opened
            break;
        default:
            break;
        }
    }

    return QMainWindow::eventFilter(watched, event);
}

void MainWindow::moveEvent(QMoveEvent* event)
{
    QMainWindow::moveEvent(event);

    if (m_dock3d && m_view3dWindow && m_view3dWindow->isVisible() &&
        m_view3dWindow->isActiveWindow() == false)
    {
        // Follow the main window while docked. The flag tells the filter that this
        // move was ours, not the user's.
        m_dock3dUpdate = true;
        dock3DWindow();
        m_dock3dUpdate = false;
    }
}

void MainWindow::resizeEvent(QResizeEvent* event)
{
    QMainWindow::resizeEvent(event);

    if (m_dock3d && m_view3dWindow && m_view3dWindow->isVisible())
    {
        m_dock3dUpdate = true;
        dock3DWindow();
        m_dock3dUpdate = false;
    }
}

// ---------------------------------------------------------------------------
// Find in the G-code pane
// ---------------------------------------------------------------------------
void MainWindow::findInGCode(const QString& text, bool forward)
{
    if (!m_gcode || !m_findInfo)
        return;

    if (text.isEmpty())
    {
        m_findInfo->clear();
        m_gcode->setExtraSelections({});
        return;
    }

    const QTextDocument::FindFlags flags =
        forward ? QTextDocument::FindFlags{} : QTextDocument::FindBackward;

    // Start from the current selection so repeated presses advance, but never from inside
    // the match just found.
    QTextCursor start = m_gcode->textCursor();

    if (start.hasSelection())
    {
        if (forward)
            start.setPosition(start.selectionEnd());
        else
            start.setPosition(start.selectionStart());
    }

    QTextCursor hit = m_gcode->document()->find(text, start, flags);

    if (hit.isNull())
    {
        // Wrap around: search from the top (or the bottom, going backwards).
        QTextCursor edge = m_gcode->document()->find(
            text, forward ? 0 : m_gcode->document()->characterCount(),
            flags | QTextDocument::FindFlags{});

        hit = edge;
    }

    if (hit.isNull())
    {
        m_findInfo->setText(QStringLiteral("未找到"));
        m_findInfo->setStyleSheet(QStringLiteral("color:#c0392b; font-size:11px;"));
        m_gcode->setExtraSelections({});
        return;
    }

    m_gcode->setTextCursor(hit);

    // Centre the hit rather than merely making it visible.
    //
    // ensureCursorVisible() scrolls the minimum amount, which with a match near the edge
    // of a tall viewport leaves it a line or two from the border - and then the line
    // above and below look like the match. Scrolling the match to the middle makes it
    // unmistakable which line the counter refers to.
    {
        const int lineNo = hit.blockNumber();
        QScrollBar* bar = m_gcode->verticalScrollBar();
        const int visible = m_gcode->viewport()->height() / std::max(1, m_gcode->fontMetrics().height());
        bar->setValue(std::max(0, lineNo - visible / 2));
    }

    m_gcode->ensureCursorVisible();

    // Highlight the entire line the match sits on, not just the matched text.
    //
    // In G-code the interesting thing is usually the whole block - the comment line that
    // starts an operation, or the move that goes with a coordinate - and a thin selection
    // around a few characters is easy to miss in a wall of F500.0.
    {
        QTextCursor lineCursor(hit);
        lineCursor.movePosition(QTextCursor::StartOfBlock);
        lineCursor.movePosition(QTextCursor::EndOfBlock, QTextCursor::KeepAnchor);

        QTextEdit::ExtraSelection sel;
        sel.cursor = lineCursor;
        sel.format.setBackground(QColor(0xff, 0xf3, 0xcd));   // pale amber
        sel.format.setForeground(QColor(0x00, 0x00, 0x00));

        m_gcode->setExtraSelections({sel});
    }

    // Count the total number of hits and report the position of this one, so the user
    // knows whether they are on the first of twelve or the last of one.
    int total = 0;
    int index = 0;

    QTextCursor scan = m_gcode->document()->find(text, 0);
    while (!scan.isNull())
    {
        ++total;
        if (scan.selectionStart() <= hit.selectionStart())
            ++index;
        scan = m_gcode->document()->find(text, scan.selectionEnd());
    }

    m_findInfo->setText(QStringLiteral("%1 / %2").arg(index).arg(total));
    m_findInfo->setStyleSheet(QStringLiteral("color:#555c66; font-size:11px;"));
}

// ---------------------------------------------------------------------------
// Tool library
// ---------------------------------------------------------------------------
namespace {
// %APPDATA%\MyCAM\MyCAM\tools on Windows.
//
// Resolved here rather than inside ToolLibrary.cpp so that file stays independent of Qt:
// the format can then be tested without a QApplication, which is what the test suite does.
std::string toolDir()
{
    const QString base =
        QStandardPaths::writableLocation(QStandardPaths::AppDataLocation);
    const QString home = QDir::homePath() + QStringLiteral("/.mycam");
    return ((base.isEmpty() ? home : base) + QStringLiteral("/tools")).toStdString();
}
} // namespace

void MainWindow::reloadToolLibrary()
{
    if (!m_toolLibBox)
        return;

    const std::string dir = toolDir();

    // Seed the library the first time it does not exist.
    //
    // A new install showing "刀具库为空" with a dead Apply button reads as a broken
    // feature. Writing a few common cutters on first use gives the user something to
    // apply straight away; they are ordinary files afterwards, editable and deletable.
    {
        std::error_code ec;
        if (!std::filesystem::exists(dir, ec))
        {
            std::vector<std::string> seedErrors;
            writeTools(dir, starterTools(), &seedErrors);
        }
    }

    std::vector<std::string> warnings;
    const std::vector<ToolLibraryEntry> tools =
        listTools(dir, &warnings);

    m_toolLibBox->blockSignals(true);
    m_toolLibBox->clear();

    if (tools.empty())
    {
        m_toolLibBox->addItem(QStringLiteral("（刀具库为空）"), -1);
        m_toolLibApply->setEnabled(false);
    }
    else
    {
        for (const ToolLibraryEntry& t : tools)
        {
            m_toolLibBox->addItem(
                QStringLiteral("%1 · Ø%2 T%3")
                    .arg(utf8ToQString(t.name))
                    .arg(t.diameter, 0, 'f', 2)
                    .arg(t.number));
        }
        m_toolLibApply->setEnabled(true);
    }

    m_toolLibBox->blockSignals(false);

    for (const std::string& w : warnings)
        statusBar()->showMessage(QStringLiteral("刀具库：%1").arg(utf8ToQString(w)), 6000);
}

void MainWindow::applySelectedTool()
{
    const int row = m_opsList ? m_opsList->currentRow() : -1;
    if (row < 0)
        return;

    const QString name = m_toolLibBox->currentText();
    if (name.isEmpty())
        return;

    std::vector<std::string> warnings;
    const std::vector<ToolLibraryEntry> tools =
        listTools(toolDir(), &warnings);

    const int idx = m_toolLibBox->currentIndex();
    if (idx < 0 || idx >= static_cast<int>(tools.size()))
        return;

    const ToolLibraryEntry& t = tools[static_cast<std::size_t>(idx)];

    OperationItem& op = m_operations[static_cast<std::size_t>(row)];
    op.toolNumber   = t.number;
    op.diameter     = t.diameter;
    op.spindleSpeed = t.spindleSpeed;
    op.feedRate     = t.feedRate;
    op.plungeFeed   = t.plungeFeed;

    refreshOperationList();
    loadOperationEditor(row);

    statusBar()->showMessage(
        QStringLiteral("已应用刀具 %1（Ø%2 T%3）")
            .arg(utf8ToQString(t.name))
            .arg(t.diameter, 0, 'f', 2)
            .arg(t.number),
        4000);
}

void MainWindow::saveCurrentToolToLibrary()
{
    const int row = m_opsList ? m_opsList->currentRow() : -1;
    if (row < 0)
        return;

    const OperationItem& op = m_operations[static_cast<std::size_t>(row)];

    bool ok = false;
    const QString name = QInputDialog::getText(
        this, QStringLiteral("存为刀具"),
        QStringLiteral("刀具名称（例如「Ø6 三刃铝用」）："),
        QLineEdit::Normal,
        QStringLiteral("Ø%1 T%2").arg(op.diameter, 0, 'f', 2).arg(op.toolNumber),
        &ok);

    if (!ok || name.trimmed().isEmpty())
        return;

    ToolLibraryEntry entry;
    entry.name         = name.trimmed().toUtf8().toStdString();
    entry.number       = op.toolNumber;
    entry.diameter     = op.diameter;
    entry.spindleSpeed = op.spindleSpeed;
    entry.feedRate     = op.feedRate;
    entry.plungeFeed   = op.plungeFeed;

    const std::filesystem::path path =
        std::filesystem::path(toolDir()) /
        (sanitizeToolName(entry.name) + ".tool");

    std::string error;
    if (!saveToolFile(path.string(), entry, &error))
    {
        QMessageBox::warning(this, QStringLiteral("保存失败"),
                             utf8ToQString(error));
        return;
    }

    reloadToolLibrary();

    // Select the entry just written, so "save then apply" works without hunting for it.
    const int at = m_toolLibBox->findText(
        QStringLiteral("%1 · Ø%2 T%3")
            .arg(utf8ToQString(entry.name))
            .arg(entry.diameter, 0, 'f', 2)
            .arg(entry.number));
    if (at >= 0)
        m_toolLibBox->setCurrentIndex(at);

    statusBar()->showMessage(
        QStringLiteral("已存入刀具库：%1").arg(name), 4000);
}

// ---------------------------------------------------------------------------
// Editable operation list
// ---------------------------------------------------------------------------
void MainWindow::syncOperationsToModel()
{
    // Every operation's stock top and final depth come from the model, not from a
    // constant baked into the defaults.
    //
    // The drill depth in particular is only correct when stockTopZ matches the real top
    // face: generateDrilling() measures from there, and that measurement decides whether
    // the cycle is G81 or G83. With a hard-coded 0 against a part whose top is at 16 the
    // depth came out as 2 mm, the drilling ratio as 0.6, and an 18 mm hole got a plain
    // drilling cycle instead of a peck cycle.
    if (m_importedMaxZ <= m_importedMinZ)
        return;   // no model imported yet

    for (OperationItem& op : m_operations)
    {
        op.stockTopZ = m_importedMaxZ;
        op.finalZ    = m_importedMinZ;

        // The clearance plane must stay above the stock, or the machine rapid-moves into
        // the part between holes.
        if (op.safeZ <= op.stockTopZ)
            op.safeZ = op.stockTopZ + 10.0;
    }
}

void MainWindow::refreshOperationList()
{
    if (!m_opsList)
        return;

    // Remember the selection so adding or reordering does not lose the user's place.
    const int keep = m_opsList->currentRow();

    m_opsList->blockSignals(true);
    m_opsList->clear();

    for (std::size_t i = 0; i < m_operations.size(); ++i)
    {
        auto* item = new QListWidgetItem(
            QStringLiteral("%1. %2")
                .arg(static_cast<int>(i) + 1)
                .arg(utf8ToQString(m_operations[i].summary())));
        item->setData(Qt::UserRole, static_cast<int>(i));
        m_opsList->addItem(item);
    }

    m_opsList->blockSignals(false);

    if (!m_operations.empty())
    {
        const int row = std::clamp(keep, 0, static_cast<int>(m_operations.size()) - 1);
        m_opsList->setCurrentRow(row);
    }
}
void MainWindow::onAutoPlan()
{
    // One click: recognised features -> ordered plan -> operation list.
    //
    // The plan is a starting point, not a verdict: it fills the list with the tool, the
    // speeds and the order it would pick, and the user can change any row afterwards.
    // That is the difference between a tool that plans for you and one that decides for
    // you - the list is still editable.
    if (m_stepPath.isEmpty())
    {
        statusBar()->showMessage(QStringLiteral("请先导入 STEP 模型"), 5000);
        return;
    }

    FeatureRecognizer rec;
    const FeatureSet features = rec.recognise(m_stepPath.toStdString());

    if (features.features.empty())
    {
        statusBar()->showMessage(QStringLiteral("模型中未识别到可加工的几何特征"), 6000);
        return;
    }

    const ProcessPlan plan = planProcess(features);

    if (plan.steps.empty())
    {
        statusBar()->showMessage(QStringLiteral("自动规划没有产生工序"), 6000);
        return;
    }

    // ---- replace the list with the plan ----
    m_operations.clear();

    for (const ProcessStep& s : plan.steps)
    {
        OperationItem item;

        switch (s.feature)
        {
        case FeatureType::Hole:     item = makeDefaultOperation(OperationType::Drill);  break;
        case FeatureType::Pocket:   item = makeDefaultOperation(OperationType::Pocket); break;
        case FeatureType::Boss:     item = makeDefaultOperation(OperationType::Contour); break;
        case FeatureType::Slot:     item = makeDefaultOperation(OperationType::Pocket); break;
        case FeatureType::Chamfer:  item = makeDefaultOperation(OperationType::Contour); break;
        case FeatureType::FreeForm: item = makeDefaultOperation(OperationType::Contour); break;
        default:                    item = makeDefaultOperation(OperationType::Contour); break;
        }

        item.diameter         = s.diameter;
        item.spindleSpeed     = s.spindleSpeed;
        item.feedRate         = s.feedRate;
        item.plungeFeed       = s.plungeFeed;
        item.cutDepth         = s.cutDepth;
        item.stepOverPercent  = s.stepOverPercent;

        // The pocket's own outline, when the recogniser produced one. Without it the
        // pocket would be machined as the whole part boundary - which is not the pocket.
        if (!s.source.outline.empty())
            item.loops.push_back(s.source.outline);

        m_operations.push_back(item);
    }

    syncOperationsToModel();
    refreshOperationList();

    statusBar()->showMessage(
        QStringLiteral("自动规划：%1 道工序（%2）")
            .arg(static_cast<int>(plan.steps.size()))
            .arg(QString::fromStdString(features.summary())),
        8000);
}


void MainWindow::loadOperationEditor(int row)
{
    if (row < 0 || row >= static_cast<int>(m_operations.size()))
    {
        m_opEditor->setEnabled(false);
        return;
    }

    m_opEditor->setEnabled(true);

    const OperationItem& op = m_operations[static_cast<std::size_t>(row)];

    // Block every signal while filling: each setValue would otherwise fire the "user
    // edited this" handler and write a half-populated row back into the list.
    const QSignalBlocker b1(m_opType);
    const QSignalBlocker b2(m_opToolNumber);
    const QSignalBlocker b3(m_opDiameter);
    const QSignalBlocker b4(m_opSpeed);
    const QSignalBlocker b5(m_opFeed);
    const QSignalBlocker b6(m_opPlunge);
    const QSignalBlocker b7(m_opCutDepth);
    const QSignalBlocker b8(m_opStepOver);

    m_opType->setCurrentIndex(m_opType->findData(static_cast<int>(op.type)));
    m_opToolNumber->setValue(op.toolNumber);
    m_opDiameter->setValue(op.diameter);
    m_opSpeed->setValue(op.spindleSpeed);
    m_opFeed->setValue(op.feedRate);
    m_opPlunge->setValue(op.plungeFeed);
    m_opCutDepth->setValue(op.cutDepth);
    m_opStepOver->setValue(op.stepOverPercent);
    m_opTiltA->setValue(op.tiltA);
    m_opTiltB->setValue(op.tiltB);
}

void MainWindow::storeOperationEditor(int row)
{
    if (row < 0 || row >= static_cast<int>(m_operations.size()))
        return;

    OperationItem& op = m_operations[static_cast<std::size_t>(row)];

    op.type             = static_cast<OperationType>(m_opType->currentData().toInt());
    op.toolNumber       = m_opToolNumber->value();
    op.diameter         = m_opDiameter->value();
    op.spindleSpeed     = m_opSpeed->value();
    op.feedRate         = m_opFeed->value();
    op.plungeFeed       = m_opPlunge->value();
    op.cutDepth         = m_opCutDepth->value();
    op.stepOverPercent  = m_opStepOver->value();
    op.tiltA            = m_opTiltA->value();
    op.tiltB            = m_opTiltB->value();
}

// ---------------------------------------------------------------------------
// Follow the program in the G-code pane during playback
// ---------------------------------------------------------------------------
void MainWindow::followGCodeInPlayback(std::size_t previewIndex)
{
    if (!m_gcode || !m_followGCode)
        return;

    if (previewIndex >= m_previewLines.size())
        return;

    const int line = m_previewLines[previewIndex];
    if (line < 0)
        return;

    QTextBlock block = m_gcode->document()->findBlockByNumber(line);
    if (!block.isValid())
        return;

    // Scroll so the block sits about a third of the way down: the lines just executed stay
    // visible above it, and the ones coming up fill the rest.
    {
        QScrollBar* bar = m_gcode->verticalScrollBar();
        const int lineHeight = std::max(1, m_gcode->fontMetrics().height());
        const int visible = std::max(1, m_gcode->viewport()->height() / lineHeight);
        bar->setValue(std::max(0, line - visible / 3));
    }

    // Highlight the whole block. The text cursor is deliberately left in place: moving it
    // would scroll the view again and undo the position just set.
    QTextCursor c(block);
    c.movePosition(QTextCursor::EndOfBlock, QTextCursor::KeepAnchor);

    QTextEdit::ExtraSelection sel;
    sel.cursor = c;
    sel.format.setBackground(QColor(0xff, 0xf0, 0xb0));   // amber
    sel.format.setForeground(QColor(0x00, 0x00, 0x00));

    m_gcode->setExtraSelections({sel});
}

void MainWindow::clearGCodeFollow()
{
    if (m_gcode)
        m_gcode->setExtraSelections({});
}

// Playback
// ---------------------------------------------------------------------------
void MainWindow::loadPlayback(const AnnotatedToolpath& path)
{
    // The writer ends every program with a retract to the clearance plane, and that move
    // is in the file. The toolpath it came from does not contain it, so a round-trip
    // comparison would report one extra point. Appending it here keeps the two sequences
    // point-for-point comparable.
    AnnotatedToolpath comparable = path;

    // Multi-operation programs already carry the retract in their preview (buildProgram
    // appends one per operation), so this only fills the gap for the single-operation
    // path builders. The Z test makes it idempotent either way.
    if (!comparable.empty())
    {
        const MachiningParams mp = currentParams();

        if (std::fabs(comparable.back().pos.z - mp.safeZ) > 1e-6)
        {
            PathPoint retract;
            retract.pos    = comparable.back().pos;
            retract.pos.z  = mp.safeZ;
            retract.motion = Motion::Rapid;
            comparable.push_back(retract);
        }
    }

    m_lastAnnotatedPath = comparable;
    m_playback.setPath(path);

    if (!m_playTimer->isActive())
        m_playTimer->stop();

    applyPlaybackFrame();
    updatePlaybackUi();
}

void MainWindow::onPlaybackTick()
{
    if (!m_playback.state().playing)
    {
        m_playTimer->stop();
        return;
    }

    // Advance by the real elapsed interval, so a dropped frame does not slow the
    // simulation down.
    const double dt = m_playTimer->interval() / 1000.0;
    m_playback.advance(dt);

    applyPlaybackFrame();
    updatePlaybackUi();

    if (!m_playback.state().playing)
        m_playTimer->stop();
}

void MainWindow::applyPlaybackFrame()
{
    if (m_playback.empty())
    {
        m_preview->clearSimulationOverlay();
#ifdef MYCAM_HAS_OCCT
        if (m_viewer3d)
        {
            m_viewer3d->clearTraversedPath();
            m_viewer3d->hideTool();
        }
#endif
        return;
    }

    const AnnotatedToolpath traversed = m_playback.traversed();

    const ToolPosition tp = m_playback.toolPosition();

    // The disc uses the milling tool's radius: it is the widest cutter in the
    // program, so an approach that overlaps the part shows up.
    const double radius = currentTool().radius();

    // The two views are in separate windows now, so both are updated unconditionally.
    m_preview->setSimulationOverlay(traversed, true, tp.x, tp.y, tp.z, radius);

    // Follow the program in the G-code pane.
    //
    // The simulation is a way to check what a program does, and that check is done by
    // reading the block being executed at the same time as watching the cutter. Without
    // this the pane sits at the top while a 5000-line program runs, and the connection
    // between a suspicious move and the line that produced it has to be made by hand.
    followGCodeInPlayback(tp.index);

#ifdef MYCAM_HAS_OCCT
    // Drive the 3D view from the same frame.
    //
    // setToolPosition()/setTraversedPath() call ensureInitialized() themselves, so
    // there is deliberately NO isReady() guard here: guarding on it meant that until
    // the 3D tab had been shown once, every frame was silently dropped, and a
    // simulation started from the 2D tab never appeared in 3D at all. If the widget
    // has no size yet those calls are no-ops; the tab-switch handler re-applies the
    // frame once it does.
    if (m_viewer3d)
    {
        std::vector<OcctViewer::PathSegment> segs;
        segs.reserve(traversed.size());

        for (std::size_t i = 1; i < traversed.size(); ++i)
        {
            const PathPoint& a = traversed[i - 1];
            const PathPoint& b = traversed[i];

            OcctViewer::PathSegment s;
            s.x1 = a.pos.x; s.y1 = a.pos.y; s.z1 = a.pos.z;
            s.x2 = b.pos.x; s.y2 = b.pos.y; s.z2 = b.pos.z;
            s.rapid = (b.motion == Motion::Rapid);
            segs.push_back(s);
        }

        m_viewer3d->setTraversedPath(segs);
        m_viewer3d->setToolPosition(tp.x, tp.y, tp.z, radius, radius * 6.0);
    }
#endif
}

void MainWindow::updatePlaybackUi()
{
    if (!m_playBtn || !m_playSlider || !m_playInfo)
        return;

    // Both strips show the same state; the 3D one may not exist yet.
    const auto sync = [this](QToolButton* btn, QToolButton* reset,
                             QSlider* slider, QLabel* info, QComboBox* speed)
    {
        if (!btn || !slider || !info)
            return;

        if (m_playback.empty())
        {
            btn->setText(QStringLiteral("▶ 播放"));
            btn->setEnabled(false);
            if (reset)  reset->setEnabled(false);
            slider->setEnabled(false);
            info->setText(QStringLiteral("—"));
            return;
        }

        btn->setEnabled(true);
        if (reset)  reset->setEnabled(true);
        slider->setEnabled(true);

        const bool playing = m_playback.state().playing;
        btn->setText(playing ? QStringLiteral("⏸ 暂停")
                             : QStringLiteral("▶ 播放"));

        // Block signals so the programmatic update does not re-seek.
        const int sliderPos = static_cast<int>(m_playback.progressFraction() * 1000.0);
        slider->blockSignals(true);
        slider->setValue(sliderPos);
        slider->blockSignals(false);

        const ToolPosition tp = m_playback.toolPosition();
        const int k = static_cast<int>(m_playback.progressFraction() * 100.0);

        info->setText(QStringLiteral("%1%  X%2 Y%3 Z%4")
                          .arg(k)
                          .arg(tp.x, 0, 'f', 1)
                          .arg(tp.y, 0, 'f', 1)
                          .arg(tp.z, 0, 'f', 1));

        // Keep the speed selectors in step, without recursing.
        if (speed)
        {
            const double want = m_playback.state().speed;
            for (int i = 0; i < speed->count(); ++i)
            {
                if (std::fabs(speed->itemData(i).toDouble() - want) < 1e-6)
                {
                    if (speed->currentIndex() != i)
                    {
                        speed->blockSignals(true);
                        speed->setCurrentIndex(i);
                        speed->blockSignals(false);
                    }
                    break;
                }
            }
        }
    };

    sync(m_playBtn, m_playResetBtn, m_playSlider, m_playInfo, m_playSpeed);
    sync(m_play3dBtn, m_play3dResetBtn, m_play3dSlider, m_play3dInfo, m_play3dSpeed);

    if (m_playback.state().playing && !m_playTimer->isActive())
        m_playTimer->start();
}

// ---------------------------------------------------------------------------
// Complete program: drill then mill, with a tool change
// ---------------------------------------------------------------------------
void MainWindow::onBuildProgram()
{
    if (m_operations.empty())
    {
        QMessageBox::warning(this, QStringLiteral("没有工序"),
                             QStringLiteral("工序列表是空的。\n\n请用「+ 添加」加入至少一道工序。"));
        return;
    }

    // A model is required for every operation type: the contour comes from the STEP
    // outline, the holes from its cylinders. Without one the program could only ever be
    // a rectangle cut in mid-air, and the failure it produced - "模型中没有可钻孔的圆柱孔"
    // pointing at operation 1 - said nothing about the actual cause.
    if (m_stepPath.isEmpty())
    {
        QMessageBox::warning(
            this, QStringLiteral("还没有模型"),
            QStringLiteral("当前没有导入 STEP 模型，用的是默认矩形轮廓。\n\n"
                           "生成程序需要模型的轮廓和孔信息。\n"
                           "请先用「文件 → 导入 STEP」打开一个零件。"));
        return;
    }

    // The same safety gate the single-operation path uses: a clearance plane below
    // the part must not reach a machine, and a multi-tool program is even less readable
    // at a glance, so it gets the same treatment.
    {
        ParamCheckInput gateInput;
        gateInput.tool     = currentTool();
        gateInput.params   = currentParams();
        gateInput.material = currentMaterial();

        const ParamCheckResult gate = checkParameters(gateInput);
        if (!gate.ok)
        {
            QString list;
            for (const ParamIssue& iss : gate.issues)
            {
                if (iss.severity == ParamSeverity::Critical)
                    list += QStringLiteral("• %1\n").arg(utf8ToQString(iss.message));
            }
            QMessageBox::warning(this, QStringLiteral("参数错误"),
                                 QStringLiteral("参数存在致命错误，无法生成安全程序：\n\n%1")
                                     .arg(list));
            return;
        }
    }

    // ---- validate the list itself ----
    //
    // These are the mistakes that produce a program which looks fine and machines
    // wrongly, so they are refused here rather than left to the operator to notice.
    {
        // Tool numbers must be unique per tool: two operations sharing a number get no
        // tool change between them, so the second one runs with the first one's cutter.
        for (std::size_t i = 0; i < m_operations.size(); ++i)
        {
            for (std::size_t j = i + 1; j < m_operations.size(); ++j)
            {
                const OperationItem& a = m_operations[i];
                const OperationItem& b = m_operations[j];

                if (a.toolNumber == b.toolNumber &&
                    std::fabs(a.diameter - b.diameter) > 1e-6)
                {
                    QMessageBox::warning(
                        this, QStringLiteral("刀具号冲突"),
                        QStringLiteral("第 %1 道和第 %2 道工序都用了 T%3，但直径不同"
                                       "（Ø%4 和 Ø%5）。\n\n"
                                       "同一个刀具号只能对应一把刀，否则中间不会换刀。\n"
                                       "请给其中一道改成别的刀具号。")
                            .arg(static_cast<int>(i) + 1)
                            .arg(static_cast<int>(j) + 1)
                            .arg(a.toolNumber)
                            .arg(a.diameter, 0, 'f', 2)
                            .arg(b.diameter, 0, 'f', 2));
                    return;
                }
            }
        }

        // A corner pass needs a pocket before it, and a smaller cutter than that pocket.
        for (std::size_t i = 0; i < m_operations.size(); ++i)
        {
            if (m_operations[i].type != OperationType::CornerClean)
                continue;

            int pocketAt = -1;
            for (int k = static_cast<int>(i) - 1; k >= 0; --k)
            {
                if (m_operations[static_cast<std::size_t>(k)].type == OperationType::Pocket)
                {
                    pocketAt = k;
                    break;
                }
            }

            if (pocketAt < 0)
            {
                QMessageBox::warning(
                    this, QStringLiteral("清角位置不对"),
                    QStringLiteral("第 %1 道是清角，但前面没有挖腔工序。\n\n"
                                   "清角是清挖腔留下的拐角残料，必须先有挖腔。")
                        .arg(static_cast<int>(i) + 1));
                return;
            }

            if (m_operations[i].diameter >=
                m_operations[static_cast<std::size_t>(pocketAt)].diameter)
            {
                QMessageBox::warning(
                    this, QStringLiteral("清角刀太大"),
                    QStringLiteral("第 %1 道清角刀 Ø%2 不小于第 %3 道挖腔刀 Ø%4。\n\n"
                                   "清角靠的是更小的半径才能进拐角，刀具必须明显更小。")
                        .arg(static_cast<int>(i) + 1)
                        .arg(m_operations[i].diameter, 0, 'f', 2)
                        .arg(pocketAt + 1)
                        .arg(m_operations[static_cast<std::size_t>(pocketAt)].diameter,
                             0, 'f', 2));
                return;
            }
        }
    }

    // ---- assemble ----
    std::vector<Operation> ops;
    ops.reserve(m_operations.size());

    for (const OperationItem& item : m_operations)
        ops.push_back(item.toOperation());

    ProgramOptions po;
    po.useG54    = m_useG54 ? m_useG54->isChecked() : true;
    po.programNo = m_programNo ? m_programNo->value() : 1000;
    po.fiveAxis  = static_cast<FiveAxisPost>(m_fiveAxisPost ? m_fiveAxisPost->currentData().toInt() : 0);
    po.hasAxisA  = m_hasAxisA ? m_hasAxisA->isChecked() : false;
    po.hasAxisB  = m_hasAxisB ? m_hasAxisB->isChecked() : false;

    const ProgramResult r = buildProgram(ops, m_holeInfo, m_contour, m_holes, po);

    if (!r.ok)
    {
        m_gcode->clear();
        m_summary->setText(QStringLiteral("<span style='color:#c0392b;'>"
                                          "程序生成失败：%1</span>")
                               .arg(utf8ToQString(r.error)));
        QMessageBox::warning(this, QStringLiteral("生成失败"),
                             utf8ToQString(r.error));
        return;
    }

    m_gcode->setPlainText(QString::fromUtf8(r.code.c_str()));
        markGCodeGenerated();
    m_preview->setAnnotatedToolpath(r.preview);

    // Keep the point-to-line map so playback can scroll the pane to the block being
    // executed.
    m_previewLines = r.previewLine;
    m_followGCode  = true;

    loadPlayback(r.preview);

    // From here the panes hold a multi-operation program; auto-regeneration must not
    // replace it behind the user's back.
    m_gcodeMultiOperation = true;

    // ---- summary ----
    QString summary;
    summary += QStringLiteral("完整程序：%1 道工序，%2 行")
                   .arg(r.steps.size())
                   .arg(r.lineCount);

    for (const ProgramResult::Step& s : r.steps)
    {
        // A skipped operation is not a failure - the program is valid, that operation
        // simply had nothing to do. A tick would suggest it ran.
        QString mark;
        if (s.skipped)
            mark = QStringLiteral("⏭ <span style='color:#b8860b;'>%1</span>")
                       .arg(utf8ToQString(s.skipReason));
        else
            mark = s.ok ? QStringLiteral("✔") : QStringLiteral("✖");

        summary += QStringLiteral("<br>%1. %2 %3")
                       .arg(s.index + 1)
                       .arg(utf8ToQString(s.label))
                       .arg(mark);
    }

    summary += QStringLiteral("<br><span style='color:#2c7a5c;'>"
                              "一个文件包含换刀，按顺序运行即可</span>");

    m_summary->setText(summary);
    statusBar()->showMessage(QStringLiteral("程序已生成 - %1 道工序，%2 行")
                                 .arg(r.steps.size())
                                 .arg(r.lineCount));
}

// ---------------------------------------------------------------------------
// Drill pipeline
// ---------------------------------------------------------------------------
DrillParams MainWindow::currentDrillParams() const
{
    DrillParams dp;

    dp.spindleSpeed = m_spindleSpeed ? m_spindleSpeed->value() : 3000.0;
    dp.feedRate     = m_plungeFeed ? m_plungeFeed->value() : 100.0;
    dp.safeZ        = m_safeZ ? m_safeZ->value() : 20.0;

    // The R plane sits a couple of millimetres above the stock top, which keeps the
    // drill out of the part while still saving most of the approach.
    const double topZ = m_stockTopZ ? m_stockTopZ->value() : 0.0;
    dp.retractZ = topZ + 2.0;

    // If the clearance plane is not above R the worker rejects it, so lift it here:
    // the user picked safeZ for contour milling, not for drilling.
    if (dp.safeZ <= dp.retractZ)
        dp.safeZ = dp.retractZ + 10.0;

    dp.useG54 = m_useG54 ? m_useG54->isChecked() : true;

    return dp;
}

void MainWindow::regenerateDrilling(bool reportErrors)
{
    const Tool tool = currentTool();

    const auto fail = [&](const QString& msg)
    {
        m_preview->setToolpath({});
        m_preview->setLeftoverRegions({});
        m_gcode->clear();
        m_summary->setText(QStringLiteral("<span style='color:#c0392b;'>钻孔失败：%1</span>")
                               .arg(msg));
        statusBar()->showMessage(QStringLiteral("钻孔失败：%1").arg(msg));
        if (reportErrors)
            QMessageBox::warning(this, QStringLiteral("钻孔失败"), msg);
    };

    if (m_holeInfo.empty())
    {
        fail(QStringLiteral("没有孔信息。\n\n"
                            "钻孔需要 STEP 模型里的圆柱孔——请先导入 STEP 文件。"));
        return;
    }

    // The drill must fit the hole, so a Ø6 end mill (the usual pocket tool) cannot
    // drill a Ø3.5 hole. Say so explicitly rather than silently drilling nothing.
    const DrillParams dp = currentDrillParams();

    const DrillResult result =
        generateDrilling(m_holeInfo, tool, dp, m_stockTopZ->value());

    if (!result.ok)
    {
        fail(QString::fromUtf8(result.error.c_str()));
        return;
    }

    m_gcode->setPlainText(QString::fromUtf8(result.code.c_str()));
        markGCodeGenerated();
    m_preview->setLeftoverRegions({});

    // Preview: show the holes and the plunge per hole.
    m_preview->setContour(m_contour);
    m_preview->setAnnotatedToolpath(result.path);
    loadPlayback(result.path);

    // ---- summary ----
    QString summary;
    summary += QStringLiteral("钻孔：%1 个孔，Ø%2 mm 钻头")
                   .arg(result.holeCount)
                   .arg(tool.diameter, 0, 'f', 2);

    summary += QStringLiteral("<br>循环 %1，钻孔深度 %2 mm")
                   .arg(result.cycle == DrillCycle::G83
                            ? QStringLiteral("G83 啄钻")
                            : QStringLiteral("G81 定点钻"))
                   .arg(result.drillDepth, 0, 'f', 2);

    if (result.cycle == DrillCycle::G83)
    {
        summary += QStringLiteral("<br>每次啄深 %1 mm").arg(result.peckDepthUsed, 0, 'f', 2);
    }

    if (result.skippedTooSmall > 0)
    {
        summary += QStringLiteral("<br><span style='color:#b8860b;'>"
                                  "⚠ %1 个孔小于钻头直径，已跳过</span>")
                       .arg(result.skippedTooSmall);
    }

    // Count newlines without pulling in a helper: the code always ends with one.
    int lineCount = 0;
    for (char ch : result.code)
    {
        if (ch == '\n')
            ++lineCount;
    }

    summary += QStringLiteral("<br>G 代码 %1 行").arg(lineCount);

    m_summary->setText(summary);

    statusBar()->showMessage(QStringLiteral("钻孔 - %1 个孔，%2")
                                 .arg(result.holeCount)
                                 .arg(result.cycle == DrillCycle::G83 ? QStringLiteral("G83")
                                                                      : QStringLiteral("G81")));
}

// ---------------------------------------------------------------------------
// Core pipeline: contour -> toolpath -> G-code
// ---------------------------------------------------------------------------
void MainWindow::regenerate(bool reportErrors)
{
    // A single-operation rebuild replaces whatever is in the panes, so the panes no longer
    // hold a multi-operation program. Its line map no longer matches the text either.
    m_gcodeMultiOperation = false;
    m_previewLines.clear();

    if (m_contour.size() < 3)
    {
        m_preview->setContour(m_contour);
        m_preview->setToolpath({});
        m_gcode->clear();
        if (reportErrors)
            QMessageBox::warning(this, QStringLiteral("轮廓无效"),
                                 QStringLiteral("轮廓至少需要 3 个点。"));
        return;
    }

    const Tool            tool   = currentTool();
    const MachiningParams params = currentParams();

    // ---- drilling is a separate pipeline ----
    //
    // A drill cycle has nothing in common with a contour path: no contour offset,
    // no Z layers, one fixed cycle per hole. Routing it here keeps the whole
    // pocket/contour machinery untouched.
    const int strategyId = m_strategy ? m_strategy->currentData().toInt() : 0;
    if (strategyId == 2)
    {
        regenerateDrilling(reportErrors);
        return;
    }

    const bool pocketMode = m_strategy && m_strategy->currentData().toInt() == 1;
    const double stepOver = m_stepOver ? (m_stepOver->value() / 100.0) : 0.7;

    // Whether the pocket clears around the holes or runs straight through them.
    //
    // A through hole is already void, so the cutter may cross it without cutting
    // anything: ignoring the holes there gives a clean set of concentric loops
    // instead of loops chopped into fragments at every hole. A blind or stepped
    // hole still has material under it, so the cutter must go around.
    const bool avoidHoles = m_pocketAvoidHoles && m_pocketAvoidHoles->isChecked();

    // ---- parameter safety gate ----
    //
    // Runs BEFORE the toolpath is built, because some mistakes make every move
    // unsafe and there is nothing useful to show: a clearance plane below the part
    // means G43 drops the tool into the workpiece on the first block, and a
    // depth of cut larger than the tool snaps it on the first plunge. Generating
    // anyway - just to colour the summary red - puts a program in the editor that
    // LOOKS runnable.
    {
        ParamCheckInput gateInput;
        gateInput.tool     = tool;
        gateInput.params   = params;
        gateInput.material = currentMaterial();
        m_lastParamCheck = checkParameters(gateInput);

        if (!m_lastParamCheck.ok)
        {
            m_preview->setToolpath({});
            m_gcode->clear();

            QString list;
            for (const ParamIssue& iss : m_lastParamCheck.issues)
            {
                if (iss.severity != ParamSeverity::Critical)
                    continue;
                list += QStringLiteral("<li>%1</li>").arg(utf8ToQString(iss.message));
            }

            m_summary->setText(
                QStringLiteral("<span style='color:#c0392b;'>"
                               "✖ 参数存在致命错误，未生成程序：</span>"
                               "<ul style='margin-left:14px;'>%1</ul>")
                    .arg(list));

            const QString msg = QStringLiteral("参数存在致命错误，无法生成安全程序：\n\n%1")
                                    .arg(list.replace(QStringLiteral("<li>"), QStringLiteral("• "))
                                             .replace(QStringLiteral("</li>"), QStringLiteral("\n")));

            statusBar()->showMessage(QStringLiteral("参数错误，未生成程序"));
            if (reportErrors)
                QMessageBox::warning(this, QStringLiteral("参数错误"), msg);
            return;
        }
    }

    ContourToolpath toolpathGen;
    const MultiToolpathResult result =
        !pocketMode ? toolpathGen.generateOuterAndHoles(m_contour, m_holes, tool, params)
        : avoidHoles ? toolpathGen.generatePocketAvoiding(m_contour, m_holes, tool, params, stepOver)
                     : toolpathGen.generatePocket(m_contour, tool, params, stepOver);

    m_preview->setContour(m_contour);

    if (!result.ok)
    {
        m_preview->setToolpath({});
        m_gcode->clear();
        const QString err = QString::fromStdString(result.error);
        m_summary->setText(QStringLiteral("<span style='color:#c0392b;'>生成失败：%1</span>").arg(err));
        statusBar()->showMessage(QStringLiteral("生成失败：%1").arg(err));
        if (reportErrors)
            QMessageBox::warning(this, QStringLiteral("生成失败"), err);
        return;
    }

    m_preview->setAnnotatedToolpath(result.annotated);
    loadPlayback(result.annotated);

    // ---- machine-safety checks ----
    //
    // Two questions a machinist asks before pressing cycle start, neither of which
    // the toolpath math can answer:
    //   1. does the path actually clear the pocket?
    //   2. are the numbers going to break the cutter?
    LeftoverReport leftover;
    if (pocketMode)
    {
        leftover = findPocketLeftover(result.annotated, m_contour, m_holes, tool);
    }

    // Highlight the uncut areas in the preview.
    {
        std::vector<Contour> regions;
        regions.reserve(leftover.regions.size());
        for (const LeftoverRegion& r : leftover.regions)
            regions.push_back(r.outline);
        m_preview->setLeftoverRegions(regions);
    }

    // ParamCheck already ran above; the result is in m_lastParamCheck.

#ifdef MYCAM_HAS_OCCT
    // Mirror the same path in the 3D view.
    if (m_viewer3d)
    {
        std::vector<OcctViewer::PathSegment> segs;
        segs.reserve(result.annotated.size());

        for (std::size_t i = 1; i < result.annotated.size(); ++i)
        {
            const PathPoint& a = result.annotated[i - 1];
            const PathPoint& b = result.annotated[i];

            OcctViewer::PathSegment s;
            s.x1 = a.pos.x; s.y1 = a.pos.y; s.z1 = a.pos.z;
            s.x2 = b.pos.x; s.y2 = b.pos.y; s.z2 = b.pos.z;
            s.rapid = (b.motion == Motion::Rapid);
            segs.push_back(s);
        }

        m_viewer3d->setToolpath(segs);

        // setToolpath rebuilds the whole scene (RemoveAll), which erases the tool
        // body and the traversed highlight that loadPlayback() had already drawn
        // earlier in this function. Re-applying the current frame afterwards puts
        // them back. This ordering bug is why the 3D view showed nothing while the
        // 2D preview animated.
        applyPlaybackFrame();
    }
#endif

    GCodeOptions options;
    options.programNumber = m_programNo->value();
    options.useG54        = m_useG54->isChecked();

    GCodeWriter writer;
    const QString code = QString::fromStdString(
        writer.build(result.annotated, tool, params, options));

    m_gcode->setPlainText(code);
        markGCodeGenerated();

    // Summary
    const std::vector<double> levels = planZLevels(params);
    QString summary = QStringLiteral("轮廓：%1（%2 点）<br>"
                                     "分层 %3 刀，总深 %4 mm<br>")
                          .arg(m_contourSource)
                          .arg(m_contour.size())
                          .arg(static_cast<int>(levels.size()))
                          .arg(params.stockTopZ - params.finalZ, 0, 'f', 2);

    if (pocketMode)
    {
        summary += QStringLiteral("挖腔：%1 圈（步距 %2% 直径）")
                       .arg(result.contours)
                       .arg(m_stepOver ? m_stepOver->value() : 70.0, 0, 'f', 0);
    }
    else
    {
        summary += QStringLiteral("加工轮廓 %1 条").arg(result.contours);
        if (!m_holes.empty())
        {
            summary += QStringLiteral("（含孔 %1 个）").arg(m_holes.size() - result.emptyHoles);
            if (result.emptyHoles > 0)
                summary += QStringLiteral("<br><span style='color:#c0392b;'>%1 个孔太小，刀具无法进入，已跳过</span>")
                               .arg(result.emptyHoles);
        }
    }

    summary += QStringLiteral("<br>刀路点数 %1<br>G 代码 %2 行")
                   .arg(result.points.size())
                   .arg(code.count('\n'));

    // ---- uncut material ----
    //
    // The report separates leftovers that are a property of the cutter from ones
    // that mean the path skipped an area. A single "6 % uncut" figure would make a
    // correct program look broken: every pocket corner keeps a small square that no
    // path with this tool can reach.
    if (pocketMode && leftover.available && leftover.ok)
    {
        if (leftover.clean || leftover.regions.empty())
        {
            summary += QStringLiteral("<br><span style='color:#2c7a5c;'>"
                                      "✔ 无残料（已切满目标区域）</span>");
        }
        else if (leftover.onlyRadiusLimited)
        {
            summary += QStringLiteral("<br><span style='color:#2c7a5c;'>"
                                      "✔ 无漏切（残料 %1 mm² 全在拐角，受刀具半径限制）</span>")
                           .arg(leftover.radiusLimitedArea, 0, 'f', 1);
            summary += QStringLiteral("<br><span style='color:#777;'>"
                                      "拐角处刀具走不到，需要用更小的刀具清角</span>");
        }
        else
        {
            summary += QStringLiteral("<br><span style='color:#c0392b;'>"
                                      "✖ 有 %1 处漏切，共 %2 mm²（拐角残料 %3 mm² 非漏切）</span>")
                           .arg(leftover.missedRegionCount)
                           .arg(leftover.missedArea, 0, 'f', 1)
                           .arg(leftover.radiusLimitedArea, 0, 'f', 1);
        }
    }

    // ---- parameter advisories ----
    if (m_lastParamCheck.criticalCount > 0 || m_lastParamCheck.warningCount > 0)
    {
        int shown = 0;
        const int total = m_lastParamCheck.criticalCount + m_lastParamCheck.warningCount;

        for (const ParamIssue& iss : m_lastParamCheck.issues)
        {
            if (iss.severity == ParamSeverity::Info)
                continue;

            if (shown >= 3)
            {
                summary += QStringLiteral("<br><span style='color:#777;'>…另有 %1 条</span>")
                               .arg(total - shown);
                break;
            }

            const bool crit = (iss.severity == ParamSeverity::Critical);
            summary += QStringLiteral("<br><span style='color:%1;'>%2 %3</span>")
                           .arg(crit ? QStringLiteral("#c0392b") : QStringLiteral("#b8860b"))
                           .arg(crit ? QStringLiteral("✖") : QStringLiteral("⚠"))
                           .arg(utf8ToQString(iss.message));
            ++shown;
        }
    }

    m_summary->setText(summary);

    statusBar()->showMessage(QStringLiteral("已生成 - %1 条路径，%2 层，%3 个刀位点")
                                 .arg(result.contours)
                                 .arg(static_cast<int>(levels.size()))
                                 .arg(result.points.size()));
}

// ---------------------------------------------------------------------------
// Slots
// ---------------------------------------------------------------------------
void MainWindow::onGenerate()
{
    regenerate(true);
}

void MainWindow::onLoadContour()
{
    const QString file = QFileDialog::getOpenFileName(
        this, QStringLiteral("打开轮廓文件"), QString(),
        QStringLiteral("轮廓文本 (*.txt *.csv);;所有文件 (*.*)"));

    if (file.isEmpty())
        return;

    QFile f(file);
    if (!f.open(QIODevice::ReadOnly | QIODevice::Text))
    {
        QMessageBox::warning(this, QStringLiteral("打开失败"), f.errorString());
        return;
    }

    // Format: one "X,Y" pair per line; "#" starts a comment.
    Contour contour;
    QTextStream in(&f);
    int lineNo = 0;
    while (!in.atEnd())
    {
        ++lineNo;
        const QString line = in.readLine().trimmed();
        if (line.isEmpty() || line.startsWith('#'))
            continue;

        const QStringList parts = line.split(',');
        if (parts.size() < 2)
        {
            QMessageBox::warning(this, QStringLiteral("格式错误"),
                                 QStringLiteral("第 %1 行不是 \"X,Y\" 格式").arg(lineNo));
            return;
        }

        bool okX = false, okY = false;
        const double x = parts.at(0).trimmed().toDouble(&okX);
        const double y = parts.at(1).trimmed().toDouble(&okY);
        if (!okX || !okY)
        {
            QMessageBox::warning(this, QStringLiteral("格式错误"),
                                 QStringLiteral("第 %1 行数值无法解析").arg(lineNo));
            return;
        }
        contour.push_back(Point2{x, y});
    }

    if (contour.size() < 3)
    {
        QMessageBox::warning(this, QStringLiteral("轮廓无效"),
                             QStringLiteral("至少需要 3 个点，实际读到 %1 个")
                                 .arg(contour.size()));
        return;
    }

    // Store as the active contour and generate immediately, so the operator sees
    // the result of loading a file without pressing a second button.
    m_contour       = contour;
    m_contourSource = QFileInfo(file).fileName();

    m_preview->setToolpath({});
    regenerate(false);

    if (m_contourLabel)
        m_contourLabel->setText(QStringLiteral("当前轮廓：%1（%2 点）")
                                    .arg(m_contourSource)
                                    .arg(m_contour.size()));
}

void MainWindow::onResetToRectangle()
{
    m_contour       = defaultContour();
    m_contourSource = QStringLiteral("默认矩形 100x60");
    m_hasModel      = false;
    m_modelMinZ     = 0.0;
    m_modelMaxZ     = 0.0;

    m_holes.clear();
    m_holeInfo.clear();
    m_preview->setHoles({});

    if (m_contourLabel)
        m_contourLabel->setText(QStringLiteral("当前轮廓：%1").arg(m_contourSource));

    m_gcode->clear();
    regenerate(false);
    statusBar()->showMessage(QStringLiteral("已重置为 100 x 60 矩形"));
}

// ---------------------------------------------------------------------------
// STEP import
// ---------------------------------------------------------------------------
void MainWindow::onLoadStep()
{
#ifdef MYCAM_HAS_OCCT
    const QString file = QFileDialog::getOpenFileName(
        this, QStringLiteral("打开 STEP 模型"), QString(),
        QStringLiteral("STEP 模型 (*.step *.stp *.STEP *.STP);;所有文件 (*.*)"));

    if (file.isEmpty())
        return;

    // Import at the stock top surface: that is the face the toolpath runs along.
    double zPlane = m_stockTopZ->value();

    QApplication::setOverrideCursor(Qt::WaitCursor);

    // A fresh importer per attempt. Reusing one StepImporter across calls makes
    // STEPControl_Reader carry the first model into the second read, which used to
    // crash inside OCCT on the retry below.
    StepImportResult imported;
    {
        StepImporter importer;
        imported = importer.import(file.toUtf8().toStdString(), zPlane,
                                   /*zTolerance*/ 0.5, /*deflection*/ 0.05);
    }

    // The user usually does not know the model's Z range before importing, so the
    // default stock-top value often misses every face. Rather than making them
    // guess and retry, fall back to the model's HIGHEST horizontal face - that is
    // the natural machining plane for a 2.5D part - and tell them what happened.
    bool autoPickedTop = false;
    if (!imported.ok && imported.faceCount > 0)
    {
        const double fallback = imported.maxZ;

        if (std::fabs(fallback - zPlane) > 1e-6)
        {
            StepImportResult retry;
            {
                StepImporter retryImporter;
                retry = retryImporter.import(file.toUtf8().toStdString(), fallback,
                                             /*zTolerance*/ 0.5, /*deflection*/ 0.05);
            }

            if (retry.ok)
            {
                imported      = retry;
                zPlane        = fallback;
                autoPickedTop = true;
            }
        }
    }

    if (!imported.ok)
    {
        QApplication::restoreOverrideCursor();
        QMessageBox::warning(
            this, QStringLiteral("STEP 导入失败"),
            QStringLiteral("文件：%1\n\n%2\n\n模型 Z 范围 %3 ~ %4 mm，"
                           "最高的水平面也没有可用的封闭轮廓。\n\n"
                           "这一步需要模型上有一个与 XY 平面平行的面，"
                           "且该面上有封闭轮廓。")
                .arg(QFileInfo(file).fileName())
                .arg(QString::fromStdString(imported.error))
                .arg(imported.minZ, 0, 'f', 2)
                .arg(imported.maxZ, 0, 'f', 2));

        m_hasModel  = true;
        m_modelMinZ = imported.minZ;
        m_modelMaxZ = imported.maxZ;
        return;
    }

    const ContourSelection sel = ContourExtractor::select(imported);
    QApplication::restoreOverrideCursor();

    #ifdef MYCAM_HAS_OCCT
    if (!sel.ok)
    {
        QMessageBox::warning(this, QStringLiteral("轮廓提取失败"),
                             QString::fromStdString(sel.error));
        return;
    }
#else
    if (!sel.ok) return;
#endif

    m_contour       = sel.outer;
    m_holes         = sel.holes;
    m_contourSource = QFileInfo(file).fileName();
    m_hasModel      = true;
    m_modelMinZ     = imported.minZ;
    m_modelMaxZ     = imported.maxZ;
    m_stepPath      = file;

    // Cylindrical holes with depth, used by the drill strategy. These come from the
    // 3D faces, not from the 2D contour, which is the only way to know how deep a
    // hole goes.
    m_holeInfo = imported.holes;

    // Remember the model's Z range and push it into every operation, so drilling depth
    // and the clearance plane match this part rather than the defaults.
    m_importedMinZ = imported.minZ;
    m_importedMaxZ = imported.maxZ;
    syncOperationsToModel();
    refreshOperationList();
    loadOperationEditor(m_opsList ? m_opsList->currentRow() : -1);

    // Show the holes that were found; they are machined together with the outer
    // contour by regenerate().
    m_preview->setHoles(sel.holes);

#ifdef MYCAM_HAS_OCCT
    // Load the same STEP file into the 3D view, if that window is already open and
    // initialised. When it is not, show3DWindow() loads it on open.
    if (m_viewer3d && m_view3dWindow && m_view3dWindow->isVisible() &&
        m_viewer3d->isReady())
    {
        const QString err = m_viewer3d->loadStep(file);
        if (!err.isEmpty())
        {
            statusBar()->showMessage(QStringLiteral("3D 视图加载失败：%1").arg(err), 8000);
        }
        else
        {
            m_loadedInto3D = file;
        }
    }
    else
    {
        m_loadedInto3D.clear();
    }
#endif

    // Suggest a depth from the model: cut down to the model bottom.
    m_suppressAutoUpdate = true;
    m_stockTopZ->setValue(imported.maxZ);
    m_finalZ->setValue(imported.minZ);

    // Lift the clearance plane above the imported part.
    //
    // The default 5 mm is a fine clearance for a part sitting at Z=0, but an
    // imported model usually sits wherever its CAD origin puts it - this one spans
    // 0..16 mm, which put the clearance plane 11 mm INSIDE the workpiece. A stale
    // default silently becomes a crash as soon as a model is loaded.
    if (m_safeZ->value() <= imported.maxZ)
    {
        m_safeZ->setValue(imported.maxZ + 10.0);
        statusBar()->showMessage(
            QStringLiteral("安全高度已自动设为 Z%1（毛坯顶面 %2 + 10 mm）")
                .arg(m_safeZ->value(), 0, 'f', 1)
                .arg(imported.maxZ, 0, 'f', 1),
            8000);
    }

    m_suppressAutoUpdate = false;

    regenerate(false);

    if (autoPickedTop)
    {
        statusBar()->showMessage(
            QStringLiteral("已自动选用模型顶面 Z = %1 mm 作为加工平面"
                           "（原设定 %2 mm 处没有水平面）")
                .arg(zPlane, 0, 'f', 2)
                .arg(0.0, 0, 'f', 2),
            10000);
    }

    if (m_contourLabel)
        m_contourLabel->setText(
            QStringLiteral("当前轮廓：%1（%2 点，%3 个孔）")
                .arg(m_contourSource)
                .arg(m_contour.size())
                .arg(sel.holes.size()));

    statusBar()->showMessage(
        QStringLiteral("STEP 已导入 - 面片 %1，水平面 %2，轮廓 %3 点，Z %4 ~ %5")
            .arg(imported.faceCount)
            .arg(imported.planeFaceCount)
            .arg(m_contour.size())
            .arg(imported.minZ, 0, 'f', 2)
            .arg(imported.maxZ, 0, 'f', 2),
        8000);
#else
    QMessageBox::information(this, QStringLiteral("未启用 OCCT"),
                             QStringLiteral("本次构建没有启用 OpenCASCADE，无法导入 STEP。\n"
                                            "请用 -DMYCAM_ENABLE_OCCT=ON 重新配置。"));
#endif
}

// ---------------------------------------------------------------------------
// G-code validation
// ---------------------------------------------------------------------------
// ---------------------------------------------------------------------------
// G-code editing state
// ---------------------------------------------------------------------------
void MainWindow::markGCodeGenerated()
{
    m_gcodeEdited = false;

    if (m_gcodeEditedLabel)
        m_gcodeEditedLabel->clear();

    // A freshly generated program is locked again: editing it is a deliberate act, not
    // something to leave switched on by accident.
    if (m_gcodeEditBtn && m_gcodeEditBtn->isChecked())
        m_gcodeEditBtn->setChecked(false);

    if (m_gcode)
    {
        m_gcode->setReadOnly(true);
        m_gcode->setStyleSheet(QString());
    }
}


void MainWindow::onValidate()
{
    const QString text = m_gcode->toPlainText();
    if (text.trimmed().isEmpty())
    {
        QMessageBox::information(this, QStringLiteral("没有内容"),
                                 QStringLiteral("请先生成 G 代码再校验。"));
        return;
    }

    const MachiningParams params = currentParams();
    const Tool            tool   = currentTool();

    // Allowed region: the contour's bounding box grown by the tool radius, so a
    // tool centre that just touches the part edge is not flagged, plus the
    // vertical band from the finished floor to the clearance plane.
    ValidationBounds bounds = contourBounds(m_contour, tool.radius());
    bounds.minZ      = params.finalZ;
    bounds.maxZ      = params.safeZ + params.retractClearance;
    bounds.stockTopZ = params.stockTopZ;

    ValidationResult result =
        GCodeValidator::validate(text.toUtf8().toStdString(), bounds);

    const std::string report = GCodeValidator::format(result);
    const QString reportQ = QString::fromStdString(report);

    // ---- round trip: read the text back and compare it to the toolpath ----
    //
    // The checks above look at the program on its own terms: is every move inside the
    // stock, is there a feed rate, does a rapid cross material. They cannot tell whether
    // the file still describes the toolpath the preview draws, and that is the claim being
    // made when the file is handed to a machine. Reading it back and matching point by
    // point tests exactly that.
    RunoffReport runoff;
    bool haveRunoff = false;

    if (!m_lastAnnotatedPath.empty())
    {
        const GCodeReadResult read = readGCode(text.toUtf8().toStdString());

        // The writer rounds to two decimals; 0.02 mm covers that with room to spare.
        runoff = compareRunoff(m_lastAnnotatedPath, read, 0.02);
        haveRunoff = true;

        for (const ReadIssue& is : read.issues)
        {
            ValidationIssue vi;
            vi.line     = is.line;
            vi.severity = IssueSeverity::Error;
            vi.code     = "READ";
            vi.message  = is.message;
            result.issues.push_back(vi);
            ++result.errorCount;
            result.ok = false;
        }
    }

    if (result.ok && result.warningCount == 0 && haveRunoff && !runoff.ok)
    {
        // The grammar is fine but the text no longer reproduces the toolpath.
        //
        // After a manual edit that is the EXPECTED result: the user changed something and
        // the two are supposed to differ now. Treating it as a failure would make the
        // feature useless for the one case it exists for. The difference is still
        // reported - in orange rather than red, and the summary says why.
        if (!m_gcodeEdited)
            result.ok = false;
    }

    // A hand-edited program that no longer matches the path: report the difference
    // PROMINENTLY, before the "grammar is fine" branch can claim all is well.
    //
    // Printing "校验通过" in green while the file differs by 2 mm would be exactly the
    // reassuring lie this check exists to prevent.
    if (m_gcodeEdited && haveRunoff && !runoff.ok)
    {
        QString text = reportQ.trimmed();

        text += QStringLiteral("\n✎ 已手动修改：与原始刀路不同（这是预期的）\n")
              + QString::fromStdString(runoff.summary);

        int shown = 0;
        for (const RunoffMismatch& m : runoff.mismatches)
        {
            if (shown >= 5)
                break;
            text += QStringLiteral("\n  行%1 #%2 %3")
                        .arg(m.line < 0 ? 0 : m.line)
                        .arg(m.index)
                        .arg(QString::fromStdString(m.what));
            ++shown;
        }

        m_validationLabel->setStyleSheet(
            QStringLiteral("color:#b9770e; font-family:Consolas,monospace; font-size:11px;"));
        m_validationLabel->setText(text);
        statusBar()->showMessage(
            QStringLiteral("手动修改：语法通过，但位置已改变 %1 mm")
                .arg(runoff.worstDeviation, 0, 'f', 3),
            8000);
        return;
    }


    if (result.ok && result.warningCount == 0)
    {
        QString text = QStringLiteral("✔ ") + reportQ.trimmed();

        if (haveRunoff)
        {
            text += QStringLiteral("  |  回读：%1")
                        .arg(QString::fromStdString(runoff.summary));
        }

        m_validationLabel->setStyleSheet(
            QStringLiteral("color:#2c7a5c; font-family:Consolas,monospace; font-size:11px;"));
        m_validationLabel->setText(text);
        statusBar()->showMessage(QStringLiteral("校验通过"), 5000);
    }
    else
    {
        QString text = reportQ.trimmed();

        if (haveRunoff)
        {
            text += QStringLiteral("\n回读验证：")
                  + QString::fromStdString(runoff.summary);

            // List the first few differences with their line numbers, so a mismatch points
            // at something locatable instead of just saying "different".
            int shown = 0;
            for (const RunoffMismatch& m : runoff.mismatches)
            {
                if (shown >= 5)
                    break;

                text += QStringLiteral("\n  行%1 #%2 %3")
                            .arg(m.line < 0 ? 0 : m.line)
                            .arg(m.index)
                            .arg(QString::fromStdString(m.what));
                ++shown;
            }
        }

        m_validationLabel->setStyleSheet(
            QStringLiteral("color:#c0392b; font-family:Consolas,monospace; font-size:11px;"));
        m_validationLabel->setText(text);
        statusBar()->showMessage(
            QStringLiteral("校验发现 %1 个错误、%2 个警告")
                .arg(result.errorCount)
                .arg(result.warningCount), 8000);
    }
}

// ---------------------------------------------------------------------------
// Parameter presets
// ---------------------------------------------------------------------------

QString MainWindow::presetDirectory() const
{
    // Per-user application data, e.g.
    //   C:/Users/<user>/AppData/Roaming/MyCAM/MyCAM/presets
    // Writing next to the executable would fail when the program lives under
    // Program Files, so the standard location is used instead.
    const QString base = QStandardPaths::writableLocation(QStandardPaths::AppDataLocation);
    return base.isEmpty() ? QStringLiteral("presets")
                          : base + QStringLiteral("/presets");
}

QString MainWindow::presetPathFor(const QString& name) const
{
    // toUtf8() rather than toStdString(): QString::toStdString() converts through
    // the C locale, which mangles non-ASCII names on a Chinese Windows install
    // ("铝件" became "??"). The sanitiser itself only removes forbidden bytes, so
    // UTF-8 round trips through it unchanged.
    const QByteArray utf8 = name.toUtf8();
    const std::string safe = cam::sanitizePresetName(utf8.toStdString());
    return presetDirectory() + QStringLiteral("/")
           + QString::fromUtf8(safe.c_str(), static_cast<int>(safe.size()))
           + QStringLiteral(".ini");
}

PresetData MainWindow::currentPresetData() const
{
    PresetData presetData;
    presetData.tool   = currentTool();
    presetData.params = currentParams();

    if (m_strategy && m_strategy->currentData().toInt() == 1)
        presetData.strategy = cam::MachiningStrategy::Pocket;
    else
        presetData.strategy = cam::MachiningStrategy::Contour;

    presetData.stepOverPercent = m_stepOver ? m_stepOver->value() : 70.0;
    presetData.programNumber   = m_programNo ? m_programNo->value() : 1000;
    presetData.useG54          = m_useG54 && m_useG54->isChecked();
    return presetData;
}

void MainWindow::applyPreset(const cam::PresetData& preset)
{
    // Suppress the debounce timer while the widgets are being overwritten,
    // otherwise every setValue() would schedule a regeneration.
    m_suppressAutoUpdate = true;

    if (m_toolDiameter) m_toolDiameter->setValue(preset.tool.diameter);
    if (m_toolNumber)   m_toolNumber->setValue(preset.tool.number);

    if (m_feedRate)        m_feedRate->setValue(preset.params.feedRate);
    if (m_plungeFeed)      m_plungeFeed->setValue(preset.params.plungeFeed);
    if (m_spindleSpeed)    m_spindleSpeed->setValue(static_cast<int>(preset.params.spindleSpeed));
    if (m_safeZ)           m_safeZ->setValue(preset.params.safeZ);
    if (m_stockTopZ)       m_stockTopZ->setValue(preset.params.stockTopZ);
    if (m_finalZ)          m_finalZ->setValue(preset.params.finalZ);
    if (m_cutDepth)        m_cutDepth->setValue(preset.params.cutDepth);
    if (m_allowance)       m_allowance->setValue(preset.params.radialAllowance);

    if (m_climbMilling)    m_climbMilling->setChecked(preset.params.climbMilling);
    if (m_useG54)          m_useG54->setChecked(preset.useG54);
    if (m_useArcs)         m_useArcs->setChecked(preset.params.useArcs);
    if (m_continuous)      m_continuous->setChecked(preset.params.continuousPocket);

    if (m_strategy)
        m_strategy->setCurrentIndex(preset.strategy == cam::MachiningStrategy::Pocket ? 1 : 0);
    if (m_stepOver)
        m_stepOver->setValue(preset.stepOverPercent);
    if (m_programNo)
        m_programNo->setValue(preset.programNumber);

    m_suppressAutoUpdate = false;

    // One regeneration for the whole preset rather than one per widget.
    regenerate(false);
}

void MainWindow::refreshPresetList()
{
    if (!m_presetBox)
        return;

    const QString previous = m_presetBox->currentData().toString();

    // Repopulating fires currentIndexChanged; a preset must not be applied just
    // because the list was rebuilt. The flag is read by onPresetSelected().
    const bool wasSuppressed = m_suppressAutoUpdate;
    m_suppressAutoUpdate = true;

    QSignalBlocker blocker(m_presetBox);
    m_presetBox->clear();
    m_presetBox->addItem(QStringLiteral("— 无 —"), QString());

    QDir dir(presetDirectory());
    if (dir.exists())
    {
        const QStringList files = dir.entryList({QStringLiteral("*.ini")},
                                                QDir::Files, QDir::Name);
        for (const QString& file : files)
        {
            const QString name = QFileInfo(file).completeBaseName();

            // The display name may differ from the file name (a preset called
            // "Alu 6061" lives in alu.ini), so read the NAME key for the label
            // but keep the file as the identifier.
            QString label = name;
            const cam::PresetLoadResult res =
                cam::loadPresetFile(dir.filePath(file).toUtf8().toStdString());
            if (res.ok && !res.name.empty())
                label = utf8ToQString(res.name);

            m_presetBox->addItem(label, name);
        }
    }

    // Restore the previous selection when it still exists.
    //
    // Done inside the blocker together with the repopulation, so restoring the
    // index does not re-apply the preset: the user's current parameter values
    // must survive a save or delete elsewhere in the list.
    const int idx = m_presetBox->findData(previous);
    if (idx >= 0)
        m_presetBox->setCurrentIndex(idx);

    m_suppressAutoUpdate = wasSuppressed;
}

void MainWindow::onPresetSelected(int index)
{
    if (index < 0 || !m_presetBox)
        return;

    // A refresh of the list can land here while the application is starting up;
    // applying a preset at that point would silently overwrite the defaults the
    // user is about to edit.
    if (m_suppressAutoUpdate)
        return;

    const QString stem = m_presetBox->currentData().toString();
    if (stem.isEmpty())
        return;   // the "— 无 —" entry

    const QString path = presetDirectory() + QStringLiteral("/") + stem + QStringLiteral(".ini");

    // Loading a preset is a user action; wrap it so the debounce timer does not
    // also fire and regenerate a second time.
    m_suppressAutoUpdate = true;
    const cam::PresetLoadResult res = cam::loadPresetFile(path.toUtf8().toStdString());
    m_suppressAutoUpdate = false;

    if (!res.ok)
    {
        QMessageBox::warning(this, QStringLiteral("读取失败"),
                             QStringLiteral("无法读取预设：%1\n%2")
                                 .arg(path, utf8ToQString(res.error)));
        return;
    }

    applyPreset(res.data);

    if (!res.warnings.empty())
    {
        QStringList lines;
        for (const std::string& w : res.warnings)
            lines << utf8ToQString(w);

        QMessageBox::information(this, QStringLiteral("预设已载入，但有问题"),
                                 QStringLiteral("以下内容被修正或忽略：\n\n%1")
                                     .arg(lines.join(QLatin1Char('\n'))));
    }

    statusBar()->showMessage(
        QStringLiteral("已载入预设：%1").arg(utf8ToQString(res.name)), 5000);
}

void MainWindow::onPresetSaveAs()
{
    bool ok = false;
    const QString name = QInputDialog::getText(
        this, QStringLiteral("保存参数预设"),
        QStringLiteral("预设名称（会作为文件名）："),
        QLineEdit::Normal, m_presetBox ? m_presetBox->currentText() : QString(), &ok);

    if (!ok)
        return;

    const QString trimmed = name.trimmed();
    if (trimmed.isEmpty())
    {
        QMessageBox::information(this, QStringLiteral("名称为空"),
                                 QStringLiteral("请输入一个预设名称。"));
        return;
    }

    const QString path = presetPathFor(trimmed);
    if (QFile::exists(path))
    {
        const auto answer = QMessageBox::question(
            this, QStringLiteral("覆盖确认"),
            QStringLiteral("预设「%1」已存在，要覆盖吗？").arg(trimmed),
            QMessageBox::Yes | QMessageBox::No, QMessageBox::No);
        if (answer != QMessageBox::Yes)
            return;
    }

    std::string error;
    const cam::PresetData presetData = currentPresetData();
    if (!cam::savePresetFile(path.toUtf8().toStdString(), presetData,
                           trimmed.toUtf8().toStdString(), &error))
    {
        QMessageBox::critical(this, QStringLiteral("保存失败"),
                              QStringLiteral("无法写入 %1\n%2")
                                  .arg(path, utf8ToQString(error)));
        return;
    }

    refreshPresetList();

    if (m_presetBox)
    {
        const int idx = m_presetBox->findData(
            QString::fromUtf8(cam::sanitizePresetName(trimmed.toUtf8().toStdString()).c_str()));
        if (idx >= 0)
        {
            QSignalBlocker blocker(m_presetBox);
            m_presetBox->setCurrentIndex(idx);
        }
    }

    statusBar()->showMessage(QStringLiteral("预设已保存：%1").arg(trimmed), 5000);
}

void MainWindow::onPresetDelete()
{
    if (!m_presetBox)
        return;

    const QString stem = m_presetBox->currentData().toString();
    if (stem.isEmpty())
    {
        QMessageBox::information(this, QStringLiteral("未选择预设"),
                                 QStringLiteral("请先在下拉框里选择一个预设。"));
        return;
    }

    const QString label  = m_presetBox->currentText();
    const QString path   = presetDirectory() + QStringLiteral("/") + stem + QStringLiteral(".ini");

    const auto answer = QMessageBox::question(
        this, QStringLiteral("删除确认"),
        QStringLiteral("确定删除预设「%1」吗？\n\n"
                       "文件会被移入回收站，需要时可以从中恢复。").arg(label),
        QMessageBox::Yes | QMessageBox::No, QMessageBox::No);

    if (answer != QMessageBox::Yes)
        return;

    bool        recycled = false;
    std::string error;
    if (!cam::deletePresetFile(path.toUtf8().toStdString(), &recycled, &error))
    {
        QMessageBox::warning(this, QStringLiteral("删除失败"),
                             QStringLiteral("无法删除 %1\n%2")
                                 .arg(path, utf8ToQString(error)));
        return;
    }

    refreshPresetList();

    statusBar()->showMessage(
        recycled
            ? QStringLiteral("已删除预设「%1」（已移入回收站）").arg(label)
            : QStringLiteral("已删除预设「%1」（已移到 presets/_trash）").arg(label),
        8000);
}

void MainWindow::onSaveGCode()
{
    const QString text = m_gcode->toPlainText();
    if (text.isEmpty())
    {
        QMessageBox::information(this, QStringLiteral("没有内容"),
                                 QStringLiteral("请先生成 G 代码。"));
        return;
    }

    const QString file = QFileDialog::getSaveFileName(
        this, QStringLiteral("保存 G 代码"),
        QStringLiteral("O%1.nc").arg(m_programNo->value()),
        QStringLiteral("G 代码 (*.nc *.tap *.txt);;所有文件 (*.*)"));

    if (file.isEmpty())
        return;

    QFile f(file);
    if (!f.open(QIODevice::WriteOnly | QIODevice::Text))
    {
        QMessageBox::warning(this, QStringLiteral("保存失败"), f.errorString());
        return;
    }

    QTextStream out(&f);
    out << text;
    f.close();

    statusBar()->showMessage(QStringLiteral("已保存：%1").arg(file), 5000);
}

void MainWindow::updateSummary()
{
    // Reserved for incremental updates; currently refreshed in regenerate().
}

} // namespace cam
