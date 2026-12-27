#pragma once

// Main window for the 2.5D contour milling milestone.
//
// Layout:
//   left   : parameter form (tool, cutting, contour)
//   centre : contour preview (shows the part outline and the tool centre path)
//   right  : generated G-code
//
// The window is deliberately self-contained: it owns the data model and calls
// ContourToolpath / GCodeWriter directly. STEP import and the 3D view come next.

#include <QMainWindow>
#include <QString>

#include "app/PresetStore.h"
#include "app/OperationItem.h"
#include "gcode/ParamCheck.h"
#include "geometry/StepImporter.h"
#include "model/Tool.h"
#include "toolpath/Drilling.h"
#include "toolpath/Playback.h"

class QDoubleSpinBox;
class QGroupBox;
class QSpinBox;
class QCheckBox;
class QPlainTextEdit;
class QLabel;
class QLineEdit;
class QShortcut;
class QSlider;
class QListWidget;
class QToolButton;
class QTimer;

class QComboBox;
class QPushButton;

namespace cam {

class ContourPreview;
class GCodeHighlighter;
#ifdef MYCAM_HAS_OCCT
class OcctViewer;
#endif

class MainWindow : public QMainWindow
{
    Q_OBJECT

public:
    explicit MainWindow(QWidget* parent = nullptr);
    ~MainWindow() override;

    // Watches the 3D window so moving it by hand stops the docking. Also keeps the
    // docked window beside this one as it is moved or resized.
    bool eventFilter(QObject* watched, QEvent* event) override;

protected:
    void moveEvent(QMoveEvent* event) override;
    void resizeEvent(QResizeEvent* event) override;

private slots:
    void onGenerate();
    void onLoadContour();
    void onLoadStep();
    void onSaveGCode();
    void onResetToRectangle();
    void onValidate();
    void onPresetSelected(int index);
    void onPresetSaveAs();
    void onPresetDelete();

    // Fired by the debounce timer after a parameter changed.
    void onAutoRegenerate();

private:
    void buildUi();
    void buildMenu();
    void loadParametersIntoUi();
    void updateSummary();

    // Connects every parameter widget to scheduleRegenerate().
    void connectAutoUpdate();

    // Restarts the debounce timer, so dragging a spin box does not trigger a
    // full toolpath regeneration on every intermediate value.
    void scheduleRegenerate();

    // Reads the current parameters into a Tool / MachiningParams pair.
    Tool            currentTool() const;
    MachiningParams currentParams() const;

    // --- parameter presets ---
    //
    // Presets live in a per-user directory, one .ini file each. The combo box
    // lists what is on disk; selecting an entry applies it, "Save as" writes a
    // new one, "Delete" removes the selected file.
    void refreshPresetList();
    void applyPreset(const PresetData& data);
    PresetData currentPresetData() const;
    QString presetDirectory() const;
    QString presetPathFor(const QString& name) const;

    // Regenerates the toolpath and G-code from m_contour.
    // Called after loading a contour or changing a parameter.
    void regenerate(bool reportErrors);

    // Drill cycle pipeline: holes come from the STEP model, not the contour.
    void regenerateDrilling(bool reportErrors);

    // Drill-cycle settings assembled from the shared parameter controls.
    DrillParams currentDrillParams() const;

    // Builds one program containing a drill pass and the current milling pass,
    // with a tool change between them.
    void onBuildProgram();

    // Opens (creating on first use) the separate 3D window.
    void show3DWindow();

    // Places the 3D window beside the main one, on whichever side has room. Called
    // when it opens and whenever the main window moves or resizes while docked.
    void dock3DWindow();

    // Jumps to the next (or previous) occurrence of 	ext in the G-code pane and shows
    // which hit it is. Wraps around at the ends.
    void findInGCode(const QString& text, bool forward = true);

    // ---- playback ----
    //
    // Loads the current annotated path into the playback engine. Called after every successful generation so the strip always simulates what is on screen.
    void loadPlayback(const AnnotatedToolpath& path);

    // One simulation frame: advances the cursor and repaints the overlay.
    void onPlaybackTick();

    // Pushes the playback state into the preview overlay and the labels.
    void applyPlaybackFrame();
    void updatePlaybackUi();

    // Workpiece material chosen in the UI; drives the parameter advisories.
    Material currentMaterial() const;

    // --- contour being machined ---
    Contour                   m_contour;   // current part contour (CCW, implicitly closed)
    std::vector<Contour>      m_holes;     // holes inside the part (each CCW)
    QString                   m_contourSource;  // file name it came from, or "默认矩形"

    // Cylindrical holes read from the STEP model, with the depth data drilling
    // needs. Empty when no STEP file is loaded or the model has no cylinders.
    std::vector<HoleInfo>     m_holeInfo;

    // Z range of the last imported STEP model (0/0 when no STEP is loaded).
    double  m_modelMinZ    = 0.0;
    double  m_modelMaxZ    = 0.0;
    bool    m_hasModel     = false;

    // --- parameter widgets ---
    QDoubleSpinBox* m_toolDiameter = nullptr;
    QSpinBox*       m_toolNumber   = nullptr;
    QDoubleSpinBox* m_feedRate     = nullptr;
    QDoubleSpinBox* m_plungeFeed   = nullptr;
    QSpinBox*       m_spindleSpeed = nullptr;
    QDoubleSpinBox* m_safeZ        = nullptr;
    QDoubleSpinBox* m_stockTopZ    = nullptr;
    QDoubleSpinBox* m_finalZ       = nullptr;
    QDoubleSpinBox* m_cutDepth     = nullptr;
    QDoubleSpinBox* m_allowance    = nullptr;
    QSpinBox*       m_programNo    = nullptr;
    QCheckBox*      m_climbMilling = nullptr;
    QCheckBox*      m_useG54       = nullptr;

    // Five-axis output: which dialect, and which rotary axes the machine has.
    QComboBox*   m_fiveAxisPost = nullptr;
    QCheckBox*   m_hasAxisA     = nullptr;
    QCheckBox*   m_hasAxisB     = nullptr;
    QComboBox*      m_strategy     = nullptr;   // 轮廓铣 / 挖腔
    QDoubleSpinBox* m_stepOver     = nullptr;   // 挖腔步距（% 刀具直径）
    QCheckBox*      m_useArcs      = nullptr;   // 圆孔输出 G02/G03
    QCheckBox*      m_continuous   = nullptr;   // 挖腔连续下刀
    QCheckBox*      m_pocketAvoidHoles = nullptr;   // 挖腔绕开孔
    QComboBox*      m_material     = nullptr;   // 工件材料（影响参数建议）

    // --- multi-operation program ---
    QPushButton*    m_buildProgramBtn = nullptr;

    // --- playback strip ---
    Playback        m_playback;
    QToolButton*    m_playBtn      = nullptr;
    QToolButton*    m_playResetBtn = nullptr;
    QSlider*        m_playSlider   = nullptr;
    QComboBox*      m_playSpeed    = nullptr;
    QLabel*         m_playInfo     = nullptr;
    QTimer*         m_playTimer    = nullptr;

    // Last path generated, kept so playback survives a repeat generate.
    AnnotatedToolpath m_lastAnnotatedPath;


    QComboBox*      m_presetBox    = nullptr;   // 已保存的参数预设
    QPushButton*    m_presetSave   = nullptr;
    QPushButton*    m_presetDelete = nullptr;

    // Result of the last parameter check, shown in the summary panel.
    ParamCheckResult m_lastParamCheck;

    // --- output widgets ---
    ContourPreview* m_preview  = nullptr;
    QPlainTextEdit* m_gcode    = nullptr;

    // G-code editing.
    //
    // The pane is read-only unless the user unlocks it. m_gcodeEdited records that the text
    // no longer comes straight from the generator, which changes what validation means: a
    // difference is then expected rather than alarming.
    QToolButton* m_gcodeEditBtn     = nullptr;
    QLabel*      m_gcodeEditedLabel = nullptr;
    bool         m_gcodeEdited      = false;

    // Marks the text as freshly generated: clears the edited state and re-locks the pane.
    void markGCodeGenerated();



    // ---- editable operation list ----
    QListWidget*    m_opsList        = nullptr;
    QToolButton*    m_opAddBtn       = nullptr;
    QToolButton*    m_opAutoPlanBtn = nullptr;

    QToolButton*    m_opRemoveBtn    = nullptr;
    QToolButton*    m_opUpBtn        = nullptr;
    QToolButton*    m_opDownBtn      = nullptr;
    QWidget*        m_opEditor       = nullptr;
    QComboBox*      m_opType         = nullptr;
    QSpinBox*       m_opToolNumber   = nullptr;
    QDoubleSpinBox* m_opDiameter     = nullptr;
    QSpinBox*       m_opSpeed        = nullptr;
    QDoubleSpinBox* m_opFeed         = nullptr;
    QDoubleSpinBox* m_opPlunge       = nullptr;
    QDoubleSpinBox* m_opCutDepth     = nullptr;
    QDoubleSpinBox* m_opStepOver     = nullptr;


    // 3+2 tilt of the selected operation, degrees.
    QDoubleSpinBox* m_opTiltA = nullptr;
    QDoubleSpinBox* m_opTiltB = nullptr;
    std::vector<OperationItem> m_operations;

    // ---- tool library ----
    QComboBox*      m_toolLibBox   = nullptr;
    QToolButton*    m_toolLibApply = nullptr;
    QToolButton*    m_toolLibSave  = nullptr;

    // Re-reads the library directory into the combo box.
    void reloadToolLibrary();
    // Copies the selected library entry into the selected operation.
    void applySelectedTool();
    // Prompts for a name and writes the selected operation's tool into the library.
    void saveCurrentToolToLibrary();

    // True while the panes hold a program built from the operation list, so automatic
    // regeneration does not replace it with a single-operation toolpath.
    bool m_gcodeMultiOperation = false;

    // Z range of the imported model, kept so operation depths can be refreshed.
    double m_importedMinZ = 0.0;
    double m_importedMaxZ = 0.0;

    // G-code line number of each preview point, so playback can scroll the pane to the
    // block being executed. Empty when the panes hold a single-operation toolpath.
    std::vector<int> m_previewLines;

    // Follow the program during playback. Cleared when the user scrolls the pane by hand,
    // re-armed when playback restarts.
    bool m_followGCode = true;

    // Scrolls the G-code pane to the block for preview point previewIndex and highlights
    // it. Does nothing when there is no line map.
    void followGCodeInPlayback(std::size_t previewIndex);
    void clearGCodeFollow();

    // Rebuilds the list widget from m_operations.
    // Applies the imported model's Z range to every operation. Call after import.
    void syncOperationsToModel();

    void refreshOperationList();
    // Generates the operation list from the recognised features of the current model.
    void onAutoPlan();

    // Copies the selected row's fields into the editor controls.
    void loadOperationEditor(int row);
    // Copies the editor controls back into the selected row.
    void storeOperationEditor(int row);

    // G-code find bar.
    QWidget*        m_findBar      = nullptr;
    QLineEdit*      m_findEdit     = nullptr;
    QToolButton*    m_findNextBtn  = nullptr;
    QToolButton*    m_findPrevBtn  = nullptr;
    QToolButton*    m_findCloseBtn = nullptr;
    QLabel*         m_findInfo     = nullptr;
    QLabel*         m_summary  = nullptr;
    QLabel*         m_contourLabel = nullptr;
    QLabel*         m_validationLabel = nullptr;

    // The 3D view lives in its own top-level window; see show3DWindow().
    QWidget*        m_view3dWindow = nullptr;

    // Docking state: true while the 3D window should follow the main one. Cleared when
    // the user moves the window by hand, re-armed when it is closed.
    bool            m_dock3d       = true;
    bool            m_dock3dUpdate = false;   // set while the move is ours, not the user's
    QToolButton*    m_view3dBtn    = nullptr;
    QString         m_loadedInto3D;   // STEP already loaded into the 3D window

    // Playback strip inside the 3D window; mirrors the one in the main window.
    QToolButton*    m_play3dBtn      = nullptr;
    QToolButton*    m_play3dResetBtn = nullptr;
    QSlider*        m_play3dSlider   = nullptr;
    QComboBox*      m_play3dSpeed    = nullptr;
    QLabel*         m_play3dInfo     = nullptr;

#ifdef MYCAM_HAS_OCCT
    OcctViewer*     m_viewer3d = nullptr;
#endif

    GCodeHighlighter* m_highlighter = nullptr;
    QTimer*           m_debounce    = nullptr;

    // True while the constructor / reset writes values into the widgets, so the
    // auto-update signal handlers do not fire in the middle of setup.
    bool m_suppressAutoUpdate = false;

    // Path of the currently loaded STEP model, re-used to refresh the 3D view.
    QString m_stepPath;
};

} // namespace cam
