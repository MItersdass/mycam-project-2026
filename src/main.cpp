// MyCAM - 2.5D contour milling CAM for CNC machining centres.
//
// Milestone 1: a working main window that can load a contour file, compute the
// toolpath and show / save the generated G-code. The OpenCASCADE 3D view and
// STEP import are added in the next milestone.

#include <QApplication>
#include <QStyleFactory>

#include "app/MainWindow.h"

int main(int argc, char* argv[])
{
    QApplication app(argc, argv);

    // Use the Fusion style rather than the platform default.
    //
    // Windows 11's native style draws QSpinBox step buttons as a single chevron that
    // the field height clips, so every numeric field showed only an "up" arrow and the
    // value could not be nudged downward. Fusion draws both buttons at a fixed size and
    // looks the same on every platform, which also keeps the UI predictable for anyone
    // used to the screenshots in the documentation.
    QApplication::setStyle(QStyleFactory::create(QStringLiteral("Fusion")));

    QApplication::setApplicationName("MyCAM");
    QApplication::setApplicationVersion("0.2.0");
    QApplication::setOrganizationName("MyCAM");

    cam::MainWindow window;
    window.show();

    return app.exec();
}