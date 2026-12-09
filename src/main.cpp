// MyCAM - 2.5D contour milling CAM for CNC machining centres.
//
// Milestone 1: a working main window that can load a contour file, compute the
// toolpath and show / save the generated G-code. The OpenCASCADE 3D view and
// STEP import are added in the next milestone.

#include <QApplication>
#include <QStyleFactory>

#include <cstdio>

#include "app/MainWindow.h"
#include "geometry/StepImporter.h"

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

    // Diagnostic mode: report what the importer makes of a model, then exit.
    //
    // "The drill only went to Z-2" is not something that can be answered from the UI: the
    // hole depths are what drive it, and they come from face geometry. Running
    //     MyCAM.exe --holes part.stp
    // prints them without opening a window.
    for (int i = 1; i < argc; ++i)
    {
        if (QString::fromLocal8Bit(argv[i]) != QStringLiteral("--holes"))
            continue;

        if (i + 1 >= argc)
        {
            std::fprintf(stderr, "usage: MyCAM --holes <file.stp>\n");
            return 2;
        }

        cam::StepImporter importer;
        const auto r = importer.import(argv[i + 1], 0.0, 0.02, 0.1);

        if (!r.ok)
        {
            std::fprintf(stderr, "import failed: %s\n", r.error.c_str());
            return 1;
        }

        std::printf("file: %s\n", argv[i + 1]);
        std::printf("model Z: %.3f .. %.3f\n", r.minZ, r.maxZ);
        std::printf("outline: %zu loops\n", r.loops.size());
        std::printf("holes: %zu\n\n", r.holes.size());

        for (std::size_t k = 0; k < r.holes.size(); ++k)
        {
            const auto& h = r.holes[k];
            std::printf("hole %zu: centre (%.3f, %.3f)  diameter %.3f\n",
                        k, h.center.x, h.center.y, h.diameter);
            std::printf("         topZ %.3f  bottomZ %.3f  depth %.3f\n",
                        h.topZ, h.bottomZ, h.depth());
            std::printf("         through %s, vertical %s\n",
                        h.through ? "yes" : "no", h.vertical ? "yes" : "no");

            const double target = h.through ? (h.bottomZ - 2.0) : h.bottomZ;
            std::printf("         drill target (over-travel 2): Z%.3f\n\n", target);
        }

        return 0;
    }

    cam::MainWindow window;
    window.show();

    return app.exec();
}