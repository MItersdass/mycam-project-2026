// MyCAM - 2.5D contour milling CAM for CNC machining centres.
//
// Milestone 1: a working main window that can load a contour file, compute the
// toolpath and show / save the generated G-code. The OpenCASCADE 3D view and
// STEP import are added in the next milestone.

#include <QApplication>
#include <QStyleFactory>

#include <algorithm>
#include <cstdio>
#include <fstream>
#include <vector>

#include "app/MainWindow.h"
#include "geometry/StepImporter.h"
#include "gcode/Program.h"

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

    // ---- --gcode <file.stp> <out.nc> ----
    //
    // Runs the whole pipeline - import, drill, pocket, corner clean - and writes the
    // program, without opening a window.
    //
    // Useful on its own for batch work, and essential for checking the output in a machine
    // simulator: the same command that produces a file to hand to Vericut also proves the
    // importer, the toolpath and the post-processor agree with each other.
    for (int i = 1; i < argc; ++i)
    {
        if (QString::fromLocal8Bit(argv[i]) != QStringLiteral("--gcode"))
            continue;

        if (i + 2 >= argc)
        {
            std::fprintf(stderr, "usage: MyCAM --gcode <file.stp> <out.nc>\n");
            return 2;
        }

        const std::string stepPath = argv[i + 1];
        const std::string outPath  = argv[i + 2];

        cam::StepImporter importer;
        const auto imported = importer.import(stepPath, 0.0, 0.02, 0.1);

        if (!imported.ok)
        {
            std::fprintf(stderr, "import failed: %s\n", imported.error.c_str());
            return 1;
        }

        // The outer contour: prefer a loop the importer marked as outer, otherwise the one
        // with the most points.
        const cam::ContourLoop* outerLoop = nullptr;
        for (const cam::ContourLoop& loop : imported.loops)
        {
            if (!loop.isOuter)
                continue;
            if (!outerLoop || loop.points.size() > outerLoop->points.size())
                outerLoop = &loop;
        }

        if (!outerLoop)
        {
            for (const cam::ContourLoop& loop : imported.loops)
            {
                if (!outerLoop || loop.points.size() > outerLoop->points.size())
                    outerLoop = &loop;
            }
        }

        if (!outerLoop || outerLoop->points.size() < 3)
        {
            std::fprintf(stderr, "no usable outer contour\n");
            return 1;
        }

        const cam::Contour& outline = outerLoop->points;

        double minX = outline.front().x, maxX = outline.front().x;
        double minY = outline.front().y, maxY = outline.front().y;
        for (const cam::Point2& p : outline)
        {
            minX = std::min(minX, p.x); maxX = std::max(maxX, p.x);
            minY = std::min(minY, p.y); maxY = std::max(maxY, p.y);
        }

        // Through holes as contours, for the pocket's island avoidance.
        std::vector<cam::Contour> holeLoops;
        for (const cam::HoleInfo& h : imported.holes)
        {
            if (!h.vertical)
                continue;

            cam::Contour c;
            const int n = 48;
            for (int k = 0; k < n; ++k)
            {
                const double a = 2.0 * 3.14159265358979323846 * k / n;
                c.push_back(cam::Point2{h.center.x + h.diameter * 0.5 * std::cos(a),
                                        h.center.y + h.diameter * 0.5 * std::sin(a)});
            }
            holeLoops.push_back(c);
        }

        // Conservative aluminium settings, matching the UI's defaults.
        const double topZ    = imported.maxZ;
        const double bottomZ = imported.minZ;

        cam::Operation drill;
        drill.type          = cam::OperationType::Drill;
        drill.tool.number   = 2;
        drill.tool.diameter = 3.5;
        drill.spindleSpeed  = 3000.0;
        drill.feedRate      = 100.0;
        drill.safeZ         = topZ + 10.0;
        drill.stockTopZ     = topZ;
        drill.retractZ      = 2.0;

        cam::Operation pocket;
        pocket.type          = cam::OperationType::Pocket;
        pocket.tool.number   = 1;
        pocket.tool.diameter = 6.0;
        pocket.spindleSpeed  = 6000.0;
        pocket.feedRate      = 500.0;
        pocket.plungeFeed    = 200.0;
        pocket.safeZ         = topZ + 10.0;
        pocket.stockTopZ     = topZ;
        pocket.finalZ        = bottomZ;
        pocket.cutDepth      = 2.0;
        pocket.stepOverRatio = 0.7;

        cam::Operation clean;
        clean.type          = cam::OperationType::CornerClean;
        clean.tool.number   = 3;
        clean.tool.diameter = 2.0;
        clean.spindleSpeed  = 9000.0;
        clean.feedRate      = 150.0;
        clean.plungeFeed    = 60.0;
        clean.safeZ         = topZ + 10.0;
        clean.stockTopZ     = topZ;
        clean.finalZ        = bottomZ;
        clean.cutDepth      = 2.0;
        clean.stepOverRatio = 0.5;

        cam::ProgramOptions po;
        po.useG54    = true;
        po.programNo = 1000;

        const cam::ProgramResult r = cam::buildProgram(
            {drill, pocket, clean}, imported.holes, outline, holeLoops, po);

        if (!r.ok)
        {
            std::fprintf(stderr, "program failed: %s\n", r.error.c_str());
            return 1;
        }

        std::ofstream out(outPath, std::ios::binary);
        out << r.code;
        out.close();

        std::printf("imported %s\n", stepPath.c_str());
        std::printf("  outline: %zu points, %.1f x %.1f\n", outline.size(),
                    maxX - minX, maxY - minY);
        std::printf("  Z: %.2f .. %.2f\n", imported.minZ, imported.maxZ);
        std::printf("  holes: %zu\n", imported.holes.size());
        std::printf("wrote %s (%d lines)\n", outPath.c_str(), r.lineCount);

        return 0;
    }

    cam::MainWindow window;
    window.show();

    return app.exec();
}