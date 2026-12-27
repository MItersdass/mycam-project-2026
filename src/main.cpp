// MyCAM - 2.5D contour milling CAM for CNC machining centres.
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
#include "geometry/ContourExtractor.h"
#include "plan/ProcessPlanner.h"
#include "geometry/Feature.h"
#include "gcode/GCodeReader.h"
#include "geometry/FeatureRecognizer.h"
#include "gcode/Program.h"
#include "gcode/Runoff.h"

#include <BRepPrimAPI_MakeBox.hxx>
#include <BRepPrimAPI_MakeCylinder.hxx>
#include <BRepAlgoAPI_Cut.hxx>
#include <STEPControl_Writer.hxx>
#include <gp_Ax2.hxx>
#include <gp_Dir.hxx>
#include <gp_Pnt.hxx>
#include <TopoDS_Shape.hxx>
#include <IFSelect_ReturnStatus.hxx>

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
    // ---- --features <file.stp> ----
    //
    // Prints the machining features recognised in a STEP file: holes, pockets, bosses,
    // slots, free-form faces. This is what the "自动规划" button works from, and printing
    // it is the quickest way to see why a plan came out the way it did.
    for (int i = 1; i < argc; ++i)
    {
        if (QString::fromLocal8Bit(argv[i]) != QStringLiteral("--features"))
            continue;

        if (i + 1 >= argc)
        {
            std::fprintf(stderr, "usage: MyCAM --features <file.stp>\n");
            return 2;
        }

        cam::FeatureRecognizer rec;
        const cam::FeatureSet set = rec.recognise(argv[i + 1]);

        std::printf("file: %s\n", argv[i + 1]);
        std::printf("bounds: X %.1f..%.1f  Y %.1f..%.1f  Z %.1f..%.1f\n",
                    set.minX, set.maxX, set.minY, set.maxY, set.minZ, set.maxZ);
        std::printf("features: %zu (%s)\n\n", set.features.size(), set.summary().c_str());

        for (std::size_t k = 0; k < set.features.size(); ++k)
        {
            const cam::Feature& f = set.features[k];
            std::printf("%2zu. %-8s %s\n", k + 1,
                        cam::featureTypeName(f.type), f.label().c_str());

            if (!f.outline.empty())
                std::printf("      轮廓 %zu 点\n", f.outline.size());
        }

        return 0;
    }

    // ---- --makepocket <out.stp> ----
    //
    // Writes a small test part: an 80 x 50 x 16 block with a 30 x 20 pocket and a
    // through hole. Used to exercise feature recognition and the outline extraction.
    for (int i = 1; i < argc; ++i)
    {
        if (QString::fromLocal8Bit(argv[i]) != QStringLiteral("--makepocket"))
            continue;

        const char* out = (i + 1 < argc) ? argv[i + 1] : "pocket_part.stp";

        TopoDS_Shape block = BRepPrimAPI_MakeBox(gp_Pnt(-40, -25, 0), 80, 50, 16).Shape();

        // Pocket 30 x 20, 5 deep, at the top.
        TopoDS_Shape pocket = BRepPrimAPI_MakeBox(gp_Pnt(-15, -10, 11), 30, 20, 6).Shape();
        block = BRepAlgoAPI_Cut(block, pocket).Shape();

        // A 4 mm through hole.
        const gp_Ax2 axis(gp_Pnt(25, 15, -1), gp_Dir(0, 0, 1));
        TopoDS_Shape hole = BRepPrimAPI_MakeCylinder(axis, 2.0, 20.0).Shape();
        block = BRepAlgoAPI_Cut(block, hole).Shape();

        STEPControl_Writer writer;
        writer.Transfer(block, STEPControl_AsIs);

        if (writer.Write(out) != IFSelect_RetDone)
        {
            std::fprintf(stderr, "write failed: %s\n", out);
            return 1;
        }

        std::printf("wrote %s\n", out);
        return 0;
    }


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

    // ---- --plan <file.stp> [out.nc] ----
    //
    // The whole chain in one command: recognise the features, plan the operations from
    // them, generate the toolpaths and write the program. This is what the "自动规划"
    // button does in the UI, without the UI - so the result can be checked from a script
    // and diffed against the previous run.
    for (int i = 1; i < argc; ++i)
    {
        if (QString::fromLocal8Bit(argv[i]) != QStringLiteral("--plan"))
            continue;

        if (i + 1 >= argc)
        {
            std::fprintf(stderr, "usage: MyCAM --plan <file.stp> [out.nc]\n");
            return 2;
        }

        const char* file = argv[i + 1];
        const char* out  = (i + 2 < argc) ? argv[i + 2] : nullptr;

        cam::FeatureRecognizer rec;
        const cam::FeatureSet features = rec.recognise(file);

        std::printf("file: %s\n", file);
        std::printf("features: %zu (%s)\n", features.features.size(),
                    features.summary().c_str());

        if (features.features.empty())
        {
            std::fprintf(stderr, "no features to machine\n");
            return 1;
        }

        const cam::ProcessPlan plan = cam::planProcess(features);

        std::printf("plan: %zu steps\n", plan.steps.size());
        for (std::size_t k = 0; k < plan.steps.size(); ++k)
        {
            const cam::ProcessStep& s = plan.steps[k];
            std::printf("  %zu. %s  Ø%.2f  S%.0f F%.0f  %s\n",
                        k + 1, s.title.c_str(), s.diameter,
                        s.spindleSpeed, s.feedRate, s.reason.c_str());
        }

        // Build the operations the plan describes and run the program builder.
        cam::StepImporter importer;
        const cam::StepImportResult imported = importer.import(file, 0.0, 0.02, 0.1);

        if (!imported.ok)
        {
            std::fprintf(stderr, "import failed: %s\n", imported.error.c_str());
            return 1;
        }

        cam::ContourExtractor extractor;
        const cam::ContourSelection sel = cam::ContourExtractor::select(imported);

        std::vector<cam::Operation> ops;
        for (const cam::ProcessStep& s : plan.steps)
        {
            cam::Operation op;
            switch (s.feature)
            {
            case cam::FeatureType::Hole:     op.type = cam::OperationType::Drill;   break;
            case cam::FeatureType::Pocket:   op.type = cam::OperationType::Pocket;  break;
            case cam::FeatureType::Slot:     op.type = cam::OperationType::Pocket;  break;
            case cam::FeatureType::Boss:     op.type = cam::OperationType::Contour; break;
            case cam::FeatureType::Chamfer:  op.type = cam::OperationType::Contour; break;
            default:                         op.type = cam::OperationType::Contour; break;
            }

            op.tool.diameter  = s.diameter;
            op.spindleSpeed   = s.spindleSpeed;
            op.feedRate       = s.feedRate;
            op.plungeFeed     = s.plungeFeed;
            op.cutDepth       = s.cutDepth;
            op.stepOverRatio  = s.stepOverPercent / 100.0;
            op.safeZ          = imported.maxZ + 10.0;
            op.stockTopZ      = imported.maxZ;
            op.finalZ         = imported.minZ;
            if (!s.source.outline.empty())
                op.loops.push_back(s.source.outline);
            ops.push_back(op);
        }

        cam::ProgramOptions po;
        po.useG54 = true;

        const cam::ProgramResult r = cam::buildProgram(ops, imported.holes, sel.outer,
                                                       sel.holes, po);

        if (!r.ok)
        {
            std::fprintf(stderr, "program failed: %s\n", r.error.c_str());
            return 1;
        }

        std::printf("program: %d lines, %zu preview points\n", r.lineCount, r.preview.size());

        if (out)
        {
            std::ofstream f(out, std::ios::binary);
            f << r.code;
            std::printf("wrote %s\n", out);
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

        // ---- round trip: read the program back and compare it to the toolpath ----
        //
        // The file is an artefact; the toolpath is the intent. Reading the text back and
        // matching it point by point is what proves the two agree, and that is the claim
        // being made when the program is handed to a machine.
        {
            const cam::GCodeReadResult read = cam::readGCode(r.code);

            std::printf("\nread back: %zu moves, %zu issues, %d cycles, %d tool changes\n",
                        read.moves.size(), read.issues.size(),
                        read.cycleCount, read.toolsChanged);

            for (const cam::ReadIssue& is : read.issues)
                std::printf("  line %d: %s\n", is.line, is.message.c_str());

            const cam::RunoffReport rep =
                cam::compareRunoff(r.preview, read, 0.02);

            std::printf("round trip: %s\n", rep.summary.c_str());

            // Around the first mismatch, print both sequences so the cause is visible.
            if (!rep.mismatches.empty())
            {
                const int at = rep.mismatches.front().index;
                const int from = std::max(0, at - 4);

                std::printf("\n  around point %d:\n", at);
                std::printf("    idx   expected                 read from file\n");

                for (int k = from; k < at + 6; ++k)
                {
                    const bool hasE = k < static_cast<int>(r.preview.size());
                    const bool hasA = k < static_cast<int>(read.moves.size());

                    char eBuf[64] = "";
                    char aBuf[64] = "";

                    if (hasE)
                        std::snprintf(eBuf, sizeof(eBuf), "(%7.3f,%7.3f,%7.3f) %s",
                                      r.preview[static_cast<std::size_t>(k)].pos.x,
                                      r.preview[static_cast<std::size_t>(k)].pos.y,
                                      r.preview[static_cast<std::size_t>(k)].pos.z,
                                      r.preview[static_cast<std::size_t>(k)].motion == cam::Motion::Rapid
                                          ? "R" : "C");

                    if (hasA)
                        std::snprintf(aBuf, sizeof(aBuf), "(%7.3f,%7.3f,%7.3f) %s",
                                      read.moves[static_cast<std::size_t>(k)].pos.x,
                                      read.moves[static_cast<std::size_t>(k)].pos.y,
                                      read.moves[static_cast<std::size_t>(k)].pos.z,
                                      read.moves[static_cast<std::size_t>(k)].motion == cam::Motion::Rapid
                                          ? "R" : "C");

                    std::printf("    %4d  %-24s %s\n", k, eBuf, aBuf);
                }
            }

            if (!read.issues.empty() || !rep.ok)
            {
                std::fprintf(stderr, "\nROUND TRIP FAILED\n");
                return 1;
            }

            std::printf("ROUND TRIP OK\n");
        }

        return 0;
    }

    cam::MainWindow window;
    window.show();

    return app.exec();
}
