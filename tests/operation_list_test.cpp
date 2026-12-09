// ---------------------------------------------------------------------------
// Editable operation list
//
// The list is data: type, tool, speeds, depth. What matters is that converting a list to
// a program preserves the order and that the validations refuse the arrangements which
// would machine wrongly.
// ---------------------------------------------------------------------------

#include <cmath>
#include <cstdio>
#include <vector>

#include "app/OperationItem.h"
#include "gcode/Program.h"
#include "geometry/StepImporter.h"
#include "model/Tool.h"

using namespace cam;

static int g_failures = 0;

static void check(bool cond, const char* what)
{
    std::printf("  [%s] %s\n", cond ? "PASS" : "FAIL", what);
    if (!cond)
        ++g_failures;
}

int main()
{
    std::printf("==========================================\n");
    std::printf(" MyCAM operation list\n");
    std::printf("==========================================\n");

    // =====================================================================
    // 1. defaults per type
    // =====================================================================
    std::printf("\n[1] each type gets sensible defaults\n");
    {
        const OperationItem drill = makeDefaultOperation(OperationType::Drill);
        const OperationItem pocket = makeDefaultOperation(OperationType::Pocket);
        const OperationItem clean = makeDefaultOperation(OperationType::CornerClean);

        std::printf("    drill:  Ø%.2f T%d S%.0f F%.0f\n",
                    drill.diameter, drill.toolNumber, drill.spindleSpeed, drill.feedRate);
        std::printf("    pocket: Ø%.2f T%d S%.0f F%.0f\n",
                    pocket.diameter, pocket.toolNumber, pocket.spindleSpeed, pocket.feedRate);
        std::printf("    clean:  Ø%.2f T%d S%.0f F%.0f\n",
                    clean.diameter, clean.toolNumber, clean.spindleSpeed, clean.feedRate);

        check(drill.type == OperationType::Drill, "drill type");
        check(pocket.type == OperationType::Pocket, "pocket type");
        check(clean.type == OperationType::CornerClean, "corner type");

        // Three different tools, three different numbers.
        check(drill.toolNumber != pocket.toolNumber &&
              drill.toolNumber != clean.toolNumber &&
              pocket.toolNumber != clean.toolNumber,
              "default tool numbers are distinct");

        // The cleaning cutter must be able to reach corners the mill could not.
        check(clean.diameter < pocket.diameter, "cleaning cutter is smaller than the mill");
    }

    // =====================================================================
    // 2. conversion preserves every field
    // =====================================================================
    std::printf("\n[2] conversion to Operation\n");
    {
        OperationItem item;
        item.type             = OperationType::Pocket;
        item.toolNumber       = 7;
        item.diameter         = 8.0;
        item.spindleSpeed     = 12000.0;
        item.feedRate         = 900.0;
        item.plungeFeed       = 300.0;
        item.stepOverPercent  = 45.0;
        item.cutDepth         = 1.5;

        const Operation op = item.toOperation();

        check(op.type == OperationType::Pocket, "type copied");
        check(op.tool.number == 7, "tool number copied");
        check(std::fabs(op.tool.diameter - 8.0) < 1e-9, "diameter copied");
        check(std::fabs(op.spindleSpeed - 12000.0) < 1e-9, "speed copied");
        check(std::fabs(op.feedRate - 900.0) < 1e-9, "feed copied");
        check(std::fabs(op.stepOverRatio - 0.45) < 1e-9, "step-over converted from %");

        const std::string sum = item.summary();
        std::printf("    summary: %s\n", sum.c_str());
        check(sum.find("挖腔") != std::string::npos, "summary names the type");
        check(sum.find("T7") != std::string::npos, "summary names the tool");
    }

    // =====================================================================
    // 3. order is preserved through buildProgram
    // =====================================================================
    std::printf("\n[3] the program follows the list order\n");
    {
        const Contour outline{Point2{0, 0}, Point2{100, 0},
                              Point2{100, 60}, Point2{0, 60}};

        ProgramOptions po;
        po.useG54    = true;
        po.programNo = 1000;

        std::vector<Operation> ops;

        OperationItem a = makeDefaultOperation(OperationType::Contour);
        a.toolNumber = 5;
        a.diameter   = 10.0;
        a.finalZ     = -5.0;   // must be below the stock top, or there is nothing to cut
        ops.push_back(a.toOperation());

        OperationItem b = makeDefaultOperation(OperationType::Pocket);
        b.toolNumber = 6;
        b.diameter   = 6.0;
        b.finalZ     = -5.0;
        ops.push_back(b.toOperation());

        const ProgramResult r = buildProgram(ops, {}, outline, {}, po);

        std::printf("    program: %zu steps\n", r.steps.size());

        if (r.ok && r.steps.size() == 2)
        {
            std::printf("    step 1: %s\n", r.steps[0].label.c_str());
            std::printf("    step 2: %s\n", r.steps[1].label.c_str());

            check(r.steps[0].label.find("轮廓铣") != std::string::npos,
                  "first step is the contour, as listed");
            check(r.steps[1].label.find("挖腔") != std::string::npos,
                  "second step is the pocket, as listed");
        }
        else
        {
            std::printf("    failed: %s\n", r.error.c_str());
            check(false, "two-operation program builds");
        }
    }

    std::printf("\nresult: %s (%d failures)\n",
                g_failures == 0 ? "ALL PASSED" : "FAILURES", g_failures);

    return g_failures == 0 ? 0 : 1;
}