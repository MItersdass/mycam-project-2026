// ---------------------------------------------------------------------------
// Feature recognition and process planning
//
// The rules that decide a tool and an order are pinned down here. They are the
// accounting a machinist does before loading the machine, written out so that a change
// to a rule shows up as a failing test rather than a part cut with the wrong cutter.
// ---------------------------------------------------------------------------

#include <cmath>
#include <cstdio>
#include <string>

#include "geometry/Feature.h"
#include "plan/ProcessPlanner.h"

using namespace cam;

static int g_failures = 0;

static void check(bool cond, const char* what)
{
    std::printf("  [%s] %s\n", cond ? "PASS" : "FAIL", what);
    if (!cond)
        ++g_failures;
}

static Feature makeHole(double cx, double cy, double dia, double top, double bot, bool through)
{
    Feature f;
    f.type = FeatureType::Hole;
    f.minX = cx - dia * 0.5; f.maxX = cx + dia * 0.5;
    f.minY = cy - dia * 0.5; f.maxY = cy + dia * 0.5;
    f.minZ = bot; f.maxZ = top;
    f.diameter = dia;
    f.through = through;
    return f;
}

static Feature makePocket(double x0, double y0, double x1, double y1, double top, double bottom)
{
    Feature f;
    f.type = FeatureType::Pocket;
    f.minX = x0; f.maxX = x1;
    f.minY = y0; f.maxY = y1;
    f.minZ = bottom; f.maxZ = top;
    f.depth = top - bottom;
    return f;
}

int main()
{
    std::printf("==========================================\n");
    std::printf(" MyCAM feature recognition and process plan\n");
    std::printf("==========================================\n");

    // =====================================================================
    // 1. feature labels
    // =====================================================================
    std::printf("\n[1] features have readable names\n");
    {
        const Feature hole = makeHole(0, 0, 3.5, 16, 0, true);
        const Feature pocket = makePocket(-10, -5, 10, 5, 16, 10);

        std::printf("    hole: %s\n", hole.label().c_str());
        std::printf("    pocket: %s\n", pocket.label().c_str());

        check(hole.label().find("孔") != std::string::npos, "a hole says so");
        check(hole.label().find("3.50") != std::string::npos, "the diameter is in the name");
        check(hole.label().find("通") != std::string::npos, "a through hole says so");
        check(pocket.label().find("型腔") != std::string::npos, "a pocket says so");
    }

    // =====================================================================
    // 2. planning orders drill first, chamfer last
    // =====================================================================
    std::printf("\n[2] the order: drill, then pocket, then chamfer\n");
    {
        FeatureSet set;
        set.features.push_back(makePocket(-20, -10, 20, 10, 16, 10));
        set.features.push_back(makeHole(-19, 12.5, 3.5, 16, 0, true));
        set.features.push_back(makeHole(19, 12.5, 3.5, 16, 0, true));

        Feature chamfer;
        chamfer.type = FeatureType::Chamfer;
        chamfer.minX = -40; chamfer.maxX = 40;
        chamfer.minY = -25; chamfer.maxY = 25;
        chamfer.minZ = 16;  chamfer.maxZ = 16;
        set.features.push_back(chamfer);

        const ProcessPlan plan = planProcess(set);

        std::printf("    %s\n", plan.summary().c_str());

        check(plan.steps.size() == 4, "a step per feature");

        bool holesFirst = plan.steps[0].feature == FeatureType::Hole &&
                          plan.steps[1].feature == FeatureType::Hole;
        check(holesFirst, "the two holes come first");

        check(plan.steps.back().feature == FeatureType::Chamfer,
              "the chamfer is last");
    }

    // =====================================================================
    // 3. tool choice: the largest cutter that fits
    // =====================================================================
    std::printf("\n[3] tool choice follows the feature size\n");
    {
        FeatureSet set;
        set.features.push_back(makePocket(-20, -10, 20, 10, 16, 10));    // 40 x 20

        const ProcessPlan plan = planProcess(set);

        std::printf("    pocket 40x20 -> Ø%.2f\n", plan.steps[0].diameter);

        // 20 mm is the smallest side, three quarters of it is 15, capped at 12.
        check(plan.steps[0].diameter >= 1.0, "a tool is picked");
        check(plan.steps[0].diameter <= 12.0, "capped at the largest reasonable cutter");
    }

    // =====================================================================
    // 4. hole tool equals the hole diameter
    // =====================================================================
    std::printf("\n[4] the drill matches the hole exactly\n");
    {
        FeatureSet set;
        set.features.push_back(makeHole(0, 0, 3.5, 16, 0, true));

        const ProcessPlan plan = planProcess(set);

        check(std::fabs(plan.steps[0].diameter - 3.5) < 1e-9,
              "the drill is the hole's diameter");
        check(plan.steps[0].cutDepth >= 16.0, "the depth covers the hole");
    }

    // =====================================================================
    // 5. cutting data follows the material
    // =====================================================================
    std::printf("\n[5] speeds slow down in a tougher material\n");
    {
        const CuttingData alu  = recommendedCutting(6.0, Material::Aluminium);
        const CuttingData steel = recommendedCutting(6.0, Material::MildSteel);
        const CuttingData ss   = recommendedCutting(6.0, Material::StainlessSteel);

        std::printf("    Ø6 aluminium: S%.0f F%.0f\n", alu.spindleSpeed, alu.feedRate);
        std::printf("    Ø6 mild steel: S%.0f F%.0f\n", steel.spindleSpeed, steel.feedRate);
        std::printf("    Ø6 stainless: S%.0f F%.0f\n", ss.spindleSpeed, ss.feedRate);

        check(alu.spindleSpeed > steel.spindleSpeed, "aluminium turns faster than steel");
        check(steel.spindleSpeed > ss.spindleSpeed, "steel turns faster than stainless");
        check(alu.feedRate > steel.feedRate, "aluminium feeds faster");
    }

    // =====================================================================
    // 6. the formulas are the stated ones
    // =====================================================================
    std::printf("\n[6] n = v*1000/(pi*D)\n");
    {
        const CuttingData d = recommendedCutting(6.0, Material::Aluminium, false);

        // v = 200 m/min -> n = 200*1000 / (pi*6) = 10610 rpm
        const double expected = 200.0 * 1000.0 / (3.14159265358979323846 * 6.0);

        std::printf("    expected %.0f, got %.0f\n", expected, d.spindleSpeed);
        check(std::fabs(d.spindleSpeed - expected) < 1.0, "the spindle speed matches");
    }

    // =====================================================================
    // 7. smaller drill turns faster
    // =====================================================================
    std::printf("\n[7] a smaller tool turns faster\n");
    {
        const CuttingData small = recommendedCutting(3.0, Material::Aluminium, false);
        const CuttingData big   = recommendedCutting(12.0, Material::Aluminium, false);

        check(small.spindleSpeed > big.spindleSpeed, "small tool, higher rpm");
    }

    std::printf("\nresult: %s (%d failures)\n",
                g_failures == 0 ? "ALL PASSED" : "FAILURES", g_failures);

    return g_failures == 0 ? 0 : 1;
}