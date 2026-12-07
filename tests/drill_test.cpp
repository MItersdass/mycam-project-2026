// ---------------------------------------------------------------------------
// Drilling cycle tests
//
// Drilling is the first operation that writes G-code on its own, so the checks
// here are about the program being runnable:
//
//   * a hole larger than the drill is refused (a Ø6 cutter cannot make Ø3.5)
//   * a through hole is drilled PAST the bottom, or the drill point leaves a cap
//   * a deep hole uses G83 and a shallow one G81
//   * the retract plane stays above the part
//   * one block per hole under a single cycle, terminated by G80
//
// Exit code 0 = all checks passed.
// ---------------------------------------------------------------------------

#include <cmath>
#include <cstdio>
#include <string>

#include "geometry/StepImporter.h"
#include "model/Tool.h"
#include "toolpath/Drilling.h"

using namespace cam;

static int g_failures = 0;

static void check(bool cond, const char* what)
{
    std::printf("  [%s] %s\n", cond ? "PASS" : "FAIL", what);
    if (!cond)
        ++g_failures;
}

static bool contains(const std::string& haystack, const std::string& needle)
{
    return haystack.find(needle) != std::string::npos;
}

// Counts occurrences of a substring.
static int countOf(const std::string& haystack, const std::string& needle)
{
    int n = 0;
    std::size_t pos = 0;
    while ((pos = haystack.find(needle, pos)) != std::string::npos)
    {
        ++n;
        pos += needle.size();
    }
    return n;
}

static HoleInfo makeHole(double x, double y, double dia, double topZ,
                         double bottomZ, bool through)
{
    HoleInfo h;
    h.center   = Point2{x, y};
    h.diameter = dia;
    h.topZ     = topZ;
    h.bottomZ  = bottomZ;
    h.through  = through;
    h.vertical = true;
    return h;
}

// ---------------------------------------------------------------------------
int main()
{
    std::printf("==========================================\n");
    std::printf(" MyCAM drilling tests\n");
    std::printf("==========================================\n");

    const double partTop = 16.0;

    // The four Ø3.5 holes of the reference part.
    std::vector<HoleInfo> holes{
        makeHole( 19.0, -12.5, 3.5, 16.0, 0.0, true),
        makeHole(-19.0, -12.5, 3.5, 16.0, 0.0, true),
        makeHole(-19.0,  12.5, 3.5, 16.0, 0.0, true),
        makeHole( 19.0,  12.5, 3.5, 16.0, 0.0, true),
    };

    Tool drill;
    drill.number   = 2;
    drill.diameter = 3.5;

    DrillParams dp;
    dp.spindleSpeed = 3000.0;
    dp.feedRate     = 100.0;
    dp.safeZ        = 30.0;
    dp.retractZ     = 18.0;
    dp.throughOverTravel = 2.0;

    // =====================================================================
    // 1. a through hole is drilled past the bottom
    // =====================================================================
    std::printf("\n[1] through holes are drilled past the bottom\n");
    {
        const DrillResult r = generateDrilling(holes, drill, dp, partTop);

        check(r.ok, "drilling generated");
        check(r.holeCount == 4, "all four holes are drilled");

        // Bottom is Z=0; over travel 2 mm means the programmed Z is -2.
        check(contains(r.code, "Z-2 "), "the cycle reaches 2 mm below the part");

        // An 18 mm hole in a Ø3.5 drill is a depth/diameter ratio of 5.1, well past
        // the 3.0 peck threshold: chips cannot clear and the drill MUST peck, or it
        // packs swarf and snaps.
        check(r.cycle == DrillCycle::G83,
              "a 5:1 deep hole in Ø3.5 pecks rather than plunging straight");
        check(contains(r.code, "G83"), "G83 appears in the code");
        check(contains(r.code, "G80"), "the cycle is cancelled with G80");
        check(contains(r.code, "M30"), "the program ends with M30");

        // One X/Y line per hole AFTER the first: the first is positioned by the G00
        // and drilled by the cycle command itself.
        const int xyLines = countOf(r.code, "\nX");
        check(xyLines == 3,
              "the three remaining holes each get a positioning line "
              "(the first is drilled by the cycle command)");
    }

    // =====================================================================
    // 2. a drill larger than the hole is refused
    // =====================================================================
    std::printf("\n[2] a drill larger than the hole is refused\n");
    {
        Tool big;
        big.number   = 1;
        big.diameter = 6.0;

        const DrillResult r = generateDrilling(holes, big, dp, partTop);

        check(!r.ok, "a Ø6 drill cannot make Ø3.5 holes");
        check(r.skippedTooSmall == 4, "all four holes are reported as too small");
        check(!r.error.empty(), "the failure carries a reason");
        std::printf("    reason: %s\n", r.error.c_str());
    }

    // =====================================================================
    // 3. deep holes peck, shallow holes do not
    // =====================================================================
    std::printf("\n[3] deep holes use G83, shallow holes G81\n");
    {
        std::vector<HoleInfo> deep{
            makeHole(0.0, 0.0, 3.5, 50.0, 0.0, true),
        };

        DrillParams deepParams = dp;
        deepParams.retractZ = 52.0;
        deepParams.safeZ    = 60.0;

        const DrillResult dr = generateDrilling(deep, drill, deepParams, 50.0);
        check(dr.ok, "deep hole generated");
        check(dr.cycle == DrillCycle::G83, "a 52 mm hole in Ø3.5 pecks");
        check(contains(dr.code, "G83"), "G83 appears in the code");
        check(contains(dr.code, "Q"), "the peck depth is given with Q");
        std::printf("    peck depth %.3f mm\n", dr.peckDepthUsed);

        std::vector<HoleInfo> shallow{
            makeHole(0.0, 0.0, 3.5, 16.0, 12.0, false),
        };
        const DrillResult sr = generateDrilling(shallow, drill, dp, 16.0);
        check(sr.ok, "shallow hole generated");
        check(sr.cycle == DrillCycle::G81, "a 4 mm hole does not peck");
        check(!contains(sr.code, "Q"), "no peck depth for G81");
    }

    // =====================================================================
    // 4. a blind hole does NOT over-travel
    // =====================================================================
    std::printf("\n[4] blind holes stop at the bottom\n");
    {
        std::vector<HoleInfo> blind{
            makeHole(0.0, 0.0, 3.5, 16.0, 8.0, false),
        };
        const DrillResult r = generateDrilling(blind, drill, dp, 16.0);

        check(r.ok, "blind hole generated");
        // Bottom is Z=8; there is no breakthrough, so the cycle stops there.
        check(contains(r.code, "Z8 "), "the cycle stops at the blind bottom");
        check(!contains(r.code, "Z6 "), "no over-travel on a blind hole");
    }

    // =====================================================================
    // 5. unsafe retract / clearance planes are refused
    // =====================================================================
    std::printf("\n[5] unsafe planes are refused\n");
    {
        DrillParams bad = dp;
        bad.retractZ = 10.0;   // below the part top of 16
        check(!generateDrilling(holes, drill, bad, partTop).ok,
              "an R plane below the part is refused");

        DrillParams bad2 = dp;
        bad2.safeZ = 17.0;     // below R
        check(!generateDrilling(holes, drill, bad2, partTop).ok,
              "a clearance plane below R is refused");
    }

    // =====================================================================
    // 6. holes are ordered as a raster
    // =====================================================================
    std::printf("\n[6] holes are ordered across the part\n");
    {
        const DrillResult r = generateDrilling(holes, drill, dp, partTop);
        check(r.ok, "generated");

        // First hole should be at the higher Y (12.5), leftmost X (-19).
        const std::size_t firstY = r.code.find("Y12.5");
        const std::size_t firstNegY = r.code.find("Y-12.5");
        check(firstY != std::string::npos && firstNegY != std::string::npos &&
                  firstY < firstNegY,
              "the +Y row is drilled before the -Y row");
    }

    // =====================================================================
    // 7. the preview path plunges once per hole
    // =====================================================================
    std::printf("\n[7] preview path has one plunge per hole\n");
    {
        const DrillResult r = generateDrilling(holes, drill, dp, partTop);

        int plunges = 0;
        for (const PathPoint& p : r.path)
        {
            if (p.motion == Motion::Plunge)
                ++plunges;
        }
        check(plunges == 4, "four plunges for four holes");
        check(r.path.size() == 16, "four moves per hole");
    }

    std::printf("\nresult: %s (%d failures)\n",
                g_failures == 0 ? "ALL PASSED" : "FAILURES", g_failures);

    return g_failures == 0 ? 0 : 1;
}