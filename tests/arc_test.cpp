// ---------------------------------------------------------------------------
// Arc recognition and G02/G03 output tests
//
// A STEP hole arrives as a polygon (the importer discretises every edge). Writing
// that back out as N x G01 makes long programs and forces the machine to stop at
// every vertex. ArcFitter detects runs of points that lie on one circle and the
// writer emits a single G02/G03 instead.
//
// The invariants checked here are the ones that would break a real part:
//   1. a true circle is recognised, with the right centre, radius and sense
//   2. a non-circular polyline is NOT recognised (no fake arcs)
//   3. the emitted G-code has the right G02/G03, I/J and the same end point
//   4. switching arcs off reproduces the pure-G01 output
//
// Exit code 0 = all checks passed, 1 = at least one failure.
// ---------------------------------------------------------------------------

#include <algorithm>
#include <cmath>
#include <cstdio>
#include <string>
#include <vector>

#include "model/Tool.h"
#include "toolpath/ArcFitter.h"
#include "toolpath/ContourToolpath.h"
#include "gcode/GCodeWriter.h"

using namespace cam;

static int g_failures = 0;

static void check(bool cond, const char* what)
{
    std::printf("  [%s] %s\n", cond ? "PASS" : "FAIL", what);
    if (!cond)
        ++g_failures;
}

static void checkNear(double actual, double expected, double tol, const char* what)
{
    const bool ok = std::fabs(actual - expected) <= tol;
    std::printf("  [%s] %s (actual=%.5f expected=%.5f)\n",
                ok ? "PASS" : "FAIL", what, actual, expected);
    if (!ok)
        ++g_failures;
}

static constexpr double kPi = 3.14159265358979323846;

static Contour makeCircle(double cx, double cy, double radius, int segments)
{
    Contour c;
    c.reserve(static_cast<std::size_t>(segments));
    for (int i = 0; i < segments; ++i)
    {
        const double a = 2.0 * kPi * i / segments;
        c.push_back(Point2{cx + radius * std::cos(a), cy + radius * std::sin(a)});
    }
    return c;
}

static std::vector<Point3> flatten(const Contour& c, bool closeIt)
{
    std::vector<Point3> pts;
    pts.reserve(c.size() + 1);
    for (const Point2& p : c)
        pts.push_back(Point3{p.x, p.y, 0.0});
    if (closeIt && !c.empty())
        pts.push_back(Point3{c.front().x, c.front().y, 0.0});
    return pts;
}

// ---------------------------------------------------------------------------
int main()
{
    std::printf("==========================================\n");
    std::printf(" MyCAM arc tests\n");
    std::printf("==========================================\n");

    // =====================================================================
    // 1. circleThrough3
    // =====================================================================
    std::printf("\n[1] circleThrough3\n");
    {
        Point2 center;
        double radius = 0.0;

        const bool ok = circleThrough3(Point2{10, 0}, Point2{0, 10}, Point2{-10, 0},
                                       &center, &radius);
        check(ok, "three points on a circle of radius 10");
        checkNear(center.x, 0.0, 1e-9, "centre x = 0");
        checkNear(center.y, 0.0, 1e-9, "centre y = 0");
        checkNear(radius, 10.0, 1e-9, "radius = 10");

        check(!circleThrough3(Point2{0, 0}, Point2{1, 0}, Point2{2, 0},
                              &center, &radius),
              "collinear points are rejected");
    }

    // =====================================================================
    // 2. a discretised circle is recognised
    // =====================================================================
    std::printf("\n[2] recognising a true circle\n");
    {
        const Contour circle = makeCircle(50.0, 30.0, 10.0, 32);
        const std::vector<Point3> pts = flatten(circle, true);

        ArcFitOptions opts;
        opts.tolerance = 0.002;

        const std::vector<ArcSpan> arcs = findArcs(pts, opts);
        std::printf("    32-segment circle -> %zu arc span(s)\n", arcs.size());

        check(!arcs.empty(), "a discretised circle yields at least one arc");

        if (!arcs.empty())
        {
            double maxRadiusErr = 0.0;
            for (const ArcSpan& s : arcs)
                maxRadiusErr = std::max(maxRadiusErr, std::fabs(s.radius - 10.0));

            checkNear(maxRadiusErr, 0.0, 0.05, "fitted radius matches the true radius");

            double maxCentreErr = 0.0;
            for (const ArcSpan& s : arcs)
            {
                maxCentreErr = std::max(maxCentreErr,
                                        length(Point2{s.center.x - 50.0,
                                                      s.center.y - 30.0}));
            }
            checkNear(maxCentreErr, 0.0, 0.05, "fitted centre matches the true centre");

            // Counter-clockwise traversal must not be reported clockwise.
            check(!arcs.front().clockwise, "CCW circle is not reported as clockwise");
        }
    }

    // =====================================================================
    // 3. a non-circular shape is NOT recognised
    // =====================================================================
    std::printf("\n[3] rejecting non-circular geometry\n");
    {
        // Square: four corners, no circle through them.
        const Contour square{Point2{0, 0}, Point2{100, 0}, Point2{100, 60}, Point2{0, 60}};
        const std::vector<ArcSpan> sqArcs = findArcs(flatten(square, true), ArcFitOptions{});
        check(sqArcs.empty(), "square yields no arcs");

        // Long thin rectangle: still no arcs.
        const Contour thin{Point2{0, 0}, Point2{200, 0}, Point2{200, 2}, Point2{0, 2}};
        check(findArcs(flatten(thin, true), ArcFitOptions{}).empty(),
              "thin rectangle yields no arcs");

        // Points off the circle by more than the tolerance must be rejected.
        Contour wobbly = makeCircle(0.0, 0.0, 10.0, 24);
        wobbly[12].x += 0.5;   // 0.5 mm dent, tolerance is 0.002
        const std::vector<ArcSpan> wobblyArcs = findArcs(flatten(wobbly, true), ArcFitOptions{});
        for (const ArcSpan& s : wobblyArcs)
            check(s.end - s.begin + 1 < 24, "a deformed circle is not accepted whole");
    }

    // =====================================================================
    // 4. G-code for a circular hole contains G02/G03
    // =====================================================================
    std::printf("\n[4] G02/G03 output for a hole\n");
    {
        Tool tool;
        tool.diameter = 6.0;
        tool.number   = 1;

        MachiningParams mp;
        mp.stockTopZ = 0.0;
        mp.finalZ    = -4.0;
        mp.cutDepth  = 2.0;
        mp.safeZ     = 5.0;

        const Contour rect = Contour{Point2{0, 0}, Point2{100, 0},
                                     Point2{100, 60}, Point2{0, 60}};
        const Contour hole = makeCircle(50.0, 30.0, 10.0, 32);

        ContourToolpath gen;
        const MultiToolpathResult res =
            gen.generateOuterAndHoles(rect, {hole}, tool, mp);

        check(res.ok, "outer + hole generation succeeds");

        // Count arc-annotated points.
        int arcPoints = 0;
        for (const PathPoint& pp : res.annotated)
        {
            if (pp.isArc)
                ++arcPoints;
        }
        std::printf("    arc-annotated points: %d of %zu\n",
                    arcPoints, res.annotated.size());
        check(arcPoints > 0, "the hole produces arc-annotated points");

        GCodeOptions opts;
        opts.programNumber = 1000;

        GCodeWriter writer;
        const std::string withArcs = writer.build(res.annotated, tool, mp, opts);

        const bool hasG02 = withArcs.find("G02 ") != std::string::npos;
        const bool hasG03 = withArcs.find("G03 ") != std::string::npos;
        check(hasG02 || hasG03, "G-code contains G02 or G03 for the hole");
        check(withArcs.find(" I") != std::string::npos, "arc blocks carry an I word");
        check(withArcs.find(" J") != std::string::npos, "arc blocks carry a J word");

        // With arcs disabled the same contour must produce no G02/G03.
        MachiningParams radial = mp;
        radial.useArcs = false;
        const MultiToolpathResult linRes =
            gen.generateOuterAndHoles(rect, {hole}, tool, radial);
        const std::string linear = writer.build(linRes.annotated, tool, radial, opts);

        check(linear.find("G02 ") == std::string::npos &&
              linear.find("G03 ") == std::string::npos,
              "useArcs=false produces no G02/G03");

        // The arc blocks must be FEW, not one per discretisation vertex. An
        // earlier defect emitted a bogus arc for every other point of the circle,
        // which still "contained G03" and so passed a looser check.
        //
        // A full circle costs exactly two half-turn moves per Z pass, so the
        // expected count is 2 * (number of Z levels). Note res.passes is the SUM
        // over the outer contour and the hole, which is why the level count is
        // recomputed here rather than derived from it.
        auto countWord = [](const std::string& text, const std::string& word)
        {
            int n = 0;
            for (std::size_t i = 0; i + word.size() <= text.size(); ++i)
                if (text.compare(i, word.size(), word) == 0)
                    ++n;
            return n;
        };

        const std::vector<double> levels = planZLevels(mp);
        const int g03Count = countWord(withArcs, "G03");
        const int g02Count = countWord(withArcs, "G02");
        const int expected = 2 * static_cast<int>(levels.size());

        std::printf("    G02=%d G03=%d (expected %d arc blocks for %zu Z levels)\n",
                    g02Count, g03Count, expected, levels.size());

        check(g03Count + g02Count == expected,
              "a circular hole costs exactly two half-turn arcs per Z pass");
        check(static_cast<std::size_t>(countWord(linear, "G01")) >
              static_cast<std::size_t>(g03Count + g02Count),
              "the linear version needs many more blocks than the arc version");

        std::printf("    arc G-code: %zu lines, linear G-code: %zu lines\n",
                    static_cast<std::size_t>(std::count(withArcs.begin(), withArcs.end(), '\n')),
                    static_cast<std::size_t>(std::count(linear.begin(), linear.end(), '\n')));
    }

    // =====================================================================
    // 5. arc endpoints are preserved
    // =====================================================================
    std::printf("\n[5] arc endpoints unchanged\n");
    {
        Tool tool;
        tool.diameter = 6.0;

        MachiningParams mp;
        mp.stockTopZ = 0.0;
        mp.finalZ    = -2.0;
        mp.cutDepth  = 2.0;
        mp.safeZ     = 5.0;

        const Contour hole = makeCircle(0.0, 0.0, 10.0, 16);

        ContourToolpath gen;
        const ToolpathResult res = gen.generate(hole, tool, mp, TrimSide::Inside);
        check(res.ok, "hole-only generation succeeds");

        // Every arc point must be at the correct radius from its own centre.
        //
        // Every arc point must be at the correct radius from its own centre.
        //
        // A hole of radius 10 cut with a Ø6 cutter puts the tool CENTRE on a circle
        // of radius 10 - 3 = 7: the cutter centre runs inside the void, one radius
        // in from the wall, so its outer edge grazes the wall and the hole comes out
        // at its nominal Ø20.
        //
        // (An earlier version of this test expected 13, i.e. the centre OUTSIDE the
        // hole. That orbit widens the hole by two radii - Ø26 from a Ø20 hole - and
        // is the bug that made a Ø3.5 hole "machinable" with a Ø6 end mill.)
        //
        // The tolerance has to cover the polygonal discretisation of the source
        // circle: a 16-segment polygon has vertices at radius 10 but chords that dip
        // to 10*cos(pi/16) = 9.808. Offsetting that polygon inward by the 3 mm tool
        // radius therefore yields arcs that vary by that same amount, so the
        // expected radius is a band, not a single number.
        const double expectedRadius = 10.0 - tool.radius();   // 7
        const double squareTol = 10.0 * (1.0 - std::cos(kPi / 16.0));   // 0.192
        int checked = 0;
        int bad = 0;
        double maxErr = 0.0;
        for (std::size_t i = 1; i < res.annotated.size(); ++i)
        {
            const PathPoint& pp = res.annotated[i];
            if (!pp.isArc || pp.motion != Motion::Cut)
                continue;

            ++checked;
            const double r = length(Point2{pp.pos.x - pp.arc.center.x,
                                           pp.pos.y - pp.arc.center.y});
            const double err = std::fabs(r - expectedRadius);
            maxErr = std::max(maxErr, err);
            if (err > squareTol + 0.01)
                ++bad;
        }

        std::printf("    checked %d arc endpoints, max radius error %.4f mm "
                    "(discretisation band %.4f mm)\n", checked, maxErr, squareTol);
        check(checked > 0, "arc endpoints were produced");
        check(bad == 0, "every arc endpoint sits on the offset circle");

        // A cutter WIDER than the hole must be refused outright. Before the offset
        // direction was fixed this generation "succeeded" and emitted a path that
        // widened a Ø3.5 hole to Ø9.5.
        const Contour smallHole = makeCircle(0.0, 0.0, 1.75, 16);   // Ø3.5
        const ToolpathResult tooBig = gen.generate(smallHole, tool, mp, TrimSide::Inside);
        check(!tooBig.ok, "a Ø6 cutter is refused for a Ø3.5 hole");
    }

    std::printf("\nresult: %s (%d failures)\n",
                g_failures == 0 ? "ALL PASSED" : "FAILURES", g_failures);

    return g_failures == 0 ? 0 : 1;
}