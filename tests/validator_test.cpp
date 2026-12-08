// ---------------------------------------------------------------------------
// G-code validator tests, with emphasis on fixed cycles
//
// The validator exists to catch programs that would crash the machine, so a
// FALSE POSITIVE is nearly as bad as a miss: a validator that flags every correct
// drill program trains the operator to ignore it.
//
// The cases below cover both directions:
//   * a real rapid through the stock is still caught
//   * a shallow but legal pocket pass is not flagged
//   * a G83 cycle with a hole bottom below the floor is NOT flagged (through-hole
//     over-travel is the whole point)
//   * a G83 whose R plane sits inside the material IS flagged
//
// Exit code 0 = all checks passed.
// ---------------------------------------------------------------------------

#include <cstdio>
#include <string>

#include "gcode/GCodeValidator.h"

using namespace cam;

static int g_failures = 0;

static void check(bool cond, const char* what)
{
    std::printf("  [%s] %s\n", cond ? "PASS" : "FAIL", what);
    if (!cond)
        ++g_failures;
}

static bool hasCode(const ValidationResult& r, const std::string& code)
{
    for (const ValidationIssue& i : r.issues)
    {
        if (i.code == code)
            return true;
    }
    return false;
}

// ---------------------------------------------------------------------------
int main()
{
    std::printf("==========================================\n");
    std::printf(" MyCAM G-code validator tests\n");
    std::printf("==========================================\n");

    ValidationBounds b;
    b.minX = -100.0; b.maxX = 100.0;
    b.minY = -100.0; b.maxY = 100.0;
    b.minZ = 0.0;            // finished floor
    b.maxZ = 100.0;
    b.stockTopZ = 16.0;

    // =====================================================================
    // 1. a real rapid through the stock is caught
    // =====================================================================
    std::printf("\n[1] rapid through the stock is caught\n");
    {
        const std::string g =
            "G90 G54\n"
            "G43 H1 Z26\n"
            "G00 X0 Y0\n"
            "G01 Z10 F200\n"
            "G00 X20 Y0\n"        // still at Z10, inside the stock -> dangerous
            "G00 Z26\n"
            "M30\n";

        const ValidationResult r = GCodeValidator::validate(g, b);
        check(!r.ok, "the program is rejected");
        check(hasCode(r, "RAPID_THROUGH_STOCK"),
              "RAPID_THROUGH_STOCK is reported");
    }

    // =====================================================================
    // 2. a correct drilling program with through-hole over-travel passes
    // =====================================================================
    std::printf("\n[2] a correct G83 drill program passes cleanly\n");
    {
        const std::string g =
            "%\n"
            "G90 G17 G54\n"
            "G43 H2 Z26\n"
            "S3000 M03\n"
            "G00 X-19 Y12.5\n"
            "G83 Z-2 R18 Q5.25 F100\n"    // Z-2 is below the floor of 0: legal
            "X19 Y12.5\n"
            "X-19 Y-12.5\n"
            "X19 Y-12.5\n"
            "G80\n"
            "G00 Z26\n"
            "M09\n"
            "M05\n"
            "M30\n"
            "%\n";

        const ValidationResult r = GCodeValidator::validate(g, b);

        for (const ValidationIssue& i : r.issues)
            std::printf("    [%s] line %d %s\n", i.code.c_str(), i.line,
                        i.message.c_str());

        check(r.ok, "a correct drill program is not rejected");
        check(!hasCode(r, "BELOW_FLOOR"),
              "the through-hole over-travel is not a floor violation");
        check(!hasCode(r, "RAPID_THROUGH_STOCK"),
              "hole positioning inside a cycle is not a rapid through stock");
    }

    // =====================================================================
    // 3. a G81 without peck also passes
    // =====================================================================
    std::printf("\n[3] a G81 shallow drill passes\n");
    {
        const std::string g =
            "G90 G54\n"
            "G43 H3 Z26\n"
            "G00 X0 Y0\n"
            "G81 Z10 R18 F80\n"
            "X20 Y0\n"
            "G80\n"
            "G00 Z26\n"
            "M30\n";

        const ValidationResult r = GCodeValidator::validate(g, b);
        check(r.ok, "G81 program accepted");
        check(!hasCode(r, "BELOW_FLOOR"), "no floor violation");
    }

    // =====================================================================
    // 4. an R plane inside the material is caught
    // =====================================================================
    std::printf("\n[4] a cycle with the R plane inside the stock is caught\n");
    {
        const std::string g =
            "G90 G54\n"
            "G43 H2 Z26\n"
            "G00 X0 Y0\n"
            "G83 Z-2 R5 F100\n"     // R5 is INSIDE the stock (top 16)
            "X20 Y0\n"
            "G80\n"
            "M30\n";

        const ValidationResult r = GCodeValidator::validate(g, b);
        check(!r.ok, "the program is rejected");
        check(hasCode(r, "CYCLE_BAD_R_PLANE"),
              "CYCLE_BAD_R_PLANE is reported");
    }

    // =====================================================================
    // 5. an ordinary contour program is unaffected
    // =====================================================================
    std::printf("\n[5] an ordinary contour program still validates\n");
    {
        const std::string g =
            "G90 G54\n"
            "G43 H1 Z26\n"
            "S6000 M03\n"
            "G00 X38 Y-22\n"
            "G01 Z14 F200\n"
            "G01 X38 Y22 F500\n"
            "G01 X-38 Y22 F500\n"
            "G01 X-38 Y-22 F500\n"
            "G01 X38 Y-22 F500\n"
            "G00 Z26\n"
            "M30\n";

        const ValidationResult r = GCodeValidator::validate(g, b);
        for (const ValidationIssue& i : r.issues)
            std::printf("    [%s] line %d\n", i.code.c_str(), i.line);

        check(r.ok, "contour program accepted");
        check(!hasCode(r, "RAPID_THROUGH_STOCK"), "no false rapid warning");
    }

    // =====================================================================
    // 6. a state left over from a cycle does not leak into later blocks
    // =====================================================================
    std::printf("\n[6] G80 ends the cycle\n");
    {
        const std::string g =
            "G90 G54\n"
            "G43 H2 Z26\n"
            "G00 X0 Y0\n"
            "G83 Z-2 R18 F100\n"
            "X20 Y0\n"
            "G80\n"
            "G01 Z10 F200\n"
            "X30 Y0\n"        // ordinary feed move, fine
            "G00 X40 Y0\n"    // rapid at Z10, inside the stock -> must be caught
            "M30\n";

        const ValidationResult r = GCodeValidator::validate(g, b);
        check(!r.ok, "a rapid after G80 is still checked");
        check(hasCode(r, "RAPID_THROUGH_STOCK"),
              "the post-cycle rapid is caught");
    }

    std::printf("\nresult: %s (%d failures)\n",
                g_failures == 0 ? "ALL PASSED" : "FAILURES", g_failures);

    return g_failures == 0 ? 0 : 1;
}