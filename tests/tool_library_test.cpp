// ---------------------------------------------------------------------------
// Tool library: storage and parsing
//
// The library is what stands between a saved aluminium setup and a steel part. What
// matters is that every field survives a round trip, that names with Chinese characters
// and Windows-forbidden symbols do not break the file name, and that one damaged file does
// not take the rest of the library down with it.
// ---------------------------------------------------------------------------

#include <cmath>
#include <cstdio>
#include <filesystem>
#include <fstream>
#include <string>

#include "app/ToolLibrary.h"

using namespace cam;

static int g_failures = 0;

static void check(bool cond, const char* what)
{
    std::printf("  [%s] %s\n", cond ? "PASS" : "FAIL", what);
    if (!cond)
        ++g_failures;
}

static void checkNear(double a, double b, const char* what)
{
    const bool ok = std::fabs(a - b) < 1e-6;
    std::printf("  [%s] %s (%.4f vs %.4f)\n", ok ? "PASS" : "FAIL", what, a, b);
    if (!ok)
        ++g_failures;
}

int main()
{
    std::printf("==========================================\n");
    std::printf(" MyCAM tool library\n");
    std::printf("==========================================\n");

    // =====================================================================
    // 1. round trip
    // =====================================================================
    std::printf("\n[1] every field survives a round trip\n");
    {
        ToolLibraryEntry e;
        e.name         = "Ø6 三刃铝用";
        e.number       = 7;
        e.diameter     = 6.35;
        e.spindleSpeed = 12000.0;
        e.feedRate     = 850.0;
        e.plungeFeed   = 260.0;
        e.note         = "carbide 3-flute";

        const std::string text = serializeTool(e);
        const ToolLoadResult r = parseTool(text, "fallback");

        check(r.ok, "parsed");
        std::printf("    name: %s\n", r.entry.name.c_str());

        check(r.entry.name == e.name, "name preserved");
        check(r.entry.number == 7, "tool number preserved");
        checkNear(r.entry.diameter, 6.35, "diameter preserved");
        checkNear(r.entry.spindleSpeed, 12000.0, "spindle preserved");
        checkNear(r.entry.feedRate, 850.0, "feed preserved");
        checkNear(r.entry.plungeFeed, 260.0, "plunge preserved");
        check(r.entry.note == "carbide 3-flute", "note preserved");
    }

    // =====================================================================
    // 2. name sanitising
    // =====================================================================
    std::printf("\n[2] names survive Windows file-system rules\n");
    {
        check(sanitizeToolName("Ø6 三刃铝用") == "Ø6 三刃铝用",
              "a Chinese name is left alone");
        check(sanitizeToolName("a/b\\c") == "a_b_c", "path separators replaced");
        check(sanitizeToolName("a:b*c?d") == "a_b_c_d", "forbidden symbols replaced");
        check(sanitizeToolName("   ") == "tool", "blank falls back to 'tool'");
        check(sanitizeToolName("") == "tool", "empty falls back to 'tool'");
        check(sanitizeToolName("name.") == "name", "trailing dot removed");
        check(sanitizeToolName("..") == "tool", "'..' is not a usable name");
    }

    // =====================================================================
    // 3. missing fields keep defaults
    // =====================================================================
    std::printf("\n[3] a partial file keeps its defaults\n");
    {
        const std::string partial =
            "[meta]\nNAME=Partial\n\n[tool]\nDIAMETER=4.0\n";

        const ToolLoadResult r = parseTool(partial, "fallback");

        check(r.ok, "parsed");
        check(r.entry.name == "Partial", "name read");
        checkNear(r.entry.diameter, 4.0, "diameter read");
        checkNear(r.entry.spindleSpeed, 6000.0, "spindle keeps its default");
    }

    // =====================================================================
    // 4. invalid values are refused
    // =====================================================================
    std::printf("\n[4] impossible tools are refused\n");
    {
        const ToolLoadResult zeroDia = parseTool("[tool]\nDIAMETER=0\n", "x");
        check(!zeroDia.ok, "a zero diameter is refused");

        const ToolLoadResult zeroRpm = parseTool("[cutting]\nSPINDLE=0\n", "x");
        check(!zeroRpm.ok, "a zero spindle speed is refused");

        const ToolLoadResult badText = parseTool("this is not a key value file\n", "x");
        check(!badText.ok, "a file with no recognised keys is refused");
    }

    // =====================================================================
    // 5. files on disk, and one damaged file among good ones
    // =====================================================================
    std::printf("\n[5] the directory listing skips damaged files\n");
    {
        namespace fs = std::filesystem;

        const fs::path dir =
            fs::temp_directory_path() / "mycam_tool_library_test";
        std::error_code ec;
        fs::remove_all(dir, ec);
        fs::create_directories(dir, ec);

        ToolLibraryEntry a;
        a.name = "Ø6 aluminium";
        a.diameter = 6.0;

        ToolLibraryEntry b;
        b.name = "Ø3.5 drill";
        b.diameter = 3.5;
        b.number = 2;

        std::string err;
        check(saveToolFile((dir / "a.tool").string(), a, &err), "first tool written");
        check(saveToolFile((dir / "b.tool").string(), b, &err), "second tool written");

        // A file that cannot be a tool.
        {
            std::ofstream f(dir / "broken.tool");
            f << "not a tool at all\n";
        }

        std::vector<std::string> warnings;
        const std::vector<ToolLibraryEntry> list = listTools(dir.string(), &warnings);

        std::printf("    found %zu tools, %zu warnings\n", list.size(), warnings.size());
        for (const std::string& w : warnings)
            std::printf("    warning: %s\n", w.c_str());

        check(list.size() == 2, "the two valid tools are listed");
        check(warnings.size() == 1, "the damaged file is reported");

        check(!list.empty() && list[0].name == "Ø3.5 drill", "sorted by name (drill first)");
        check(list.size() == 2 && list[1].name == "Ø6 aluminium", "sorted by name (mill second)");

        fs::remove_all(dir, ec);
    }

    std::printf("\nresult: %s (%d failures)\n",
                g_failures == 0 ? "ALL PASSED" : "FAILURES", g_failures);

    return g_failures == 0 ? 0 : 1;
}