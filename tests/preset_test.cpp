// ---------------------------------------------------------------------------
// Parameter preset tests
//
// A preset is a small hand-editable text file. The behaviour that matters:
//   * round trip: save then load reproduces every field
//   * tolerance: unknown keys are ignored, missing keys keep defaults
//   * robustness: garbage values are replaced by safe defaults with a warning,
//     never accepted and never fatal
//   * file names: user text is sanitised for Windows
//
// Exit code 0 = all checks passed, 1 = at least one failure.
// ---------------------------------------------------------------------------

#include <cmath>
#include <cstdio>
#include <filesystem>
#include <string>

#include "app/PresetStore.h"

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

// A preset with every field set to something other than its default, so a field
// that fails to round trip is visible.
static PresetData makeDistinctPreset()
{
    PresetData d;
    d.tool.number       = 7;
    d.tool.diameter     = 12.5;
    d.tool.fluteLength  = 35.0;
    d.tool.cornerRadius = 1.5;

    d.params.safeZ            = 25.0;
    d.params.stockTopZ        = 3.0;
    d.params.finalZ           = -12.5;
    d.params.cutDepth         = 1.75;
    d.params.feedRate         = 850.0;
    d.params.plungeFeed       = 140.0;
    d.params.spindleSpeed     = 4200.0;
    d.params.climbMilling     = false;
    d.params.retractClearance = 2.5;
    d.params.radialAllowance  = 0.3;
    d.params.useArcs          = false;
    d.params.arcTolerance     = 0.005;
    d.params.continuousPocket = false;

    d.strategy         = MachiningStrategy::Pocket;
    d.stepOverPercent  = 45.0;
    d.programNumber    = 4321;
    d.useG54           = false;
    return d;
}

// ---------------------------------------------------------------------------
int main()
{
    std::printf("==========================================\n");
    std::printf(" MyCAM preset tests\n");
    std::printf("==========================================\n");

    // =====================================================================
    // 1. round trip
    // =====================================================================
    std::printf("\n[1] save and load reproduce every field\n");
    {
        const PresetData original = makeDistinctPreset();
        const std::string text = serializePreset(original, "Aluminium roughing");

        check(!text.empty(), "serialisation produces text");
        check(text.find("NAME=Aluminium roughing") != std::string::npos,
              "contains the preset name");

        const PresetLoadResult res = parsePreset(text, "fallback");
        check(res.ok, "parse succeeds");
        check(res.warnings.empty(), "no warnings on a well-formed file");
        check(res.name == "Aluminium roughing", "name round trips");

        const PresetData& d = res.data;
        check(d.tool.number == 7, "tool number");
        checkNear(d.tool.diameter, 12.5, 1e-6, "tool diameter");
        checkNear(d.tool.fluteLength, 35.0, 1e-6, "flute length");
        checkNear(d.tool.cornerRadius, 1.5, 1e-6, "corner radius");

        checkNear(d.params.safeZ, 25.0, 1e-6, "safe Z");
        checkNear(d.params.stockTopZ, 3.0, 1e-6, "stock top Z");
        checkNear(d.params.finalZ, -12.5, 1e-6, "final Z");
        checkNear(d.params.cutDepth, 1.75, 1e-6, "cut depth");
        checkNear(d.params.feedRate, 850.0, 1e-6, "feed rate");
        checkNear(d.params.plungeFeed, 140.0, 1e-6, "plunge feed");
        checkNear(d.params.spindleSpeed, 4200.0, 1e-6, "spindle speed");
        check(d.params.climbMilling == false, "climb milling = false");
        checkNear(d.params.retractClearance, 2.5, 1e-6, "retract clearance");
        checkNear(d.params.radialAllowance, 0.3, 1e-6, "radial allowance");
        check(d.params.useArcs == false, "useArcs = false");
        checkNear(d.params.arcTolerance, 0.005, 1e-6, "arc tolerance");
        check(d.params.continuousPocket == false, "continuous pocket = false");

        check(d.strategy == MachiningStrategy::Pocket, "strategy = Pocket");
        checkNear(d.stepOverPercent, 45.0, 1e-6, "step over percent");
        check(d.programNumber == 4321, "program number");
        check(d.useG54 == false, "useG54 = false");
    }

    // =====================================================================
    // 2. defaults survive a minimal file
    // =====================================================================
    std::printf("\n[2] missing keys keep their defaults\n");
    {
        const PresetData defaults;

        const PresetLoadResult res = parsePreset("NAME=tiny\nFEED_RATE=300\n", "file");
        check(res.ok, "a two-key file parses");
        check(res.name == "tiny", "name from the file");
        checkNear(res.data.params.feedRate, 300.0, 1e-6, "overridden feed rate");
        checkNear(res.data.tool.diameter, defaults.tool.diameter, 1e-6,
                  "unspecified tool diameter keeps the default");
        checkNear(res.data.params.cutDepth, defaults.params.cutDepth, 1e-6,
                  "unspecified cut depth keeps the default");
        check(res.data.strategy == MachiningStrategy::Contour,
              "unspecified strategy defaults to Contour");

        // No NAME key at all: the caller-supplied fallback is used.
        const PresetLoadResult noName = parsePreset("DIAMETER=8\n", "from_filename");
        check(noName.name == "from_filename", "fallback name used when NAME is absent");
    }

    // =====================================================================
    // 3. unknown keys and comments are tolerated
    // =====================================================================
    std::printf("\n[3] unknown keys and comments\n");
    {
        const std::string text =
            "# a comment\n"
            "; another comment\n"
            "[unknown_section]\n"
            "FUTURE_OPTION=42\n"
            "DIAMETER=10\n"
            "\n"
            "   \n"
            "CLIMB=yes\n";

        const PresetLoadResult res = parsePreset(text, "x");
        check(res.ok, "file with unknown keys parses");
        check(res.warnings.empty(), "unknown keys are silent, not warnings");
        checkNear(res.data.tool.diameter, 10.0, 1e-6, "known key still applied");
        check(res.data.params.climbMilling == true, "CLIMB=yes read as true");
    }

    // =====================================================================
    // 4. garbage values fall back to safe defaults
    // =====================================================================
    std::printf("\n[4] garbage values are rejected with a warning\n");
    {
        const std::string text =
            "DIAMETER=abc\n"
            "CUT_DEPTH=-5\n"
            "FEED_RATE=0\n"
            "PLUNGE_FEED=-100\n"
            "NUMBER=9999\n"
            "STEP_OVER_PERCENT=5\n"
            "PROGRAM_NUMBER=99999\n"
            "SPINDLE=-1\n"
            "CLIMB=maybe\n"
            "MODE=sideways\n"
            "no_equals_sign_here\n";

        const PresetLoadResult res = parsePreset(text, "garbage");
        check(res.ok, "a file full of garbage still loads");
        check(!res.warnings.empty(), "warnings are produced");
        std::printf("    %zu warnings\n", res.warnings.size());

        checkNear(res.data.tool.diameter, 6.0, 1e-6,
                  "unparseable diameter replaced by 6.0");
        checkNear(res.data.params.cutDepth, 2.0, 1e-6,
                  "negative cut depth replaced by 2.0");
        checkNear(res.data.params.feedRate, 500.0, 1e-6,
                  "zero feed rate replaced by 500");
        checkNear(res.data.params.plungeFeed, 200.0, 1e-6,
                  "negative plunge feed replaced by 200");
        check(res.data.tool.number == 1, "out-of-range tool number replaced by 1");
        checkNear(res.data.stepOverPercent, 70.0, 1e-6,
                  "out-of-range step over replaced by 70");
        check(res.data.programNumber == 1000, "out-of-range program number replaced by 1000");
        checkNear(res.data.params.spindleSpeed, 6000.0, 1e-6,
                  "negative spindle replaced by 6000");
        check(res.data.strategy == MachiningStrategy::Contour,
              "invalid MODE leaves the default strategy");
    }

    // =====================================================================
    // 5. a completely non-numeric diameter cannot reach the toolpath code
    // =====================================================================
    std::printf("\n[5] degenerate input never yields an unusable tool\n");
    {
        const PresetLoadResult res = parsePreset("DIAMETER=0\n", "zero");
        check(res.data.tool.diameter > 0.0,
              "zero diameter is replaced by a positive value");

        const PresetLoadResult nan = parsePreset("DIAMETER=nan\nCUT_DEPTH=inf\n", "nan");
        check(std::isfinite(nan.data.tool.diameter) && nan.data.tool.diameter > 0.0,
              "NaN diameter replaced");
        check(std::isfinite(nan.data.params.cutDepth) && nan.data.params.cutDepth > 0.0,
              "infinite cut depth replaced");

        // An empty file is a valid, all-defaults preset.
        const PresetLoadResult emptyRes = parsePreset("", "empty");
        check(emptyRes.ok, "empty file loads as defaults");
        check(emptyRes.name == "empty", "empty file uses the fallback name");
    }

    // =====================================================================
    // 6. file name sanitising
    // =====================================================================
    std::printf("\n[6] preset name sanitising\n");
    {
        check(sanitizePresetName("Aluminium roughing") == "Aluminium roughing",
              "plain name is unchanged");
        check(sanitizePresetName("a/b\\c:d*e?f\"g<h>i|j") == "abcdefghij",
              "forbidden characters are removed");
        check(sanitizePresetName("  spaced  ") == "spaced", "surrounding spaces trimmed");
        check(sanitizePresetName("trailing...") == "trailing", "trailing dots trimmed");
        check(sanitizePresetName("") == "preset", "empty name becomes 'preset'");
        check(sanitizePresetName("CON") == "preset", "reserved device name rejected");
        check(sanitizePresetName("nul") == "preset", "reserved device name in lower case");

        const std::string longName(200, 'x');
        check(sanitizePresetName(longName).size() == 80, "long names are truncated");
    }

    // =====================================================================
    // 7. real file round trip through the filesystem
    // =====================================================================
    std::printf("\n[7] file round trip\n");
    {
        const std::filesystem::path dir =
            std::filesystem::temp_directory_path() / "mycam_preset_test";
        std::filesystem::remove_all(dir);

        const std::filesystem::path file = dir / "roughing" / "alu.ini";

        const PresetData original = makeDistinctPreset();
        std::string err;
        const bool saved = savePresetFile(file.string(), original, "Alu rough", &err);

        check(saved, "save creates the file and its parent directories");
        if (!saved)
            std::printf("    error: %s\n", err.c_str());

        check(std::filesystem::exists(file), "file exists on disk");

        const PresetLoadResult res = loadPresetFile(file.string());
        check(res.ok, "loading it back succeeds");
        check(res.name == "Alu rough", "name survived the file round trip");
        checkNear(res.data.tool.diameter, 12.5, 1e-6, "diameter survived");
        checkNear(res.data.params.feedRate, 850.0, 1e-6, "feed rate survived");
        check(res.data.strategy == MachiningStrategy::Pocket, "strategy survived");

        // A missing file must report an error, not crash.
        const PresetLoadResult missing =
            loadPresetFile((dir / "does_not_exist.ini").string());
        check(!missing.ok, "missing file reports failure");
        check(!missing.error.empty(), "missing file has an error message");
        check(missing.name == "does_not_exist",
              "missing file still reports a usable name");

        // A non-ASCII path must work end to end. On Windows, handing a UTF-8
        // std::string straight to std::filesystem::path decodes it with the ANSI
        // code page, which silently wrote the file under the wrong name ("铝件"
        // became mojibake) while the load path then failed to find it.
        const std::filesystem::path cjkFile = dir / "中文名称.ini";
        const std::string cjkUtf8 = cjkFile.u8string();

        std::string cjkErr;
        const bool cjkSaved =
            savePresetFile(cjkUtf8, original, "铝合金 6061 粗加工", &cjkErr);
        check(cjkSaved, "a non-ASCII preset name saves");
        if (!cjkSaved)
            std::printf("    error: %s\n", cjkErr.c_str());

        const PresetLoadResult cjkRes = loadPresetFile(cjkUtf8);
        check(cjkRes.ok, "the non-ASCII preset loads back");
        check(cjkRes.name == "铝合金 6061 粗加工",
              "the non-ASCII NAME value survives the round trip");
        checkNear(cjkRes.data.tool.diameter, 12.5, 1e-6,
                  "fields survive a non-ASCII path");

        // And the file really is on disk under the expected name.
        check(std::filesystem::exists(cjkFile), "the file exists under its UTF-8 name");

        std::filesystem::remove_all(dir);
    }

    // =====================================================================
    // 8. deleting a preset is recoverable
    // =====================================================================
    std::printf("\n[8] delete moves the file aside instead of destroying it\n");
    {
        const std::filesystem::path dir =
            std::filesystem::temp_directory_path() / "mycam_preset_delete";
        std::filesystem::remove_all(dir);
        std::filesystem::create_directories(dir);

        const std::filesystem::path file = dir / "to_be_deleted.ini";
        const PresetData data = makeDistinctPreset();

        std::string err;
        check(savePresetFile(file.string(), data, "doomed", &err), "file saved");
        check(std::filesystem::exists(file), "file exists before delete");

        bool recycled = false;
        std::string note;
        const bool deleted = deletePresetFile(file.string(), &recycled, &note);

        check(deleted, "delete reports success");
        check(!std::filesystem::exists(file), "the original path no longer exists");

        // Either it went to the Recycle Bin (recycled == true) or into the local
        // _trash folder. On a CI runner the shell may be unavailable, so both
        // outcomes are acceptable - but in neither case may the bytes be gone.
        if (!recycled)
        {
            const std::filesystem::path trash = dir / "_trash";
            check(std::filesystem::exists(trash), "fallback _trash folder created");

            bool found = false;
            if (std::filesystem::exists(trash))
            {
                for (const auto& entry : std::filesystem::directory_iterator(trash))
                {
                    if (entry.path().extension() == ".ini")
                        found = true;
                }
            }
            check(found, "the deleted file is preserved in _trash");
        }
        else
        {
            std::printf("    (removed via the Recycle Bin)\n");
        }

        // Deleting a file that is not there must fail cleanly.
        bool recycled2 = false;
        std::string note2;
        check(!deletePresetFile(file.string(), &recycled2, &note2),
              "deleting a missing file reports failure");
        check(!note2.empty(), "and gives a message");

        std::filesystem::remove_all(dir);
    }

    std::printf("\nresult: %s (%d failures)\n",
                g_failures == 0 ? "ALL PASSED" : "FAILURES", g_failures);

    return g_failures == 0 ? 0 : 1;
}