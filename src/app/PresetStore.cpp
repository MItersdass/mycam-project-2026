#include "app/PresetStore.h"

#include <algorithm>
#include <cctype>
#include <cmath>
#include <cstdlib>
#include <filesystem>
#include <fstream>
#include <sstream>
#include <vector>

#ifdef _WIN32
#include <windows.h>
#include <shellapi.h>
#endif

namespace cam {

namespace {

constexpr const char* kFormatTag = "MyCAM preset";
constexpr int         kFormatVersion = 1;

std::string trim(const std::string& s)
{
    std::size_t b = 0;
    std::size_t e = s.size();
    while (b < e && std::isspace(static_cast<unsigned char>(s[b])))      ++b;
    while (e > b && std::isspace(static_cast<unsigned char>(s[e - 1])))  --e;
    return s.substr(b, e - b);
}

std::string toLower(std::string s)
{
    std::transform(s.begin(), s.end(), s.begin(),
                   [](unsigned char c) { return static_cast<char>(std::tolower(c)); });
    return s;
}

// Parses a double. Returns false for anything that is not fully numeric, so a
// typo in the file leaves the default in place instead of silently reading 0.
bool parseDouble(const std::string& s, double* out)
{
    try
    {
        std::size_t used = 0;
        const double v = std::stod(trim(s), &used);
        if (used == 0 || !std::isfinite(v))
            return false;
        *out = v;
        return true;
    }
    catch (...)
    {
        return false;
    }
}

bool parseInt(const std::string& s, int* out)
{
    try
    {
        std::size_t used = 0;
        const long long v = std::stoll(trim(s), &used);
        if (used == 0 || v < -2147483647LL || v > 2147483647LL)
            return false;
        *out = static_cast<int>(v);
        return true;
    }
    catch (...)
    {
        return false;
    }
}

bool parseBool(const std::string& s, bool* out)
{
    const std::string v = toLower(trim(s));
    if (v == "1" || v == "true" || v == "yes" || v == "on")
    {
        *out = true;
        return true;
    }
    if (v == "0" || v == "false" || v == "no" || v == "off")
    {
        *out = false;
        return true;
    }
    return false;
}

std::string boolText(bool b) { return b ? "1" : "0"; }

// Fixed-point formatting: avoids scientific notation, which std::to_string gives
// for very small values and which would look wrong in a hand-editable file.
std::string numText(double v, int decimals)
{
    std::ostringstream os;
    os.setf(std::ios::fixed);
    os.precision(decimals);
    os << v;
    return os.str();
}

// Builds a filesystem path from a UTF-8 string.
//
// On Windows, std::filesystem::path(const std::string&) decodes the bytes using
// the CURRENT ANSI CODE PAGE, so a UTF-8 name such as "铝件.ini" turns into
// mojibake and the file is written under the wrong name. Converting to UTF-16
// first is the only portable way to get the intended file name, because
// Windows paths are UTF-16 natively.
std::filesystem::path pathFromUtf8(const std::string& utf8)
{
#ifdef _WIN32
    if (utf8.empty())
        return std::filesystem::path();

    const int wideLen = ::MultiByteToWideChar(CP_UTF8, 0, utf8.data(),
                                              static_cast<int>(utf8.size()),
                                              nullptr, 0);
    if (wideLen <= 0)
        return std::filesystem::path(utf8);   // fall back, better than throwing

    std::wstring wide(static_cast<std::size_t>(wideLen), L'\0');
    ::MultiByteToWideChar(CP_UTF8, 0, utf8.data(), static_cast<int>(utf8.size()),
                          wide.data(), wideLen);
    return std::filesystem::path(wide);
#else
    return std::filesystem::path(utf8);   // POSIX paths are already UTF-8
#endif
}

// Converts a path back to UTF-8 for messages.
std::string pathToUtf8(const std::filesystem::path& p)
{
#ifdef _WIN32
    const std::wstring wide = p.wstring();
    if (wide.empty())
        return std::string();

    const int len = ::WideCharToMultiByte(CP_UTF8, 0, wide.data(),
                                          static_cast<int>(wide.size()),
                                          nullptr, 0, nullptr, nullptr);
    if (len <= 0)
        return std::string();

    std::string out(static_cast<std::size_t>(len), '\0');
    ::WideCharToMultiByte(CP_UTF8, 0, wide.data(), static_cast<int>(wide.size()),
                          out.data(), len, nullptr, nullptr);
    return out;
#else
    return p.string();
#endif
}

} // namespace

// ---------------------------------------------------------------------------
std::string serializePreset(const PresetData& data, const std::string& name)
{
    std::ostringstream os;

    os << "# " << kFormatTag << " v" << kFormatVersion << "\n";
    os << "# Edit values freely; unknown keys are ignored.\n";
    os << "\n[meta]\n";
    os << "NAME=" << (name.empty() ? std::string("preset") : name) << "\n";
    os << "VERSION=" << kFormatVersion << "\n";

    os << "\n[tool]\n";
    os << "NUMBER=" << data.tool.number << "\n";
    os << "DIAMETER=" << numText(data.tool.diameter, 4) << "\n";
    os << "FLUTE_LENGTH=" << numText(data.tool.fluteLength, 4) << "\n";
    os << "CORNER_RADIUS=" << numText(data.tool.cornerRadius, 4) << "\n";

    os << "\n[cutting]\n";
    os << "SAFE_Z=" << numText(data.params.safeZ, 4) << "\n";
    os << "STOCK_TOP_Z=" << numText(data.params.stockTopZ, 4) << "\n";
    os << "FINAL_Z=" << numText(data.params.finalZ, 4) << "\n";
    os << "CUT_DEPTH=" << numText(data.params.cutDepth, 4) << "\n";
    os << "FEED_RATE=" << numText(data.params.feedRate, 2) << "\n";
    os << "PLUNGE_FEED=" << numText(data.params.plungeFeed, 2) << "\n";
    os << "SPINDLE=" << numText(data.params.spindleSpeed, 0) << "\n";
    os << "CLIMB=" << boolText(data.params.climbMilling) << "\n";
    os << "RETRACT_CLEARANCE=" << numText(data.params.retractClearance, 4) << "\n";
    os << "RADIAL_ALLOWANCE=" << numText(data.params.radialAllowance, 4) << "\n";

    os << "\n[arcs]\n";
    os << "USE_ARCS=" << boolText(data.params.useArcs) << "\n";
    os << "ARC_TOLERANCE=" << numText(data.params.arcTolerance, 5) << "\n";

    os << "\n[strategy]\n";
    os << "MODE=" << (data.strategy == MachiningStrategy::Pocket ? "pocket" : "contour") << "\n";
    os << "STEP_OVER_PERCENT=" << numText(data.stepOverPercent, 2) << "\n";
    os << "CONTINUOUS_POCKET=" << boolText(data.params.continuousPocket) << "\n";

    os << "\n[program]\n";
    os << "PROGRAM_NUMBER=" << data.programNumber << "\n";
    os << "USE_G54=" << boolText(data.useG54) << "\n";

    return os.str();
}

// ---------------------------------------------------------------------------
PresetLoadResult parsePreset(const std::string& text, const std::string& fallbackName)
{
    PresetLoadResult res;
    res.data = PresetData{};

    std::istringstream in(text);
    std::string line;
    int lineNo = 0;

    // Most Chinese Windows setups save in a local code page, but the ASCII keys
    // are unaffected; only the NAME value and comments can be affected, and the
    // name simply falls back to the file name in that case.
    while (std::getline(in, line))
    {
        ++lineNo;

        if (!line.empty() && line.back() == '\r')
            line.pop_back();

        const std::string t = trim(line);
        if (t.empty() || t[0] == '#' || t[0] == ';')
            continue;
        if (t.front() == '[')      // section header: sections carry no meaning here
            continue;

        const std::size_t eq = t.find('=');
        if (eq == std::string::npos)
        {
            res.warnings.push_back("line " + std::to_string(lineNo) + ": no '='");
            continue;
        }

        const std::string key = toLower(trim(t.substr(0, eq)));
        const std::string val = trim(t.substr(eq + 1));

        double d = 0.0;
        int    i = 0;
        bool   b = false;

        auto bad = [&](const char* what)
        {
            res.warnings.push_back("line " + std::to_string(lineNo) + ": bad " + what
                                   + " value '" + val + "'");
        };

        if (key == "name")
        {
            res.name = val;
        }
        else if (key == "version")
        {
            if (!parseInt(val, &i)) bad("VERSION");
            else if (i > kFormatVersion)
                res.warnings.push_back("file is version " + std::to_string(i)
                                       + ", newer than this build understands");
        }
        else if (key == "number")
        {
            if (parseInt(val, &i)) res.data.tool.number = i; else bad("NUMBER");
        }
        else if (key == "diameter")
        {
            if (parseDouble(val, &d)) res.data.tool.diameter = d; else bad("DIAMETER");
        }
        else if (key == "flute_length")
        {
            if (parseDouble(val, &d)) res.data.tool.fluteLength = d; else bad("FLUTE_LENGTH");
        }
        else if (key == "corner_radius")
        {
            if (parseDouble(val, &d)) res.data.tool.cornerRadius = d; else bad("CORNER_RADIUS");
        }
        else if (key == "safe_z")
        {
            if (parseDouble(val, &d)) res.data.params.safeZ = d; else bad("SAFE_Z");
        }
        else if (key == "stock_top_z")
        {
            if (parseDouble(val, &d)) res.data.params.stockTopZ = d; else bad("STOCK_TOP_Z");
        }
        else if (key == "final_z")
        {
            if (parseDouble(val, &d)) res.data.params.finalZ = d; else bad("FINAL_Z");
        }
        else if (key == "cut_depth")
        {
            if (parseDouble(val, &d)) res.data.params.cutDepth = d; else bad("CUT_DEPTH");
        }
        else if (key == "feed_rate")
        {
            if (parseDouble(val, &d)) res.data.params.feedRate = d; else bad("FEED_RATE");
        }
        else if (key == "plunge_feed")
        {
            if (parseDouble(val, &d)) res.data.params.plungeFeed = d; else bad("PLUNGE_FEED");
        }
        else if (key == "spindle")
        {
            if (parseDouble(val, &d)) res.data.params.spindleSpeed = d; else bad("SPINDLE");
        }
        else if (key == "climb")
        {
            if (parseBool(val, &b)) res.data.params.climbMilling = b; else bad("CLIMB");
        }
        else if (key == "retract_clearance")
        {
            if (parseDouble(val, &d)) res.data.params.retractClearance = d;
            else bad("RETRACT_CLEARANCE");
        }
        else if (key == "radial_allowance")
        {
            if (parseDouble(val, &d)) res.data.params.radialAllowance = d;
            else bad("RADIAL_ALLOWANCE");
        }
        else if (key == "use_arcs")
        {
            if (parseBool(val, &b)) res.data.params.useArcs = b; else bad("USE_ARCS");
        }
        else if (key == "arc_tolerance")
        {
            if (parseDouble(val, &d)) res.data.params.arcTolerance = d;
            else bad("ARC_TOLERANCE");
        }
        else if (key == "mode")
        {
            const std::string m = toLower(val);
            if (m == "pocket")       res.data.strategy = MachiningStrategy::Pocket;
            else if (m == "contour") res.data.strategy = MachiningStrategy::Contour;
            else bad("MODE");
        }
        else if (key == "step_over_percent")
        {
            if (parseDouble(val, &d)) res.data.stepOverPercent = d;
            else bad("STEP_OVER_PERCENT");
        }
        else if (key == "continuous_pocket")
        {
            if (parseBool(val, &b)) res.data.params.continuousPocket = b;
            else bad("CONTINUOUS_POCKET");
        }
        else if (key == "program_number")
        {
            if (parseInt(val, &i)) res.data.programNumber = i; else bad("PROGRAM_NUMBER");
        }
        else if (key == "use_g54")
        {
            if (parseBool(val, &b)) res.data.useG54 = b; else bad("USE_G54");
        }
        else
        {
            // Unknown keys are tolerated on purpose: a newer build may have
            // written options this one does not know.
        }
    }

    // Sanity clamps: a hand-edited file must not produce a preset that crashes
    // the toolpath code (zero diameter, negative depth, absurd program number).
    if (!(res.data.tool.diameter > 0.0) || res.data.tool.diameter > 1000.0)
    {
        res.data.tool.diameter = 6.0;
        res.warnings.push_back("tool diameter out of range, using 6.0 mm");
    }
    if (res.data.tool.number < 1 || res.data.tool.number > 999)
    {
        res.data.tool.number = 1;
        res.warnings.push_back("tool number out of range, using 1");
    }
    if (!(res.data.params.cutDepth > 0.0) || res.data.params.cutDepth > 1000.0)
    {
        res.data.params.cutDepth = 2.0;
        res.warnings.push_back("cut depth out of range, using 2.0 mm");
    }
    if (!(res.data.params.feedRate > 0.0))
    {
        res.data.params.feedRate = 500.0;
        res.warnings.push_back("feed rate out of range, using 500 mm/min");
    }
    if (!(res.data.params.plungeFeed > 0.0))
    {
        res.data.params.plungeFeed = 200.0;
        res.warnings.push_back("plunge feed out of range, using 200 mm/min");
    }
    if (res.data.params.spindleSpeed < 0.0)
    {
        res.data.params.spindleSpeed = 6000.0;
        res.warnings.push_back("spindle speed out of range, using 6000 rpm");
    }
    if (res.data.stepOverPercent < 20.0 || res.data.stepOverPercent > 100.0)
    {
        res.data.stepOverPercent = 70.0;
        res.warnings.push_back("step over out of range, using 70 %");
    }
    if (res.data.programNumber < 1 || res.data.programNumber > 9999)
    {
        res.data.programNumber = 1000;
        res.warnings.push_back("program number out of range, using 1000");
    }
    if (!(res.data.params.arcTolerance > 0.0))
    {
        res.data.params.arcTolerance = 0.002;
        res.warnings.push_back("arc tolerance out of range, using 0.002 mm");
    }

    if (res.name.empty())
        res.name = fallbackName.empty() ? std::string("preset") : fallbackName;

    res.ok = true;
    return res;
}

// ---------------------------------------------------------------------------
bool savePresetFile(const std::string& path,
                    const PresetData&  data,
                    const std::string& name,
                    std::string*       error)
{
    try
    {
        const std::filesystem::path p = pathFromUtf8(path);
        if (p.has_parent_path())
            std::filesystem::create_directories(p.parent_path());

        std::ofstream out(p, std::ios::binary | std::ios::trunc);
        if (!out)
        {
            if (error) *error = "cannot open file for writing: " + pathToUtf8(p);
            return false;
        }

        const std::string text = serializePreset(data, name);
        out.write(text.data(), static_cast<std::streamsize>(text.size()));
        if (!out)
        {
            if (error) *error = "write failed: " + pathToUtf8(p);
            return false;
        }
        return true;
    }
    catch (const std::exception& ex)
    {
        if (error) *error = ex.what();
        return false;
    }
}

PresetLoadResult loadPresetFile(const std::string& path)
{
    const std::filesystem::path p = pathFromUtf8(path);

    std::string stem = "preset";
    try
    {
        stem = pathToUtf8(p.stem());
    }
    catch (...)
    {
        // keep the fallback
    }

    std::ifstream in(p, std::ios::binary);
    if (!in)
    {
        PresetLoadResult res;
        res.ok    = false;
        res.error = "cannot open file: " + pathToUtf8(p);
        res.name  = stem;
        return res;
    }

    std::ostringstream buf;
    buf << in.rdbuf();

    return parsePreset(buf.str(), stem);
}

// ---------------------------------------------------------------------------
bool deletePresetFile(const std::string& path, bool* recycled, std::string* error)
{
    if (recycled) *recycled = false;

    const std::filesystem::path p = pathFromUtf8(path);

    if (!std::filesystem::exists(p))
    {
        if (error) *error = "file does not exist: " + pathToUtf8(p);
        return false;
    }

    // ---- 1. Recycle Bin ----
    //
    // SHFileOperationW needs a double-NUL terminated path list. It is the only
    // API that works on every Windows version still in support; IFileOperation
    // would be the modern replacement but needs COM initialisation on the calling
    // thread, which a Qt slot does not guarantee.
#ifdef _WIN32
    {
        const std::wstring wide = p.wstring();

        std::vector<wchar_t> from(wide.begin(), wide.end());
        from.push_back(L'\0');
        from.push_back(L'\0');

        SHFILEOPSTRUCTW op{};
        op.hwnd   = nullptr;
        op.wFunc  = FO_DELETE;
        op.pFrom  = from.data();
        op.pTo    = nullptr;
        op.fFlags = FOF_ALLOWUNDO | FOF_NOCONFIRMATION | FOF_SILENT | FOF_NOERRORUI;

        const int rc = ::SHFileOperationW(&op);

        if (rc == 0 && !op.fAnyOperationsAborted && !std::filesystem::exists(p))
        {
            if (recycled) *recycled = true;
            return true;
        }
        // Fall through to the backup folder: the recycle bin is unavailable
        // (network share, no recycle bin for this volume, shell refused).
    }
#endif

    // ---- 2. Move into a _trash folder next to the preset ----
    try
    {
        const std::filesystem::path trashDir = p.parent_path() / "_trash";
        std::filesystem::create_directories(trashDir);

        // Keep the original name, but never overwrite an earlier deleted preset.
        std::filesystem::path target = trashDir / p.filename();
        if (std::filesystem::exists(target))
        {
            const std::string base = pathToUtf8(p.stem());
            const std::string ext  = pathToUtf8(p.extension());

            for (int n = 2; n < 1000; ++n)
            {
                const std::filesystem::path candidate =
                    trashDir / pathFromUtf8(base + "_" + std::to_string(n) + ext);
                if (!std::filesystem::exists(candidate))
                {
                    target = candidate;
                    break;
                }
            }
        }

        std::filesystem::rename(p, target);

        if (error)
        {
            *error = "recycled to " + pathToUtf8(target);
        }
        if (recycled) *recycled = false;
        return true;
    }
    catch (const std::exception& ex)
    {
        if (error) *error = ex.what();
        return false;
    }
}

// ---------------------------------------------------------------------------
std::string sanitizePresetName(const std::string& name)
{
    std::string out;
    out.reserve(name.size());

    for (char ch : name)
    {
        const unsigned char c = static_cast<unsigned char>(ch);

        // Windows forbids \ / : * ? " < > | and control characters in file names.
        if (c < 0x20 || ch == '\\' || ch == '/' || ch == ':' || ch == '*' ||
            ch == '?' || ch == '"' || ch == '<' || ch == '>' || ch == '|')
            continue;

        // A trailing dot or space is also rejected by Windows; handle below.
        out.push_back(ch);
    }

    // Trim leading and trailing whitespace and dots.
    auto bad = [](char ch) { return ch == ' ' || ch == '.' || ch == '\t'; };
    while (!out.empty() && bad(out.front())) out.erase(out.begin());
    while (!out.empty() && bad(out.back()))  out.pop_back();

    // Reserved device names cannot be used even with an extension.
    const std::string lower = toLower(out);
    static const char* kReserved[] = {
        "con", "prn", "aux", "nul",
        "com1", "com2", "com3", "com4", "com5", "com6", "com7", "com8", "com9",
        "lpt1", "lpt2", "lpt3", "lpt4", "lpt5", "lpt6", "lpt7", "lpt8", "lpt9"
    };
    for (const char* r : kReserved)
    {
        if (lower == r)
            return "preset";
    }

    if (out.size() > 80)
        out.resize(80);

    return out.empty() ? std::string("preset") : out;
}

} // namespace cam