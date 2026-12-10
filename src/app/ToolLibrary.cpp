#include "app/ToolLibrary.h"

#include <algorithm>
#include <cstdio>
#include <filesystem>
#include <fstream>
#include <map>
#include <sstream>



namespace cam {

namespace {

constexpr int kFormatVersion = 1;

// Numbers are written with a fixed number of decimals and no locale dependence: a Chinese
// or German Windows would otherwise print a comma for the decimal point and the next parse
// would read "6,5" as 6.
std::string numText(double v, int decimals)
{
    char buf[64];
    std::snprintf(buf, sizeof(buf), "%.*f", decimals, v);
    return buf;
}

std::string trim(const std::string& s)
{
    std::size_t b = 0;
    std::size_t e = s.size();
    while (b < e && (s[b] == ' ' || s[b] == '\t' || s[b] == '\r' || s[b] == '\n'))
        ++b;
    while (e > b && (s[e - 1] == ' ' || s[e - 1] == '\t' || s[e - 1] == '\r' || s[e - 1] == '\n'))
        --e;
    return s.substr(b, e - b);
}

bool parseDouble(const std::string& s, double* out)
{
    try
    {
        std::size_t used = 0;
        const double v = std::stod(s, &used);
        if (used == 0)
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
        const int v = std::stoi(s, &used);
        if (used == 0)
            return false;
        *out = v;
        return true;
    }
    catch (...)
    {
        return false;
    }
}

} // namespace

// ---------------------------------------------------------------------------
// Serialisation
// ---------------------------------------------------------------------------
std::string serializeTool(const ToolLibraryEntry& entry)
{
    std::ostringstream os;

    os << "# MyCAM tool v" << kFormatVersion << "\n";
    os << "# Edit values freely; unknown keys are ignored.\n";
    os << "\n[meta]\n";
    os << "NAME=" << (entry.name.empty() ? std::string("tool") : entry.name) << "\n";
    os << "VERSION=" << kFormatVersion << "\n";
    os << "NOTE=" << entry.note << "\n";

    os << "\n[tool]\n";
    os << "NUMBER=" << entry.number << "\n";
    os << "DIAMETER=" << numText(entry.diameter, 4) << "\n";

    os << "\n[cutting]\n";
    os << "SPINDLE=" << numText(entry.spindleSpeed, 1) << "\n";
    os << "FEED=" << numText(entry.feedRate, 1) << "\n";
    os << "PLUNGE=" << numText(entry.plungeFeed, 1) << "\n";

    return os.str();
}

ToolLoadResult parseTool(const std::string& text, const std::string& fallbackName)
{
    ToolLoadResult res;
    res.entry.name = fallbackName;

    std::istringstream in(text);
    std::string line;
    std::string section;
    int lineNo = 0;
    bool sawDiameter = false;

    while (std::getline(in, line))
    {
        ++lineNo;

        const std::string t = trim(line);
        if (t.empty() || t[0] == '#')
            continue;

        if (t.front() == '[' && t.back() == ']')
        {
            section = t.substr(1, t.size() - 2);
            continue;
        }

        const std::size_t eq = t.find('=');
        if (eq == std::string::npos)
        {
            res.warnings.push_back("line " + std::to_string(lineNo) + ": no '='");
            continue;
        }

        const std::string key = trim(t.substr(0, eq));
        const std::string val = trim(t.substr(eq + 1));

        if (key == "NAME")
        {
            if (!val.empty())
                res.entry.name = val;
        }
        else if (key == "NOTE")
        {
            res.entry.note = val;
        }
        else if (key == "NUMBER")
        {
            if (!parseInt(val, &res.entry.number))
                res.warnings.push_back("line " + std::to_string(lineNo) + ": bad NUMBER");
        }
        else if (key == "DIAMETER")
        {
            sawDiameter = true;
            if (!parseDouble(val, &res.entry.diameter))
                res.warnings.push_back("line " + std::to_string(lineNo) + ": bad DIAMETER");
        }
        else if (key == "SPINDLE")
        {
            if (!parseDouble(val, &res.entry.spindleSpeed))
                res.warnings.push_back("line " + std::to_string(lineNo) + ": bad SPINDLE");
        }
        else if (key == "FEED")
        {
            if (!parseDouble(val, &res.entry.feedRate))
                res.warnings.push_back("line " + std::to_string(lineNo) + ": bad FEED");
        }
        else if (key == "PLUNGE")
        {
            if (!parseDouble(val, &res.entry.plungeFeed))
                res.warnings.push_back("line " + std::to_string(lineNo) + ": bad PLUNGE");
        }
        // VERSION and anything from a newer build are ignored on purpose.

        (void)section;
    }

    // A file with no DIAMETER is not a tool.
    //
    // Every key is optional by design so a file written by an older build still loads.
    // But a file with no recognisable key at all - a stray text file dropped into the
    // folder, or one truncated to nothing - would otherwise parse "successfully" as a
    // default Ø6 tool and appear in the list, where the user might apply it.
    if (!sawDiameter)
    {
        res.error = "文件中没有 DIAMETER，不是有效的刀具文件";
        return res;
    }

    if (res.entry.diameter <= 0.0)
    {
        res.error = "刀具直径必须大于 0";
        return res;
    }

    if (res.entry.spindleSpeed <= 0.0)
    {
        res.error = "主轴转速必须大于 0";
        return res;
    }

    res.ok = true;
    return res;
}

bool saveToolFile(const std::string&      path,
                  const ToolLibraryEntry& entry,
                  std::string*            error)
{
    namespace fs = std::filesystem;

    std::error_code ec;

    // Treat `path` as UTF-8 and hand the result to the file system as a wide path.
    //
    // On Windows std::string is the ANSI code page, so a tool named "Ø6 三刃铝用" arrives
    // here as UTF-8 bytes that ofstream interprets in GBK - the file gets a mangled name,
    // or the open simply fails. fs::u8path decodes the bytes properly and the conversion
    // to a filesystem::path keeps the name intact all the way to CreateFileW.
    const fs::path p = fs::u8path(path);

    if (p.has_parent_path())
        fs::create_directories(p.parent_path(), ec);

    std::ofstream out(p, std::ios::binary);
    if (!out)
    {
        if (error)
            *error = "无法写入文件：" + path;
        return false;
    }

    out << serializeTool(entry);
    out.close();

    if (!out)
    {
        if (error)
            *error = "写入失败：" + path;
        return false;
    }

    return true;
}

ToolLoadResult loadToolFile(const std::string& path)
{
    // UTF-8 path, same reasoning as saveToolFile().
    std::ifstream in(std::filesystem::u8path(path), std::ios::binary);
    if (!in)
    {
        ToolLoadResult res;
        res.error = "无法打开文件：" + path;
        return res;
    }

    std::ostringstream os;
    os << in.rdbuf();

    // File name without extension, used when the file has no NAME key.
    std::string fallback = path;
    const std::size_t sl = fallback.find_last_of("/\\");
    if (sl != std::string::npos)
        fallback = fallback.substr(sl + 1);
    const std::size_t dot = fallback.find_last_of('.');
    if (dot != std::string::npos)
        fallback = fallback.substr(0, dot);

    return parseTool(os.str(), fallback);
}

std::string sanitizeToolName(const std::string& name)
{
    std::string out;
    for (char c : name)
    {
        switch (c)
        {
        case '\\': case '/': case ':': case '*': case '?':
        case '"':  case '<': case '>': case '|':
            out += '_';
            break;
        default:
            out += c;
            break;
        }
    }

    out = trim(out);

    if (out.empty() || out == "." || out == "..")
        return "tool";

    // Windows silently strips a trailing dot or space; doing it here keeps the name the
    // user sees equal to the file name on disk.
    while (!out.empty() && (out.back() == '.' || out.back() == ' '))
        out.pop_back();

    return out.empty() ? "tool" : out;
}



std::vector<ToolLibraryEntry> listTools(const std::string&        directory,
                                        std::vector<std::string>* warnings)
{
    namespace fs = std::filesystem;

    std::vector<ToolLibraryEntry> out;

    std::error_code ec;
    if (!fs::exists(directory, ec))
        return out;

    for (const fs::directory_entry& de :
             fs::directory_iterator(fs::u8path(directory), ec))
    {
        if (ec)
            break;

        if (!de.is_regular_file(ec))
            continue;

        const std::string ext = de.path().extension().string();
        if (ext != ".tool" && ext != ".ini" && ext != ".txt")
            continue;

        // u8string: the name may contain Chinese, and .string() would give ANSI bytes.
        const ToolLoadResult r = loadToolFile(de.path().u8string());
        if (r.ok)
        {
            out.push_back(r.entry);
        }
        else if (warnings)
        {
            warnings->push_back(de.path().filename().string() + ": " + r.error);
        }
    }

    std::sort(out.begin(), out.end(),
              [](const ToolLibraryEntry& a, const ToolLibraryEntry& b)
              { return a.name < b.name; });

    return out;
}

std::vector<ToolLibraryEntry> starterTools()
{
    // A handful of common cutters at conservative aluminium settings.
    //
    // An empty library on first run is a dead end: the combo box says "刀具库为空" and
    // there is nothing to apply, so the feature looks broken before it has been used. These
    // entries give the user something to apply, adjust and learn the pattern from. They are
    // written once, on first run, and are ordinary files afterwards - editable and
    // deletable like any other.
    std::vector<ToolLibraryEntry> tools;

    auto add = [&tools](const std::string& name, int number, double dia,
                        double rpm, double feed, double plunge, const char* note)
    {
        ToolLibraryEntry e;
        e.name         = name;
        e.number       = number;
        e.diameter     = dia;
        e.spindleSpeed = rpm;
        e.feedRate     = feed;
        e.plungeFeed   = plunge;
        e.note         = note;
        tools.push_back(e);
    };

    add("Ø3.5 钻头（铝）", 2, 3.5, 3000.0, 100.0, 100.0, "HSS 钻头，通孔超钻 2mm");
    add("Ø2 清角刀（铝）", 3, 2.0, 9000.0, 150.0, 60.0, "两刃，清拐角残料");
    add("Ø6 三刃铝用",     1, 6.0, 6000.0, 500.0, 200.0, "carbide 3-flute，铝");
    add("Ø8 三刃铝用",     1, 8.0, 5000.0, 600.0, 240.0, "carbide 3-flute，铝");
    add("Ø6 四刃钢用",     4, 6.0, 2400.0, 180.0, 72.0, "HSS 4-flute，软钢");

    return tools;
}

bool writeTools(const std::string&                     directory,
                const std::vector<ToolLibraryEntry>&   tools,
                std::vector<std::string>*              errors)
{
    bool allOk = true;

    for (const ToolLibraryEntry& t : tools)
    {
        const std::string path =
            directory + "/" + sanitizeToolName(t.name) + ".tool";

        std::string err;
        if (!saveToolFile(path, t, &err))
        {
            allOk = false;
            if (errors)
                errors->push_back(err);
        }
    }

    return allOk;
}

} // namespace cam
