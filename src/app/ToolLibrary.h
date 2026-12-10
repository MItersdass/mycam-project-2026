#pragma once

// Tool library: named cutters with their cutting parameters.
//
// A tool is more than a diameter. The same Ø6 end mill cuts aluminium at 6000 rpm / 500
// mm/min and mild steel at 2400 rpm / 180 mm/min, and a Ø3.5 drill has its own pair again.
// Re-entering all of that on every operation row is where mistakes come from, and the one
// that hurts is applying the aluminium feed rate to a steel part.
//
// The library stores the whole set - number, diameter, spindle speed, feed, plunge - under
// a name the user chooses, and the operation editor loads a set with one click.
//
// Format: the same hand-written key=value text used for parameter presets. One file per
// tool, in %APPDATA%\MyCAM\MyCAM\tools. Unknown keys are ignored, missing keys keep their
// defaults, and a corrupt file is reported rather than thrown.

#include <string>
#include <vector>

#include "model/Tool.h"

namespace cam {

// One entry in the library.
struct ToolLibraryEntry
{
    std::string name;

    int    number      = 1;
    double diameter    = 6.0;
    double spindleSpeed = 6000.0;
    double feedRate     = 500.0;
    double plungeFeed   = 200.0;

    // Free text: "6mm carbide 3-flute", "HSS", and so on. Optional.
    std::string note;
};

struct ToolLoadResult
{
    bool              ok = false;
    ToolLibraryEntry  entry;
    std::string       error;
    std::vector<std::string> warnings;
};

// Serialises an entry. Always ends with a trailing newline.
std::string serializeTool(const ToolLibraryEntry& entry);

// Parses the text format. `fallbackName` is used when the file has no NAME key.
ToolLoadResult parseTool(const std::string& text, const std::string& fallbackName);

// Writes an entry to a file, creating parent directories.
bool saveToolFile(const std::string& path,
                  const ToolLibraryEntry& entry,
                  std::string* error);

// Reads and parses a tool file.
ToolLoadResult loadToolFile(const std::string& path);

// Sanitises a name for use as a file name. Falls back to "tool".
std::string sanitizeToolName(const std::string& name);

// Lists every tool file in the directory, sorted by name.
//
// Files that fail to parse are reported in `warnings` and left out, so one damaged file
// does not hide the rest of the library.
//
// The directory is a parameter rather than resolved here: this file stays free of Qt so
// the format can be tested without a GUI, and the application supplies the path from
// QStandardPaths.
std::vector<ToolLibraryEntry> listTools(const std::string& directory,
                                        std::vector<std::string>* warnings);

// A handful of common cutters at conservative aluminium settings, used to seed an empty
// library on first run so the feature has something to work with.
std::vector<ToolLibraryEntry> starterTools();

// Writes every entry into `directory`, one file each. Returns false if any failed, with
// the reasons in `errors`.
bool writeTools(const std::string&                   directory,
                const std::vector<ToolLibraryEntry>& tools,
                std::vector<std::string>*            errors);

} // namespace cam