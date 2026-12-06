#pragma once

// Named parameter presets: save a complete machining setup and load it back.
//
// A preset covers everything the user tunes before generating a program:
// the tool, the cutting parameters, and the strategy options that live in the
// UI rather than in MachiningParams (contour vs pocket, step over, program
// number, G54).
//
// Format
//   Deliberately a tiny hand-written "key=value" text format with [sections],
//   not JSON. It needs no dependency, stays readable and editable in Notepad,
//   and a user can hand-tweak one value without understanding a schema.
//
//   Unknown keys are ignored and missing keys keep their default, so a preset
//   written by an older build still loads - it just leaves newer options at
//   their defaults. This is what makes the format safe to extend.
//
// The reader never throws and never trusts the file: a corrupt line is skipped
// and reported through the result rather than aborting the load.

#include <string>
#include <vector>

#include "model/Tool.h"

namespace cam {

enum class MachiningStrategy
{
    Contour = 0,   // mill the outline and the holes
    Pocket  = 1    // clear the interior with concentric loops
};

// Everything a preset stores.
struct PresetData
{
    // ---- tool ----
    Tool tool;

    // ---- cutting ----
    MachiningParams params;

    // ---- strategy ----
    MachiningStrategy strategy = MachiningStrategy::Contour;
    double stepOverPercent = 70.0;   // % of the tool diameter, pocket only
    int    programNumber   = 1000;   // O number
    bool   useG54          = true;
};

struct PresetLoadResult
{
    bool              ok = false;
    PresetData        data;
    std::string       name;          // from the NAME key, falls back to the file name
    std::string       error;         // set when ok == false
    std::vector<std::string> warnings;  // skipped lines, unknown keys
};

// Serialises a preset to the text format. Always ends with a trailing newline.
std::string serializePreset(const PresetData& data, const std::string& name);

// Parses the text format. `fallbackName` is used when the file has no NAME key.
PresetLoadResult parsePreset(const std::string& text,
                             const std::string& fallbackName);

// Writes the preset to a file, creating parent directories as needed.
bool savePresetFile(const std::string& path,
                    const PresetData&  data,
                    const std::string& name,
                    std::string*       error);

// Reads and parses a preset file.
PresetLoadResult loadPresetFile(const std::string& path);

// Removes a preset file, preferring a recoverable delete.
//
// On Windows the file goes to the Recycle Bin, so a mis-click can be undone from
// Explorer. If that fails (network path, no shell, the file is on a volume without
// a bin) the file is moved into a "_trash" folder next to the presets instead of
// being destroyed, so the user can still get it back.
//
// Returns false with a message only when the file could not be removed at all.
// `recycled` reports which path was taken, for the status message.
bool deletePresetFile(const std::string& path,
                      bool*              recycled,
                      std::string*       error);

// Sanitises a user-supplied preset name for use as a file name:
// removes path separators and characters Windows forbids, trims spaces, and
// falls back to "preset" when nothing usable remains.
std::string sanitizePresetName(const std::string& name);

} // namespace cam