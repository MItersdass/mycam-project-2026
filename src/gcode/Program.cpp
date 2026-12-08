#include "gcode/Program.h"

#include <algorithm>
#include <cstdio>

#include "gcode/GCodeWriter.h"
#include "toolpath/ContourToolpath.h"

namespace cam {

namespace {

std::string fmt(double v, int decimals = 3)
{
    char buf[64];
    std::snprintf(buf, sizeof(buf), "%.*f", decimals, v);
    std::string s(buf);
    if (s.find('.') != std::string::npos)
    {
        while (!s.empty() && s.back() == '0')
            s.pop_back();
        if (!s.empty() && s.back() == '.')
            s.pop_back();
    }
    return s;
}

// Strips the program wrapper (%, Oxxxx, M30) from a single-operation program.
// No longer used for merging - GCodeScope::MotionOnly and DrillParams::motionOnly
// emit the body directly - but kept for callers that only have finished text.
[[maybe_unused]] std::string stripWrapper(const std::string& code)
{
    std::string out;
    std::size_t pos = 0;

    while (pos < code.size())
    {
        const std::size_t eol = code.find('\n', pos);
        const std::string line = code.substr(pos, eol == std::string::npos
                                                      ? std::string::npos
                                                      : eol - pos);
        pos = (eol == std::string::npos) ? code.size() : eol + 1;

        // Drop the delimiters and the program number, but keep T/M06/S/G43 so the
        // operation stays self-contained.
        if (line == "%")
            continue;
        if (!line.empty() && line[0] == 'O' && line.find('(') != std::string::npos)
            continue;
        if (line.rfind("M30", 0) == 0)
            continue;

        out += line;
        out += '\n';
    }

    return out;
}

} // namespace

const char* operationTypeName(OperationType t)
{
    switch (t)
    {
    case OperationType::Drill:   return "钻孔";
    case OperationType::Pocket:  return "挖腔";
    case OperationType::Contour: return "轮廓铣";
    }
    return "未知";
}

std::string Operation::label() const
{
    char buf[160];
    std::snprintf(buf, sizeof(buf), "%s Ø%.2f (T%d)",
                  operationTypeName(type), tool.diameter, tool.number);
    return buf;
}

ProgramResult buildProgram(const std::vector<Operation>& operations,
                           const std::vector<HoleInfo>&   holes,
                           const Contour&                 contour,
                           const std::vector<Contour>&    holeLoops,
                           const ProgramOptions&          options)
{
    ProgramResult res;

    if (operations.empty())
    {
        res.error = "没有工序";
        return res;
    }

    std::string& g = res.code;

    g += "%\n";
    g += "O" + std::to_string(options.programNo) + " (MYCAM)\n";

    int currentTool = -1;   // -1 = nothing in the spindle yet

    for (std::size_t i = 0; i < operations.size(); ++i)
    {
        const Operation& op = operations[i];

        ProgramResult::Step step;
        step.index = static_cast<int>(i);
        step.label = op.label();

        // ---- tool change ----
        //
        // Only when the tool actually changes. Re-issuing M06 for the tool already
        // in the spindle is harmless on some machines and fatal on others.
        if (op.tool.number != currentTool)
        {
            g += "\n(=== " + op.label() + " ===)\n";
            g += "T" + std::to_string(op.tool.number) + " M06\n";
            g += "G90 G17";
            if (options.useG54)
                g += " G54";
            g += "\n";
            g += "G43 H" + std::to_string(op.tool.number) + " Z" + fmt(op.safeZ, 1) + "\n";
            currentTool = op.tool.number;
        }

        // ---- spindle start ----
        //
        // A fresh S/M03 per operation, ALWAYS - the speed differs per tool, and M05
        // at the end of the previous operation left the spindle stopped. Doing this
        // only on a tool change would leave the second use of the SAME tool cutting
        // with a stopped spindle.
        g += "S" + std::to_string(static_cast<int>(op.spindleSpeed)) + " M03\n";
        g += "M08\n";

        // ---- per-operation body ----
        std::string body;

        if (op.type == OperationType::Drill)
        {
            DrillParams dp;
            dp.spindleSpeed      = op.spindleSpeed;
            dp.feedRate          = op.feedRate;
            dp.safeZ             = op.safeZ;
            dp.retractZ          = op.stockTopZ + op.retractZ;
            dp.throughOverTravel = op.throughOverTravel;
            dp.peckDepth         = op.peckDepth;
            dp.useG54            = false;   // emitted above, once
            dp.motionOnly        = true;    // the program wrapper owns T/S/G43/M30

            if (dp.safeZ <= dp.retractZ)
                dp.safeZ = dp.retractZ + 10.0;

            const DrillResult dr =
                generateDrilling(holes, op.tool, dp, op.stockTopZ);

            if (!dr.ok)
            {
                step.error = dr.error;
                res.steps.push_back(step);
                res.error = "工序 " + std::to_string(i + 1) + "（" + op.label() + "）："
                            + dr.error;
                return res;
            }

            // motionOnly was set on dp above, so dr.code already contains just the
            // positioning and cycle blocks.
            body = dr.code;

            for (const PathPoint& p : dr.path)
                res.preview.push_back(p);
        }
        else
        {
            MachiningParams mp;
            mp.spindleSpeed     = op.spindleSpeed;
            mp.feedRate         = op.feedRate;
            mp.plungeFeed       = op.plungeFeed;
            mp.safeZ            = op.safeZ;
            mp.stockTopZ        = op.stockTopZ;
            mp.finalZ           = op.finalZ;
            mp.cutDepth         = op.cutDepth;
            mp.radialAllowance  = op.radialAllowance;
            mp.climbMilling     = op.climbMilling;
            mp.useArcs          = op.useArcs;
            mp.continuousPocket = op.continuousPocket;

            ContourToolpath gen;

            MultiToolpathResult tp;
            if (op.type == OperationType::Pocket)
            {
                tp = op.avoidHoles
                         ? gen.generatePocketAvoiding(contour, holeLoops, op.tool, mp,
                                                      op.stepOverRatio)
                         : gen.generatePocket(contour, op.tool, mp, op.stepOverRatio);
            }
            else
            {
                tp = gen.generateOuterAndHoles(contour, holeLoops, op.tool, mp);
            }

            if (!tp.ok)
            {
                step.error = tp.error;
                res.steps.push_back(step);
                res.error = "工序 " + std::to_string(i + 1) + "（" + op.label() + "）："
                            + tp.error;
                return res;
            }

            GCodeOptions go;
            go.scope           = GCodeScope::MotionOnly;
            go.emitLineNumbers = false;  // numbering would collide between blocks
            go.emitComments    = true;

            GCodeWriter writer;
            body = writer.build(tp.annotated, op.tool, mp, go);

            for (const PathPoint& p : tp.annotated)
                res.preview.push_back(p);
        }

        g += body;
        g += "M09\n";
        g += "M05\n";

        step.ok = true;
        res.steps.push_back(step);
    }

    g += "\nM30\n";
    g += "%\n";

    for (char ch : g)
    {
        if (ch == '\n')
            ++res.lineCount;
    }

    res.ok = true;
    return res;
}

} // namespace cam