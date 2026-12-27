#include "gcode/Program.h"

#include <algorithm>
#include <cmath>
#include <cstdio>

#include "gcode/GCodeWriter.h"
#include "toolpath/ContourToolpath.h"
#include "toolpath/CornerClean.h"
#include "toolpath/LeftoverCheck.h"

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
    case OperationType::CornerClean: return "清角";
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


    // ---- five-axis availability check ----
    //
    // An operation with a tilt needs a rotary axis to achieve it. A program that asks for a
    // 45 degree tilt and is sent to a machine that cannot tilt runs as if the tilt were not
    // there: the header still says 45 degrees, nothing turns, and the part comes out wrong
    // in a way no error message warns about. Refusing here is the only safe answer - a
    // program that cannot run is better than one that runs incorrectly.
    for (std::size_t i = 0; i < operations.size(); ++i)
    {
        const Operation& op = operations[i];

        if (!op.indexed())
            continue;

        if (options.fiveAxis == FiveAxisPost::Off)
        {
            char buf[256];
            std::snprintf(buf, sizeof(buf),
                          "工序 %d 要求倾斜 (A=%.1f B=%.1f)，但后处理为三轴模式",
                          static_cast<int>(i) + 1, op.tiltA, op.tiltB);
            res.error = buf;
            res.steps.push_back(ProgramResult::Step{static_cast<int>(i), op.label(), false, buf, false});
            return res;
        }

        // Which axis the angle actually needs.
        if (op.tiltA != 0.0 && !options.hasAxisA)
        {
            char buf[256];
            std::snprintf(buf, sizeof(buf),
                          "工序 %d 需要 A 轴转动 %.1f°，但机床上没有 A 轴",
                          static_cast<int>(i) + 1, op.tiltA);
            res.error = buf;
            res.steps.push_back(ProgramResult::Step{static_cast<int>(i), op.label(), false, buf, false});
            return res;
        }

        if (op.tiltB != 0.0 && !options.hasAxisB)
        {
            char buf[256];
            std::snprintf(buf, sizeof(buf),
                          "工序 %d 需要 B 轴转动 %.1f°，但机床上没有 B 轴",
                          static_cast<int>(i) + 1, op.tiltB);
            res.error = buf;
            res.steps.push_back(ProgramResult::Step{static_cast<int>(i), op.label(), false, buf, false});
            return res;
        }
    }

    std::string& g = res.code;

    g += "%\n";
    g += "O" + std::to_string(options.programNo) + " (MYCAM)\n";

    // List the operations in the header.
    //
    // Without this the only way to know what a file contains is to scroll to the end,
    // and "did the cleaning pass make it in?" became a question the user had to answer by
    // searching. The header answers it at a glance, and matches how a hand-written
    // program is normally laid out.
    {
        g += "(OPERATIONS: ";
        for (std::size_t k = 0; k < operations.size(); ++k)
        {
            if (k > 0)
                g += " -> ";
            g += operations[k].label();
        }
        g += ")\n";
    }

    // Line count of everything written so far - the "%", the program number and the
    // operation list - so the line numbers recorded for each move are absolute.
    res.lineCount = 0;
    for (char c : g)
        if (c == '\n')
            ++res.lineCount;

    int currentTool = -1;   // -1 = nothing in the spindle yet

    // Path of the most recent pocket operation, kept so a following CornerClean pass
    // knows what was already cut. Corner cleaning is defined as "remove what the last
    // pocket left behind", so it is meaningless without that path.
    AnnotatedToolpath lastPocketPath;

    for (std::size_t i = 0; i < operations.size(); ++i)
    {
        const Operation& op = operations[i];

        ProgramResult::Step step;
        step.index = static_cast<int>(i);
        step.label = op.label();

        // Where this operation's preview points start, so the body's moves can be mapped
        // back onto exactly those points.
        const std::size_t previewMark = res.preview.size();

        // ---- skip what has nothing to do ----
        //
        // A drilling operation on a model with no holes has no work to perform. Failing
        // the whole program over it meant the user could not mill a part just because
        // they had not drawn the holes yet - the drill row was still in the list from
        // last time.
        //
        // Skipped BEFORE the tool change: loading a drill and starting its spindle only
        // to do nothing is worse than not doing it at all, and on a machine it leaves the
        // wrong tool in the spindle for the next operation to discover.
        if (op.type == OperationType::Drill && holes.empty())
        {
            step.ok        = true;
            step.skipped   = true;
            step.skipReason = "模型中没有孔，跳过钻孔";
            res.steps.push_back(step);
            continue;
        }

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

        // ---- 3+2 orientation for this operation ----
        //
        // The tilt is per OPERATION: one program may cut a slanted feature at 30° and then
        // come back to vertical for the rest. It is set here, after the tool change and
        // before any motion, so the plane exists before the tool starts moving.
        if (op.indexed() && options.fiveAxis != FiveAxisPost::Off)
        {
            char b[256];

            if (options.fiveAxis == FiveAxisPost::Fanuc)
            {
                std::snprintf(b, sizeof(b),
                              "G68.2 P1 Q0 I%.3f J%.3f K0.000",
                              op.tiltA, op.tiltB);
                g += b;
                g += "\n";
                g += "G53.1\n";
            }
            else
            {
                std::snprintf(b, sizeof(b),
                              "CYCLE800(0, \"TABLE\", 0, 57, 0, 0, 0, %.3f, %.3f, 0, 0, 0, 0, 0, 0, 1)",
                              op.tiltA, op.tiltB);
                g += b;
                g += "\n";
            }
        }

        // ---- spindle start ----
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
            mp.tiltA            = op.tiltA;
            mp.tiltB            = op.tiltB;
            mp.useArcs          = op.useArcs;
            mp.continuousPocket = op.continuousPocket;

            ContourToolpath gen;

            // Set when the corner branch has already produced the body, so the shared
            // pocket/contour path below is skipped without skipping the epilogue.
            bool cornerDone = false;

            // ---- corner cleaning ----
            //
            // Needs the previous pocket pass to know what was left uncut. Without it
            // there is no leftover region to follow, and emitting a path anyway would
            // be guessing - so that is a hard error rather than a silently empty op.
            if (op.type == OperationType::CornerClean)
            {
                if (lastPocketPath.empty())
                {
                    step.error = "清角工序前没有挖腔工序，无法确定残料位置";
                    res.steps.push_back(step);
                    res.error = "工序 " + std::to_string(i + 1) + "（" + op.label() + "）："
                                + step.error;
                    return res;
                }

                // The leftover must be measured against the ROUGHING tool's target, not the small
                // tool's.
                //
                // findPocketLeftover() shrinks the target by the tool radius: a Ø2 cutter is
                // expected to reach within 1 mm of the wall, a Ø6 one only within 3 mm.
                // Measuring an Ø6 path against a Ø2 target reports the whole 2 mm band it can
                // never reach as "missed", and generateCornerClean() refuses missed regions
                // on principle - so the pass came out empty.
                //
                // The right question is "what did the big tool leave behind", which is what
                // the roughing tool's target answers.
                Tool roughTool = op.tool;
                if (i > 0)
                    roughTool = operations[i - 1].tool;

                const LeftoverReport leftover =
                    findPocketLeftover(lastPocketPath, contour, holeLoops, roughTool);

                CornerCleanParams cp;
                cp.stepOverRatio = op.stepOverRatio;
                cp.safeZ         = op.safeZ;

                const CornerCleanResult cr =
                    generateCornerClean(leftover, op.tool, mp, cp);

                if (!cr.ok)
                {
                    step.error = cr.error;
                    res.steps.push_back(step);
                    res.error = "工序 " + std::to_string(i + 1) + "（" + op.label() + "）："
                                + cr.error;
                    return res;
                }

                GCodeOptions go;
                go.scope           = GCodeScope::MotionOnly;
                go.emitLineNumbers = false;
                go.emitComments    = true;
                go.fiveAxis       = options.fiveAxis;

                GCodeWriter writer;
                body = writer.build(cr.path, op.tool, mp, go);

                for (const PathPoint& p : cr.path)
                    res.preview.push_back(p);

                // Fall through to the shared epilogue below.
                //
                // A `continue` here used to skip the epilogue's "M09 / M05" - worse, the
                // body itself is appended there too, so the corner operation appeared in
                // the file as a tool change and a spindle start followed immediately by
                // M30: valid G-code, no motion at all.
                cornerDone = true;
            }

            if (!cornerDone)
            {
                // The outline this operation machines: its own, when a process plan gave it
                // one, otherwise the part outline. A planned pocket carries its own boundary,
                // so three pockets in one program are three different shapes.
                const bool perOpOutline = !op.loops.empty();

                MultiToolpathResult tp;
                if (op.type == OperationType::Pocket)
                {
                    tp = op.avoidHoles
                             ? gen.generatePocketAvoiding(contour, holeLoops, op.tool, mp,
                                                          op.stepOverRatio)
                             : (perOpOutline
                                    ? gen.generatePocket(op.loops.front(), op.tool, mp,
                                                         op.stepOverRatio)
                                    : gen.generatePocket(contour, op.tool, mp,
                                                         op.stepOverRatio));
                }
                else
                {
                    tp = perOpOutline
                             ? gen.generateOuterAndHoles(op.loops.front(), holeLoops, op.tool, mp)
                             : gen.generateOuterAndHoles(contour, holeLoops, op.tool, mp);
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
                go.fiveAxis       = options.fiveAxis;

                GCodeWriter writer;
                body = writer.build(tp.annotated, op.tool, mp, go);

                for (const PathPoint& p : tp.annotated)
                    res.preview.push_back(p);

                // Remember what was cut so a following CornerClean pass has something to
                // measure against.
                if (op.type == OperationType::Pocket)
                    lastPocketPath = tp.annotated;
            }
        }

        // ---- append the operation body and map its moves to line numbers ----
        //
        // previewLine is filled here, at the moment the block layout is known: the line
        // each preview point becomes is the current line count plus its offset inside the
        // body. Reconstructing that later by matching coordinates would drift, because the
        // writer rounds every coordinate it prints.
        {
            const std::size_t firstPreview = previewMark;
            const std::size_t pointCount   = res.preview.size() - firstPreview;

            // Line index of the body's first line within g.
            const int bodyStartLine = res.lineCount;

            // Walk the body, and for each emitted move (a line starting with G0/G1/G2/G3)
            // assign the next preview point to it. Points beyond the body's move count
            // (a rapid the writer merged into an earlier line) get the last known line.
            std::vector<int> moveLines;
            moveLines.reserve(pointCount);

            int line = bodyStartLine;
            std::size_t pos = 0;

            while (pos < body.size())
            {
                const std::size_t nl = body.find('\n', pos);
                const std::string one = body.substr(pos, nl == std::string::npos
                                                             ? std::string::npos
                                                             : nl - pos);

                if (one.rfind("G0", 0) == 0 || one.rfind("G1", 0) == 0 ||
                    one.rfind("G2", 0) == 0 || one.rfind("G3", 0) == 0)
                {
                    moveLines.push_back(line);
                }

                if (nl == std::string::npos)
                    break;

                pos = nl + 1;
                ++line;
            }

            res.previewLine.resize(res.preview.size(), -1);

            for (std::size_t k = 0; k < pointCount; ++k)
            {
                if (k < moveLines.size())
                    res.previewLine[firstPreview + k] = moveLines[k];
                else if (!moveLines.empty())
                    res.previewLine[firstPreview + k] = moveLines.back();
            }

            res.lineCount = bodyStartLine;
            for (char c : body)
                if (c == '\n')
                    ++res.lineCount;
        }

        g += body;
        g += "M09\n";
        g += "M05\n";
        res.lineCount += 2;

        // The writer ends every body with a retract to the clearance plane. That move is in
        // the file, so it belongs in the preview too - otherwise a round-trip comparison
        // sees one extra point per operation at the end and reports a mismatch that is not
        // a defect.
        if (!body.empty() && !res.preview.empty() &&
            std::fabs(res.preview.back().pos.z - op.safeZ) > 1e-6)
        {
            PathPoint retract;
            retract.pos    = res.preview.back().pos;
            retract.pos.z  = op.safeZ;
            retract.motion = Motion::Rapid;

            res.preview.push_back(retract);
            res.previewLine.push_back(res.lineCount - 3);
        }

        step.ok = true;
        res.steps.push_back(step);
    }

    // Cancel any tilt the program left active. G68.2 / CYCLE800 survive M30 on some
    // controls, so the next program would run in a rotated frame - a classic way to
    // crash the second job on a machine.
    {
        bool anyTilt = false;
        for (const Operation& op : operations)
            if (op.indexed())
                anyTilt = true;

        if (anyTilt && options.fiveAxis != FiveAxisPost::Off)
        {
            if (options.fiveAxis == FiveAxisPost::Fanuc)
                g += "G69\n";
            else
                g += "CYCLE800()\n";
        }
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
