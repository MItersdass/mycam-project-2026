#include "gcode/GCodeWriter.h"

#include <cmath>
#include <cstdio>
#include <sstream>

namespace cam {

namespace {

// 判断两点是否为同一个 XY 位置（容差 1e-6 mm）
bool sameXY(const Point3& a, const Point3& b)
{
    return std::fabs(a.x - b.x) < 1e-6 && std::fabs(a.y - b.y) < 1e-6;
}

// 判断两点是否为同一个 XYZ 位置
bool sameXYZ(const Point3& a, const Point3& b)
{
    return sameXY(a, b) && std::fabs(a.z - b.z) < 1e-6;
}

} // namespace

// ---------------------------------------------------------------------------
// 坐标格式化：保留 3 位小数，去掉多余的 0
// ---------------------------------------------------------------------------
std::string GCodeWriter::coord(double v)
{
    char buf[32];
    std::snprintf(buf, sizeof(buf), "%.3f", v);

    std::string s(buf);

    // 去掉尾随的 0，至少保留 1 位小数
    if (s.find('.') != std::string::npos)
    {
        while (!s.empty() && s.back() == '0')
            s.pop_back();
        if (!s.empty() && s.back() == '.')
            s.push_back('0');
    }

    // 避免输出 "-0.0"
    if (s == "-0.0")
        s = "0.0";

    return s;
}

void GCodeWriter::appendBlock(std::string& out, int& lineNo, const GCodeOptions& opts,
                       const std::string& block) const
{
    if (opts.emitLineNumbers)
    {
        char prefix[16];
        std::snprintf(prefix, sizeof(prefix), "N%d ", lineNo);
        out += prefix;
        lineNo += opts.lineNumberStep;
    }
    out += block;
    out += '\n';
}

// ---------------------------------------------------------------------------
// 主生成流程
// ---------------------------------------------------------------------------
// ---------------------------------------------------------------------------
// Motion-only body for multi-operation programs
// ---------------------------------------------------------------------------
std::string GCodeWriter::buildMotionOnly(const AnnotatedToolpath& path,
                                         const MachiningParams&   params,
                                         const GCodeOptions&      options) const
{
    std::string out;
    int lineNo = 10;

    // Feed rates are re-stated on EVERY move rather than relying on a modal F from
    // an earlier operation: after a tool change the previous feed is still active,
    // and a pocket cut at the drill's 100 mm/min is a crash waiting to happen.
    Point3 prev{0.0, 0.0, params.safeZ};

    for (std::size_t i = 0; i < path.size(); ++i)
    {
        const PathPoint& pp = path[i];
        const Point3&    p  = pp.pos;

        if (sameXYZ(prev, p))
            continue;

        const bool sameXYPos = sameXY(prev, p);
        const bool changedZ  = std::fabs(p.z - prev.z) > 1e-6;
        const bool changedXY = !sameXYPos;

        switch (pp.motion)
        {
        case Motion::Rapid:
            if (sameXYPos)
            {
                appendBlock(out, lineNo, options, "G00 Z" + coord(p.z));
            }
            else
            {
                std::ostringstream os;
                os << "G00 X" << coord(p.x) << " Y" << coord(p.y);
                if (changedZ)
                    os << " Z" << coord(p.z);
                appendBlock(out, lineNo, options, os.str());
            }
            break;

        case Motion::Plunge:
        {
            std::ostringstream os;
            os << "G01 Z" << coord(p.z) << " F" << coord(params.plungeFeed);
            if (changedXY)
                os << " X" << coord(p.x) << " Y" << coord(p.y);
            appendBlock(out, lineNo, options, os.str());
            break;
        }

        case Motion::Cut:
        default:
            if (pp.isArc && changedXY)
            {
                const double arcI = pp.arc.center.x - prev.x;
                const double arcJ = pp.arc.center.y - prev.y;

                std::ostringstream os;
                os << (pp.arc.clockwise ? "G02" : "G03")
                   << " X" << coord(p.x) << " Y" << coord(p.y);
                if (changedZ)
                    os << " Z" << coord(p.z);
                os << " I" << coord(arcI) << " J" << coord(arcJ)
                   << " F" << coord(params.feedRate);
                appendBlock(out, lineNo, options, os.str());
                break;
            }

            std::ostringstream os;
            os << "G01 X" << coord(p.x) << " Y" << coord(p.y);
            if (changedZ)
                os << " Z" << coord(p.z);
            os << " F" << coord(params.feedRate);
            appendBlock(out, lineNo, options, os.str());
            break;
        }

        prev = p;
    }

    // Retract only: no M05, no G28, no M30 - the program wrapper owns those.
    appendBlock(out, lineNo, options, "G00 Z" + coord(params.safeZ));

    return out;
}

std::string GCodeWriter::build(const Toolpath&        path,
                               const Tool&            tool,
                               const MachiningParams& params,
                               const GCodeOptions&    options) const
{
    // Legacy entry point: treat every point as a cutting move and let the
    // geometry decide. Prefer the annotated overload.
    AnnotatedToolpath annotated;
    annotated.reserve(path.size());
    for (const Point3& p : path)
        annotated.push_back(PathPoint{p, Motion::Cut});

    return build(annotated, tool, params, options);
}

std::string GCodeWriter::build(const AnnotatedToolpath& path,
                               const Tool&              tool,
                               const MachiningParams&   params,
                               const GCodeOptions&      options) const
{
    std::string out;
    int lineNo = 10;

    // ---- MotionOnly: this operation inside a larger program ----
    //
    // A merged program writes the tool change, spindle start, work offset and
    // program delimiters once for the whole program. This branch emits the motion
    // and nothing else, so the merged text cannot contain a second T/M06 or a stray
    // O number - which is exactly what string-trimming a full program used to leave
    // behind.
    const bool motionOnly = (options.scope == GCodeScope::MotionOnly);

    if (motionOnly)
    {
        return buildMotionOnly(path, params, options);
    }

    // ---- 程序头 ----
    // 注意：O 号必须位于文件第一行且没有行号前缀，否则 Fanuc 不识别为程序号。
    {
        out += "O";
        out += std::to_string(options.programNumber);
        out += '\n';
    }

    if (options.emitComments)
    {
        appendBlock(out, lineNo, options, "(MyCAM - 2.5D CONTOUR MILLING)");
        appendBlock(out, lineNo, options, "(GENERATED BY MYCAM, VERIFY BEFORE CUTTING)");

        char buf[128];
        std::snprintf(buf, sizeof(buf), "(TOOL D%.2f MM / T%d)", tool.diameter, tool.number);
        appendBlock(out, lineNo, options, buf);

        std::snprintf(buf, sizeof(buf), "(Z FROM %.2f TO %.2f, STEP %.2f)",
                      params.stockTopZ, params.finalZ, params.cutDepth);
        appendBlock(out, lineNo, options, buf);
    }

    // ---- 初始化状态 ----
    {
        std::string init;
        if (options.useG21) init += "G21 ";   // 公制
        if (options.useG90) init += "G90 ";   // 绝对坐标
        if (options.useG54) init += "G54 ";   // 工件坐标系
        if (!init.empty())
            appendBlock(out, lineNo, options, init + "G17 G40 G49");   // XY 平面、取消刀补、取消长度补偿
    }

    // ---- 3+2 orientation ----
    //
    // Emitted right after the initial state and before any motion: the tilted work plane has
    // to be established while the tool is still at the clearance height, not in the middle of
    // a cut. The angles come from params; with both zero nothing is written and the program
    // is the same three-axis one it always was.
    const bool tilted = (params.tiltA != 0.0 || params.tiltB != 0.0);

    if (tilted && options.fiveAxis != FiveAxisPost::Off)
    {
        char b[256];

        if (options.fiveAxis == FiveAxisPost::Fanuc)
        {
            // G68.2 P1: the "tilted work plane" feature - the machine turns the axes and
            // the rest of the program is written in the tilted frame.
            //
            // I J K carry the Euler angles (A about X, B about Y, C about Z). G53.1 then
            // tells the control the tool axis is the Z of that frame, so the operation
            // stays ordinary XYZ from here on.
            std::snprintf(b, sizeof(b),
                          "G68.2 P1 Q0 I%.3f J%.3f K0.000",
                          params.tiltA, params.tiltB);
            appendBlock(out, lineNo, options, b);
            appendBlock(out, lineNo, options, "G53.1");
        }
        else
        {
            // Siemens: CYCLE800 with the table rotation.
            std::snprintf(b, sizeof(b),
                          "CYCLE800(0, \"TABLE\", 0, 57, 0, 0, 0, %.3f, %.3f, 0, 0, 0, 0, 0, 0, 1)",
                          params.tiltA, params.tiltB);
            appendBlock(out, lineNo, options, b);
        }
    }

    // ---- 主轴与换刀 ----
    // ---- 主轴与换刀 ----
    {
        std::ostringstream os;
        os << "T" << tool.number << " M06";
        appendBlock(out, lineNo, options, os.str());
    }
    {
        std::ostringstream os;
        os << "S" << static_cast<int>(params.spindleSpeed) << " M03";   // 正转
        appendBlock(out, lineNo, options, os.str());
    }
    if (options.useG43)
    {
        std::ostringstream os;
        os << "G43 H" << tool.number << " Z" << coord(params.safeZ);
        appendBlock(out, lineNo, options, os.str());
    }
    else
    {
        appendBlock(out, lineNo, options, "G00 Z" + coord(params.safeZ));
    }

    // ---- 轨迹输出 ----
    // Every point carries its motion type, so the G-code follows the toolpath
    // intent instead of guessing from the geometry:
    //   Rapid  -> G00 (with Z when it changes)
    //   Plunge -> G01 Z.. F<plungeFeed>
    //   Cut    -> G01 X.. Y.. F<feedRate>
    Point3 prev{0.0, 0.0, params.safeZ};

    for (std::size_t i = 0; i < path.size(); ++i)
    {
        const PathPoint& pp = path[i];
        const Point3&    p  = pp.pos;

        if (sameXYZ(prev, p))
            continue;

        const bool sameXYPos  = sameXY(prev, p);
        const bool changedZ   = std::fabs(p.z - prev.z) > 1e-6;
        const bool changedXY  = !sameXYPos;
        const bool rising     = p.z > prev.z + 1e-6;

        switch (pp.motion)
        {
        case Motion::Rapid:
        {
            if (sameXYPos)
            {
                // pure retract
                appendBlock(out, lineNo, options, "G00 Z" + coord(p.z));
            }
            else
            {
                // traverse: raise to a safe height first if the current Z is
                // below it, then move across in XY
                if (rising && !changedZ)
                {
                    appendBlock(out, lineNo, options, "G00 X" + coord(p.x)
                                                    + " Y" + coord(p.y));
                }
                else
                {
                    std::ostringstream os;
                    os << "G00 X" << coord(p.x) << " Y" << coord(p.y);
                    if (changedZ)
                        os << " Z" << coord(p.z);
                    appendBlock(out, lineNo, options, os.str());
                }
            }
            break;
        }

        case Motion::Plunge:
        {
            std::ostringstream os;
            os << "G01 Z" << coord(p.z) << " F" << coord(params.plungeFeed);
            if (changedXY)
                os << " X" << coord(p.x) << " Y" << coord(p.y);
            appendBlock(out, lineNo, options, os.str());
            break;
        }

        case Motion::Cut:
        default:
        {
            if (pp.isArc && changedXY)
            {
                // G02 (clockwise) / G03 (counter-clockwise) with the arc centre
                // given as an I/J offset FROM THE START POINT, which is what
                // Fanuc expects in absolute (G90) mode.
                const double arcI = pp.arc.center.x - prev.x;
                const double arcJ = pp.arc.center.y - prev.y;

                std::ostringstream os;
                os << (pp.arc.clockwise ? "G02" : "G03")
                   << " X" << coord(p.x) << " Y" << coord(p.y);
                if (changedZ)
                    os << " Z" << coord(p.z);
                os << " I" << coord(arcI) << " J" << coord(arcJ)
                   << " F" << coord(params.feedRate);
                appendBlock(out, lineNo, options, os.str());
                break;
            }

            std::ostringstream os;
            os << "G01 X" << coord(p.x) << " Y" << coord(p.y);
            if (changedZ)
                os << " Z" << coord(p.z);
            os << " F" << coord(params.feedRate);
            appendBlock(out, lineNo, options, os.str());
            break;
        }
        }

        prev = p;
    }

    // ---- 程序尾 ----
    // Cancel the tilted work plane before parking the machine. Leaving G68.2 active
    // across a program end leaves the next program running in a rotated frame - a classic
    // way to crash the second job on a machine.
    if (tilted && options.fiveAxis != FiveAxisPost::Off)
    {
        if (options.fiveAxis == FiveAxisPost::Fanuc)
            appendBlock(out, lineNo, options, "G69");
        else
            appendBlock(out, lineNo, options, "CYCLE800()");
    }

    appendBlock(out, lineNo, options, "M05");           // 主轴停止
    appendBlock(out, lineNo, options, "G91 G28 Z0");    // 回参考点（Z 向）
    appendBlock(out, lineNo, options, "G90");
    appendBlock(out, lineNo, options, "M30");           // 程序结束

    return out;
}

} // namespace cam
