#include "app/OperationItem.h"

#include <cstdio>

namespace cam {

std::string OperationItem::summary() const
{
    char buf[160];

    const char* kind = operationTypeName(type);

    std::snprintf(buf, sizeof(buf), "%s  Ø%.2f  T%d", kind, diameter, toolNumber);
    return buf;
}

Operation OperationItem::toOperation() const
{
    Operation op;

    op.type                = type;
    op.tool.number         = toolNumber;
    op.tool.diameter       = diameter;
    op.spindleSpeed        = spindleSpeed;
    op.feedRate            = feedRate;
    op.plungeFeed          = plungeFeed;
    op.safeZ               = safeZ;
    op.stockTopZ           = stockTopZ;
    op.finalZ              = finalZ;
    op.cutDepth            = cutDepth;
    op.stepOverRatio       = stepOverPercent / 100.0;
    op.climbMilling        = climbMilling;
    op.useArcs             = useArcs;
    op.continuousPocket    = continuousPocket;
    op.avoidHoles          = avoidHoles;
    op.retractZ            = retractZ;
    op.throughOverTravel   = throughOverTravel;
    op.tiltA                = tiltA;
    op.tiltB                = tiltB;
    op.loops                = loops;

    return op;
}

OperationItem makeDefaultOperation(OperationType type)
{
    OperationItem item;
    item.type = type;

    // A new operation must cut something.
    //
    // stockTopZ defaults to 0 and finalZ used to default to 0 as well, so every freshly
    // added operation failed with "invalid Z range" until the user noticed the depth
    // field. Starting one cut depth below the stock top means a new row produces a valid
    // program immediately; the user then sets the real depth.
    item.stockTopZ = 0.0;
    item.finalZ    = -5.0;

    switch (type)
    {
    case OperationType::Drill:
        item.toolNumber      = 2;
        item.diameter        = 3.5;
        item.spindleSpeed    = 3000.0;
        item.feedRate        = 100.0;
        item.plungeFeed      = 100.0;
        item.retractZ        = 2.0;
        item.throughOverTravel = 2.0;
        break;

    case OperationType::Pocket:
        item.toolNumber      = 1;
        item.diameter        = 6.0;
        item.spindleSpeed    = 6000.0;
        item.feedRate        = 500.0;
        item.plungeFeed      = 200.0;
        item.continuousPocket = true;
        item.avoidHoles      = false;
        break;

    case OperationType::CornerClean:
        item.toolNumber      = 3;
        item.diameter        = 2.0;
        item.spindleSpeed    = 9000.0;
        item.feedRate        = 150.0;
        item.plungeFeed      = 60.0;
        item.stepOverPercent = 50.0;
        break;

    case OperationType::Contour:
        item.toolNumber      = 1;
        item.diameter        = 6.0;
        item.spindleSpeed    = 6000.0;
        item.feedRate        = 500.0;
        item.plungeFeed      = 200.0;
        break;
    }

    return item;
}

} // namespace cam
