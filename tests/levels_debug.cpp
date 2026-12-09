// Debug: how many Z levels does a corner pass get, and what are the op's params?

#include <cstdio>
#include <cmath>

#include "app/OperationItem.h"
#include "gcode/Program.h"
#include "model/Tool.h"

using namespace cam;

int main()
{
    std::printf("=== default drill/pocket/clean ===\n");

    for (auto t : {OperationType::Drill, OperationType::Pocket, OperationType::CornerClean})
    {
        const OperationItem it = makeDefaultOperation(t);
        std::printf("%-8s stockTopZ=%.2f finalZ=%.2f cutDepth=%.2f\n",
                    operationTypeName(t), it.stockTopZ, it.finalZ, it.cutDepth);
    }

    std::printf("\n=== what syncOperationsToModel would produce ===\n");

    OperationItem it = makeDefaultOperation(OperationType::CornerClean);
    it.stockTopZ = 16.0;
    it.finalZ    = 0.0;

    MachiningParams mp;
    mp.stockTopZ = it.stockTopZ;
    mp.finalZ    = it.finalZ;
    mp.cutDepth  = it.cutDepth;

    const std::vector<double> levels = planZLevels(mp);

    std::printf("stockTopZ=%.2f finalZ=%.2f cutDepth=%.2f -> %zu levels:",
                mp.stockTopZ, mp.finalZ, mp.cutDepth, levels.size());
    for (double z : levels)
        std::printf(" %.1f", z);
    std::printf("\n");

    return 0;
}