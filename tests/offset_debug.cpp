// Debug: dump the actual vertices of each concentric offset for a 100x60 rectangle.

#include <cstdio>
#include <cmath>

#include "model/Tool.h"
#include "toolpath/ContourToolpath.h"

using namespace cam;

int main()
{
    const Contour rect{Point2{0, 0}, Point2{100, 0}, Point2{100, 60}, Point2{0, 60}};

    const double wall = 3.0;
    const double step = 4.2;

    std::printf("base rectangle: %.1f x %.1f\n\n", 100.0, 60.0);

    for (int i = 0; i < 8; ++i)
    {
        const double d = -(wall + i * step);
        const Contour c = ContourToolpath::offsetContour(rect, d);

        if (c.empty())
        {
            std::printf("loop %d: empty (offset %.2f)\n", i, d);
            break;
        }

        double minX = c.front().x, maxX = c.front().x;
        double minY = c.front().y, maxY = c.front().y;
        for (const Point2& p : c)
        {
            minX = std::min(minX, p.x); maxX = std::max(maxX, p.x);
            minY = std::min(minY, p.y); maxY = std::max(maxY, p.y);
        }

        std::printf("loop %d: offset %.2f, %zu points, bbox %.2f x %.2f\n",
                    i, d, c.size(), maxX - minX, maxY - minY);

        // Print the first few vertices to see whether they are on the axis.
        std::printf("        vertices: ");
        for (std::size_t k = 0; k < c.size() && k < 8; ++k)
            std::printf("(%.3f,%.3f) ", c[k].x, c[k].y);
        std::printf("\n");
    }

    return 0;
}