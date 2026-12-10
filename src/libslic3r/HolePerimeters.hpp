#pragma once

#include <utility>

#include "ClipperUtils.hpp"
#include "ExPolygon.hpp"
#include "Point.hpp"
#include "Polygon.hpp"

namespace Slic3r::HolePerimeters {

// 'fill' starts at the innermost existing wall centerline. On each pass the
// new centerline must fit in the fill with a full bead and continuous support.
inline Polygons reinforce(ExPolygons &fill, const ExPolygons *support, int extra,
    coord_t spacing, coord_t width)
{
    Polygons walls;
    if (extra <= 0 || spacing <= 0 || width <= 0)
        return walls;
    for (int pass = 0; pass < extra; ++pass) {
        Polygons existing_holes;
        for (const ExPolygon &island : fill)
            for (const Polygon &hole : island.holes) {
                existing_holes.push_back(hole);
                existing_holes.back().reverse();
            }

        const size_t previous_count = walls.size();
        for (const Polygon &hole : existing_holes) {
            const ExPolygons expanded = offset_ex(ExPolygons{ExPolygon(hole)}, float(spacing));
            if (expanded.size() != 1 || !expanded.front().holes.empty())
                continue;
            const ExPolygons outside = offset_ex(expanded, .5f * float(width));
            const ExPolygons inside = offset_ex(expanded, -.5f * float(width));
            if (outside.empty() || inside.empty())
                continue;
            const ExPolygons reserved = diff_ex(outside, ExPolygons{ExPolygon(hole)});
            if (!diff_ex(reserved, fill).empty())
                continue;
            if (support && !diff_ex(diff_ex(outside, inside), *support).empty())
                continue;

            fill = diff_ex(fill, expanded);
            walls.push_back(expanded.front().contour);
        }
        if (walls.size() == previous_count)
            break;
    }
    return walls;
}

} // namespace Slic3r::HolePerimeters
