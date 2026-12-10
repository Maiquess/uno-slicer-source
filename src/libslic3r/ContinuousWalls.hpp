#pragma once

#include <algorithm>
#include <cmath>
#include <limits>
#include <optional>
#include <utility>

#include "ClipperUtils.hpp"
#include "ExPolygon.hpp"
#include "ExtrusionEntity.hpp"
#include "Point.hpp"
#include "Polygon.hpp"
#include "Polyline.hpp"

namespace Slic3r::ContinuousWalls {

inline std::optional<ExtrusionMultiPath> join(const ExtrusionLoop &first, const ExtrusionLoop &second,
    const ExPolygons &supported_centerlines)
{
    if (first.loop_role() != second.loop_role() || first.paths.size() != 1 || second.paths.size() != 1)
        return std::nullopt;
    const auto &a = first.paths.front();
    const auto &b = second.paths.front();
    if (a.role() != erPerimeter || b.role() != erPerimeter || a.z_contoured || b.z_contoured ||
        a.is_force_no_extrusion() || b.is_force_no_extrusion() || a.mm3_per_mm <= 0. || b.mm3_per_mm <= 0. ||
        a.width <= 0.f || std::abs(a.width - b.width) > .01f || std::abs(a.height - b.height) > .01f)
        return std::nullopt;

    const auto &aa = a.polyline.points;
    const auto &bb = b.polyline.points;
    if (aa.size() < 4 || bb.size() < 4 || aa.front() != aa.back() || bb.front() != bb.back() ||
        aa.size() > 20000 / bb.size() || aa.front().z() != bb.front().z())
        return std::nullopt;
    const auto planar = [](const Points3 &points) {
        return std::all_of(points.begin(), points.end(), [&](const auto &p) { return p.z() == points.front().z(); });
    };
    if (!planar(aa) || !planar(bb))
        return std::nullopt;

    Polygon first_ring = first.polygon();
    Polygon second_ring = second.polygon();
    first_ring.make_counter_clockwise();
    second_ring.make_counter_clockwise();
    if (first_ring.area() < second_ring.area())
        std::swap(first_ring, second_ring);
    const ExPolygons outer{ExPolygon(first_ring)}, inner{ExPolygon(second_ring)};
    if (!diff_ex(inner, outer).empty())
        return std::nullopt;
    const Polygons between = to_polygons(diff_ex(outer, inner));

    double best = std::numeric_limits<double>::max();
    Point start, finish;
    const double minimum = scale_(.45 * std::min(a.width, b.width));
    const double maximum = scale_(1.6 * std::max(a.width, b.width));
    for (size_t i = 0; i + 1 < aa.size(); ++i) {
        for (size_t j = 0; j + 1 < bb.size(); ++j) {
            const Point ap = aa[i].to_point(), bp = bb[j].to_point();
            const double distance = (ap - bp).cast<double>().norm();
            if (distance < minimum || distance > maximum || distance >= best)
                continue;
            const Polyline connector{ap, bp};
            if (!diff_pl(connector, between).empty() || !diff_pl(Polylines{connector}, supported_centerlines).empty())
                continue;
            best = distance;
            start = ap;
            finish = bp;
        }
    }
    if (best == std::numeric_limits<double>::max())
        return std::nullopt;

    ExtrusionLoop first_split = first;
    ExtrusionLoop second_split = second;
    if (!first_split.split_at_vertex(start) || !second_split.split_at_vertex(finish) ||
        first_split.first_point() != start || first_split.last_point() != start ||
        second_split.first_point() != finish)
        return std::nullopt;

    ExtrusionMultiPath result;
    first_split.clip_end(0., &result.paths);
    if (result.paths.empty())
        return std::nullopt;

    const double bridge_flow = .5 * std::min(a.mm3_per_mm, b.mm3_per_mm);
    ExtrusionPath connector(erPerimeter, bridge_flow, std::min(a.width, b.width), std::min(a.height, b.height));
    connector.polyline.append(result.paths.back().polyline.points.back());
    connector.polyline.append(second_split.first_point3());
    result.paths.push_back(std::move(connector));

    ExtrusionPaths continuation;
    second_split.clip_end(best * bridge_flow / b.mm3_per_mm, &continuation);
    if (continuation.empty())
        return std::nullopt;
    for (ExtrusionPath &path : continuation)
        result.paths.push_back(std::move(path));
    result.set_reverse();
    return result;
}

} // namespace Slic3r::ContinuousWalls
