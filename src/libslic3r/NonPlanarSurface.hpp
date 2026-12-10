#pragma once

#include <algorithm>
#include <cmath>
#include <cstddef>
#include <optional>
#include <utility>
#include <vector>

#include "BoundingBox.hpp"
#include "NonPlanarTrajectory.hpp"
#include "Point.hpp"
#include "SLA/IndexedMesh.hpp"
#include "TriangleMesh.hpp"
#include "libslic3r.h"

namespace Slic3r::NonPlanar {

// The substrate query must describe the material actually printed under the nozzle.
// An unavailable measurement rejects the candidate instead of guessing a thickness.
template<class Substrate>
std::optional<std::vector<SurfaceSample>> project_top_stroke(const std::vector<Vec2d> &stroke,
    const sla::IndexedMesh &top_mesh, const TrajectoryLimits &limits, Substrate &&substrate_height)
{
    const auto box = bounding_box(*top_mesh.get_triangle_mesh());
    if (stroke.size() < 2 || !box.defined || !box.max.allFinite() ||
        !std::isfinite(limits.max_sample_spacing) || limits.max_sample_spacing <= 0. ||
        !std::isfinite(limits.max_slope) || limits.max_slope <= 0.)
        return std::nullopt;

    const double probe_z = box.max.z() + 1.;
    const auto sample = [&](const Vec2d &xy) -> std::optional<SurfaceSample> {
        if (!xy.allFinite())
            return std::nullopt;
        const auto hit = top_mesh.query_ray_hit(Vec3d(xy.x(), xy.y(), probe_z), -Vec3d::UnitZ());
        if (!hit.is_hit() || !hit.normal().allFinite() || hit.normal().z() <= 0. ||
            hit.normal().head<2>().norm() > limits.max_slope * hit.normal().z())
            return std::nullopt;
        const Vec3d target = hit.position();
        const auto substrate = substrate_height(xy, target.z());
        if (!substrate || !std::isfinite(*substrate))
            return std::nullopt;
        return SurfaceSample{target, *substrate};
    };

    auto first = sample(stroke.front());
    if (!first)
        return std::nullopt;
    std::vector<SurfaceSample> samples{*first};
    for (std::size_t i = 1; i < stroke.size(); ++i) {
        const Vec2d delta = stroke[i] - stroke[i - 1];
        const double length = delta.norm();
        if (!std::isfinite(length))
            return std::nullopt;
        if (length <= EPSILON)
            continue;
        const double subdivisions = std::ceil(length / limits.max_sample_spacing);
        constexpr std::size_t sample_limit = 200'000;
        if (subdivisions > double(sample_limit - samples.size()))
            return std::nullopt;
        const auto count = static_cast<std::size_t>(subdivisions);
        for (std::size_t j = 1; j <= count; ++j) {
            auto next = sample(stroke[i - 1] + (double(j) / double(count)) * delta);
            if (!next)
                return std::nullopt;
            samples.push_back(*next);
        }
    }
    if (samples.size() < 2)
        return std::nullopt;
    return samples;
}

struct SimulatedTopStroke {
    std::vector<Vec3d> entry;
    std::vector<ExtrusionSegment> extrusion;
    std::vector<Vec3d> exit;
};

// The exact incoming and outgoing positions matter: both moves can hit a wall
// when all the extrusion segments themselves pass the collision checks.
inline std::optional<SimulatedTopStroke> simulate_top_stroke(const std::vector<SurfaceSample> &samples,
    const TrajectoryLimits &limits, const HeadEnvelope &head, const BoundingBoxf3 &axes,
    const std::vector<BoundingBoxf3> &obstacles, const Vec3d &incoming, const Vec3d &outgoing, double travel_z)
{
    auto extrusion = plan_top_stroke(samples, limits, head, axes, obstacles);
    if (!extrusion || !incoming.allFinite() || !outgoing.allFinite() || !std::isfinite(travel_z) ||
        travel_z < std::max({incoming.z(), outgoing.z(), samples.front().position.z(), samples.back().position.z()}))
        return std::nullopt;

    const auto travel = [&](const Vec3d &start, const Vec3d &end) -> std::optional<std::vector<Vec3d>> {
        std::vector<Vec3d> moves;
        Vec3d at = start;
        for (const Vec3d &next : {Vec3d(start.x(), start.y(), travel_z), Vec3d(end.x(), end.y(), travel_z), end}) {
            if (check_segment(at, next, head, axes, obstacles) != Clearance::Clear)
                return std::nullopt;
            if ((next - at).squaredNorm() > EPSILON * EPSILON)
                moves.push_back(next);
            at = next;
        }
        return moves;
    };
    auto entry = travel(incoming, samples.front().position);
    auto exit = travel(samples.back().position, outgoing);
    if (!entry || !exit)
        return std::nullopt;
    return SimulatedTopStroke{std::move(*entry), std::move(*extrusion), std::move(*exit)};
}

} // namespace Slic3r::NonPlanar
