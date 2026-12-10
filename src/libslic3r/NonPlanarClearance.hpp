
#pragma once

#include <algorithm>
#include <cmath>
#include <optional>
#include <vector>

#include "BoundingBox.hpp"
#include "Point.hpp"

namespace Slic3r::NonPlanar {

struct HeadEnvelope {
    double tip_radius;
    double body_radius;
    double tip_length;
    double body_height;
    double clearance;
};

struct SweptHead {
    BoundingBoxf3 tip;
    BoundingBoxf3 body;
};

// Conservative bounds over the whole linear segment. The intended bead is excluded below
// the nozzle tip. The caller must test both boxes against machine and printed geometry.
inline std::optional<SweptHead> swept_head(const Vec3d &from, const Vec3d &to, const HeadEnvelope &head)
{
    if (!from.allFinite() || !to.allFinite() ||
        !std::isfinite(head.tip_radius) || !std::isfinite(head.body_radius) ||
        !std::isfinite(head.tip_length) || !std::isfinite(head.body_height) ||
        !std::isfinite(head.clearance) || head.tip_radius <= 0. ||
        head.body_radius < head.tip_radius || head.tip_length <= 0. ||
        head.body_height <= 0. || head.clearance < 0.)
        return std::nullopt;

    const double tip_radius = head.tip_radius + head.clearance;
    const double body_radius = head.body_radius + head.clearance;
    const Vec3d lower = from.cwiseMin(to);
    const Vec3d upper = from.cwiseMax(to);
    const double body_bottom = std::max(0., head.tip_length - head.clearance);
    const Vec3d tip_min = lower - Vec3d(tip_radius, tip_radius, 0.);
    const Vec3d tip_max = upper + Vec3d(tip_radius, tip_radius, head.tip_length + head.clearance);
    const Vec3d body_min = lower + Vec3d(-body_radius, -body_radius, body_bottom);
    const Vec3d body_max = upper + Vec3d(body_radius, body_radius, head.tip_length + head.body_height + head.clearance);
    if (!tip_min.allFinite() || !tip_max.allFinite() || !body_min.allFinite() || !body_max.allFinite())
        return std::nullopt;
    return SweptHead{BoundingBoxf3(tip_min, tip_max), BoundingBoxf3(body_min, body_max)};
}

inline bool overlaps(const BoundingBoxf3 &a, const BoundingBoxf3 &b)
{
    return a.defined && b.defined &&
           (a.min.array() <= b.max.array()).all() && (b.min.array() <= a.max.array()).all();
}

enum class Clearance {
    Clear,
    UnknownGeometry,
    AxisLimit,
    Obstacle,
};

// The axis bounds constrain the nozzle reference point. Obstacles describe the
// previously printed material and fixed parts of the machine in the same coordinates.
inline Clearance check_segment(const Vec3d &from, const Vec3d &to, const HeadEnvelope &head,
    const BoundingBoxf3 &axis_bounds, const std::vector<BoundingBoxf3> &obstacles)
{
    const auto swept = swept_head(from, to, head);
    const auto valid_box = [](const BoundingBoxf3 &box) {
        return box.defined && box.min.allFinite() && box.max.allFinite() &&
            (box.min.array() <= box.max.array()).all();
    };
    if (!swept || !valid_box(axis_bounds))
        return Clearance::UnknownGeometry;
    if ((from.cwiseMin(to).array() < axis_bounds.min.array()).any() ||
        (from.cwiseMax(to).array() > axis_bounds.max.array()).any())
        return Clearance::AxisLimit;
    for (const BoundingBoxf3 &obstacle : obstacles) {
        if (!valid_box(obstacle))
            return Clearance::UnknownGeometry;
        if (overlaps(swept->tip, obstacle) || overlaps(swept->body, obstacle))
            return Clearance::Obstacle;
    }
    return Clearance::Clear;
}

} // namespace Slic3r::NonPlanar
