#pragma once

#include <algorithm>
#include <cmath>
#include <cstddef>
#include <optional>
#include <vector>

#include "Flow.hpp"
#include "NonPlanarClearance.hpp"
#include "Point.hpp"
#include "libslic3r.h"

namespace Slic3r::NonPlanar {

struct SurfaceSample {
    Vec3d position;
    double substrate_z;
};

struct TrajectoryLimits {
    double planar_z;
    double max_z_change;
    double max_slope;
    double max_sample_spacing;
    double min_layer_height;
    double max_layer_height;
    double line_spacing;
    double line_width;
    double max_xy_speed;
    double max_z_speed;
    double max_volumetric_speed;
    double max_acceleration;
};

struct ExtrusionSegment {
    Vec3d to;
    double material_mm3;
    double speed_mm_per_second;
    double acceleration_mm_per_second_squared;
};

// Samples describe a single top-surface stroke and its already printed substrate.
// Failure leaves the whole stroke available for conventional slicing.
inline std::optional<std::vector<ExtrusionSegment>> plan_top_stroke(
    const std::vector<SurfaceSample> &samples, const TrajectoryLimits &limits, const HeadEnvelope &head,
    const BoundingBoxf3 &axes, const std::vector<BoundingBoxf3> &obstacles)
{
    const auto positive = [](double n) { return std::isfinite(n) && n > 0.; };
    if (samples.size() < 2 || !std::isfinite(limits.planar_z) || !positive(limits.max_z_change) ||
        !positive(limits.max_slope) || !positive(limits.max_sample_spacing) ||
        !positive(limits.min_layer_height) || !positive(limits.max_layer_height) ||
        limits.max_layer_height < limits.min_layer_height || !positive(limits.line_spacing) ||
        !positive(limits.line_width) || limits.max_layer_height > limits.line_width ||
        !positive(limits.max_xy_speed) || !positive(limits.max_z_speed) ||
        !positive(limits.max_volumetric_speed) || !positive(limits.max_acceleration))
        return std::nullopt;

    const auto thickness = [](const SurfaceSample &sample) { return sample.position.z() - sample.substrate_z; };
    for (const SurfaceSample &sample : samples) {
        const double layer_height = thickness(sample);
        if (!sample.position.allFinite() || !std::isfinite(sample.substrate_z) ||
            std::abs(sample.position.z() - limits.planar_z) > limits.max_z_change ||
            layer_height < limits.min_layer_height || layer_height > limits.max_layer_height)
            return std::nullopt;
    }

    std::vector<ExtrusionSegment> segments;
    segments.reserve(samples.size() - 1);
    for (std::size_t i = 1; i < samples.size(); ++i) {
        const SurfaceSample &from = samples[i - 1];
        const SurfaceSample &to = samples[i];
        const Vec3d delta = to.position - from.position;
        const double xy = delta.head<2>().norm();
        const double dz = std::abs(delta.z());
        if (xy <= EPSILON || xy > limits.max_sample_spacing + EPSILON || dz > xy * limits.max_slope + EPSILON ||
            check_segment(from.position, to.position, head, axes, obstacles) != Clearance::Clear)
            return std::nullopt;

        // Keep the volume per unit of actual travel consistent with the measured layer thickness.
        const double height = (thickness(from) + thickness(to)) / 2.;
        const double bead_spacing = Flow::rounded_rectangle_extrusion_spacing(float(limits.line_width), float(height));
        const double section = height * std::min(bead_spacing, limits.line_spacing);
        const double length = delta.norm();
        double speed = std::min(limits.max_xy_speed * length / xy, limits.max_volumetric_speed / section);
        if (dz > EPSILON)
            speed = std::min(speed, limits.max_z_speed * length / dz);
        // A short segment must allow acceleration from rest and deceleration back to rest.
        speed = std::min(speed, std::sqrt(limits.max_acceleration * length));
        const double volume = section * length;
        if (!positive(speed) || !positive(volume))
            return std::nullopt;
        segments.push_back({to.position, volume, speed, limits.max_acceleration});
    }
    return segments;
}

} // namespace Slic3r::NonPlanar
