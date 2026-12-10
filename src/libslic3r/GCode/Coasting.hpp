#pragma once

#include <algorithm>
#include <cmath>
#include <optional>

#include "libslic3r/Polyline.hpp"
#include "libslic3r/libslic3r.h"

namespace Slic3r::Coasting {

struct Settings {
    double volume;
    double minimum_path_volume;
    double maximum_distance;
    double speed_percent;
    bool adaptive;
};

struct Parameters {
    double distance;
    double speed;
};

// Length and distance are in mm, volumetric flow in mm^3/s, and speed in mm/s.
inline std::optional<Parameters> plan_tail(double path_length, double mm3_per_mm, double print_speed,
                                           double reference_flow, const Settings &settings, double line_width = 0.)
{
    if (!std::isfinite(path_length) || !std::isfinite(mm3_per_mm) || !std::isfinite(print_speed) ||
        !std::isfinite(settings.volume) || !std::isfinite(settings.minimum_path_volume) ||
        !std::isfinite(settings.maximum_distance) || !std::isfinite(settings.speed_percent) ||
        !std::isfinite(line_width) || line_width < 0. ||
        path_length <= 0. || mm3_per_mm <= 0. || print_speed <= 0. ||
        settings.volume <= 0. || settings.minimum_path_volume < 0. ||
        settings.maximum_distance <= 0. || settings.speed_percent <= 0. ||
        path_length * mm3_per_mm < settings.minimum_path_volume)
        return std::nullopt;

    double volume = settings.volume;
    if (settings.adaptive && std::isfinite(reference_flow) && reference_flow > 0.)
        volume *= std::min(1., mm3_per_mm * print_speed / reference_flow);

    const double distance = std::min(settings.maximum_distance, volume / mm3_per_mm);
    // Leave at least one bead of commanded extrusion.
    if (distance <= 0. || distance >= path_length || path_length - distance < line_width)
        return std::nullopt;

    // Reuse the validated print speed limit at the end of the extrusion.
    return Parameters{distance, print_speed * std::min(1., settings.speed_percent * 0.01)};
}

inline constexpr char begin_marker[] = ";UNO_COASTING_BEGIN\n";
inline constexpr char end_marker[] = ";UNO_COASTING_END\n";

// Split into two contiguous paths without changing either endpoint of the original path.
inline bool split_path(const Polyline3 &path, double distance, Polyline3 &extruding, Polyline3 &coasting)
{
    if (path.points.size() < 2 || !std::isfinite(distance) || distance <= 0.)
        return false;
    const double tail = scale_(distance);
    const double length = path.length();
    if (tail <= SCALED_EPSILON || length - tail <= SCALED_EPSILON)
        return false;
    return path.split_at_length(length - tail, &extruding, &coasting) &&
           extruding.points.size() > 1 && coasting.points.size() > 1;
}

} // namespace Slic3r::Coasting
