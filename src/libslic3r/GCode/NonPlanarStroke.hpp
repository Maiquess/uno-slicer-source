#pragma once

#include <cmath>
#include <limits>
#include <optional>
#include <string>
#include <vector>

#include "MachineKinematics.hpp"
#include "libslic3r/BoundingBox.hpp"
#include "libslic3r/Extruder.hpp"
#include "libslic3r/GCodeWriter.hpp"
#include "libslic3r/NonPlanarSurface.hpp"
#include "libslic3r/Point.hpp"
#include "libslic3r/PrintConfig.hpp"
#include "libslic3r/libslic3r.h"

namespace Slic3r::NonPlanar {

// All coordinates and obstacles are expressed in the writer's logical Cartesian
// coordinates. The caller supplies the current print acceleration and the flow
// adjustment for the selected role.
inline std::optional<std::string> generate_top_stroke(GCodeWriter &writer,
    const std::vector<SurfaceSample> &samples, const TrajectoryLimits &limits,
    const HeadEnvelope &head, const BoundingBoxf3 &axes, const std::vector<BoundingBoxf3> &obstacles,
    const Vec3d &outgoing, double travel_z, unsigned int restore_acceleration, double flow_ratio)
{
    const auto *cartesian = dynamic_cast<const CartesianKinematics *>(&writer.kinematics());
    const auto flavor = writer.config.gcode_flavor.value;
    const auto *filament = writer.filament();
    const auto incoming = writer.get_position();
    const double conversion = filament == nullptr ? 0. : filament->e_per_mm3() * flow_ratio;
    const double restore_feed = writer.get_current_speed();
    constexpr double rounding = .002;
    const Vec3d margin = Vec3d::Constant(rounding);
    if (cartesian == nullptr || cartesian->has_axis_remap() ||
        (flavor != gcfKlipper && flavor != gcfMarlinFirmware && flavor != gcfMarlinLegacy) ||
        !writer.is_current_position_clear() || !incoming.allFinite() || writer.get_zhop() > EPSILON ||
        filament == nullptr || filament->retracted() > EPSILON || !std::isfinite(conversion) || conversion <= 0. ||
        !std::isfinite(flow_ratio) || flow_ratio <= 0. || !std::isfinite(restore_feed) || restore_feed <= 0. ||
        !std::isfinite(head.clearance) || head.clearance < 0. ||
        !std::isfinite(limits.max_acceleration) || limits.max_acceleration < 1. ||
        limits.max_acceleration > double(std::numeric_limits<unsigned int>::max()) || restore_acceleration == 0 ||
        !axes.defined || !axes.min.allFinite() || !axes.max.allFinite() ||
        ((axes.max - axes.min).array() <= 2. * rounding).any())
        return std::nullopt;

    const Vec3d probe = incoming - Vec3d(0., 0., .01);
    if (std::abs(writer.planned_travel_z(probe, true).second - probe.z()) > EPSILON)
        return std::nullopt;

    // Leave room for the rounding of both the head coordinates and the axis limits.
    auto guarded_head = head;
    guarded_head.clearance += rounding;
    const BoundingBoxf3 guarded_axes(axes.min + margin, axes.max - margin);
    const double diameter = filament->filament_diameter();
    const double flow = conversion * filament->filament_crossection();
    if (!std::isfinite(diameter) || diameter <= 0. || !std::isfinite(flow) || flow <= 0.)
        return std::nullopt;
    auto guarded_limits = limits;
    guarded_limits.max_volumetric_speed /= flow;
    auto simulation = simulate_top_stroke(samples, guarded_limits, guarded_head, guarded_axes, obstacles,
                                          incoming, outgoing, travel_z);
    if (!simulation)
        return std::nullopt;

    constexpr double seconds_per_minute = 60.;
    for (const ExtrusionSegment &segment : simulation->extrusion)
        if (!std::isfinite(conversion * segment.material_mm3) ||
            !std::isfinite(segment.speed_mm_per_second * seconds_per_minute))
            return std::nullopt;

    std::string gcode;
    for (const Vec3d &point : simulation->entry)
        gcode += writer.travel_to_xyz(point, {}, true);
    gcode += writer.set_print_acceleration(static_cast<unsigned int>(limits.max_acceleration));
    for (const ExtrusionSegment &segment : simulation->extrusion) {
        writer.set_speed(gcode, segment.speed_mm_per_second * seconds_per_minute);
        writer.extrude_to_xyz(gcode, segment.to, conversion * segment.material_mm3);
    }
    gcode += writer.set_print_acceleration(restore_acceleration);
    for (const Vec3d &point : simulation->exit)
        gcode += writer.travel_to_xyz(point, {}, true);
    writer.set_speed(gcode, restore_feed);
    return gcode;
}

} // namespace Slic3r::NonPlanar
