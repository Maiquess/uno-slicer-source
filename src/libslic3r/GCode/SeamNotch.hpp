#pragma once

#include <algorithm>
#include <array>
#include <cmath>
#include <utility>

#include "../ExtrusionEntity.hpp"
#include "../Geometry/Circle.hpp"
#include "../Point.hpp"
#include "../Polyline.hpp"

namespace Slic3r::SeamNotch {

// The caller has already placed the seam at the start/end of the closed loop.
inline bool recess_round_loop(ExtrusionLoop &loop, bool hole, double depth, double half_length)
{
    if (!std::isfinite(depth) || !std::isfinite(half_length) || depth <= 0. || half_length <= 0. || loop.paths.empty())
        return false;
    Vec2ds points;
    double width = depth * 4.;
    for (const ExtrusionPath &path : loop.paths) {
        if (path.role() != erExternalPerimeter || path.z_contoured || path.polyline.points.size() < 2 || path.width <= 0.)
            return false;
        width = std::min(width, double(path.width));
        for (const Point3 &p : path.polyline.points) {
            const Vec2d point(unscale<double>(p.x()), unscale<double>(p.y()));
            if (points.empty() || (point - points.back()).squaredNorm() > 1e-12)
                points.push_back(point);
        }
    }
    if (points.size() < 13 || (points.front() - points.back()).squaredNorm() > 1e-12)
        return false;
    points.pop_back();

    const Vec2d center = Geometry::circle_center_taubin_newton(points);
    if (!center.allFinite())
        return false;
    double radius = 0.;
    for (const Vec2d &point : points)
        radius += (point - center).norm();
    radius /= double(points.size());
    const double tolerance = std::min(.15, radius * .02);
    if (radius <= width || std::any_of(points.begin(), points.end(), [&](const Vec2d &point) {
        return std::abs((point - center).norm() - radius) > tolerance;
    }))
        return false;

    double length = 0.;
    for (const auto &path : loop.paths)
        length += unscale<double>(path.polyline.length());
    if (length <= 4. * half_length)
        return false;

    const double notch = std::min(depth, width * .25) * (hole ? 1. : -1.);
    const double pi = std::acos(-1.);
    const std::array<double, 4> samples{half_length * .5, half_length, length - half_length, length - half_length * .5};
    const auto shifted = [&](const Vec3d &position, double travelled) {
        const double distance = std::max(0., std::min(travelled, length - travelled));
        Vec3d target = position;
        if (distance < half_length) {
            const Vec2d xy = position.head<2>() * SCALING_FACTOR;
            const Vec2d radial = xy - center;
            if (radial.squaredNorm() > 1e-12)
                target.head<2>() += radial.normalized() * scale_(notch * .5 * (1. + std::cos(pi * distance / half_length)));
        }
        return Point3(coord_t(std::llround(target.x())), coord_t(std::llround(target.y())), coord_t(std::llround(target.z())));
    };

    double travelled = 0.;
    for (ExtrusionPath &path : loop.paths) {
        const auto &vertices = path.polyline.points;
        Polyline3 updated;
        updated.append(shifted(vertices.front().cast<double>(), travelled));
        for (size_t i = 1; i < vertices.size(); ++i) {
            const Vec3d a = vertices[i - 1].cast<double>();
            const Vec3d b = vertices[i].cast<double>();
            const double segment = unscale<double>((b - a).norm());
            if (segment <= 0.)
                continue;
            for (const double sample : samples)
                if (sample > travelled + 1e-6 && sample < travelled + segment - 1e-6)
                    updated.append(shifted(a + (b - a) * ((sample - travelled) / segment), sample));
            travelled += segment;
            updated.append(shifted(b, travelled));
        }
        path.polyline = std::move(updated);
    }
    return true;
}

} // namespace Slic3r::SeamNotch
