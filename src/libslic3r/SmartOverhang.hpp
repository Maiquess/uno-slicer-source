#pragma once

#include <algorithm>
#include <cmath>
#include <exception>
#include <optional>
#include <utility>
#include <vector>

#include "BoundingBox.hpp"
#include "MeshBoolean.hpp"
#include "Point.hpp"
#include "SLA/IndexedMesh.hpp"
#include "TriangleMesh.hpp"

namespace Slic3r::SmartOverhang {

enum class ChamferMethod { Add, Remove, Either };

struct Chamfer {
    indexed_triangle_set mesh;
    double volume;
    indexed_triangle_set changed_shape;
    bool removes_material;
};

// A flat rectangular ledge with one attached side is an unambiguous first case. Reject
// partial faces, holes in the selection and ambiguous attachment rather than guessing.
inline std::optional<Chamfer> rectangular_chamfer(const indexed_triangle_set &mesh,
    const indexed_triangle_set &selected, double angle_radians, double maximum_drop, double minimum_area,
    bool remove, const indexed_triangle_set *protected_faces)
{
    if (mesh.indices.empty() || selected.indices.empty() || !std::isfinite(angle_radians) ||
        !std::isfinite(maximum_drop) || !std::isfinite(minimum_area) || minimum_area < 0. ||
        maximum_drop <= 0. || angle_radians <= 0. || angle_radians >= std::acos(0.))
        return std::nullopt;

    BoundingBoxf3 patch;
    double area = 0.;
    for (const auto &face : selected.indices) {
        const Vec3d a = selected.vertices[face[0]].cast<double>();
        const Vec3d b = selected.vertices[face[1]].cast<double>();
        const Vec3d c = selected.vertices[face[2]].cast<double>();
        const Vec3d normal = (b - a).cross(c - a);
        if (!normal.allFinite() || normal.z() >= 0. || std::hypot(normal.x(), normal.y()) > -normal.z() * 1e-4)
            return std::nullopt;
        patch.merge(a);
        patch.merge(b);
        patch.merge(c);
        area -= normal.z() * .5;
    }
    constexpr double overlap = .02;
    const Vec3d size = patch.size();
    const double rectangular_area = size.x() * size.y();
    if (area < minimum_area || size.z() > 1e-4 || size.x() < .2 || size.y() < .2 ||
        std::abs(area - rectangular_area) > rectangular_area * 1e-4)
        return std::nullopt;

    const BoundingBoxf3 bounds = bounding_box(mesh);
    if (!bounds.defined || !bounds.min.allFinite() || !bounds.max.allFinite())
        return std::nullopt;
    const sla::IndexedMesh raycaster(mesh);
    const double z = patch.min.z();
    std::optional<indexed_triangle_set> wedge;
    double expected_removed_volume = 0.;
    for (int across : {0, 1}) {
        const int along = 1 - across;
        const double span = size[across];
        const double drop = (span + overlap) * std::tan(angle_radians) - overlap;
        const double min_z = z - (remove ? overlap : drop);
        const double max_z = z + (remove ? drop : overlap);
        if (drop <= overlap || drop > maximum_drop || min_z < bounds.min.z() || max_z > bounds.max.z())
            continue;

        for (double sign : {-1., 1.}) {
            const double anchor = sign > 0. ? patch.min[across] : patch.max[across];
            const double tip = anchor + sign * span;
            if (anchor - sign * overlap < bounds.min[across] || anchor - sign * overlap > bounds.max[across])
                continue;

            const auto point = [across, along](double u, double v, double height) {
                Vec3d position;
                position[across] = u;
                position[along] = v;
                position.z() = height;
                return position;
            };
            const auto inside = [&](double u, double v, double height) {
                return raycaster.query_ray_hit(point(u, v, height), Vec3d::UnitZ()).is_inside();
            };
            const double sample_z = z - drop * .5;
            bool attached = true;
            for (double fraction : {.2, .8}) {
                const double v = patch.min[along] + size[along] * fraction;
                attached &= inside(anchor - sign * overlap, v, sample_z) &&
                    !inside(tip - sign * overlap, v, sample_z);
                if (remove)
                    attached &= inside(tip - sign * overlap, v, max_z + overlap);
            }
            if (!attached)
                continue;

            // Keep the body of the wedge clear of original surfaces. Only the thin
            // attachment strips at the wall and at the underside may intersect.
            const Vec3d interior_min = point(std::min(anchor + sign * overlap, tip - sign * overlap),
                                              patch.min[along] + overlap, remove ? z + overlap : min_z);
            const Vec3d interior_max = point(std::max(anchor + sign * overlap, tip - sign * overlap),
                                              patch.max[along] - overlap, remove ? max_z : z - overlap);
            const bool obstructed = std::any_of(mesh.indices.begin(), mesh.indices.end(), [&](const auto &face) {
                BoundingBoxf3 face_box;
                for (int corner : {0, 1, 2})
                    face_box.merge(mesh.vertices[face[corner]].template cast<double>());
                return (face_box.max.array() > interior_min.array()).all() &&
                       (face_box.min.array() < interior_max.array()).all();
            });
            if (obstructed)
                continue;
            if (wedge)
                return std::nullopt;

            indexed_triangle_set solid;
            for (double v : {patch.min[along], patch.max[along]}) {
                solid.vertices.push_back(point(remove ? anchor : anchor - sign * overlap, v, min_z).cast<float>());
                solid.vertices.push_back(point(remove ? tip + sign * overlap : tip, v, max_z).cast<float>());
                solid.vertices.push_back(point(remove ? tip + sign * overlap : anchor - sign * overlap,
                                               v, remove ? min_z : max_z).cast<float>());
            }
            solid.indices = {{0, 1, 2}, {3, 5, 4}, {1, 0, 3}, {1, 3, 4},
                             {2, 1, 4}, {2, 4, 5}, {0, 2, 5}, {0, 5, 3}};
            if (its_volume(solid) < 0.)
                its_flip_triangles(solid);
            if (protected_faces != nullptr) {
                const auto changed_area = bounding_box(solid);
                if (std::any_of(protected_faces->indices.begin(), protected_faces->indices.end(), [&](const auto &face) {
                    BoundingBoxf3 face_bounds;
                    for (int corner : {0, 1, 2})
                        face_bounds.merge(protected_faces->vertices[face[corner]].template cast<double>());
                    return (face_bounds.max.array() >= changed_area.min.array()).all() &&
                           (face_bounds.min.array() <= changed_area.max.array()).all();
                }))
                    continue;
            }
            if (remove) {
                // The ideal cut is a triangle above the old underside, clipped at the exterior face.
                const double slope = (drop + overlap) / (span + overlap);
                const double cut_span = span - overlap / slope;
                if (cut_span <= 0.)
                    continue;
                expected_removed_volume = cut_span * cut_span * slope * size[along] / 2.;
            }
            wedge = std::move(solid);
        }
    }
    if (!wedge)
        return std::nullopt;

    try {
        const auto original = MeshBoolean::cgal::triangle_mesh_to_cgal(mesh);
        if (!original || !MeshBoolean::cgal::does_bound_a_volume(*original) || MeshBoolean::cgal::does_self_intersect(*original))
            return std::nullopt;
        indexed_triangle_set result = mesh;
        if (remove)
            MeshBoolean::cgal::minus(result, *wedge);
        else
            MeshBoolean::cgal::plus(result, *wedge);
        const auto check = MeshBoolean::cgal::triangle_mesh_to_cgal(result);
        const double delta = double(its_volume(result)) - its_volume(mesh);
        const double volume = remove ? -delta : delta;
        if (!check || !MeshBoolean::cgal::does_bound_a_volume(*check) ||
            MeshBoolean::cgal::does_self_intersect(*check) || its_num_open_edges(result) != 0 || !(volume > 0.))
            return std::nullopt;
        if (remove && (its_number_of_patches(result) != its_number_of_patches(mesh) ||
            std::abs(volume - expected_removed_volume) > std::max(.01, .015 * expected_removed_volume)))
            return std::nullopt;
        const BoundingBoxf3 corrected_bounds = bounding_box(result);
        if ((corrected_bounds.min - bounds.min).cwiseAbs().maxCoeff() > 1e-4 ||
            (corrected_bounds.max - bounds.max).cwiseAbs().maxCoeff() > 1e-4)
            return std::nullopt;
        return Chamfer{std::move(result), volume, std::move(*wedge), remove};
    } catch (const std::exception &) {
        return std::nullopt;
    }
}

inline std::optional<Chamfer> plan_rectangular_chamfer(const indexed_triangle_set &mesh,
    const indexed_triangle_set &selected, double angle, double depth, double minimum_area = 0.,
    ChamferMethod method = ChamferMethod::Add, const indexed_triangle_set *protected_faces = nullptr)
{
    if (method != ChamferMethod::Remove)
        if (auto added = rectangular_chamfer(mesh, selected, angle, depth, minimum_area, false, protected_faces))
            return added;
    if (method == ChamferMethod::Add)
        return std::nullopt;
    return rectangular_chamfer(mesh, selected, angle, depth, minimum_area, true, protected_faces);
}

struct DetectedChamfer {
    indexed_triangle_set underside;
    Chamfer chamfer;
};

inline std::optional<DetectedChamfer> detect_rectangular_chamfer(
    const indexed_triangle_set &mesh, double angle, double maximum_drop, double minimum_area,
    ChamferMethod method = ChamferMethod::Add, const indexed_triangle_set *protected_faces = nullptr)
{
    if (mesh.indices.empty() || mesh.vertices.empty())
        return std::nullopt;

    const auto bounds = bounding_box(mesh);
    const auto neighbors = its_face_neighbors(mesh);
    std::vector<unsigned char> is_underside(mesh.indices.size());
    for (size_t i = 0; i < mesh.indices.size(); ++i) {
        const auto &face = mesh.indices[i];
        const Vec3d a = mesh.vertices[face[0]].cast<double>();
        const Vec3d b = mesh.vertices[face[1]].cast<double>();
        const Vec3d c = mesh.vertices[face[2]].cast<double>();
        const Vec3d normal = (b - a).cross(c - a);
        is_underside[i] = a.z() > bounds.min.z() + EPSILON && normal.z() < 0. &&
                         std::hypot(normal.x(), normal.y()) <= -normal.z() * 1e-4;
    }

    struct Patch {
        indexed_triangle_set mesh;
        double area = 0.;
    };
    std::vector<Patch> patches;
    for (size_t start = 0; start < is_underside.size(); ++start) {
        if (!is_underside[start])
            continue;
        Patch patch;
        std::vector<size_t> stack{start};
        is_underside[start] = false;
        while (!stack.empty()) {
            const size_t face_idx = stack.back();
            stack.pop_back();
            const auto &face = mesh.indices[face_idx];
            const Vec3f a = mesh.vertices[face[0]], b = mesh.vertices[face[1]], c = mesh.vertices[face[2]];
            patch.area -= double((b - a).cross(c - a).z()) * .5;
            const auto base = int(patch.mesh.vertices.size());
            patch.mesh.vertices.insert(patch.mesh.vertices.end(), {a, b, c});
            patch.mesh.indices.emplace_back(base, base + 1, base + 2);
            for (int adjacent : neighbors[face_idx])
                if (adjacent >= 0 && is_underside[adjacent]) {
                    is_underside[adjacent] = false;
                    stack.push_back(size_t(adjacent));
                }
        }

        const auto patch_bounds = bounding_box(patch.mesh);
        const Vec3d size = patch_bounds.size();
        const double rectangle = size.x() * size.y();
        if (patch.area >= minimum_area && size.z() <= 1e-4 &&
            std::abs(rectangle - patch.area) <= rectangle * 1e-4)
            patches.push_back(std::move(patch));
    }
    std::sort(patches.begin(), patches.end(), [](const Patch &a, const Patch &b) { return a.area > b.area; });
    for (Patch &patch : patches)
        if (auto result = plan_rectangular_chamfer(mesh, patch.mesh, angle, maximum_drop, minimum_area, method, protected_faces))
            return DetectedChamfer{std::move(patch.mesh), std::move(*result)};
    return std::nullopt;
}

} // namespace Slic3r::SmartOverhang
