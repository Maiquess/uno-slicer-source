// Adapted from fich-l/orcaslicer-nonplanar (AGPL-3.0), based on Daniel Ahlers' nonplanar work.
#pragma once

#include "libslic3r.h"
#include "NonplanarFacet.hpp"
#include "Point.hpp"
#include "Polygon.hpp"
#include "ExPolygon.hpp"
#include "Geometry.hpp"
#include "ClipperUtils.hpp"

namespace Slic3r {

typedef struct {
  float x;
  float y;
  float z;
} mesh_vertex;

typedef struct {
  mesh_vertex    max;
  mesh_vertex    min;
} mesh_stats;

class NonplanarTopSurface;

typedef std::vector<NonplanarTopSurface> NonplanarTopSurfaces;

class NonplanarTopSurface
{
    public:
    std::map<int, NonplanarFacet> mesh;
    mesh_stats stats;
    int stable_id = -1;
    NonplanarTopSurface() {};
    ~NonplanarTopSurface() {};
    NonplanarTopSurface(std::map<int, NonplanarFacet> &_mesh);
    bool operator==(const NonplanarTopSurface& other) const;
    void calculate_stats();
    void translate(float x, float y, float z);
    void scale(float factor);
    void scale(float versor[3]);
    void rotate_z(float angle);
    void debug_output();
    NonplanarTopSurfaces group_surfaces();
    void mark_neighbor_surfaces(int id);
    bool check_max_printing_height(float height);
    void check_printable_surfaces(float max_angle);
    bool check_surface_area();
    ExPolygons horizontal_projection() const;
    // Only the facets whose lowest vertex is at least min_z.
    ExPolygons horizontal_projection_above(double min_z) const;

};

// User-facing nonplanar errors share one format: what happened, where (height
// and layer as shown by the layer slider), what to do.  The technical detail
// goes to the log and, for internal checks, in short into the message.
// " at height 8.40 mm (layer 43)"; layer_id is 0-based.
std::string nonplanar_location(double z, size_t layer_id);
// Angle to suggest after a failure at `angle` (12 -> 10).
double      nonplanar_suggested_angle(double angle);
// A surface step a nonplanar line cannot follow (steeper than 12 degrees).
[[noreturn]] void throw_nonplanar_too_steep(double z, size_t layer_id, double angle, size_t object_id, const std::string &detail);
// An internal consistency check; not caused by a setting.
[[noreturn]] void throw_nonplanar_internal(const std::string &where, const std::string &detail, size_t object_id);
};

