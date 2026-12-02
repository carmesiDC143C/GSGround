// GS Ground core: processing parameters.
// SDK-independent. All distances are METERS unless noted; the PLY is converted to meters
// with ply_units_to_meters on load.
#pragma once

#include <string>
#include <vector>

namespace gsg {

// One list drives the struct, JSON I/O, validation and cache keys.
// X(type, name, default, stage, lo, hi)
//   type: F = double, I = int, B = bool, C = choice (int index into choices_<name>)
#define GSG_PARAM_LIST(X)                                        \
    X(F, ply_units_to_meters, 1.0, load, 1e-4, 1000.0)           \
    X(F, min_opacity, 0.1, clean, 0.0, 1.0)                      \
    X(F, max_splat_scale, 0.5, clean, 0.0, 100.0)                \
    X(F, voxel_size, 0.05, clean, 0.0, 2.0)                      \
    X(B, outlier_filter, 1, clean, 0, 1)                         \
    X(I, outlier_k, 16, clean, 2, 100)                           \
    X(F, outlier_std, 2.5, clean, 0.5, 10.0)                     \
    X(C, up_axis, 0, classify, 0, 6)                             \
    X(C, method, 0, classify, 0, 1)                              \
    X(F, cloth_resolution, 0.5, classify, 0.05, 10.0)            \
    X(I, cloth_rigidness, 2, classify, 1, 3)                     \
    X(I, cloth_iterations, 500, classify, 50, 2000)              \
    X(F, ground_tolerance, 0.15, classify, 0.01, 5.0)            \
    X(F, pmf_max_window, 20.0, classify, 1.0, 200.0)             \
    X(F, pmf_slope, 0.3, classify, 0.0, 5.0)                     \
    X(F, max_slope_deg, 45.0, classify, 1.0, 90.0)               \
    X(F, color_weight, 0.0, classify, 0.0, 1.0)                  \
    X(B, color_grass, 1, classify, 0, 1)                         \
    X(B, color_earth, 1, classify, 0, 1)                         \
    X(B, color_asphalt, 1, classify, 0, 1)                       \
    X(F, cell_size, 0.1, surface, 0.01, 5.0)                     \
    X(I, min_points_per_cell, 1, surface, 1, 50)                 \
    X(F, fill_radius, 5.0, surface, 0.0, 100.0)                  \
    X(F, boundary_alpha, 1.0, surface, 0.0, 50.0)                \
    X(B, fill_interior, 1, surface, 0, 1)                        \
    X(C, smooth_mode, 2, surface, 0, 2)                          \
    X(I, smooth_iterations, 4, surface, 0, 100)                  \
    X(F, smooth_strength, 0.5, surface, 0.0, 1.0)                \
    X(F, smooth_edge_height, 0.05, surface, 0.005, 2.0)          \
    X(I, target_faces, 200000, mesh, 0, 5000000)                 \
    X(F, adaptivity, 0.5, mesh, 0.0, 1.0)                        \
    X(F, surface_offset, 0.0, mesh, -1.0, 1.0)                   \
    X(F, slope_mask_min, 15.0, mesh, 0.0, 90.0)                  \
    X(F, slope_mask_max, 35.0, mesh, 0.0, 90.0)                  \
    X(I, seed, 1, mesh, 0, 99999)                                \
    X(B, make_exclusion, 1, mesh, 0, 1)                          \
    X(F, exclusion_min_height, 0.3, mesh, 0.0, 10.0)             \
    X(F, exclusion_max_height, 2.0, mesh, 0.1, 100.0)            \
    X(F, exclusion_grow, 0.2, mesh, 0.0, 5.0)                    \
    X(F, exclusion_min_area, 0.05, mesh, 0.0, 100.0)             \
    X(F, exclusion_simplify, 0.05, mesh, 0.0, 1.0)              \
    X(B, quads, 1, mesh, 0, 1)

enum UpAxis { UP_POS_Z, UP_NEG_Z, UP_POS_Y, UP_NEG_Y, UP_POS_X, UP_NEG_X, UP_AUTO };
enum Method { METHOD_CSF, METHOD_PMF };
enum SmoothMode { SMOOTH_NONE, SMOOTH_LAPLACIAN, SMOOTH_BILATERAL };

// Choice names, as used in JSON presets (compatible with the Python tool's presets).
const std::vector<std::string>& choices(const std::string& param);

#define GSG_T_F double
#define GSG_T_I int
#define GSG_T_B bool
#define GSG_T_C int
#define GSG_DECL(t, n, d, s, lo, hi) GSG_T_##t n = (GSG_T_##t)(d);

struct Params {
    std::string ply_path;
    GSG_PARAM_LIST(GSG_DECL)

    // Throws std::invalid_argument when a value is out of range.
    void validate() const;
    // Flat JSON object. include_source adds ply_path.
    std::string to_json(bool include_source = false) const;
    // Applies the keys found in json on top of the current values (unknown keys ignored).
    // Throws std::invalid_argument on malformed JSON or bad values.
    void apply_json(const std::string& json);
    // Deterministic text of every parameter of one stage ("load", "clean", ...), for cache keys.
    std::string stage_text(const std::string& stage) const;
};

#undef GSG_DECL

// Built-in presets (same content as presets/*.json).
struct Preset { const char* name; const char* json; };
const std::vector<Preset>& builtin_presets();

}  // namespace gsg
