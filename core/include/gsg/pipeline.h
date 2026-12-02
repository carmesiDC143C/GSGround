// GS Ground core: splat PLY -> ground-only mesh. No 3ds Max or third-party dependencies.
//
// Stages: load -> clean -> classify -> surface -> mesh. Pipeline caches each stage keyed by its
// own parameters plus the upstream key, so changing only mesh parameters re-runs only the mesh
// stage (fast), not loading and classification.
#pragma once

#include <array>
#include <map>
#include <memory>
#include <string>
#include <vector>

#include "gsg/grid.h"
#include "gsg/params.h"
#include "gsg/ply_io.h"

namespace gsg {

using Mat3 = std::array<double, 9>;  // row-major

// ------------------------------------------------------------------ stage results
struct CleanCloud {           // after filtering, METERS, PLY axes
    std::vector<double> xyz;  // 3*N
    std::vector<float> rgb;   // 3*N
    size_t size() const { return xyz.size() / 3; }
    // point counts after each cleaning step (shown in the plugin status)
    size_t n_read = 0, n_opacity = 0, n_range = 0, n_voxel = 0, n_outlier = 0;
    int relaxed = 0;  // 1 = size filter skipped, 2 = opacity filter skipped too (kept < 20 %)
};

struct Classified {
    Mat3 R{};                  // PLY -> aligned (up = +Z)
    std::vector<double> xyz;   // aligned, meters, 3*N
    std::vector<float> rgb;    // 3*N
    std::vector<uint8_t> ground;
    std::vector<double> dz;    // height above classification surface
    size_t size() const { return ground.size(); }
    size_t ground_count() const;
};

struct Heightfield {
    Grid2D grid;
    ImgD h;              // heights, aligned frame, meters
    ImgB domain;         // cells that become mesh
    ImgB measured;       // cells with real ground data (and in domain)
    ImgI density;        // ground points per cell
    std::vector<float> rgb;  // 3 per cell, mean ground colour (nearest measured)
};

struct MeshResult {
    std::vector<double> verts;       // 3*V, PLY frame & PLY units
    std::vector<int> faces;          // 3*F, 0-based, CCW seen from up
    // Quad mode: quads holds 4*Q corner indices (CCW). faces then holds 2 triangles per quad,
    // in quad order, each with the quad's diagonal as its edge 2 (v2 -> v0), so a host can hide
    // that edge and show / convert the mesh as pure quads.
    std::vector<int> quads;
    std::vector<float> color;        // 3*V, 0..1 splat colour
    std::vector<float> slope_mask;   // V, 1 = flat (scatter), 0 = steep
    std::vector<float> confidence;   // V, 1 = dense measured ground, 0 = filled hole
    std::vector<float> uv;           // 2*V planar map
    std::vector<std::vector<double>> exclusion;  // closed polylines, 3*M each, PLY frame & units
    std::map<std::string, double> stats;
    size_t num_verts() const { return verts.size() / 3; }
    size_t num_faces() const { return faces.size() / 3; }
    size_t num_quads() const { return quads.size() / 4; }
    bool is_quad() const { return !quads.empty(); }
};

struct PreviewPoints {
    std::vector<double> xyz;  // 3*N, PLY frame & units
    std::vector<uint8_t> ground;
    std::vector<float> rgb;
};

// ------------------------------------------------------------------ stages (free functions)
CleanCloud clean(const SplatCloud& cloud, const Params& p, const Progress& progress = nullptr);
void voxel_downsample(CleanCloud& c, double size);
std::vector<uint8_t> statistical_inliers(const std::vector<double>& xyz, int k, double std_mult,
                                         const Progress& progress = nullptr);

Mat3 rotation_to_z(const double up[3]);
void detect_up(const std::vector<double>& xyz, unsigned seed, double out_up[3]);
Mat3 up_rotation(const std::vector<double>& xyz, const Params& p);

void csf_surface(const std::vector<double>& xyz, const Params& p, Grid2D& grid, ImgD& surf,
                 const Progress& progress = nullptr);
void pmf_surface(const std::vector<double>& xyz, const Params& p, Grid2D& grid, ImgD& surf,
                 const Progress& progress = nullptr);
float ground_color_score(const float rgb[3], bool grass, bool earth, bool asphalt);
// xyz_aligned in, fills ground and dz.
void classify_points(const std::vector<double>& xyz, const std::vector<float>& rgb, const Params& p,
                     std::vector<uint8_t>& ground, std::vector<double>& dz, const Progress& progress = nullptr);

Heightfield build_heightfield(const std::vector<double>& gxyz, const std::vector<float>& grgb, const Params& p,
                              const Progress& progress = nullptr);
MeshResult build_mesh(const Heightfield& hf, const Params& p, const Mat3& R, double units_to_m);
std::vector<std::vector<double>> build_exclusion(const Heightfield& hf, const std::vector<double>& ng_xyz,
                                                 const std::vector<double>& ng_dz, const Params& p, const Mat3& R,
                                                 double units_to_m);

// Outline helpers (exposed for tests).
std::vector<std::vector<std::array<double, 2>>> trace_outlines(const ImgB& mask);
std::vector<std::array<double, 2>> simplify_closed(const std::vector<std::array<double, 2>>& pts, double tol);

// ------------------------------------------------------------------ cached pipeline
class Pipeline {
public:
    // progress(fraction, message) -> false cancels (throws Cancelled).
    Progress progress;
    std::map<std::string, double> timings;  // seconds of the stages that ran in the last call
    std::vector<std::string> log;

    const SplatCloud& load(const Params& p);
    const CleanCloud& cleaned(const Params& p);
    const Classified& classified(const Params& p);
    const Heightfield& surface(const Params& p);
    const MeshResult& mesh(const Params& p);
    PreviewPoints preview(const Params& p, size_t max_points, unsigned seed = 0);

    // Cache keys: load, clean, classify, surface, mesh.
    std::array<std::string, 5> keys(const Params& p) const;
    // True if the given stage result is cached for these params (0=load .. 4=mesh).
    bool cached(const Params& p, int stage) const;
    void clear();
    // Drop the raw PLY (keeps later stages). Saves memory on big captures.
    void release_raw();
    // The raw PLY as last loaded (nullptr if not loaded or released).
    const SplatCloud* raw() const { return load_.get(); }

private:
    std::string k_[5];
    std::unique_ptr<SplatCloud> load_;
    std::unique_ptr<CleanCloud> clean_;
    std::unique_ptr<Classified> cls_;
    std::unique_ptr<Heightfield> srf_;
    std::unique_ptr<MeshResult> mesh_;
    Progress sub(const char* stage, double lo, double hi);
};

}  // namespace gsg
