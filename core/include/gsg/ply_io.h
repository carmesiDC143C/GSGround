// PLY reader / writer for Gaussian splat captures.
#pragma once

#include <cstddef>
#include <cstdint>
#include <functional>
#include <string>
#include <vector>

namespace gsg {

// Progress callback: fraction 0..1 and a message. Return false to cancel.
using Progress = std::function<bool(double, const std::string&)>;

struct Cancelled : std::exception {
    const char* what() const noexcept override { return "Cancelled"; }
};

struct SplatCloud {
    std::vector<float> xyz;      // 3*N, PLY units
    std::vector<float> opacity;  // N, 0..1 (sigmoid-decoded for 3DGS)
    std::vector<float> scale;    // N, largest axis in PLY units (0 if unknown)
    std::vector<float> rgb;      // 3*N, 0..1
    bool is_splat = false;       // true for 3DGS layout, false for plain point clouds
    size_t size() const { return opacity.size(); }
};

// Reads binary (little/big endian) or ascii PLY. Understands the standard 3DGS layout
// (x y z, opacity logit, scale_0..2 log, f_dc_0..2) and plain colored point clouds.
// path is UTF-8.
SplatCloud read_splat_ply(const std::string& path, const Progress& progress = nullptr);

// Writes a 3DGS-layout PLY (used by tests). opacity in 0..1, log_scale per point (one value
// used for all three axes).
void write_splat_ply(const std::string& path, const std::vector<double>& xyz, const std::vector<double>& rgb,
                     const std::vector<double>& opacity, const std::vector<double>& log_scale);

// Size and modification time of a file, for cache keys. Empty string if missing.
std::string file_stamp(const std::string& path);
bool file_exists(const std::string& path);

}  // namespace gsg
