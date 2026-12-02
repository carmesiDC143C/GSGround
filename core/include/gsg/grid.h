// 2D rasters and the image operations the pipeline needs (replaces scipy.ndimage).
#pragma once

#include <cstdint>
#include <functional>
#include <vector>

namespace gsg {

template <class T>
struct Img {
    int ny = 0, nx = 0;
    std::vector<T> a;
    Img() = default;
    Img(int ny_, int nx_, T v = T()) : ny(ny_), nx(nx_), a((size_t)ny_ * nx_, v) {}
    T& operator()(int y, int x) { return a[(size_t)y * nx + x]; }
    const T& operator()(int y, int x) const { return a[(size_t)y * nx + x]; }
    T& operator[](size_t i) { return a[i]; }
    const T& operator[](size_t i) const { return a[i]; }
    size_t size() const { return a.size(); }
};

using ImgD = Img<double>;
using ImgB = Img<uint8_t>;
using ImgI = Img<int>;

// Square-cell raster in the up-aligned frame (x, y horizontal).
struct Grid2D {
    double cell = 1, x0 = 0, y0 = 0;
    int nx = 0, ny = 0;
    Grid2D() = default;
    // xyz is 3*N interleaved; pad in cells.
    Grid2D(const std::vector<double>& xyz, double cell, int pad = 1);
    void index(double x, double y, int& iy, int& ix) const;
    double cx(int ix) const { return x0 + ix * cell; }
    double cy(int iy) const { return y0 + iy * cell; }
    double sample(const ImgD& g, double x, double y) const;  // bilinear
};

// Exact Euclidean distance transform (in cells) to the nearest cell where feature != 0.
// nearest (optional) receives the linear index of that feature cell.
// If there is no feature at all, distances are +inf and nearest is -1.
void edt(const ImgB& feature, std::vector<double>* dist, std::vector<int>* nearest);

// Copy the value of the nearest valid cell into every invalid one. Throws if nothing is valid.
ImgD nearest_fill(const ImgD& g, const ImgB& valid);

// scipy.ndimage.binary_fill_holes (4-connected background).
ImgB fill_holes(const ImgB& m);
// 4-connected component labels (0 = background, 1..n). Returns n.
int label(const ImgB& m, ImgI& lab);
// Remove 4-connected components with fewer than min_cells cells.
ImgB remove_small(const ImgB& m, double min_cells);

// Cross-structured binary dilation / erosion (border = 0), iterations times.
ImgB dilate_cross(const ImgB& m, int iterations = 1);
ImgB erode_cross(const ImgB& m, int iterations = 1);

// Grey erosion / dilation with a disk footprint of radius r cells, border mode "nearest".
ImgD grey_erode_disk(const ImgD& g, int r);
ImgD grey_dilate_disk(const ImgD& g, int r);

// Mean of 4 neighbours, edge padding.
void neighbor_mean(const ImgD& h, ImgD& out);
// Weighted 4-neighbour sum: h edge-padded, w zero-padded. s = sum(w*h), c = sum(w).
void neighbor_wsum(const ImgD& h, const ImgD& w, ImgD& s, ImgD& c);

// Laplace (membrane) fill of the unknown cells inside domain; known cells stay fixed. Multigrid.
ImgD inpaint(const ImgD& h, const ImgB& known, const ImgB& domain, int iters = 60);

// Run fn(begin, end) over [0, n) on all hardware threads.
void parallel_for(size_t n, const std::function<void(size_t, size_t)>& fn, size_t min_chunk = 4096);

}  // namespace gsg
