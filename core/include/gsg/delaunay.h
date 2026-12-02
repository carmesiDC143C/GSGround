// 2D Delaunay triangulation (sweep-hull, after the "Delaunator" algorithm by V. Agafonkin).
// Output triangles are counter-clockwise (y up).
#pragma once

#include <vector>

namespace gsg {

// coords: x0,y0,x1,y1,... Returns 3*T vertex indices. Empty if fewer than 3 non-collinear points.
std::vector<int> delaunay(const std::vector<double>& coords);

}  // namespace gsg
