#pragma once

#include <vector>

#include <TopoDS_Shape.hxx>
#include <gp_Pnt.hxx>

namespace Slic3r {

struct BodyGap {
    int    a, b;       // indices into the shapes given, a < b
    double distance;   // 0 when the two touch or overlap
    gp_Pnt on_a, on_b; // one nearest point on each
};

// Every pair of shapes closer than max_gap, ordered by (a, b); null shapes are left out. `computed`, when given, receives
// how many pairs needed the exact (slow) distance. ORCA_CAD_PAR_PRINTCHECK=0 computes every pair, one after another.
std::vector<BodyGap> body_gaps(const std::vector<TopoDS_Shape>& shapes, double max_gap, int* computed = nullptr);

} // namespace Slic3r
