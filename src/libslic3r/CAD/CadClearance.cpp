#include "CadClearance.hpp"

#include <cstdlib>
#include <cstring>
#include <vector>

#include <tbb/blocked_range.h>
#include <tbb/parallel_for.h>

#include <Bnd_Box.hxx>
#include <BRepBndLib.hxx>
#include <BRepBuilderAPI_Copy.hxx>
#include <BRepExtrema_DistShapeShape.hxx>

namespace Slic3r {

namespace {

// The exact distance of one pair, false when OCCT finds no solution.
bool exact_gap(const TopoDS_Shape& a, const TopoDS_Shape& b, double& distance, gp_Pnt& on_a, gp_Pnt& on_b) {
    BRepExtrema_DistShapeShape d(a, b);
    if (!d.IsDone() || d.NbSolution() < 1)
        return false;
    distance = d.Value();
    on_a     = d.PointOnShape1(1);
    on_b     = d.PointOnShape2(1);
    return true;
}

struct Candidate {
    int a, b;
};

// One parallel_for slot: whether the pair was reported and, if so, its gap.
struct Slot {
    bool    reported = false;
    BodyGap gap {};
};

} // namespace

std::vector<BodyGap> body_gaps(const std::vector<TopoDS_Shape>& shapes, double max_gap, int* computed) {
    std::vector<int> live; // indices of the shapes that are not null
    for (size_t i = 0; i < shapes.size(); ++i)
        if (!shapes[i].IsNull())
            live.push_back((int)i);

    std::vector<BodyGap> gaps;
    const char* mode = std::getenv("ORCA_CAD_PAR_PRINTCHECK");
    if (mode != nullptr && std::strcmp(mode, "0") == 0) {
        int ran = 0;
        for (size_t ia = 0; ia < live.size(); ++ia)
            for (size_t ib = ia + 1; ib < live.size(); ++ib) {
                ++ran;
                double distance;
                gp_Pnt on_a, on_b;
                if (exact_gap(shapes[live[ia]], shapes[live[ib]], distance, on_a, on_b) && distance < max_gap)
                    gaps.push_back({live[ia], live[ib], distance, on_a, on_b});
            }
        if (computed != nullptr)
            *computed = ran;
        return gaps;
    }

    // Bounding box per live shape, computed once, to skip pairs that cannot be close.
    std::vector<Bnd_Box> boxes;
    boxes.reserve(live.size());
    for (size_t i = 0; i < live.size(); ++i) {
        Bnd_Box box;
        BRepBndLib::Add(shapes[live[i]], box, false);
        boxes.push_back(box);
    }

    std::vector<Candidate> candidates; // ordered by (a, b)
    for (size_t ia = 0; ia < live.size(); ++ia)
        for (size_t ib = ia + 1; ib < live.size(); ++ib)
            if (boxes[ia].Distance(boxes[ib]) < max_gap)
                candidates.push_back({live[ia], live[ib]});

    std::vector<Slot> slots(candidates.size());
    tbb::parallel_for(
        tbb::blocked_range<size_t>(0, candidates.size(), 1),
        [&](const tbb::blocked_range<size_t>& range) {
            for (size_t k = range.begin(); k != range.end(); ++k) {
                const Candidate& c = candidates[k];
                // Private copies: OCCT algorithms may modify shared sub-shapes.
                BRepBuilderAPI_Copy copy_a(shapes[c.a]);
                BRepBuilderAPI_Copy copy_b(shapes[c.b]);
                double distance;
                gp_Pnt on_a, on_b;
                if (exact_gap(copy_a.Shape(), copy_b.Shape(), distance, on_a, on_b) && distance < max_gap)
                    slots[k] = Slot{true, BodyGap{c.a, c.b, distance, on_a, on_b}};
            }
        },
        tbb::simple_partitioner());

    gaps.reserve(candidates.size());
    for (const Slot& slot : slots)
        if (slot.reported)
            gaps.push_back(slot.gap);
    if (computed != nullptr)
        *computed = (int)candidates.size();
    return gaps;
}

} // namespace Slic3r
