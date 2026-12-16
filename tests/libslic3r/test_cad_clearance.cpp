#include <catch2/catch_all.hpp>

#include <cmath>
#include <cstdlib>
#include <string>
#include <vector>

#include <BRepPrimAPI_MakeBox.hxx>
#include <BRepPrimAPI_MakeSphere.hxx>

#include "libslic3r/CAD/CadClearance.hpp"

using namespace Slic3r;

TEST_CASE("body_gaps reports the pairs closer than max_gap", "[CadDocument][printcheck]")
{
    auto set_env = [](const char* v) {
#ifdef _WIN32
        _putenv_s("ORCA_CAD_PAR_PRINTCHECK", v ? v : "");
#else
        if (v) setenv("ORCA_CAD_PAR_PRINTCHECK", v, 1); else unsetenv("ORCA_CAD_PAR_PRINTCHECK");
#endif
    };
    const char* old = std::getenv("ORCA_CAD_PAR_PRINTCHECK");
    const std::string saved = old ? old : "";
    auto box = [](double x, double y) { return BRepPrimAPI_MakeBox(gp_Pnt(x, y, 0), 10, 10, 10).Shape(); };
    const std::vector<TopoDS_Shape> shapes{
        box(0, 0),                                                  // 0
        box(10.2, 0),                                               // 1: 0.2 from 0
        box(100, 0),                                                // 2: far from everything
        box(0, 10),                                                 // 3: touches 0
        TopoDS_Shape(),                                             // 4: null
        BRepPrimAPI_MakeSphere(gp_Pnt(300, 0, 0), 5).Shape(),       // 5 and 6: boxes 0.1 apart in x and in y,
        BRepPrimAPI_MakeSphere(gp_Pnt(310.1, 10.1, 0), 5).Shape()}; //          surfaces about 4.3 apart
    for (const bool on : {true, false}) {
        INFO("switch on " << on);
        set_env(on ? nullptr : "0");
        int computed = -1;
        const std::vector<BodyGap> gaps = body_gaps(shapes, 0.3, &computed);
        std::string got;
        for (const BodyGap& g : gaps) got += std::to_string(g.a) + "-" + std::to_string(g.b) + " ";
        CHECK(got == "0-1 0-3 1-3 ");
        REQUIRE(gaps.size() == 3);
        CHECK(std::abs(gaps[0].distance - 0.2) < 1e-6);
        CHECK(std::abs(gaps[0].on_a.X() - 10.0) < 1e-6);
        CHECK(std::abs(gaps[0].on_b.X() - 10.2) < 1e-6);
        CHECK(gaps[1].distance < 1e-6);
        CHECK(std::abs(gaps[2].distance - 0.2) < 1e-6);
        // 6 shapes = 15 pairs. Only 4 have boxes closer than 0.3: 0-1, 0-3, 1-3 and the two spheres.
        CHECK(computed == (on ? 4 : 15));
    }
    set_env(saved.empty() ? nullptr : saved.c_str());
}
