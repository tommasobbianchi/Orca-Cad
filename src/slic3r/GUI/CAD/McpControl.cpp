#include "slic3r/GUI/CAD/McpControl.hpp"
#include "libslic3r/Point.hpp"
#include "libslic3r/ClipperUtils.hpp"
#include "libslic3r/ExPolygon.hpp"
#include <Eigen/Eigenvalues>   // SelfAdjointEigenSolver for the curve_axis (tip 16) normal covariance
#include <functional>
#include <stdexcept>
#include <math.h>
#include <TopAbs_ShapeEnum.hxx>
#include <Standard_TypeDef.hxx>
#include <exception>
#include <cstdint>

#ifndef _WIN32  // POSIX Unix-domain-socket transport only (slice 1)

#include <sys/socket.h>
#include <sys/un.h>
#include <netinet/in.h>
#include <arpa/inet.h>
#include <sys/stat.h>   // umask/chmod: the socket's file mode IS its access control
#include <unistd.h>
#include <cstdlib>
#include <cstring>
#include <string>
#include <vector>
#include <fstream>
#include <thread>
#include <future>
#include <chrono>
#include <memory>
#include <cmath>
#include <algorithm>
#include <numeric>
#include <utility>
#include <atomic>
#include <mutex>
#include <deque>
#include <cstdio>   // SEEK_END
#include <set>
#ifdef __linux__
#include <execinfo.h>   // backtrace: the UI thread's stack when it stops answering
#include <fcntl.h>
#include <pthread.h>
#include <signal.h>
#include <sys/syscall.h>
#endif

#include <nlohmann/json.hpp>
#include <boost/log/trivial.hpp>
#include <boost/filesystem.hpp>
#include <Standard_Failure.hxx>   // OCCT base error

#include "slic3r/GUI/GUI_App.hpp"
#include "slic3r/GUI/Plater.hpp"
#include <wx/base64.h>
#include <wx/mstream.h>
#include <tuple>
#include <iomanip>
#include <sstream>
#include <wx/dcscreen.h>
#include <wx/evtloop.h>
#include <wx/textctrl.h>
#include <wx/timer.h>
#include <wx/utils.h>
#include <map>
#include <type_traits>
#include "slic3r/GUI/Camera.hpp"
#include "slic3r/GUI/ImGuiWrapper.hpp"
#include <wx/dcmemory.h>
#include <wx/bitmap.h>
#include <wx/image.h>
#include "slic3r/GUI/MainFrame.hpp"
#include "slic3r/GUI/CAD/DesignPanel.hpp"
#include "slic3r/GUI/CAD/DesignCanvas.hpp"
#include "slic3r/GUI/CAD/DesignSketchTool.hpp"
#include "slic3r/GUI/CAD/DesignOffer.hpp"   // offer table — served whole by list_verbs, fired by run_verb
#include "slic3r/GUI/CAD/DesignTextDialog.hpp"   // vectorise_text — the headless Text tool's shared vectorisation

#include "libslic3r/CAD/CadDocument.hpp"
#include "libslic3r/CAD/SketchEngine.hpp"
#include "libslic3r/CAD/GeometryEngine.hpp"
#include "libslic3r/CAD/SketchSolver.hpp"
#include "libslic3r/TriangleMesh.hpp"
#include "libslic3r/AABBMesh.hpp"
#include <functional>
#include "libslic3r/Format/OBJ.hpp"
#include <boost/algorithm/string/case_conv.hpp>
#include <boost/filesystem/path.hpp>
#include "libslic3r/BoundingBox.hpp"

#include <gp_Pln.hxx>
#include <BRepAlgoAPI_Cut.hxx>
#include <BRepAlgoAPI_Section.hxx>
#include <BRepAdaptor_Surface.hxx>
#include <BRepAdaptor_Curve.hxx>
#include <BRep_Tool.hxx>
#include <GeomAPI_ProjectPointOnSurf.hxx>
#include <TopExp.hxx>
#include <TopTools_IndexedDataMapOfShapeListOfShape.hxx>
#include <TopTools_ListOfShape.hxx>
#include <TopExp_Explorer.hxx>
#include <TopoDS.hxx>
#include <TopoDS_Edge.hxx>
#include <TopoDS_Compound.hxx>
#include <BRep_Builder.hxx>
#include <GProp_GProps.hxx>
#include <BRepGProp.hxx>
#include <Bnd_Box.hxx>
#include <BRepBuilderAPI_Transform.hxx>
#include <BRepAlgoAPI_Common.hxx>
#include <BRepAlgoAPI_Fuse.hxx>
#include <BRepExtrema_DistShapeShape.hxx>
#include <gp_Trsf.hxx>
#include <BRepBndLib.hxx>
#include <BRepPrimAPI_MakeBox.hxx>

using json = nlohmann::json;

// Element i of a JSON array as a finite number. An agent controls this input: indexing a short, missing or non-numeric
// array with operator[] is undefined behaviour in nlohmann (it killed the app), so every [x,y,z] goes through here.
static double jn(const json& a, size_t i)
{
    if (!a.is_array() || i >= a.size() || !a[i].is_number()) throw std::runtime_error("expected an array of numbers, e.g. [x, y, z]");
    const double v = a[i].get<double>();
    if (!std::isfinite(v)) throw std::runtime_error("numbers must be finite");
    return v;
}

namespace Slic3r { namespace GUI {

namespace {

const char* feature_type_name(CadFeatureType t)
{
    switch (t) {
        case CadFeatureType::Sketch:  return "Sketch";
        case CadFeatureType::Extrude: return "Extrude";
        case CadFeatureType::Fillet:  return "Fillet";
        case CadFeatureType::Chamfer: return "Chamfer";
        case CadFeatureType::Hole:    return "Hole";
        case CadFeatureType::Thread:  return "Thread";
        case CadFeatureType::Shell:   return "Shell";
        case CadFeatureType::Revolve: return "Revolve";
        case CadFeatureType::Sweep:   return "Sweep";
        case CadFeatureType::Pattern: return "Pattern";
        case CadFeatureType::Plane:   return "Plane";
        case CadFeatureType::Loft:    return "Loft";
        case CadFeatureType::Draft:   return "Draft";
        case CadFeatureType::Import:  return "Import";
        case CadFeatureType::Boolean: return "Boolean";
         case CadFeatureType::Cut:     return "Cut";
        case CadFeatureType::Mirror:  return "Mirror";
        case CadFeatureType::Axis:    return "Axis";
        case CadFeatureType::CoordSys: return "CoordSys";
        case CadFeatureType::Helix:    return "Helix";
        case CadFeatureType::Sketch3D: return "Sketch3D";
        case CadFeatureType::SmRule:          return "SheetRule";
        case CadFeatureType::SmBase:          return "SheetBase";
        case CadFeatureType::SmEdgeFlange:    return "SheetFlange";
        case CadFeatureType::SmContourFlange: return "SheetContour";
        case CadFeatureType::SmHem:           return "SheetHem";
        case CadFeatureType::SmUnfold:        return "SheetUnfold";
        case CadFeatureType::SmRefold:        return "SheetRefold";
        case CadFeatureType::Transform: return "Transform";
        case CadFeatureType::Thicken:  return "Thicken";
        case CadFeatureType::Project:  return "Project";
        case CadFeatureType::DeleteFace: return "DeleteFace";
        case CadFeatureType::Rib:        return "Rib";
        case CadFeatureType::TieRod:     return "TieRod";
        case CadFeatureType::SurfaceExtrude: return "SurfaceExtrude";
        case CadFeatureType::SurfaceRevolve: return "SurfaceRevolve";
        case CadFeatureType::ThickenSurface: return "ThickenSurface";
        case CadFeatureType::SurfaceOffset:   return "SurfaceOffset";
        case CadFeatureType::SurfaceLoft:     return "SurfaceLoft";
        case CadFeatureType::SurfaceFill:     return "SurfaceFill";
        case CadFeatureType::Mate:      return "Mate";
    }
    return "Unknown";
}

// --- JSON-RPC envelope helpers -------------------------------------------------
std::string rpc_result(const json& id, const json& result)
{
    return json{{"jsonrpc", "2.0"}, {"id", id}, {"result", result}}.dump();
}
std::string rpc_error(const json& id, int code, const std::string& msg, const json& data = nullptr)
{
    json e{{"code", code}, {"message", msg}};
    if (!data.is_null()) e["data"] = data;
    return json{{"jsonrpc", "2.0"}, {"id", id}, {"error", std::move(e)}}.dump();
}

// Which state refused a command, as data: {owner, transient, hint}. `transient` ones are waited out by the
// dispatcher; the rest need the caller (or the user) to hand the state back.
json busy_data(const std::string& why)
{
    auto has = [&](const char* k) { return why.find(k) != std::string::npos; };
    if (has("rebuilt"))          return {{"owner", "rebuild"},     {"transient", true},  {"hint", "a rebuild is running; the command was retried for 15 s"}};
    if (has("feature card"))     return {{"owner", "feature_card"}, {"transient", false}, {"hint", "a feature card is open in the GUI: confirm or cancel it there (run_verb 'cancel', or Esc)"}};
    if (has("Text dialog"))      return {{"owner", "text_dialog"},  {"transient", false}, {"hint", "close the Text dialog in the GUI"}};
    if (has("constraining"))     return {{"owner", "constrain"},    {"transient", false}, {"hint", "leave the constrain mode in the GUI (Esc)"}};
    if (has("sketch is open"))   return {{"owner", "sketch"},       {"transient", false}, {"hint", "sketch_commit or sketch_cancel first; sketch_* methods are allowed while it is open"}};
    return {{"owner", "unknown"}, {"transient", false}};
}

// --- the three slice-1 methods (run on the wx MAIN thread) ---------------------

// Methods that never change the design (they may still write a file). The busy check lets these through while a
// card or sketch owns the tab, and describe_tools reports them as readOnly so a client need not guess.
bool read_only_method(const std::string& m)
{
    static const std::set<std::string> k = {
        "describe_tools", "describe_scene", "query_topology", "measure", "mass_properties",
        "slice_body", "validate_against", "list_verbs", "sketch_describe", "sketch_validate",
        "check_interference", "select_topology", "min_distance", "analyze_printability", "inspect_design", "list_commands", "export", "save", "screenshot", "ui.inspect", "ui.candidates", "ui.worldToScreen", "ui.screenshot", "variables_export", "sketch_dimensions", "list_fields",
        "sweep_variable", "set_body_visible", "isolate_body", "set_body_color", "set_body_opacity", "explode", "section_set" };
    return k.count(m) > 0;
}

json describe_tools_core()
{
    // Hand-written descriptor. The bridge turns this into MCP tool schemas; later
    // slices grow this list (ideally from the kernel directly).
    return json{
        {"app", "Orca CAD"},
        {"protocol", "jsonrpc-2.0"},
        {"common_params", json{{"bind", "ANY verb that adds a feature: {field: expression, ...} binds that feature's fields in the same command (as set_feature_expr); refusals are listed in bind_errors"}, {"as", "ANY verb that adds a feature: the feature's name in the same command"}, {"body_as", "ANY verb that makes or works on a body: names that body (rename_body in the same command)"}, {"face", "wherever a face id is taken: {normal:[x,y,z], pick:max_z|min_z|max_x|min_x|max_y|min_y|largest|smallest, body?} picks it by geometry, no query_topology needed"}}},
        {"slice", 5},
        // Read this before using any face or edge id.
        {"id_lifetime",
         "Global face and edge ids are indices into the CURRENT topology and expire the moment "
         "a feature rebuilds the model. Reading the scene once and then issuing several "
         "operations addresses the wrong edge on every call after the first, and does NOT "
         "error, because a stale id still names a real edge. Either re-read query_topology "
         "before each id-taking call, or pass the 'generation' you were given back with the "
         "call and have it refused if the model has moved on."},
        {"tools", json::array({
            json{{"name", "describe_tools"}, {"summary", "List callable tools and their parameters."},
                 {"params", json::array()}},
            json{{"name", "describe_scene"}, {"summary", "Feature tree + per-body bounding boxes of the Design document."},
                 {"params", json::array()}},
            json{{"name", "extrude"}, {"summary", "Extrude a profile to a depth. Give an explicit closed `profile` (list of [x,y]) or default to a centred width x height rectangle. End conditions match Onshape."},
                 {"params", json::array({
                     json{{"name", "width"},    {"type", "number"}, {"unit", "mm"}, {"default", 20}, {"min", 0.01}},
                     json{{"name", "height"},   {"type", "number"}, {"unit", "mm"}, {"default", 20}, {"min", 0.01}},
                     json{{"name", "distance"}, {"type", "number"}, {"unit", "mm"}, {"default", 10}, {"min", 0.01}},
                     json{{"name", "plane"},    {"type", "string"}, {"enum", json::array({"XY", "XZ", "YZ"})}, {"default", "XY"}},
                     json{{"name", "profile"},  {"type", "array"}, {"default", json::array()}, {"description", "optional closed contour [[x,y],...] in plane mm; overrides width/height"}},
                     json{{"name", "boolean"},  {"type", "string"}, {"enum", json::array({"new", "union", "subtract", "intersect"})}, {"default", "new"}},
                     json{{"name", "end"},      {"type", "string"}, {"enum", json::array({"blind", "symmetric", "two_sided", "through_all", "up_to_face"})}, {"default", "blind"}},
                     json{{"name", "distance2"},{"type", "number"}, {"unit", "mm"}, {"default", 0}, {"description", "second-side depth when end=two_sided (else falls back to distance)"}},
                     json{{"name", "up_to_face"},{"type", "integer"}, {"default", -1}, {"description", "target face id (query_topology on the last body) when end=up_to_face"}},
                     json{{"name", "taper"},    {"type", "number"}, {"unit", "deg"}, {"default", 0}, {"description", "draft/taper of the side wall"}},
                     json{{"name", "thin_in"},  {"type", "number"}, {"unit", "mm"}, {"default", 0}, {"description", "thin extrude: wall thickness inside the (closed) outline; with thin_out, a wall around it instead of a filled solid"}},
                     json{{"name", "thin_out"}, {"type", "number"}, {"unit", "mm"}, {"default", 0}, {"description", "thin extrude: wall thickness outside the outline"}},
                     json{{"name", "entities"}, {"type", "array"}, {"description", "extrude only these loops of an existing `sketch` (entity indices from sketch_describe): disjoint ones become separate islands, a loop inside another is its hole"}},
                     json{{"name", "flip"},     {"type", "boolean"}, {"default", false}},
                     json{{"name", "sketch"},   {"type", "integer"}, {"description", "extrude this existing Sketch feature (sketch_commit returns sketch_index) instead of a polygon/rectangle; circles, arcs and holes included"}},
                 })}},
            json{{"name", "revolve"}, {"summary", "Revolve a profile about a plane axis. Give an explicit `profile` offset from the axis (or a rectangle) — angle degrees about axis 0=plane X / 1=plane Y."},
                 {"params", json::array({
                     json{{"name", "width"},   {"type", "number"}, {"unit", "mm"}, {"default", 20}, {"min", 0.01}},
                     json{{"name", "height"},  {"type", "number"}, {"unit", "mm"}, {"default", 10}, {"min", 0.01}},
                     json{{"name", "angle"},   {"type", "number"}, {"unit", "deg"}, {"default", 360}},
                     json{{"name", "axis"},    {"type", "integer"}, {"enum", json::array({0, 1})}, {"default", 0}},
                     json{{"name", "flip"},    {"type", "boolean"}, {"default", false}},
                     json{{"name", "sketch"},  {"type", "integer"}, {"description", "revolve this existing Sketch feature (sketch_commit returns sketch_index) instead of a polygon/rectangle"}},
                     json{{"name", "plane"},   {"type", "string"}, {"enum", json::array({"XY", "XZ", "YZ"})}, {"default", "XY"}},
                     json{{"name", "profile"}, {"type", "array"}, {"default", json::array()}, {"description", "optional closed contour [[x,y],...] in plane mm; overrides width/height"}},
                     json{{"name", "boolean"}, {"type", "string"}, {"enum", json::array({"new", "union", "subtract", "intersect"})}, {"default", "new"}},
                 })}},
            json{{"name", "fillet"}, {"summary", "Round measured edges of a body: edge ids, or `where` to pick the edges by what they are in the same call (e.g. {\"extreme\":\"max_z\",\"kind\":\"line\"} = the top edges)."},
                 {"params", json::array({
                     json{{"name", "edge"},   {"type", "integer|array"}, {"description", "one edge id, or an array of ids rounded together in one feature"}},
                     json{{"name", "where"},  {"type", "object"}, {"description", "instead of `edge`: a select_topology filter (normal, kind, radius, length_min/max, parallel, z, extreme max_z|min_x.., near), resolved on the target body"}},
                     json{{"name", "radius"}, {"type", "number"}, {"unit", "mm"}, {"default", 1}, {"min", 0.01}},
                     json{{"name", "body"},   {"type", "integer"}, {"default", -1}, {"description", "target body; omit for the last body. edge id is resolved against THIS body."}},
                     json{{"name", "radius_end"}, {"type", "number"}, {"unit", "mm"}, {"min", 0}, {"description", "variable fillet: the radius runs linearly from `radius` to this along each edge (0 closes the round to a point)"}},
                     json{{"name", "start"},  {"type", "array"}, {"description", "[x,y,z]: with radius_end, `radius` applies at the end of the edge nearest this point"}},
                     json{{"name", "radii"},  {"type", "array"}, {"description", "radius spline: the control radii after `radius`, with `knots` (clamped, sorted, 0..1, degree = knots - radii - 2); `start` picks the end the spline begins at"}},
                     json{{"name", "knots"},  {"type", "array"}, {"description", "the full knot vector of the radius spline"}},
                     json{{"name", "fit"},    {"type", "string"}, {"enum", json::array({"taper"})}, {"description", "taper: where `radius` does not fit, the radius follows the room (a smooth law, min(radius, 0.9 x room))"}},
                     json{{"name", "chord"},  {"type", "boolean"}, {"default", false}, {"description", "`radius` is the width of the round measured across it (chord length), not a radius"}},
                 })}},
            json{{"name", "sm_rule"}, {"summary", "Sheet-metal rule used by every later sheet-metal feature: thickness, inner bend radius, K-factor, hem gap."},
                 {"params", json::array({
                     json{{"name", "thickness"},   {"type", "number"}, {"unit", "mm"}, {"default", 2.5}},
                     json{{"name", "bend_radius"}, {"type", "number"}, {"unit", "mm"}, {"default", -1}, {"description", "inner bend radius; <= 0 means equal to the thickness"}},
                     json{{"name", "k_factor"},    {"type", "number"}, {"default", 0.44}, {"description", "neutral-layer position, used to unfold"}},
                     json{{"name", "gap"},         {"type", "number"}, {"unit", "mm"}, {"default", 0.01}, {"description", "gap inside a hem"}},
                 })}},
            json{{"name", "sm_base"}, {"summary", "Base flange: a plate of the rule thickness from a closed sketch (grows along the sketch normal; flip reverses)."},
                 {"params", json::array({
                     json{{"name", "sketch"}, {"type", "integer"}, {"description", "closed profile sketch index"}},
                     json{{"name", "flip"},   {"type", "boolean"}, {"default", false}},
                 })}},
            json{{"name", "sm_flange"}, {"summary", "Edge flanges on the thickness edges of a sheet (edge ids from query_topology). The plate is trimmed back by the bend setback; height is measured along the flange's outer face from the virtual sharp."},
                 {"params", json::array({
                     json{{"name", "edge"},   {"type", "integer|array"}, {"description", "edge id(s) at the end of the sheet; several edges in one call close their corners"}},
                     json{{"name", "height"}, {"type", "number"}, {"unit", "mm"}, {"default", 20}},
                     json{{"name", "angle"},  {"type", "number"}, {"unit", "deg"}, {"default", 90}, {"max", 170}},
                     json{{"name", "flip"},   {"type", "boolean"}, {"default", false}, {"description", "bend toward the other face"}},
                     json{{"name", "body"},   {"type", "integer"}, {"default", -1}},
                 })}},
            json{{"name", "sm_contour"}, {"summary", "Contour flange: an open chain of lines becomes a bent sheet of the given width along the sketch normal; material grows to the right of travel (travel x normal)."},
                 {"params", json::array({
                     json{{"name", "sketch"}, {"type", "integer"}},
                     json{{"name", "width"},  {"type", "number"}, {"unit", "mm"}, {"default", 20}},
                     json{{"name", "flip"},   {"type", "boolean"}, {"default", false}},
                 })}},
            json{{"name", "sm_hem"}, {"summary", "Flat hem: folds the end of a flange back over its sheet. length is measured to the outside of the fold."},
                 {"params", json::array({
                     json{{"name", "edge"},   {"type", "integer"}, {"description", "the flange's end edge on the face to fold away from"}},
                     json{{"name", "length"}, {"type", "number"}, {"unit", "mm"}, {"default", 8}},
                     json{{"name", "body"},   {"type", "integer"}, {"default", -1}},
                 })}},
            json{{"name", "sm_unfold"}, {"summary", "Unfold every bend into a flat pattern (the first sheet face stays put)."}, {"params", json::array()}},
            json{{"name", "sm_refold"}, {"summary", "Fold an unfolded sheet back; cuts made while flat are carried into the folded part."},
                 {"params", json::array({ json{{"name", "unfold"}, {"type", "integer"}, {"description", "feature index returned by sm_unfold"}} })}},
            json{{"name", "chamfer"}, {"summary", "Chamfer measured edges of a body: edge ids, or `where` to pick the edges by what they are in the same call."},
                 {"params", json::array({
                     json{{"name", "edge"},     {"type", "integer|array"}, {"description", "one edge id, or an array of ids chamfered together in one feature"}},
                     json{{"name", "where"},    {"type", "object"}, {"description", "instead of `edge`: a select_topology filter (see fillet), resolved on the target body"}},
                     json{{"name", "distance"}, {"type", "number"}, {"unit", "mm"}, {"default", 1}, {"min", 0.01}},
                     json{{"name", "body"},     {"type", "integer"}, {"default", -1}, {"description", "target body; omit for the last body. edge id is resolved against THIS body."}},
                 })}},
            json{{"name", "hole"}, {"summary", "Drill a circular hole into the current body at (x,y) on a plane."},
                 {"params", json::array({
                     json{{"name", "diameter"}, {"type", "number"}, {"unit", "mm"}, {"default", 5}, {"min", 0.01}},
                     json{{"name", "depth"},    {"type", "number"}, {"unit", "mm"}, {"default", 10}, {"min", 0.01}},
                     json{{"name", "through"},  {"type", "boolean"}, {"default", false}},
                     json{{"name", "teardrop"}, {"type", "boolean"}, {"default", false}, {"description", "pointed 45 deg top for a bore lying horizontal on the bed (prints without support); ignored when the axis is near-vertical"}},
                     json{{"name", "layer_h"}, {"type", "number"}, {"unit", "mm"}, {"default", 0.2}, {"description", "print layer height the teardrop flat top is snapped UP to (its Z sits on a layer boundary, at least one layer above the circle); the flat may come out narrower than asked"}},
                     json{{"name", "teardrop_flat"}, {"type", "number"}, {"unit", "mm"}, {"default", 0}, {"description", "teardrop with a flat top of this width instead of a sharp point (0 = pointed). The 45 deg sides stay tangent to the circle; the width is capped at 0.8 x the radius"}},
                     json{{"name", "x"},        {"type", "number"}, {"unit", "mm"}, {"default", 0}, {"description", "in the sketch plane's frame (origin = describe_scene.modeling_origin), NOT world"}},
                     json{{"name", "y"},        {"type", "number"}, {"unit", "mm"}, {"default", 0}, {"description", "in the sketch plane's frame (origin = describe_scene.modeling_origin), NOT world"}},
                     json{{"name", "plane"},    {"type", "string"}, {"enum", json::array({"XY", "XZ", "YZ"})}, {"default", "XY"}},
                     json{{"name", "face"},     {"type", "integer"}, {"description", "a planar face id from query_topology: drill ON it (x,y from the face centre), and the hole follows that face when an earlier step is edited. Replaces plane."}},
                     json{{"name", "body"},     {"type", "integer"}, {"description", "the body that face is on; omit for the last"}},
                 })}},
            json{{"name", "hole_styled"}, {"summary", "Drill a hole with optional counterbore (style=1) or countersink (style=2) at (x,y) on a plane."},
                 {"params", json::array({
                     json{{"name", "diameter"},        {"type", "number"}, {"unit", "mm"}, {"default", 5}, {"min", 0.01}},
                     json{{"name", "depth"},           {"type", "number"}, {"unit", "mm"}, {"default", 10}, {"min", 0.01}},
                     json{{"name", "through"},         {"type", "boolean"}, {"default", true}},
                     json{{"name", "x"},               {"type", "number"}, {"unit", "mm"}, {"default", 0}, {"description", "in the sketch plane's frame (origin = describe_scene.modeling_origin), NOT world"}},
                     json{{"name", "y"},               {"type", "number"}, {"unit", "mm"}, {"default", 0}, {"description", "in the sketch plane's frame (origin = describe_scene.modeling_origin), NOT world"}},
                     json{{"name", "plane"},           {"type", "string"}, {"enum", json::array({"XY", "XZ", "YZ"})}, {"default", "XY"}},
                     json{{"name", "style"},           {"type", "integer"}, {"default", 0}, {"description", "0=simple, 1=counterbore, 2=countersink"}},
                     json{{"name", "cbore_diameter"},  {"type", "number"}, {"unit", "mm"}, {"default", 0}},
                     json{{"name", "cbore_depth"},     {"type", "number"}, {"unit", "mm"}, {"default", 0}},
                     json{{"name", "csink_diameter"},  {"type", "number"}, {"unit", "mm"}, {"default", 0}},
                     json{{"name", "csink_angle"},     {"type", "number"}, {"unit", "deg"}, {"default", 90}},
                     json{{"name", "standard"},        {"type", "string"}, {"default", ""}, {"description", "provenance designation, e.g. M6"}},
                     json{{"name", "bridge_layer_h"},  {"type", "number"}, {"unit", "mm"}, {"default", 0}, {"description", "counterbore only: >0 leaves two crossed sacrificial strips of this thickness (0.4 typical) under the ledge so a counterbore printed ledge-down bridges without support; marked in, drill the small bore through after printing"}},
                     json{{"name", "teardrop"},        {"type", "boolean"}, {"default", false}, {"description", "pointed 45 deg top for a horizontal bore"}},
                 })}},
            json{{"name", "hole_standard"}, {"summary", "Drill a standard clearance hole (ISO 273 / ANSI) at (x,y) on a plane. style: 0=simple, 1=counterbore, 2=countersink."},
                 {"params", json::array({
                     json{{"name", "designation"},  {"type", "string"}, {"description", "e.g. M6, 1/4-20; or \"M3 insert\" (M2..M8) for a blind heat-set insert pocket (hole diameter and default depth from the insert table; give depth to override; style ignored)"}},
                     json{{"name", "style"},        {"type", "integer"}, {"default", 0}},
                     json{{"name", "through"},      {"type", "boolean"}, {"default", true}},
                     json{{"name", "depth"},        {"type", "number"}, {"unit", "mm"}, {"default", 10}, {"min", 0.01}},
                     json{{"name", "x"},            {"type", "number"}, {"unit", "mm"}, {"default", 0}, {"description", "in the sketch plane's frame (origin = describe_scene.modeling_origin), NOT world"}},
                     json{{"name", "y"},            {"type", "number"}, {"unit", "mm"}, {"default", 0}, {"description", "in the sketch plane's frame (origin = describe_scene.modeling_origin), NOT world"}},
                     json{{"name", "plane"},        {"type", "string"}, {"enum", json::array({"XY", "XZ", "YZ"})}, {"default", "XY"}},
                 })}},
            json{{"name", "boolean"}, {"summary", "Combine two bodies: union | subtract (tool from target) | intersect. Subtract with clearance cuts a pocket for the tool with a fit gap; the tool body is unchanged."},
                 {"params", json::array({
                     json{{"name", "op"},        {"type", "string"}, {"enum", json::array({"union", "subtract", "intersect"})}, {"default", "subtract"}},
                     json{{"name", "target"},    {"type", "integer"}, {"default", 0}},
                     json{{"name", "tool"},      {"type", "integer"}, {"default", 1}},
                     json{{"name", "keep_tool"}, {"type", "boolean"}, {"default", false}},
                     json{{"name", "tolerance"}, {"type", "number"}, {"unit", "mm"}, {"default", 0}, {"description", "OCCT fuzzy value for near-coincident faces; not a gap"}},
                     json{{"name", "clearance"}, {"type", "number"}, {"unit", "mm"}, {"default", 0}, {"description", "subtract only: cut as if every face of the tool were moved out by this much. Bind with {\"bool_clearance\": expr}"}},
                 })}},
            json{{"name", "pattern"}, {"summary", "Replicate a body: linear (count along a plane axis at spacing) or circular (count over an angle about the plane normal)."},
                 {"params", json::array({
                     json{{"name", "circular"}, {"type", "boolean"}, {"default", false}},
                     json{{"name", "count"},    {"type", "integer"}, {"default", 3}, {"min", 1}},
                     json{{"name", "spacing"},  {"type", "number"}, {"unit", "mm"}, {"default", 10}, {"description", "linear step"}},
                     json{{"name", "dir"},      {"type", "integer"}, {"enum", json::array({0, 1})}, {"default", 0}, {"description", "linear axis: 0=plane X, 1=plane Y"}},
                     json{{"name", "angle"},    {"type", "number"}, {"unit", "deg"}, {"default", 360}, {"description", "circular total sweep"}},
                     json{{"name", "plane"},    {"type", "string"}, {"enum", json::array({"XY", "XZ", "YZ"})}, {"default", "XY"}},
                     json{{"name", "body"},     {"type", "integer"}, {"default", -1}, {"description", "target body; omit for the last body"}},
                     json{{"name", "features"}, {"type", "array"}, {"description", "FEATURE pattern: repeat what these earlier features (indices) did to the body, instead of copying the body. Then `axis`/`origin` replace plane/dir: linear = count x spacing along `axis` (+ `count2` x `spacing2` along `axis2` for a grid); circular = count over `angle` about the line through `origin` along `axis`"}},
                     json{{"name", "path_sketch"}, {"type", "integer"}, {"description", "feature pattern along a curve: sketch feature index; `spacing` is then an arc length along its entity `path_entity`, instance k = the features moved by path(k*spacing) - path(0)"}},
                     json{{"name", "path_entity"}, {"type", "integer"}, {"default", 0}},
                     json{{"name", "mirror"},   {"type", "boolean"}, {"default", false}, {"description", "feature pattern: reflect what the features did in the plane through `origin` with normal `axis`, instead of repeating it"}},
                     json{{"name", "axis"},     {"type", "array"}, {"description", "[x,y,z] direction (feature pattern); the plane normal when mirroring"}},
                     json{{"name", "origin"},   {"type", "array"}, {"description", "[x,y,z] a point on the rotation axis in model coordinates, like sketch coordinates (circular feature pattern)"}},
                     json{{"name", "axis2"},    {"type", "array"}, {"description", "[x,y,z] second grid direction (linear feature pattern)"}},
                     json{{"name", "count2"},   {"type", "integer"}, {"default", 1}, {"min", 1}},
                     json{{"name", "spacing2"}, {"type", "number"}, {"unit", "mm"}, {"default", 0}},
                 })}},
            json{{"name", "pattern_on_curve"}, {"summary", "Replicate a body along a sketch curve: `count` copies placed at equal-parameter points on the entity, each translated by (P_i - P_0)."},
                 {"params", json::array({
                     json{{"name", "count"},  {"type", "integer"}, {"default", 3}, {"min", 1}},
                     json{{"name", "sketch"}, {"type", "integer"}, {"description", "feature index of the sketch holding the guide curve"}},
                     json{{"name", "entity"}, {"type", "integer"}, {"description", "entity index of the guide curve within that sketch"}},
                     json{{"name", "body"},   {"type", "integer"}, {"default", -1}, {"description", "target body; omit for the last body"}},
                 })}},
            json{{"name", "shell"}, {"summary", "Hollow a body to a wall thickness (inward); optionally leave faces open: ids, or `where` to pick them by what they are (e.g. {\"normal\":\"+z\"} = the top face)."},
                 {"params", json::array({
                     json{{"name", "thickness"}, {"type", "number"}, {"unit", "mm"}, {"default", 1}, {"min", 0.01}},
                     json{{"name", "where"},     {"type", "object"}, {"description", "instead of `face`/`faces`: a select_topology face filter (normal, kind, radius, z, extreme, near)"}},
                     json{{"name", "face"},      {"type", "integer"}, {"default", -1}, {"description", "face id to leave open (query_topology); omit for a closed hollow"}},
                     json{{"name", "faces"},     {"type", "array"}, {"description", "several face ids to leave open"}},
                     json{{"name", "body"},      {"type", "integer"}, {"default", -1}, {"description", "target body; omit for the last body"}},
                 })}},
            json{{"name", "draft"}, {"summary", "Taper a body face by an angle about its base (pull direction +Z)."},
                 {"params", json::array({
                     json{{"name", "face"},  {"type", "integer"}, {"description", "face id to draft (query_topology)"}},
                     json{{"name", "faces"}, {"type", "array"}, {"description", "several face ids drafted together (instead of face)"}},
                     json{{"name", "pull"},  {"type", "array"}, {"description", "[x,y,z] pull direction (default +Z); with `neutral`"}},
                     json{{"name", "neutral"}, {"type", "array"}, {"description", "[x,y,z] a point on the neutral plane, which is perpendicular to the pull and stays put (default: the body's lowest Z)"}},
                     json{{"name", "angle"}, {"type", "number"}, {"unit", "deg"}, {"default", 5}},
                     json{{"name", "body"},  {"type", "integer"}, {"default", -1}, {"description", "target body; omit for the last body"}},
                 })}},
            json{{"name", "mirror"}, {"summary", "Mirror a body about a base plane. mode=new creates a mirrored copy; mode=add fuses the mirror back into the source."},
                 {"params", json::array({
                     json{{"name", "plane"},        {"type", "string"}, {"enum", json::array({"XY", "XZ", "YZ"})}, {"default", "XZ"}},
                     json{{"name", "mode"},         {"type", "string"}, {"enum", json::array({"new", "add"})},     {"default", "new"}},
                     json{{"name", "keep_original"},{"type", "boolean"}, {"default", true}, {"description", "when mode=new, keep the source body"}},
                     json{{"name", "body"},         {"type", "integer"}, {"default", -1}, {"description", "target body; omit for the last body"}},
                 })}},
            json{{"name", "transform"}, {"summary", "Move, rotate and/or uniformly scale a body (B-rep transform; scale about the pivot first, then rotate, then move). copy=true keeps the source and appends the transformed copy as a new body."},
                 {"params", json::array({
                     json{{"name", "body"},    {"type", "integer"}, {"default", -1}, {"description", "target body; omit for the last body"}},
                     json{{"name", "scale"},   {"type", "number"}, {"default", 1}, {"description", "uniform scale factor about the pivot (> 0)"}},
                     json{{"name", "dx"},      {"type", "number"}, {"unit", "mm"}, {"default", 0}},
                     json{{"name", "dy"},      {"type", "number"}, {"unit", "mm"}, {"default", 0}},
                     json{{"name", "dz"},      {"type", "number"}, {"unit", "mm"}, {"default", 0}},
                     json{{"name", "axis_x"},  {"type", "number"}, {"default", 0}},
                     json{{"name", "axis_y"},  {"type", "number"}, {"default", 0}},
                     json{{"name", "axis_z"},  {"type", "number"}, {"default", 1}},
                     json{{"name", "pivot_x"}, {"type", "number"}, {"unit", "mm"}, {"default", 0}},
                     json{{"name", "pivot_y"}, {"type", "number"}, {"unit", "mm"}, {"default", 0}},
                     json{{"name", "pivot_z"}, {"type", "number"}, {"unit", "mm"}, {"default", 0}},
                     json{{"name", "angle"},   {"type", "number"}, {"unit", "deg"}, {"default", 0}},
                     json{{"name", "copy"},    {"type", "boolean"}, {"default", false}},
                 })}},
            json{{"name", "use"}, {"summary", "Use / Project a sketch onto a plane, parent-linked: editing the source moves the projection; deleting the source is refused. Lines/points/splines project onto any plane, circles and arcs onto parallel planes only."},
                 {"params", json::array({
                     json{{"name", "source_sketch"}, {"type", "integer"}, {"description", "feature index of the sketch to project"}},
                     json{{"name", "plane"},  {"type", "string"}, {"default", "XY"}, {"description", "XY, XZ, YZ or datum:N"}},
                     json{{"name", "entities"}, {"type", "array"}, {"default", json::array()}, {"description", "entity indices of the source; empty = all"}}})}},
            json{{"name", "sketch3d"}, {"summary", "Create a free 3D curve through world-mm points (polyline, or a smooth spline). It makes no solid; use it as a Sweep path."},
                 {"params", json::array({
                     json{{"name", "points"}, {"type", "array"}, {"description", "[[x,y,z], ...], at least two"}},
                     json{{"name", "smooth"}, {"type", "boolean"}, {"default", false}},
                     json{{"name", "closed"}, {"type", "boolean"}, {"default", false}}})}},
            json{{"name", "new_document"}, {"summary", "Clear every feature and variable, to start a different part. Not a way to change something: edit the feature (set_feature_expr, sketch_edit). A design with anything in it is cleared only with discard_changes:true (undoable; fresh:true also forgets the undo history)."},
                 {"params", json::array({json{{"name", "discard_changes"}, {"type", "boolean"}, {"default", false}},
                                         json{{"name", "fresh"}, {"type", "boolean"}, {"default", false}}})}},
            json{{"name", "ui_option"}, {"summary", "Switch a Design UI option: imgui_tree = draw the feature tree on the canvas (ImGui) instead of the side panel; imgui_ribbon = draw the tool ribbon on the canvas instead of the wx toolbar groups; imgui_menu = the right-click offer as an ImGui popup; imgui_topbar = the row above the viewport (document actions, toolbox, Commit, Confirm/Cancel) drawn on the canvas instead of the wx row."},
                 {"params", json::array({
                     json{{"name", "name"},  {"type", "string"}, {"enum", json::array({"imgui_tree", "imgui_ribbon", "imgui_menu"})}},
                     json{{"name", "value"}, {"type", "boolean"}, {"default", false}}})}},
            json{{"name", "plane"}, {"summary", "Create a datum plane: offset (mm) from base 0=XY, 1=XZ, 2=YZ or 3+N = Nth earlier datum, optional tilt (deg) about axis. Sketch on it with sketch_begin plane=datum:N. type: offset | on_face | at_angle (edge, angle) | midplane (face, face2) | tangent (cylindrical face, angle) | two_edges (edge, edge2); face/edge ids from query_topology, body/body2/edge_body/edge2_body default the last body."},
                 {"params", json::array({
                     json{{"name", "base"},   {"type", "integer"}, {"default", 0}},
                     json{{"name", "offset"}, {"type", "number"}, {"unit", "mm"}, {"default", 0}},
                     json{{"name", "tilt"},   {"type", "number"}, {"unit", "deg"}, {"default", 0}},
                     json{{"name", "axis"},   {"type", "integer"}, {"default", 0}}})}},
            json{{"name", "axis"}, {"summary", "Create a datum axis (reference line): two points, face normal, cylinder centreline, plane intersection, or along edge."},
                 {"params", json::array({
                     json{{"name", "type"},     {"type", "string"}, {"enum", json::array({"two_points", "face_normal", "cylinder", "plane_intersection", "along_edge"})}, {"default", "two_points"}},
                     json{{"name", "p1"},       {"type", "array"}, {"default", json::array({0,0,0})}, {"description", "first point [x,y,z] for two_points"}},
                     json{{"name", "p2"},       {"type", "array"}, {"default", json::array({0,0,10})}, {"description", "second point [x,y,z] for two_points"}},
                     json{{"name", "body"},     {"type", "integer"}, {"default", -1}, {"description", "body for face/edge refs"}},
                     json{{"name", "face"},     {"type", "integer"}, {"default", -1}, {"description", "face id (query_topology) for face_normal/cylinder"}},
                     json{{"name", "edge"},     {"type", "integer"}, {"default", -1}, {"description", "edge id (query_topology) for along_edge"}},
                     json{{"name", "plane_a"},  {"type", "integer"}, {"default", -1}, {"description", "first datum plane feature index for plane_intersection"}},
                     json{{"name", "plane_b"},  {"type", "integer"}, {"default", -1}, {"description", "second datum plane feature index for plane_intersection"}},
                 })}},
            json{{"name", "coordsys"}, {"summary", "Create a datum coordinate system (origin + orthonormal axes). PointWorld aligns to world; FaceAndDirection uses a face for Z and an edge/hint for X."},
                 {"params", json::array({
                     json{{"name", "type"},      {"type", "string"}, {"enum", json::array({"point_world", "face_and_direction"})}, {"default", "point_world"}},
                     json{{"name", "point"},     {"type", "array"}, {"default", json::array({0,0,0})}, {"description", "origin [x,y,z] for point_world"}},
                     json{{"name", "body"},      {"type", "integer"}, {"default", -1}, {"description", "body for face/edge refs"}},
                     json{{"name", "face"},      {"type", "integer"}, {"default", -1}, {"description", "face id (query_topology) for Z axis"}},
                     json{{"name", "edge"},      {"type", "integer"}, {"default", -1}, {"description", "edge id (query_topology) for X axis hint"}},
                     json{{"name", "x_hint"},    {"type", "array"}, {"default", json::array({1,0,0})}, {"description", "fallback X direction hint if no edge given"}},
                 })}},
            json{{"name", "helix"}, {"summary", "Create a helical curve (consumed by sweep as a path to build springs/coils/augers). pitch = axial rise per turn. left_handed flips the winding. taper_deg != 0 gives a conical helix."},
                 {"params", json::array({
                     json{{"name", "radius"},      {"type", "number"}, {"unit", "mm"},  {"default", 10}, {"min", 0.01}},
                     json{{"name", "pitch"},       {"type", "number"}, {"unit", "mm"},  {"default", 5},  {"min", 0.01}},
                     json{{"name", "height"},      {"type", "number"}, {"unit", "mm"},  {"default", 20}, {"min", 0.01}},
                     json{{"name", "left_handed"}, {"type", "boolean"}, {"default", false}},
                     json{{"name", "taper_deg"},   {"type", "number"}, {"unit", "deg"}, {"default", 0}},
                     json{{"name", "plane"},       {"type", "string"}, {"enum", json::array({"XY", "XZ", "YZ"})}, {"default", "XY"}},
                 })}},
            json{{"name", "thicken"}, {"summary", "Offset a face of a body by a wall thickness, producing a new thin solid body."},
                 {"params", json::array({
                     json{{"name", "body"},      {"type", "integer"}, {"default", -1}, {"description", "target body; omit for the last body"}},
                     json{{"name", "face"},      {"type", "integer"}, {"description", "face id to thicken (query_topology)"}},
                     json{{"name", "thickness"}, {"type", "number"}, {"unit", "mm"}, {"default", 2}, {"min", 0.01}},
                     json{{"name", "flip"},      {"type", "boolean"}, {"default", false}},
                 })}},
            json{{"name", "split"}, {"summary", "Split a body along the plane of a picked face."},
                 {"params", json::array({
                     json{{"name", "body"},      {"type", "integer"}, {"default", -1}, {"description", "target body; omit for the last body"}},
                     json{{"name", "face_body"}, {"type", "integer"}, {"default", -1}, {"description", "body that owns the face; -1 = target"}},
                     json{{"name", "face"},      {"type", "integer"}, {"description", "face id to split along (query_topology)"}},
                     json{{"name", "keep_upper"},{"type", "boolean"}, {"default", true}},
                     json{{"name", "keep_lower"},{"type", "boolean"}, {"default", true}},
                 })}},
             json{{"name", "project"}, {"summary", "Project edges of a solid onto a sketch plane, producing a new sketch feature."},
                  {"params", json::array({
                      json{{"name", "source_body"}, {"type", "integer"}, {"default", -1}, {"description", "body owning the edges; -1 = last body"}},
                      json{{"name", "face"},        {"type", "integer"}, {"default", -1}, {"description", "global face id on the source body; when set, all its edges are projected"}},
                      json{{"name", "edges"},       {"type", "array"}, {"default", json::array()}, {"description", "global edge ids to project; empty => project the face"}},
                      json{{"name", "plane"},       {"type", "string"}, {"default", "XY"}, {"description", "target sketch plane (XY/XZ/YZ)"}},
                  })}},
             json{{"name", "delete_face"}, {"summary", "Remove faces from a solid, healing the gap via OCCT defeaturing."},
                  {"params", json::array({
                      json{{"name", "body"},  {"type", "integer"}, {"default", -1}, {"description", "target body; omit for the last body"}},
                      json{{"name", "faces"}, {"type", "array"}, {"description", "global face ids to delete"}},
                  })}},
            json{{"name", "bridge"}, {"summary", "Build a cubic-Bezier G1 bridge (BSpline) between two sketch-entity endpoints within a sketch feature."},
                  {"params", json::array({
                      json{{"name", "sketch"}, {"type", "integer"}, {"description", "sketch feature index"}},
                      json{{"name", "ent_a"},  {"type", "integer"}, {"description", "first entity index within the sketch"}},
                      json{{"name", "end_a"},  {"type", "integer"}, {"enum", json::array({0, 1})}, {"default", 1}, {"description", "0 = start/p0 side, 1 = end/p1 side"}},
                      json{{"name", "ent_b"},  {"type", "integer"}, {"description", "second entity index within the sketch"}},
                      json{{"name", "end_b"},  {"type", "integer"}, {"enum", json::array({0, 1})}, {"default", 0}, {"description", "0 = start/p0 side, 1 = end/p1 side"}},
                  })}},
            json{{"name", "tie_rod"}, {"summary", "Anti-warp tie bar: a steel U-channel (standard stock, cut to length, laid upside down so its legs sit in two narrow grooves) with a flat steel plate on its edge at each end, taped together before printing and dropped into an open-topped cavity in one short pause at pause_height_mm (commit adds the pause to the plate). The plates bear on the end walls (print those solid) and the shrinking part squeezes them against the bar. The bar is centred on the picked end face and runs along its normal to the far side, or stops before an earlier bar (an L takes one in each arm). Meant for 100..350 mm."},
                  {"params", json::array({
                      json{{"name", "face"},         {"type", "integer"}, {"description", "face id of a flat upright end face"}},
                      json{{"name", "body"},         {"type", "integer"}, {"default", -1}, {"description", "body of that face; omit for the last body"}},
                      json{{"name", "floor"},        {"type", "number"}, {"unit", "mm"}, {"default", 1.5}},
                      json{{"name", "end_wall"},     {"type", "number"}, {"unit", "mm"}, {"default", 8}},
                      json{{"name", "bar_width"},    {"type", "number"}, {"unit", "mm"}, {"default", 10}, {"min", 4}, {"max", 20}, {"description", "bar across (horizontal)"}},
                      json{{"name", "bar_height"},   {"type", "number"}, {"unit", "mm"}, {"default", 10}, {"min", 4}, {"max", 20}, {"description", "U-channel height; it goes in upside down (legs down)"}},
                      json{{"name", "bar_wall"},     {"type", "number"}, {"unit", "mm"}, {"default", 1.5}, {"min", 0.8}, {"max", 4}, {"description", "steel wall of the U; the legs sit in two narrow grooves with a plastic rib between them"}},
                      json{{"name", "plate_width"},  {"type", "number"}, {"unit", "mm"}, {"default", 25}, {"min", 10}, {"max", 40}, {"description", "end plate across (horizontal); it stands on its edge"}},
                      json{{"name", "plate_height"}, {"type", "number"}, {"unit", "mm"}, {"default", 10}, {"min", 6}, {"max", 30}},
                      json{{"name", "plate_thickness"}, {"type", "number"}, {"unit", "mm"}, {"default", 5}, {"min", 2}, {"max", 10}, {"description", "along the bar"}},
                      json{{"name", "xy_clearance"}, {"type", "number"}, {"unit", "mm"}, {"default", 0.25}, {"min", 0}, {"max", 1}},
                      json{{"name", "z_clearance"},  {"type", "number"}, {"unit", "mm"}, {"default", 0.2}, {"min", 0}, {"max", 1}},
                      json{{"name", "relief"},       {"type", "number"}, {"unit", "mm"}, {"default", 0}, {"description", "extra pocket length on the bar side of each plate"}},
                      json{{"name", "offset"},       {"type", "number"}, {"unit", "mm"}, {"default", 0}, {"description", "bar axis sideways from the middle of the end face"}},
                  })}},
            json{{"name", "rib"}, {"summary", "Grow a thin rib wall (stiffener) from an open Line sketch entity, fused to a body."},
                  {"params", json::array({
                      json{{"name", "sketch"},    {"type", "integer"}, {"description", "sketch feature index holding the open line"}},
                      json{{"name", "entity"},    {"type", "integer"}, {"description", "entity index of the open Line within the sketch"}},
                      json{{"name", "thickness"}, {"type", "number"}, {"unit", "mm"}, {"default", 2}, {"min", 0.01}},
                      json{{"name", "depth"},     {"type", "number"}, {"unit", "mm"}, {"default", 10}, {"min", 0.01}},
                      json{{"name", "body"},      {"type", "integer"}, {"default", -1}, {"description", "target body; omit for the last body"}},
                  })}},
            json{{"name", "surface_extrude"}, {"summary", "Extrude a sketch wire with no end caps -> an open sheet body."},
                  {"params", json::array({
                      json{{"name", "sketch"},  {"type", "integer"}, {"description", "sketch feature index"}},
                      json{{"name", "distance"},{"type", "number"}, {"unit", "mm"}, {"default", 10}, {"min", 0.01}},
                  })}},
            json{{"name", "surface_revolve"}, {"summary", "Revolve a sketch wire with no caps -> an open sheet body."},
                  {"params", json::array({
                      json{{"name", "sketch"},  {"type", "integer"}, {"description", "sketch feature index"}},
                      json{{"name", "angle"},   {"type", "number"}, {"unit", "deg"}, {"default", 360}},
                      json{{"name", "axis"},    {"type", "integer"}, {"enum", json::array({0, 1})}, {"default", 0}},
                  })}},
            json{{"name", "mate"}, {"summary", "Mate two bodies: transform the moving body (cs_b) so its connector lands on the fixed one (cs_a). kind: 0=Fastened, 1=Planar, 2=Revolute, 3=Slider, 4=Cylindrical. Motion: bind mate_angle (revolute) or mate_offset (slider) with set_feature_expr to a variable, then step it with sweep_variable (bbox/interference per step) or set_variable."},
                 {"params", json::array({
                     json{{"name", "kind"},    {"type", "integer"}, {"default", 0}, {"description", "0=Fastened (rigid), 1=Planar (normal only), 2=Revolute (free rotation about axis), 3=Slider (free translation along axis), 4=Cylindrical (free rotation+translation)"}},
                     json{{"name", "cs_a"},    {"type", "integer"}, {"description", "feature index of the fixed CoordSys (mate connector A)"}},
                     json{{"name", "cs_b"},    {"type", "integer"}, {"description", "feature index of the CoordSys on the body that moves"}},
                     json{{"name", "offset"},  {"type", "number"}, {"unit", "mm"}, {"default", 0}},
                     json{{"name", "angle"},   {"type", "number"}, {"unit", "deg"}, {"default", 0}},
                     json{{"name", "flip"},    {"type", "boolean"}, {"default", false}},
                 })}},
            json{{"name", "check_interference"}, {"summary", "Solid bodies that overlap, as {body_a, body_b, volume}. Read-only; bodies that merely touch enclose no volume and are not reported."},
                 {"params", json::array({
                     json{{"name", "min_volume"}, {"type", "number"}, {"unit", "mm^3"}, {"default", 1e-6}, {"description", "overlap volume above which a pair counts as interfering"}},
                 })}},
            json{{"name", "query_topology"}, {"summary", "Measured faces (centroid/normal/cylinder) and edges (length/circle) of a body."},
                 {"params", json::array({
                     json{{"name", "body"}, {"type", "integer"}, {"default", 0}},
                 })}},
            json{{"name", "measure"}, {"summary", "Distance (and angle, when both have direction) between two refs {face|edge|point} on a body."},
                 {"params", json::array({
                     json{{"name", "body"}, {"type", "integer"}, {"default", 0}},
                     json{{"name", "a"}, {"type", "object"}},
                     json{{"name", "b"}, {"type", "object"}},
                 })}},
            json{{"name", "mass_properties"}, {"summary", "Volume / surface area / centre of mass / inertia tensor of a body."},
                 {"params", json::array({
                     json{{"name", "body"}, {"type", "integer"}, {"default", 0}},
                 })}},
            json{{"name", "slice_body"}, {"summary", "Cross-section of a body by a base plane at an offset (sections-as-evidence); returns ordered world contours, each flagged closed/open."},
                 {"params", json::array({
                     json{{"name", "body"}, {"type", "integer"}, {"default", 0}},
                     json{{"name", "plane"}, {"type", "string"}, {"enum", json::array({"XY", "XZ", "YZ"})}, {"default", "XY"}},
                     json{{"name", "offset"}, {"type", "number"}, {"unit", "mm"}, {"default", 0}},
                 })}},
            json{{"name", "import_step"}, {"summary", "Import a STEP file as native B-rep bodies (the reference part to measure). Other CAD files (.sldprt .f3d .ipt .CATPart .FCStd .3dm .igs .sat) are converted to STEP first by the external cadmpeg tool when it is installed."},
                 {"params", json::array({
                     json{{"name", "path"}, {"type", "string"}},
                 })}},
            json{{"name", "import_mesh"}, {"summary", "Convert a triangle mesh (STL/OBJ) into an editable B-rep body. Reports whether the result is a real solid or an open shell, and why."},
                 {"params", json::array({
                     json{{"name", "path"}, {"type", "string"}},
                     json{{"name", "tolerance"}, {"type", "number"}, {"default", 0.01}},
                     json{{"name", "merge_angle_deg"}, {"type", "number"}, {"default", 5.0}},
                 })}},
            json{{"name", "validate_against"}, {"summary", "Volume + bbox/centroid + surface deviation (max/mean/rms mm) of a body vs a reference {step:path|body:id} (the RE acceptance metric)."},
                 {"params", json::array({
                     json{{"name", "body"}, {"type", "integer"}, {"default", 0}},
                     json{{"name", "reference"}, {"type", "object"}},
                 })}},
            json{{"name", "inspect_design"}, {"summary", "One-call state of the design: features, bodies (bbox, faces/edges, volume, area, centre of mass), variables, error feature, undo/redo depth, whether a sketch is open."},
                 {"params", json::array({
                     json{{"name", "measure"}, {"type", "boolean"}, {"default", true}, {"description", "false skips the per-body mass properties"}},
                 })}},
            json{{"name", "sketch_constrain"}, {"summary", "Add geometric constraints and dimensions to the open sketch; each is solved on its own and an inconsistent one is rejected alone (named in `rejected`). Entity refs are indices from sketch_add; points are \"3.start\", \"3.end\", \"3.center\", \"origin\"."},
                 {"params", json::array({
                     json{{"name", "atomic"}, {"type", "boolean"}, {"default", true}, {"description", "true: all constraints are solved as one system, all or nothing; false: each on its own, conflicting ones rejected alone"}},
                     json{{"name", "constraints"}, {"type", "array"}, {"description", "[{type, a, b, c, value, orientation}]. types: coincident, horizontal|vertical (one line), horizontal_points|vertical_points, distance (value mm, orientation aligned|horizontal|vertical), fix, lock_x, lock_y, equal, parallel, perpendicular, collinear, tangent, concentric, midpoint (point a, line b), symmetric (points a,b about line c), symmetric_x|symmetric_y, point_on_line, point_on_object, radius, diameter (value mm), angle (two lines, value deg)"}},
                 })}},
            json{{"name", "export"}, {"summary", "Write the design's bodies to a STEP, IGES, STL (binary) or OBJ file (absolute path under $HOME or /tmp; ORCA_CAD_MCP_ALLOW overrides the roots). The project itself is `save`."},
                 {"params", json::array({
                     json{{"name", "path"},   {"type", "string"}},
                     json{{"name", "format"}, {"type", "string"}, {"enum", json::array({"step", "iges", "stl", "obj"})}, {"description", "default: from the path's extension; a mismatch is refused"}},
                     json{{"name", "bodies"}, {"type", "array"}, {"description", "[body ids] to export; default all"}},
                     json{{"name", "weld"}, {"type", "boolean"}, {"description", "fuse the chosen bodies into one solid before writing"}},
                     json{{"name", "rotate"}, {"type", "array"}, {"description", "[rx, ry, rz] degrees about each body's centre (print orientation)"}},
                     json{{"name", "drop_to_bed"}, {"type", "boolean"}, {"description", "set each body's lowest point on z=0"}},
                     json{{"name", "plate"}, {"type", "object"}, {"description", "{gap: mm}: lay the bodies out in a row on the bed, dropped to z=0"}},
                 })}},
            json{{"name", "undo"}, {"summary", "Undo the last feature-level change (one step per user action). ok is true even when there was nothing to undo; check `did`. Not a way to start over: the third undo in a row is refused (to change something, edit the feature)."},
                 {"params", json::array({json{{"name", "discard_changes"}, {"type", "boolean"}, {"default", false}, {"description", "only when the user wants more than two steps undone"}}})}},
            json{{"name", "redo"}, {"summary", "Redo the last undone change."},
                 {"params", json::array()}},
            json{{"name", "batch"}, {"summary", "Run several tool calls in one turn. Stops at the first error, or when time_budget_s (default 30) is used up, and (rollback=true) restores the features and variables it started with. Sketch-session calls are not rolled back, so commit sketches inside the batch."},
                 {"params", json::array({
                     json{{"name", "commands"}, {"type", "array"}, {"description", "[{command: <tool name>, params: {...}}, ...], at most 10000"}},
                     json{{"name", "rollback"}, {"type", "boolean"}, {"default", true}},
                     json{{"name", "verbose"},  {"type", "boolean"}, {"default", true}, {"description", "false returns only ok per step"}},
                 })}},
        })},
    };
}

// A body's id that outlives re-indexing: the feature that made it and which of that feature's bodies it is ("f3.0"). Booleans,
// undo and deletes shift body INDICES; the recompute carries colour, name and every feature's body reference by this identity,
// so a caller that keeps the id keeps the body. It changes only when the history is reordered or the maker is deleted.
int body_by_name(const CadDocument& doc, const std::string& name);   // defined with the other body helpers

std::string body_stable_id(const CadDocument& doc, int i)
{
    int ord = 0;
    for (int j = 0; j < i; ++j)
        if (doc.bodies[j].source_feature == doc.bodies[i].source_feature) ++ord;
    return "f" + std::to_string(doc.bodies[i].source_feature) + "." + std::to_string(ord);
}

json describe_scene(DesignPanel* panel)
{
    CadDocument& doc = panel->mcp_doc();

    json features = json::array();
    for (size_t i = 0; i < doc.features.size(); ++i) {
        const CadFeature& f = doc.features[i];
        json row{
            {"index", int(i)}, {"type", feature_type_name(f.type)},
            {"name", f.name}, {"enabled", f.enabled}};
        if (f.attach_face >= 0) row["attached_to"] = json{{"body", f.attach_body}, {"face", f.attach_face}};   // a sketch riding a face
        features.push_back(std::move(row));
    }

    json bodies = json::array();
    for (size_t i = 0; i < doc.bodies.size(); ++i) {
        // The user's name when the body has one, the derived maker name otherwise — the same
        // rule the Bodies row shows, so a driver and a person read the same thing.
        json b{{"index", int(i)},
               {"id", body_stable_id(doc, int(i))},
               {"name", doc.bodies[i].has_user_name ? doc.bodies[i].user_name : doc.bodies[i].name},
               {"user_name", doc.bodies[i].has_user_name},
               {"has_color", doc.bodies[i].has_color}};
        // Per-body bbox/centre from the already-tessellated display meshes.
        if (i < doc.display_body_meshes.size() && !doc.display_body_meshes[i].empty()) {
            BoundingBoxf3 bb = doc.display_body_meshes[i].bounding_box();
            b["bbox"] = json{{"min", {bb.min.x(), bb.min.y(), bb.min.z()}},
                             {"max", {bb.max.x(), bb.max.y(), bb.max.z()}}};
            Vec3d c = bb.center();
            b["center"] = {c.x(), c.y(), c.z()};
        }
        bodies.push_back(std::move(b));
    }

    return json{
        {"modeling_origin", {doc.modeling_origin.x(), doc.modeling_origin.y(), doc.modeling_origin.z()}},
        {"features", std::move(features)},
        {"bodies", std::move(bodies)},
        {"error", doc.error},
        // Pass this back as "generation" on any call that takes a face or edge id and the call
        // is refused if the topology has moved on. See the note on the dispatcher.
        {"generation", doc.topo_generation},
    };
}

// --- Measure layer (read-only "evidence" half of the RE loop) ------------------
inline json vec3(const Vec3d& v) { return json::array({v.x(), v.y(), v.z()}); }

// Shared Build helpers.
// Compact descriptors for the methods the hand-written core above does not list. {name, type, description}.
struct P { const char* n; const char* t; const char* d; };
json compact_tool(const char* name, const char* summary, std::initializer_list<P> ps)
{
    json a = json::array();
    for (const P& p : ps) a.push_back(json{{"name", p.n}, {"type", p.t}, {"description", p.d}});
    return json{{"name", name}, {"summary", summary}, {"params", a}};
}

json describe_tools()
{
    json out = describe_tools_core();
    json& tools = out["tools"];
    const P kEnt{"entities", "array", "[{type:line|circle|arc|ellipse|spline|point, ...}] or indices of existing entities"};
    for (json& t : std::vector<json>{
        compact_tool("sketch_begin", "Open a sketch on a plane (XY, XZ, YZ or datum:N). Every plane passes through modeling_origin (see describe_scene), so sketch coordinates are relative to the bed centre. Only one sketch is open at a time.", {{"plane", "string", "XY|XZ|YZ|datum:N"}, {"face", "integer", "instead of plane: sketch on this planar face id (query_topology); the sketch follows the face through upstream edits"}, {"body", "integer", "body of the face, default last"}}),
        compact_tool("sketch_add", "Add entities to the open sketch. Auto-inferred exact relations (coincident joints, H/V, origin) unless infer:false.", {
            {"entities", "array", "[{type:line,p0,p1}|{type:circle,center,radius}|{type:arc,center,radius,start_angle,end_angle}|{type:point,p}...]"},
            {"type", "string", "single-entity shorthand"}, {"rect", "array", "[x0,y0,x1,y1] rectangle shorthand"},
            {"shape", "string", "rounded_rect {rect, radius} | slot {p0, p1, width} | trapezoid {base:[x0,x1], y, top_width, height, top_x0?}: closed outline, exact geometry, auto-constrained"},
            {"construction", "boolean", "add as construction geometry"}, {"infer", "boolean", "default true; false adds geometry only, so your own constraints are not rejected as redundant"}}),
        compact_tool("sketch_commit", "Close the open sketch into a Sketch feature; returns sketch_index, to hand to extrude/revolve/sweep/loft.", {}),
        compact_tool("sketch_cancel", "Discard the open sketch.", {}),
        compact_tool("sketch_edit", "Reopen a committed entity sketch for editing (what a double-click on its tree row does). Its formulas and names follow the constraints the edit moves.", {{"sketch", "integer", "Sketch feature index"}}),
        compact_tool("sketch_select", "Select sketch entities by index.", {kEnt}),
        compact_tool("sketch_delete", "Delete the selected (or given) sketch entities.", {kEnt}),
        compact_tool("sketch_construction", "Toggle construction on the selected (or given) entities.", {kEnt}),
        compact_tool("sketch_offset", "Offset the selected entities by a distance.", {{"distance", "number", "mm, signed"}}),
        compact_tool("sketch_mirror", "Mirror the selected entities about a line entity.", {{"axis", "integer", "line entity index to mirror about"}}),
        compact_tool("sketch_describe", "Entities, constraints, degrees of freedom and solve state of the open sketch.", {}),
        compact_tool("sketch_validate", "Check the open sketch for open loops / overlaps before it is used as a profile.", {}),
        compact_tool("sketch_heal", "Repair small gaps and duplicate entities in the open sketch.", {}),
        compact_tool("sketch_set_value", "Set the dimension of the current selection: a line's length, a circle's diameter, an arc's radius, an angle, or the distance between two entities.", {{"value", "number", "mm or degrees"}}),
        compact_tool("list_verbs", "The GUI's tool vocabulary: every verb with its enabled state for the current selection.", {{"applicable_only", "boolean", "hide verbs that do not apply"}}),
        compact_tool("run_verb", "Fire a GUI tool verb as the toolbar would. Opens its card, so it is not batchable.", {{"verb", "string", "verb id from list_verbs"}}),
        compact_tool("set_variable", "Create or change a named variable (expression, units-free mm).", {{"name", "string", ""}, {"expr", "string", "number or expression"}}),
        compact_tool("set_parameter", "Same as set_variable, and says how many features the change rebuilt (recomputed) and how many came from the cache (restored).", {{"name", "string", ""}, {"expr", "string", "number or expression"}}),
        compact_tool("list_commands", "Every tool and every ribbon verb with whether it can run now and, if not, why. filter = a substring of the name.", {{"filter", "string", "optional substring"}}),
        compact_tool("execute", "Run a tool by name or a ribbon verb by id (see list_commands). verbose:false returns only ok and the error.", {{"command", "string", "tool name or verb id"}, {"params", "object", "that command's parameters"}, {"verbose", "boolean", "default true"}}),
        compact_tool("sweep_variable", "Regression run: set a variable to each of `values`, rebuild, record volume / size / interferences and check them against `expect` ({bodies, volume_min, volume_max, size_min, size_max, no_interference}). The design is restored afterwards.", {{"name", "string", "variable"}, {"values", "array", "expressions or numbers"}, {"expect", "object", "optional limits"}}),
        compact_tool("select_topology", "Find faces or edges by what they are, not by id: where {normal '+z'|[x,y,z], kind planar|cylindrical|line|circle, radius/radius_min/radius_max, length_min/length_max, parallel x|y|z, z, extreme max_z|min_x.., near [x,y,z]}. Returns ids with the generation they are good for; use them before the next rebuild (fillet, chamfer, hole...).", {{"body", "integer", "body index, id or name"}, {"type", "string", "face|edge"}, {"where", "object", "filters"}, {"limit", "integer", "default 200"}}),
        compact_tool("support_fin", "A breakaway support fin against a near-vertical planar face (the Support Fins technique): a thin wall standing off the face by gap, plus horizontal one-layer tines crossing the gap into the part, fused to it. Parameters: gap 0.2, thickness 1.2, tine_width 0.6, tine_height 0.2, tine_reach 0.5, tine_rows 5, tines_per_row 2, margin 1.", {{"face", "integer", "face id (select_topology)"}, {"body", "integer", "body index, id or name; default last"}, {"gap", "number", "mm"}, {"thickness", "number", "mm"}, {"tine_rows", "integer", ""}}),
        compact_tool("job_status", "Any tool call with async:true in its params answers at once with a job id and runs in the background; this returns {state: running|done, elapsed_s, reply}. Answered even while the app is busy with the job.", {{"job", "string", "job id from the async call"}}),
        compact_tool("name_dimension", "Name a sketch dimension (index from sketch_dimensions); set_feature_expr then takes field \"dim:<name>\". name \"\" removes it. Names are positions: deleting a constraint from the sketch shifts the ones after it.", {{"sketch", "integer", "Sketch feature index"}, {"index", "integer", "dimension index"}, {"name", "string", "letters, digits, _"}}),
        compact_tool("min_distance", "Shortest distance between two bodies and the closest points; b can be tried at a hypothetical offset (move_b) without changing anything.", {{"a", "integer", "body index or name"}, {"b", "integer", "body index or name"}, {"move_b", "array", "[dx,dy,dz] mm"}}),
        compact_tool("analyze_printability", "Overhang area and levels (a flat pocket ceiling shows as one level), bed contact, height and disconnected solids of a body in a print orientation. rotate [rx,ry,rz] deg; the body rests on its lowest point.", {{"body", "integer", "body index or name"}, {"rotate", "array", "[rx,ry,rz] deg"}, {"overhang_angle", "number", "deg from vertical, default 45"}, {"bridge_max", "number", "mm a flat roof may span before a warning, default 20"}, {"layer_h", "number", "mm, layer height used in the suggestions; default: document variable print_layer_h, else 0.4"}, {"line_width", "number", "mm, extrusion line width for the wall check; default: document variable print_line_w, else 1.05 x print_nozzle, else 0.4"}, {"clearance", "number", "mm, minimum gap between fitted bodies on every axis (also the default of the two below when given); default 0.3 for the fix and rotated analyses"}, {"clearance_xy", "number", "mm, horizontal gap needed, default 0.2"}, {"clearance_z", "number", "mm, vertical gap needed (layers), default 0.25"}}),
        compact_tool("apply_print_fix", "Apply the automatic fix of a Print check note: analyse `body` (rotate identity), pick the first note of `kind` (or `index`) that has a fix, run it through the verb dispatcher and return {ok, applied_label, steps, remaining}. Refuses when the note has no fix.", {{"body", "integer", "body index or name"}, {"kind", "string", "note kind (vertical_edge, base_corner, warp_risk, tight_pair, ...)"}, {"index", "integer", "note index in the analysis' notes instead of kind"}, {"alt", "integer", "1 = the note's alternative fix (fix2, e.g. warp_risk: round the corners instead of mouse ears); default 0"}}),
        compact_tool("rename_body", "Give a body a name. Verbs that take `body` then accept the name as well as the index (extrude, hole, pattern, fillet, boolean...).", {{"body", "integer", "body index"}, {"name", "string", "unique name"}}),
        compact_tool("set_body_visible", "Show or hide a body in the viewport (the eye in the Bodies list). Display only.", {{"body", "integer", "body id"}, {"visible", "boolean", "default true"}}),
        compact_tool("isolate_body", "Hide every body but this one; with no body (or show_all:true) show them all again.", {{"body", "integer", "body id"}, {"show_all", "boolean", ""}}),
        compact_tool("set_body_color", "Colour a body and/or make it translucent. color '#rrggbb' or [r,g,b]; opacity 0..1. Display only.", {{"body", "integer", "body id"}, {"color", "string", "#rrggbb"}, {"opacity", "number", "0..1"}}),
        compact_tool("set_body_opacity", "Same as set_body_color; use opacity to see through a body.", {{"body", "integer", "body id"}, {"opacity", "number", "0..1"}}),
        compact_tool("explode", "Spread the bodies apart from the middle of the whole by distance mm to see inside an assembly; 0 puts them back. Display only, but a mesh committed to the plate while exploded ships exploded.", {{"distance", "number", "mm"}}),
        compact_tool("section_set", "Section view: cut the model at z = offset and keep the lower or upper half. on:false removes it.", {{"on", "boolean", "default true"}, {"offset", "number", "z in mm (default: mid height)"}, {"side", "string", "lower|upper"}}),
        compact_tool("list_fields", "The field names set_feature_expr accepts; with feature, that feature's current values, a sketch's dimensions, and what is bound.", {{"feature", "integer", "optional feature index"}}),
        compact_tool("set_feature_expr", "Set one value of an existing feature, or bind it to a formula, and recompute: the way to change a part, the other features stay. expr is a number (\"8\") or a formula; field is a name from list_fields {feature}, or dim:<n> for a sketch dimension. An unknown field or a failing expression is refused and the document is left as it was.", {{"feature", "integer", "feature index"}, {"field", "string", "field name"}, {"expr", "string", ""}}),
        compact_tool("sweep", "Sweep a profile sketch along a path sketch.", {{"profile", "integer", "Sketch feature index"}, {"path", "integer", "Sketch feature index"}, {"boolean", "string", "new|union|subtract|intersect"}}),
        compact_tool("primitive", "A box, cylinder, sphere, cone or torus in one call (a Sketch + Extrude/Revolve underneath, so it stays editable). Sizes in mm; radius or diameter.",
                     {{"shape", "string", "box|cylinder|sphere|cone|torus"}, {"at", "array", "[x,y,z] centre of the base (box, cylinder, cone) or of the shape (sphere, torus); default the origin"},
                      {"width", "number", "box x"}, {"depth", "number", "box y"}, {"height", "number", "box, cylinder, cone z"},
                      {"radius", "number", "cylinder, cone base, sphere; torus ring centre line (or diameter)"}, {"radius2", "number", "cone top radius, 0 = a point (or diameter2)"},
                      {"tube_radius", "number", "torus tube (or tube_diameter)"}, {"boolean", "string", "new|union|subtract|intersect"}, {"body", "integer", "target body for union/subtract"}}),
        compact_tool("stitch", "Join two sheet bodies that meet along an edge into one (Boolean union with a fuzzy tolerance).",
                     {{"a", "any", "target body (index or name)"}, {"b", "any", "tool body, consumed"}, {"tolerance", "number", "merge edges closer than this, default 0.05 mm"}, {"keep_tool", "boolean", ""}}),
        compact_tool("surface_extend", "Grow a planar sheet past a straight free edge, in its plane, away from the face; stitched on.",
                     {{"edge", "integer", "edge id from query_topology"}, {"distance", "number", "mm"}, {"body", "integer", "default last"}, {"face", "integer", "the sheet's face if several"}, {"stitch", "boolean", "default true"}, {"tolerance", "number", "stitch tolerance"}}),
        compact_tool("surface_patch", "Close a hole in a sheet: fill the loop of boundary edges (need not be planar) and stitch the patch on.",
                     {{"edges", "array", "edge ids bounding the hole, any order"}, {"body", "integer", "default last"}, {"samples", "integer", "points per curved edge, default 48"}, {"stitch", "boolean", "default true"}, {"tolerance", "number", "stitch tolerance"}}),
        compact_tool("joint_motion", "Drive a joint through its range. op=scan: pose (centre of mass of every body) and overlaps per step. op=limit: the first value where a new overlap starts (free_to / contact, bisected). op=seek: the value where bodies a and b are `target` mm apart.",
                     {{"op", "string", "scan|limit|seek"}, {"name", "string", "variable bound to the joint"}, {"mate", "integer", "or a Mate feature index (drives its angle, or offset for non-revolute; field overrides)"}, {"field", "string", "angle|offset"},
                      {"from", "number", "start value (deg for revolute, mm for slider)"}, {"to", "number", "end value"}, {"steps", "integer", "scan 10, limit/seek coarse 36"},
                      {"a", "any", "body (index or name) to restrict limit / required by seek"}, {"b", "any", "second body"}, {"target", "number", "seek: distance wanted, default 0"}, {"tol", "number", "bisection tolerance in joint units, default 0.001"}, {"min_volume", "number", "overlap volume that counts, default 1e-6 mm3"}}),
        compact_tool("extrude_circle", "A circle at (x, y) extruded in ONE command: constrained sketch + diameter and position bound to expressions + extrude (all editable features).",
                     {{"plane", "string", "XY|XZ|YZ|datum:N, default XY"}, {"diameter", "number", "mm"}, {"x", "number", "centre X in the plane, default 0"}, {"y", "number", "centre Y, default 0"}, {"distance", "number", "extrude depth, > 0"}, {"boolean", "string", "new|union|subtract|intersect"},
                      {"diameter_expr", "string", "expression bound to the diameter"}, {"x_expr", "string", "expression bound to the centre X"}, {"y_expr", "string", "expression bound to the centre Y"}, {"sketch_as", "string", "name of the sketch feature"}}),
        compact_tool("extrude_rect", "A centred rectangle extruded in ONE command: constrained sketch + sizes bound to expressions + extrude (all editable features). Use bind {distance: expr} and as for the extrude.",
                     {{"plane", "string", "XY|XZ|YZ|datum:N, default XY"}, {"width", "number", "mm, X"}, {"height", "number", "mm, Y"}, {"distance", "number", "extrude depth, > 0"}, {"boolean", "string", "new|union|subtract|intersect"},
                      {"width_expr", "string", "expression bound to the width (and half of it to the centring)"}, {"height_expr", "string", "same for the height"}, {"sketch_as", "string", "name of the sketch feature"}}),
        compact_tool("add_text", "The headless Text tool: create a Text sketch feature — the same thing the GUI Text dialog makes — with no dialog, optionally extruded. Stops at the Text feature when extrude_distance is absent.",
                     {{"text", "string", "the text, <= 200 chars"}, {"height", "number", "cap height mm, default 6"},
                      {"font", "string", "optional WxFontUtils descriptor; default = what the dialog uses"},
                      {"plane", "string", "XY|XZ|YZ|datum:N, default XY"}, {"face", "integer", "instead of plane: planar face id (query_topology)"},
                      {"body", "integer", "body of the face / target of a boolean"}, {"x", "number", "centre offset in the plane, default 0"}, {"y", "number", "centre offset, default 0"},
                      {"extrude_distance", "number", "chained extrude depth, > 0"}, {"boolean", "string", "new|union|subtract, default union"},
                      {"end", "string", "blind|two_sided, default blind"}, {"distance2", "number", "second-side depth when two_sided"}}),
        compact_tool("push_pull", "Move a planar face along its normal: + grows the body, - cuts into it.",
                     {{"face", "integer", "face id from query_topology"}, {"body", "integer", "owner body (default last)"}, {"distance", "number", "mm, signed"}}),
        compact_tool("sketch_op", "On the open sketch: trim / extend (at), fillet (a, b, radius) / chamfer (a, b, distance) a corner of two lines, linear_pattern (entities, count, step) / circular_pattern (entities, count, center, angle).",
                     {{"op", "string", "trim|extend|fillet|chamfer|linear_pattern|circular_pattern"}, {"at", "array", "[x,y] on the entity to trim/extend"}, {"tol", "number", "pick tolerance mm, default 2"},
                      {"a", "integer", "first line"}, {"b", "integer", "second line"}, {"radius", "number", "fillet radius"}, {"distance", "number", "chamfer setback"},
                      {"entities", "array", "pattern sources (default all)"}, {"count", "integer", "total instances, sources included"}, {"step", "array", "[dx,dy] mm"},
                      {"center", "array", "[x,y] rotation centre"}, {"angle", "number", "total sweep deg, default 360"}}),
        compact_tool("coil", "A spring in one call: helix + round wire + sweep. Sizes in mm.",
                     {{"radius", "number", "coil radius to the wire centre"}, {"pitch", "number", "rise per turn"}, {"height", "number", "total rise"},
                      {"wire_radius", "number", "or wire_diameter"}, {"left_handed", "boolean", ""}, {"plane", "string", "XY|XZ|YZ axis plane, or normal+origin"}, {"boolean", "string", "new|union|subtract|intersect"}}),
        compact_tool("pipe", "A round pipe along a 3D polyline or spline (world-mm points, as sketch3d).",
                     {{"points", "array", "[[x,y,z],...], at least two"}, {"radius", "number", "or diameter"}, {"smooth", "boolean", "spline through the points"}, {"boolean", "string", "new|union|subtract|intersect"}}),
        compact_tool("loft", "Loft through two or more profile sketches, in order.", {{"profiles", "array", "[Sketch feature index,...]"}, {"ruled", "boolean", "straight (ruled) instead of smooth"}, {"boolean", "string", "new|union|subtract|intersect"}}),
        compact_tool("thread", "Helical thread about the plane normal at (x,y): external adds material to the last body, internal cuts it.", {
            {"radius", "number", "major radius, mm"}, {"pitch", "number", "mm per turn"}, {"height", "number", "axial length"}, {"depth", "number", "radial depth"},
            {"internal", "boolean", ""}, {"x", "number", ""}, {"y", "number", ""}, {"plane", "string", "XY|XZ|YZ"}}),
        compact_tool("cut", "Trim a body by a plane (split by plane).", {{"plane", "string", "XY|XZ|YZ"}, {"offset", "number", "mm along the plane normal"}, {"flip", "boolean", ""},
            {"origin", "array", "[x,y,z] model coords of a point on the plane (with normal)"}, {"normal", "array", "[x,y,z]: an explicit plane of any tilt instead of `plane`"}, {"keep", "string", "upper|lower|both (both splits into two bodies)"}, {"body", "integer", "default last"}}),
        compact_tool("surface_fill", "Fill a closed sketch boundary with a smooth sheet face.", {{"sketch", "integer", "Sketch feature index"}}),
        compact_tool("surface_loft", "Skin two or more profile sketches into an open sheet.", {{"profiles", "array", "[Sketch feature index,...]"}, {"ruled", "boolean", ""}}),
        compact_tool("surface_offset", "Offset the last sheet body.", {{"offset", "number", "signed mm"}}),
        compact_tool("thicken_surface", "Thicken the last sheet body into a solid.", {{"thickness", "number", "mm"}, {"flip", "boolean", ""}}),
        compact_tool("ui.candidates", "Select Other: what a click at at=[x,y] could take, nearest first (kind/body/face/edge). Also sets filter={face,edge,vertex} (the SELECT filter) and cycle=true|false (click cycling vs escalate-to-body).", {}),
    compact_tool("ui.inspect", "GUI state: which window has keyboard focus, whether ImGui wants text/keyboard/mouse, canvas size, sketch open. For focus and click regression tests.", {}),
        compact_tool("ui.worldToScreen", "Pixel (canvas coordinates) of a world point under the current camera.", {{"point", "array", "[x,y,z] mm"}}),
        compact_tool("ui.move", "Move the pointer over the design canvas (canvas pixels).", {{"at", "array", "[x,y] px"}, {"mods", "array", "shift|ctrl|alt"}}),
        compact_tool("ui.click", "Click on the design canvas through the real event path: move, press, release (count 2 = double click).", {{"at", "array", "[x,y] px"}, {"button", "integer", "1 left, 2 middle, 3 right"}, {"count", "integer", "1|2"}, {"mods", "array", "shift|ctrl|alt"}}),
        compact_tool("ui.drag", "Press at `from`, move to `to` in `steps`, release.", {{"from", "array", "[x,y] px"}, {"to", "array", "[x,y] px"}, {"steps", "integer", "default 8"}, {"step_ms", "integer", "pause per move, default 25"}, {"button", "integer", "1|2|3"}, {"mods", "array", "shift|ctrl|alt"}}),
        compact_tool("ui.tree", "Rig driver for the on-canvas tree row commands: copy | paste | delete | toggle (suppress) on a row; the selection is ui.inspect tree.selected.", {{"event", "string", "copy|paste|delete|toggle"}, {"row", "integer", "feature row"}, {"discard_changes", "boolean", "needed for a delete that would erase most of the design"}}),
        compact_tool("ui.card", "Rig driver for the wx feature cards: open (dressup|extrude|revolve|surface_revolve|sweep|surface_extrude|surface_fill|thicken|boolean|mirror|cut|transform|rib|plane|axis|coordsys|mate|project|deleteface|loft|surface_loft|hole|thread|helix|surface_offset|thicken_surface|shell|draft|pattern|sheet[:mode]), set {field: number}, check [feature indices] (pattern), confirm.", {{"open", "string", "card name"}, {"set", "object", "field values: size size2 law distance extrude_mode thin_in thin_out shell_thickness draft_angle add_shell_face add_draft_face pattern_what pattern_type pattern_axis pattern_axis2 count spacing angle count2 spacing2 mirror_offset sheet_thickness sheet_radius sheet_k sheet_gap sheet_height sheet_angle sheet_length sheet_flip sheet_mode"}, {"check", "array", "feature indices to repeat"}, {"confirm", "boolean", "press the check mark"}}),
        compact_tool("ui.key", "Press a key as the keyboard delivers it (shortcut gate first, then the focused window).", {{"key", "string", "a character, or Escape|Enter|Tab|Backspace|Delete|Space|Left|Right|Up|Down|Home|End|PageUp|PageDown|F1-F12"}, {"mods", "array", "shift|ctrl|alt"}}),
        compact_tool("ui.text", "Type text into the focused window, one character event each.", {{"text", "string", "up to 4096 characters"}}),
        compact_tool("ui.screenshot", "Same as screenshot.", {{"path", "string", "absolute .png"}, {"view", "string", ""}, {"fit", "boolean", ""}}),
        compact_tool("rename_variable", "Rename a variable; every expression that uses it follows (token-wise).", {{"from", "string", ""}, {"to", "string", ""}}),
        compact_tool("variables_export", "The variables as CSV (name,expression); also written to `path` when given.", {{"path", "string", "optional absolute .csv"}}),
        compact_tool("variables_import", "Add or replace variables from CSV text or a file; all rows are checked first.", {{"csv", "string", ""}, {"path", "string", ""}}),
        compact_tool("sketch_dimensions", "The dimensions of a committed sketch, in creation order (the index is stable until the sketch is edited), with their kind, value and bound expression. Bind one with set_feature_expr {feature: sketch, field: \"dim:<index>\", expr}.", {{"sketch", "integer", "Sketch feature index"}}),
        compact_tool("rename_feature", "Rename a feature in the history.", {{"feature", "integer", "feature index"}, {"name", "string", "new name"}}),
        compact_tool("move_feature", "Move a feature to another history position; stops where a dependency (a sketch below its consumer) forbids the next step.", {{"feature", "integer", "feature index"}, {"to", "integer", "destination index"}}),
        compact_tool("thread_to_insert", "Replace an internal metric thread under M6 with a heat-set insert pocket on the same plane and spot; the thread is suppressed, not deleted.", {{"feature", "integer", "feature index of the internal thread"}}),
        compact_tool("nut_trap", "Hexagonal pocket for a metric nut (ISO 4032 size + print_clear_xy), optionally with a side slot and a bolt hole, cut into the target body from a plane or face.", {{"bolt", "boolean", "also drill the bolt clearance hole through"}, {"bridge_layer_h", "number", "with bolt: thickness of the two crossed sacrificial layers on the ledge; 0 = none"}, {"designation", "string", "M1.6|M2|M2.5|M3|M4|M5|M6|M8|M10|M12|M14|M16|M20|M24|#2-56|#4-40|#6-32|#8-32|#10-24|#10-32|1/4-20|5/16-18|3/8-16"}, {"x", "number", "centre x in the plane"}, {"y", "number", "centre y in the plane"}, {"slot", "number", "mm from the centre along +x to slide the nut in; 0 = none"}, {"plane", "string", "XY|XZ|YZ"}, {"face", "integer", "a face id to cut into (x,y from its centre); overrides plane"}, {"flip", "boolean", "cut the other way"}, {"body", "integer", "default last"}}),
        compact_tool("suppress", "Suppress (or restore) a feature; downstream features rebuild without it.", {{"feature", "integer", "feature index"}, {"suppressed", "boolean", "default true"}}),
        compact_tool("rollback", "Roll the history back to just after a feature (later ones are kept but not built); -1 restores the full history.", {{"index", "integer", "feature index or -1"}}),
        compact_tool("save", "Save the project to an absolute .3mf path under $HOME or /tmp. The 3MF holds the design recipe (reopens editable) and the bodies as printable objects; the bodies are sent to the plate first when it is empty (mesh:false never, mesh:true always).", {{"path", "string", ""}, {"mesh", "boolean", "commit the bodies as objects (default: when the plate has none)"}}),
        compact_tool("open", "Open a .3mf project, replacing the current one. Refused while it has unsaved changes unless discard:true. Applied on the next UI turn.", {{"path", "string", ""}, {"discard", "boolean", ""}}),
        compact_tool("screenshot", "PNG of the design viewport (X11 screen read-back; the window must be visible).", {{"path", "string", "absolute .png under $HOME or /tmp"}, {"view", "string", "iso|top|front|... applied first"}, {"fit", "boolean", "fit the view first"}}),
    }) {
        bool dup = false;
        for (const json& e : tools) dup = dup || e["name"] == t["name"];
        if (!dup) tools.push_back(std::move(t));
    }
    for (json& t : tools) {   // MCP annotations
        const bool ro = read_only_method(t["name"].get<std::string>());
        t["readOnly"] = ro;
        t["destructive"] = !ro && (t["name"] == "open" || t["name"] == "new_document");
    }
    return out;
}

SketchPlane plane_from(const json& params, const CadDocument& doc)
{
    if (params.contains("normal")) {
        auto v3 = [&](const char* k) {
            const json& a = params[k];
            if (!a.is_array() || a.size() != 3 || !a[0].is_number() || !a[1].is_number() || !a[2].is_number()) throw std::runtime_error(std::string(k) + " must be [x,y,z]");
            return Vec3d(a[0].get<double>(), a[1].get<double>(), a[2].get<double>());
        };
        SketchPlane pl;
        const Vec3d nrm = v3("normal");
        if (nrm.norm() < 1e-9) throw std::runtime_error("normal must not be zero");
        pl.normal = nrm.normalized();
        pl.origin = (params.contains("origin") ? v3("origin") : Vec3d(0, 0, 0)) + doc.modeling_origin;   // model coordinates in, world stored
        const Vec3d h = std::abs(pl.normal.x()) < 0.9 ? Vec3d(1, 0, 0) : Vec3d(0, 1, 0);
        pl.x_axis = (h - pl.normal * h.dot(pl.normal)).normalized();
        pl.y_axis = pl.normal.cross(pl.x_axis);
        return pl;
    }
    std::string n = params.value("plane", std::string("XY"));
    if (n.rfind("datum:", 0) == 0) {   // "datum:N" = the Nth datum plane, as sketch_begin takes it
        const auto datums = doc.resolve_datum_planes();
        const int  k      = std::atoi(n.c_str() + 6);
        if (k < 0 || k >= int(datums.size())) throw std::runtime_error("no such datum plane: " + n);
        return datums[k].second;
    }
    SketchPlane pl = n == "XZ" ? SketchPlane::XZ() : n == "YZ" ? SketchPlane::YZ() : SketchPlane::XY();
    pl.origin = doc.modeling_origin;   // land on the bed centre, like the GUI
    return pl;
}

// A hole or thread given a `face` (an id from query_topology, on `body`, default the last) sits ON that face and follows it
// through upstream edits, as a sketch drawn on a face does: the hole's x,y are then from the face centre, the plane faces
// into the body. A thread's face is the cylinder it is cut on, its plane the cylinder's axis.
// Print profile (DfAM R1): when the document defines print_layer_h, a hole's layer fields follow it instead of a frozen number.
static void bind_print_layers(CadDocument& doc, CadFeature& f, const json& params, bool bridge)
{
    if (!doc.variables.count("print_layer_h")) return;
    if (!params.contains("layer_h")) f.expr["hole_layer_h"] = "print_layer_h";
    if (bridge && f.hole_bridge_layer_h > 1e-6) f.expr["hole_bridge_layer_h"] = "2*print_layer_h";
}

static bool face_of_params(const json& params, const CadDocument& doc, int& body, int& face, TopoDS_Face& fc)
{
    if (!params.contains("face")) return false;
    if (!params["face"].is_number_integer()) throw std::runtime_error("'face' must be a face id from query_topology");
    body = params.value("body", int(doc.bodies.size()) - 1);
    face = params["face"].get<int>();
    if (body < 0 || body >= int(doc.bodies.size())) throw std::runtime_error("body index out of range");
    fc = GeometryEngine::face_by_index(doc.bodies[size_t(body)].shape, face);
    if (fc.IsNull()) throw std::runtime_error("no such face on that body (ids expire when the model rebuilds)");
    return true;
}

SketchPlane hole_plane_from(const json& params, const CadDocument& doc)
{
    int body, face; TopoDS_Face fc;
    if (!face_of_params(params, doc, body, face, fc)) return plane_from(params, doc);
    SketchPlane pl;
    if (!doc.plane_of_face(body, face, pl)) throw std::runtime_error("the face is not planar");
    pl.normal = -pl.normal;                       // into the body, as the GUI's hole does
    pl.y_axis = pl.normal.cross(pl.x_axis);
    return pl;
}

SketchPlane thread_plane_from(const json& params, const CadDocument& doc)
{
    int body, face; TopoDS_Face fc;
    if (!face_of_params(params, doc, body, face, fc)) return plane_from(params, doc);
    const GeometryEngine::CylinderFace cf = GeometryEngine::cylinder_of_face(fc);
    if (!cf.ok) throw std::runtime_error("the face is not a cylinder");
    SketchPlane p;
    p.origin = cf.base;
    p.normal = cf.axis;
    const Vec3d ref = std::abs(cf.axis.z()) < 0.9 ? Vec3d(0, 0, 1) : Vec3d(1, 0, 0);
    p.x_axis = ref.cross(cf.axis).normalized();
    p.y_axis = cf.axis.cross(p.x_axis).normalized();
    return p;
}

void attach_to_face(CadFeature& f, const json& params, const CadDocument& doc)
{
    int body, face; TopoDS_Face fc;
    if (!face_of_params(params, doc, body, face, fc)) return;
    f.attach_body = body;
    f.attach_face = face;
    f.target_body = body;
}
BooleanMode bool_from(const std::string& s)
{
    if (s == "union" || s == "add")       return BooleanMode::Add;
    if (s == "subtract" || s == "cut")    return BooleanMode::Cut;
    if (s == "intersect" || s == "common")return BooleanMode::Intersect;
    return BooleanMode::New;
}
// Optional explicit closed profile: params["profile"] = [[x,y],...] in plane mm.
// This is the Measure->Build bridge — feed a measured contour straight back.
bool profile_from(const json& params, SketchProfile& out)
{
    if (!params.contains("profile")) return false;
    out.points.clear();
    for (const auto& p : params["profile"]) out.points.emplace_back(jn(p, 0), jn(p, 1));
    out.closed = true;
    return out.points.size() >= 3;
}

// Resolve body index -> shape, throwing a clear error if out of range / null.
const TopoDS_Shape& body_shape(DesignPanel* panel, const json& params)
{
    CadDocument& doc = panel->mcp_doc();
    int idx = params.contains("body") && params["body"].is_string() ? body_by_name(doc, params["body"].get<std::string>()) : params.value("body", 0);
    if (idx < 0 || idx >= int(doc.bodies.size()))
        throw std::runtime_error("body index out of range (have " + std::to_string(doc.bodies.size()) + ")");
    if (doc.bodies[idx].shape.IsNull())
        throw std::runtime_error("body has no shape");
    return doc.bodies[idx].shape;
}

json query_topology(DesignPanel* panel, const json& params)
{
    const TopoDS_Shape& shape = body_shape(panel, params);
    // Enumerate once. The _by_index accessors rescan the shape on every call (edge_by_index
    // rebuilds the whole indexed map), so indexing a body face-by-face is quadratic: ~15 s on a
    // 4.7k-face imported solid, on the UI thread. faces_of/edges_of keep the very same ids.
    const std::vector<TopoDS_Face> all_faces = GeometryEngine::faces_of(shape);
    const std::vector<TopoDS_Edge> all_edges = GeometryEngine::edges_of(shape);

    json faces = json::array();
    const int nf = int(all_faces.size());
    for (int i = 0; i < nf; ++i) {
        const TopoDS_Face& f = all_faces[i];
        if (f.IsNull()) continue;
        json jf{{"id", i}, {"centroid", vec3(GeometryEngine::face_centroid_world(f))},
                {"normal", vec3(GeometryEngine::face_normal_world(f))}, {"kind", "planar"}};
        GeometryEngine::CylinderFace cyl = GeometryEngine::cylinder_of_face(f);
        if (cyl.ok) { jf["kind"] = "cylindrical"; jf["radius"] = cyl.radius;
                      jf["axis"] = vec3(cyl.axis); jf["internal"] = cyl.internal; }
        faces.push_back(std::move(jf));
    }
    json edges = json::array();
    const int ne = int(all_edges.size());
    for (int i = 0; i < ne; ++i) {
        const TopoDS_Edge& e = all_edges[i];
        if (e.IsNull()) continue;
        std::vector<Vec3d> pts = GeometryEngine::sample_edge_world(e);
        if (pts.size() < 2) continue;
        double len = 0; for (size_t k = 1; k < pts.size(); ++k) len += (pts[k] - pts[k-1]).norm();
        json je{{"id", i}, {"length", len}, {"p0", vec3(pts.front())}, {"p1", vec3(pts.back())},
                {"kind", "line"}};
        GeometryEngine::CylinderFace circ = GeometryEngine::circle_of_edge(e);
        if (circ.ok) { je["kind"] = "circle"; je["radius"] = circ.radius; je["center"] = vec3(circ.base); }
        if (pts.size() > 2) {   // curved: a line is fixed by its ends, a curve is not - give the midpoint by arc length and a thinned polyline
            double acc = 0; Vec3d mid = pts.front();
            for (size_t k = 1; k < pts.size() && acc < len * 0.5; ++k) {
                const double seg = (pts[k] - pts[k-1]).norm();
                mid = seg > 0 && acc + seg >= len * 0.5 ? Vec3d(pts[k-1] + (pts[k] - pts[k-1]) * ((len * 0.5 - acc) / seg)) : pts[k];
                acc += seg;
            }
            je["mid"] = vec3(mid);
            json smp = json::array();
            const size_t step = std::max<size_t>(1, pts.size() / 12);
            for (size_t k = 0; k < pts.size(); k += step) smp.push_back(vec3(pts[k]));
            smp.push_back(vec3(pts.back()));
            je["samples"] = std::move(smp);
        }
        edges.push_back(std::move(je));
    }
    return json{{"body", params.value("body", 0)}, {"face_count", nf}, {"edge_count", ne},
                {"faces", std::move(faces)}, {"edges", std::move(edges)},
                // The ids above are indices into this exact topology and expire with it. Echo
                // this back as "generation" on the calls that consume them.
                {"generation", panel->mcp_doc().topo_generation}};
}

// Faces and edges by what they ARE, not by an id that means something else after the next rebuild: ask here, then use the ids in
// the same turn (they carry the `generation` they are good for). {body, type:"face"|"edge", where:{...}, limit?}
//   normal "+z"|"-z"|"+x"|... or [x,y,z] (faces, within ~1 degree)    kind "planar"|"cylindrical"|"line"|"circle"
//   radius (+ tol) or radius_min / radius_max                         length_min / length_max (edges)
//   parallel "x"|"y"|"z" (edges)       z (centroid / mid height, +- tol, default 1e-3)
//   extreme "max_z"|"min_z"|"max_x"|"min_x"|"max_y"|"min_y"           near [x,y,z] (closest first)
json action_select_topology(DesignPanel* panel, const json& params)
{
    const std::string type = params.value("type", std::string("face"));
    if (type != "face" && type != "edge") throw std::runtime_error("type is face or edge");
    const json where = params.value("where", json::object());
    json topo = query_topology(panel, params);
    const json& all = topo[type == "face" ? "faces" : "edges"];
    auto axis_of = [](const std::string& a) -> Vec3d {
        if (a.size() == 2 && (a[0] == '+' || a[0] == '-')) {
            const double sg = a[0] == '+' ? 1. : -1.;
            if (a[1] == 'x') return Vec3d(sg, 0, 0);
            if (a[1] == 'y') return Vec3d(0, sg, 0);
            if (a[1] == 'z') return Vec3d(0, 0, sg);
        }
        throw std::runtime_error("an axis is \"+x\", \"-x\", \"+y\", \"-y\", \"+z\" or \"-z\"");
    };
    auto v3 = [](const json& a) { return Vec3d(a[0].get<double>(), a[1].get<double>(), a[2].get<double>()); };
    std::vector<const json*> hit;
    for (const json& e : all) {
        if (where.contains("kind") && e.value("kind", std::string()) != where["kind"].get<std::string>()) continue;
        if (where.contains("radius")) {
            if (!e.contains("radius") || std::abs(e["radius"].get<double>() - where["radius"].get<double>()) > where.value("tol", 1e-3)) continue;
        }
        if (where.contains("radius_min") && (!e.contains("radius") || e["radius"].get<double>() < where["radius_min"].get<double>())) continue;
        if (where.contains("radius_max") && (!e.contains("radius") || e["radius"].get<double>() > where["radius_max"].get<double>())) continue;
        if (type == "face" && where.contains("normal")) {
            const Vec3d want = where["normal"].is_string() ? axis_of(where["normal"].get<std::string>()) : Vec3d(v3(where["normal"]).normalized());
            if (v3(e["normal"]).normalized().dot(want) < 0.9998) continue;
        }
        if (type == "edge") {
            const Vec3d a = v3(e["p0"]), b = v3(e["p1"]);
            const double len = e["length"].get<double>();
            if (where.contains("length_min") && len < where["length_min"].get<double>()) continue;
            if (where.contains("length_max") && len > where["length_max"].get<double>()) continue;
            if (where.contains("parallel")) {
                const std::string ax = where["parallel"].get<std::string>();
                const Vec3d u = axis_of("+" + ax);
                const Vec3d d = (b - a);
                if (d.norm() < 1e-9 || std::abs(d.normalized().dot(u)) < 0.9998) continue;
            }
        }
        if (where.contains("z")) {
            const double z = type == "face" ? v3(e["centroid"]).z() : 0.5 * (v3(e["p0"]).z() + v3(e["p1"]).z());
            if (std::abs(z - where["z"].get<double>()) > where.value("tol", 1e-3)) continue;
        }
        hit.push_back(&e);
    }
    auto pos = [&](const json& e) { return type == "face" ? v3(e["centroid"]) : Vec3d(0.5 * (v3(e["p0"]) + v3(e["p1"]))); };
    if (where.contains("extreme") && !hit.empty()) {
        const std::string ex = where["extreme"].get<std::string>();
        if (ex.size() != 5 || (ex.substr(0, 4) != "max_" && ex.substr(0, 4) != "min_")) throw std::runtime_error("extreme is max_x|min_x|max_y|min_y|max_z|min_z");
        const int k = ex[4] == 'x' ? 0 : ex[4] == 'y' ? 1 : 2;
        const bool mx = ex[1] == 'a';
        double best = mx ? -1e300 : 1e300;
        for (const json* e : hit) best = mx ? std::max(best, pos(*e)[k]) : std::min(best, pos(*e)[k]);
        std::vector<const json*> keep;
        for (const json* e : hit) if (std::abs(pos(*e)[k] - best) < 1e-3) keep.push_back(e);
        hit.swap(keep);
    }
    if (where.contains("near")) {
        const Vec3d q = v3(where["near"]);
        std::sort(hit.begin(), hit.end(), [&](const json* a, const json* b) { return (pos(*a) - q).norm() < (pos(*b) - q).norm(); });
    }
    const size_t limit = size_t(std::max(1, params.value("limit", 200)));
    if (hit.size() > limit) hit.resize(limit);
    json ids = json::array(), matches = json::array();
    for (const json* e : hit) { ids.push_back((*e)["id"]); matches.push_back(*e); }
    return json{{"ok", true}, {"type", type}, {"count", int(ids.size())}, {"ids", ids}, {"matches", matches}, {"generation", topo["generation"]}};
}

// One measurement reference -> a representative point and (optionally) a direction.
// ref = {"face": id} | {"edge": id} | {"point": [x,y,z]} on the given body.
bool resolve_ref(const TopoDS_Shape& shape, const json& ref, Vec3d& point, Vec3d& dir, bool& has_dir)
{
    has_dir = false;
    if (ref.contains("point")) { const json& p = ref["point"]; point = Vec3d(jn(p, 0), jn(p, 1), jn(p, 2)); return true; }
    if (ref.contains("face")) {
        TopoDS_Face f = GeometryEngine::face_by_index(shape, ref["face"].get<int>());
        if (f.IsNull()) return false;
        point = GeometryEngine::face_centroid_world(f);
        dir = GeometryEngine::face_normal_world(f); has_dir = true; return true;
    }
    if (ref.contains("edge")) {
        TopoDS_Edge e = GeometryEngine::edge_by_index(shape, ref["edge"].get<int>());
        if (e.IsNull()) return false;
        std::vector<Vec3d> pts = GeometryEngine::sample_edge_world(e);
        if (pts.empty()) return false;
        point = pts[pts.size() / 2];                       // midpoint sample
        if (pts.size() >= 2) { dir = (pts.back() - pts.front()).normalized(); has_dir = true; }
        return true;
    }
    return false;
}

json measure(DesignPanel* panel, const json& params)
{
    const TopoDS_Shape& shape = body_shape(panel, params);
    Vec3d pa, pb, da, db; bool hda = false, hdb = false;
    if (!params.contains("a") || !params.contains("b"))
        throw std::runtime_error("measure needs refs 'a' and 'b' ({face|edge|point})");
    if (!resolve_ref(shape, params["a"], pa, da, hda) || !resolve_ref(shape, params["b"], pb, db, hdb))
        throw std::runtime_error("could not resolve a measurement reference");
    json r{{"distance", (pa - pb).norm()}, {"point_a", vec3(pa)}, {"point_b", vec3(pb)}};
    if (hda && hdb) {
        double c = std::max(-1.0, std::min(1.0, da.normalized().dot(db.normalized())));
        r["angle_deg"] = std::acos(c) * 180.0 / M_PI;
    }
    return r;
}

json mass_properties(DesignPanel* panel, const json& params)
{
    const TopoDS_Shape& shape = body_shape(panel, params);
    auto mp = GeometryEngine::mass_properties(shape);
    if (!mp.valid) throw std::runtime_error("mass properties could not be computed (null/empty shape)");
    // A sheet body has no volume and no inertia. Report the area and say so, rather than
    // returning numbers a caller would reasonably treat as a material check.
    if (!mp.is_solid)
        return json{
            {"surface_area", mp.surface_area},
            {"volume", 0.0},
            {"is_solid", false},
            {"valid", mp.valid},
            {"note", "sheet body (open shell): it encloses no material, so volume and inertia "
                     "are not defined; surface_area is exact"},
        };
    return json{
        {"volume", mp.volume},
        {"surface_area", mp.surface_area},
        {"center_of_mass", json::array({mp.center_of_mass.x(), mp.center_of_mass.y(), mp.center_of_mass.z()})},
        {"inertia", mp.inertia},
        {"is_solid", true},
        {"valid", mp.valid},
    };
}

// Chain raw section segments (each a sampled-edge polyline) into ordered contours by joining
// endpoints within tol. Grows the tail; when the tail is stuck, reverses the contour and grows
// the other end. A contour is closed when its two ends meet. OCCT section vertices are exact,
// so a small absolute tol suffices.
std::vector<std::pair<std::vector<Vec3d>, bool>>
chain_segments(std::vector<std::vector<Vec3d>> segs, double tol)
{
    std::vector<std::pair<std::vector<Vec3d>, bool>> contours;
    std::vector<char> used(segs.size(), 0);
    auto meets = [&](const Vec3d& a, const Vec3d& b) { return (a - b).norm() <= tol; };
    for (size_t i = 0; i < segs.size(); ++i) {
        if (used[i] || segs[i].size() < 2) continue;
        used[i] = 1;
        std::vector<Vec3d> c = segs[i];
        for (int side = 0; side < 2; ) {           // grow tail; reverse once when stuck
            bool grew = false;
            for (size_t j = 0; j < segs.size(); ++j) {
                if (used[j] || segs[j].size() < 2) continue;
                if (meets(c.back(), segs[j].front())) {
                    c.insert(c.end(), segs[j].begin() + 1, segs[j].end()); used[j] = 1; grew = true;
                } else if (meets(c.back(), segs[j].back())) {
                    for (auto it = segs[j].rbegin() + 1; it != segs[j].rend(); ++it) c.push_back(*it);
                    used[j] = 1; grew = true;
                }
            }
            if (grew) { side = 0; continue; }
            std::reverse(c.begin(), c.end()); ++side;   // try the other end
        }
        bool closed = c.size() > 2 && meets(c.front(), c.back());
        contours.emplace_back(std::move(c), closed);
    }
    return contours;
}

// sections-as-evidence: cross-section of a body by a named base plane at an offset.
json slice_body(DesignPanel* panel, const json& params)
{
    const TopoDS_Shape& shape = body_shape(panel, params);
    const std::string plane_name = params.value("plane", std::string("XY"));
    const double offset = params.value("offset", 0.0);
    // Base plane normal; offset shifts the plane along it.
    gp_Dir n = plane_name == "XZ" ? gp_Dir(0, 1, 0)
             : plane_name == "YZ" ? gp_Dir(1, 0, 0)
                                  : gp_Dir(0, 0, 1);
    gp_Pnt o(n.X() * offset, n.Y() * offset, n.Z() * offset);
    BRepAlgoAPI_Section sect(shape, gp_Pln(o, n), false);
    sect.ComputePCurveOn1(false);
    sect.Approximation(true);
    sect.Build();
    if (!sect.IsDone()) throw std::runtime_error("section failed");
    std::vector<std::vector<Vec3d>> segs;
    for (TopExp_Explorer ex(sect.Shape(), TopAbs_EDGE); ex.More(); ex.Next()) {
        std::vector<Vec3d> pts = GeometryEngine::sample_edge_world(TopoDS::Edge(ex.Current()));
        if (pts.size() >= 2) segs.push_back(std::move(pts));
    }
    const int raw = int(segs.size());
    auto contours = chain_segments(std::move(segs), 1e-3);
    json jcont = json::array();
    int closed_n = 0;
    for (auto& pc : contours) {
        if (pc.second) ++closed_n;
        json pts = json::array();
        for (const Vec3d& p : pc.first) pts.push_back(vec3(p));
        jcont.push_back(json{{"closed", pc.second}, {"points", std::move(pts)}});
    }
    return json{{"body", params.value("body", 0)}, {"plane", plane_name}, {"offset", offset},
                {"segment_count", raw}, {"contour_count", int(contours.size())},
                {"closed_count", closed_n}, {"contours", std::move(jcont)}};
}

// --- Build: bring a reference part in (Import STEP as native B-rep bodies) ------
json import_step(DesignPanel* panel, const json& params)
{
    if (!params.contains("path")) throw std::runtime_error("import_step needs 'path'");
    const std::string path = params["path"].get<std::string>();
    std::string err;
    std::vector<TopoDS_Shape> solids = GeometryEngine::read_cad_solids(path, err);
    if (solids.empty()) throw std::runtime_error(err.empty() ? "no solids in the file" : err);

    CadDocument& doc = panel->mcp_doc();
    doc.place_on_bed(solids);
    doc.checkpoint();
    int first = int(doc.features.size());
    for (const TopoDS_Shape& s : solids) {
        CadFeature f;
        f.type           = CadFeatureType::Import;
        f.name           = "STEP" + std::to_string(int(doc.features.size()) + 1);
        f.imported_solid = s;
        f.mode           = BooleanMode::New;   // each solid = its own coexisting body
        doc.append_feature(f);
    }
    bool ok = doc.recompute();
    if (!ok) { const std::string why = doc.error; doc.undo(); doc.error = why; }
    panel->mcp_after_change();
    return json{{"ok", ok}, {"imported", int(solids.size())}, {"first_feature", first},
                {"bodies", int(doc.bodies.size())}, {"error", doc.error}};
}

// --- Import a triangle mesh as a B-rep body (GeometryEngine::mesh_to_brep) ---
// Same destination as import_step: a CadFeatureType::Import body every feature tool can edit.
// The full conversion stats come back so a caller can tell an honest solid from an open shell
// instead of discovering it later when a boolean silently fails.
json import_mesh(DesignPanel* panel, const json& params)
{
    if (!params.contains("path")) throw std::runtime_error("import_mesh needs 'path'");
    const std::string path       = params["path"].get<std::string>();
    const double tolerance       = params.value("tolerance", 0.01);
    const double merge_angle_deg = params.value("merge_angle_deg", 5.0);

    TriangleMesh mesh;
    const std::string ext = boost::algorithm::to_lower_copy(
        boost::filesystem::path(path).extension().string());
    if (ext == ".stl") {
        if (!mesh.ReadSTLFile(path.c_str())) throw std::runtime_error("could not read STL: " + path);
    } else if (ext == ".obj") {
        ObjInfo obj_info; std::string obj_err;
        if (!load_obj(path.c_str(), &mesh, obj_info, obj_err))
            throw std::runtime_error("could not read OBJ: " + obj_err);
    } else {
        throw std::runtime_error("unsupported mesh format (want .stl or .obj): " + ext);
    }

    // Each connected piece is its own body (mesh_to_brep would fuse them into one); the group is centred on the bed together.
    GeometryEngine::MeshBrepStats st;
    std::vector<TopoDS_Shape> shapes;
    bool all_solid = true; double volume = 0.0;
    for (const TriangleMesh& piece : mesh.split()) {
        GeometryEngine::MeshBrepStats ps;
        TopoDS_Shape sh = GeometryEngine::mesh_to_brep(piece.its, tolerance, merge_angle_deg, ps);
        if (sh.IsNull()) continue;
        if (shapes.empty()) st = ps;
        all_solid = all_solid && ps.is_solid; volume += ps.volume;
        shapes.push_back(sh);
    }
    if (shapes.empty()) throw std::runtime_error("mesh conversion produced no geometry");
    st.is_solid = all_solid; st.volume = volume;

    CadDocument& doc = panel->mcp_doc();
    doc.place_on_bed(shapes);
    doc.checkpoint();
    const int first = int(doc.features.size());
    for (const TopoDS_Shape& sh : shapes) {
        CadFeature f;
        f.type           = CadFeatureType::Import;
        f.name           = "Mesh" + std::to_string(int(doc.features.size()) + 1);
        f.imported_solid = sh;
        f.mode           = BooleanMode::New;
        doc.append_feature(f);
    }

    const bool ok = doc.recompute();
    if (!ok) { const std::string why = doc.error; doc.undo(); doc.error = why; }
    panel->mcp_after_change();
    return json{{"ok", ok}, {"first_feature", first}, {"bodies", int(doc.bodies.size())},
                {"input_triangles", st.input_tris}, {"kept_triangles", st.kept_tris},
                {"degenerate_collapsed", st.degenerate_collapsed},
                {"degenerate_sliver", st.degenerate_sliver},
                {"faces_built", st.faces_built}, {"faces_failed", st.faces_failed},
                {"faces_final", st.faces_final}, {"unique_edges", st.unique_edges},
                {"boundary_edges", st.boundary_edges},
                {"nonmanifold_edges", st.nonmanifold_edges},
                {"watertight", st.watertight}, {"is_solid", st.is_solid},
                {"volume", st.volume}, {"error", doc.error}};
}

// --- Validate: volume + bbox deviation of a body vs a reference (the "scarto %") --
// ponytail: volume delta + bbox/centroid offset (the RE skill's actual acceptance metric).
// Surface-deviation heat-map is the upgrade path (per-vertex BRepExtrema), add when needed.
struct ShapeMetrics { double volume; Vec3d centroid, bmin, bmax; };
ShapeMetrics shape_metrics(const TopoDS_Shape& s)
{
    GProp_GProps vp; BRepGProp::VolumeProperties(s, vp);
    gp_Pnt c = vp.CentreOfMass();
    Bnd_Box bb; BRepBndLib::Add(s, bb);
    double x0, y0, z0, x1, y1, z1; bb.Get(x0, y0, z0, x1, y1, z1);
    return {vp.Mass(), Vec3d(c.X(), c.Y(), c.Z()), Vec3d(x0, y0, z0), Vec3d(x1, y1, z1)};
}

json validate_against(DesignPanel* panel, const json& params)
{
    const TopoDS_Shape& cand = body_shape(panel, params);   // candidate = the reconstruction
    if (!params.contains("reference")) throw std::runtime_error("validate_against needs 'reference' {step|body}");
    const json& r = params["reference"];

    TopoDS_Shape ref;
    if (r.contains("step")) {
        std::string err;
        std::vector<TopoDS_Shape> solids = GeometryEngine::read_cad_solids(r["step"].get<std::string>(), err);
        if (solids.empty()) throw std::runtime_error(err.empty() ? "reference STEP has no solids" : err);
        BRep_Builder b; TopoDS_Compound comp; b.MakeCompound(comp);
        for (const TopoDS_Shape& s : solids) if (!s.IsNull()) b.Add(comp, s);
        ref = comp;
    } else if (r.contains("body")) {
        CadDocument& doc = panel->mcp_doc();
        int idx = r["body"].get<int>();
        if (idx < 0 || idx >= int(doc.bodies.size()) || doc.bodies[idx].shape.IsNull())
            throw std::runtime_error("reference body index out of range / null");
        ref = doc.bodies[idx].shape;
    } else {
        throw std::runtime_error("reference must be {\"step\": path} or {\"body\": id}");
    }

    ShapeMetrics a = shape_metrics(cand), b = shape_metrics(ref);
    double dv = b.volume > 0 ? (a.volume - b.volume) / b.volume * 100.0 : 0.0;
    Vec3d coff = a.centroid - b.centroid;
    Vec3d dmin = a.bmin - b.bmin, dmax = a.bmax - b.bmax;
    // Surface-level deviation (one-sided Hausdorff, candidate vertices -> reference solid):
    // catches local shape error that matching volume + bbox can hide.
    GeometryEngine::Deviation dev = GeometryEngine::surface_deviation(cand, ref);
    return json{
        {"volume", a.volume}, {"volume_reference", b.volume}, {"volume_delta_pct", dv},
        {"centroid_offset", vec3(coff)}, {"centroid_offset_mm", coff.norm()},
        {"bbox", json{{"min", vec3(a.bmin)}, {"max", vec3(a.bmax)}}},
        {"bbox_reference", json{{"min", vec3(b.bmin)}, {"max", vec3(b.bmax)}}},
        {"bbox_delta", json{{"min", vec3(dmin)}, {"max", vec3(dmax)}}},
        {"surface_deviation", json{{"max_mm", dev.max_mm}, {"mean_mm", dev.mean_mm},
                                   {"rms_mm", dev.rms_mm}, {"samples", dev.sample_count}}},
    };
}

// An existing Sketch feature to extrude/revolve instead of a fresh polygon: -1 when not given.
// sketch_commit returns the index as `sketch_index`. Checked BEFORE any checkpoint so a bad index leaves no
// stray undo step.
int sketch_ref_arg(const json& params, const CadDocument& doc)
{
    if (!params.contains("sketch")) return -1;
    if (!params["sketch"].is_number_integer()) throw std::runtime_error("'sketch' must be a feature index");
    const int s = params["sketch"].get<int>();
    if (s < 0 || s >= int(doc.features.size()) || doc.features[s].type != CadFeatureType::Sketch)
        throw std::runtime_error("'sketch' must be the index of a Sketch feature (sketch_commit returns it as sketch_index)");
    return s;
}

int target_body_arg(const json& params, const CadDocument& doc);   // defined below, with the other body helpers

json action_extrude(DesignPanel* panel, const json& params)
{
    const double d = params.value("distance", 10.0);
    if (d <= 0) throw std::runtime_error("distance must be > 0");
    CadDocument& doc = panel->mcp_doc();
    SketchPlane pl = plane_from(params, doc);
    BooleanMode mode = bool_from(params.value("boolean", std::string("new")));

    const int sk = sketch_ref_arg(params, doc);
    SketchProfile prof;
    bool has_prof = sk < 0 && profile_from(params, prof);
    double w = 0, h = 0;
    if (!has_prof && sk < 0) {
        w = params.value("width", 20.0); h = params.value("height", 20.0);
        if (w <= 0 || h <= 0) throw std::runtime_error("width and height must be > 0");
    }
    const int target = target_body_arg(params, doc);   // the body a union / subtract acts on; default the last
    doc.checkpoint();
    int s = sk >= 0 ? sk
          : has_prof ? doc.add_sketch_profile(prof, pl, "Sketch")
                     : doc.add_sketch(SketchShape::Rectangle, pl, w, h, 0.0, "Sketch");
    int e = doc.add_extrude(s, d, /*symmetric*/false, mode, "Extrude");
    if (target >= 0) doc.features[size_t(e)].target_body = target;
    // End condition (Onshape parity). apply reads extrude_end directly; the kernel `symmetric`
    // bool is unused, so set the field here. up_to_face id comes from query_topology on the
    // target (last) body. taper_deg lofts the side wall; flip negates the direction.
    const std::string end = params.value("end", std::string("blind"));
    CadFeature& fe = doc.features[e];
    fe.flip      = params.value("flip", false);
    fe.taper_deg = params.value("taper", 0.0);
    if (params.contains("entities")) {
        if (sk < 0 || !params["entities"].is_array() || params["entities"].empty() || params["entities"].size() > 256) { doc.undo(); throw std::runtime_error("entities needs an existing 'sketch' and a non-empty array of entity indices"); }
        for (const json& x : params["entities"]) {
            if (!x.is_number_integer() || x.get<int>() < 0) { doc.undo(); throw std::runtime_error("entities must hold entity indices"); }
            fe.extrude_entities.push_back(x.get<int>());
        }
    }
    fe.thin_in   = params.value("thin_in", 0.0);
    fe.thin_out  = params.value("thin_out", 0.0);
    if (fe.thin_in < 0 || fe.thin_out < 0 || fe.thin_in > 1e6 || fe.thin_out > 1e6) { doc.undo(); throw std::runtime_error("thin_in and thin_out must be >= 0"); }
    if      (end == "symmetric")   fe.extrude_end = ExtrudeEnd::Symmetric;
    else if (end == "two_sided")  { fe.extrude_end = ExtrudeEnd::TwoSided; fe.distance2 = params.value("distance2", d); }
    else if (end == "through_all")  fe.extrude_end = ExtrudeEnd::ThroughAll;
    else if (end == "up_to_face")  { fe.extrude_end = ExtrudeEnd::UpToFace; fe.up_to_face = params.value("up_to_face", -1); }
    else                            fe.extrude_end = ExtrudeEnd::Blind;
    if (mode == BooleanMode::Cut && !params.contains("flip"))
        fe.flip = doc.default_cut_flip(fe);
    bool ok = doc.recompute();
    if (!ok) { const std::string why = doc.error; doc.undo(); doc.error = why; }
    panel->mcp_after_change();
    return json{{"ok", ok}, {"sketch_index", s}, {"extrude_index", e}, {"end", end},
                {"bodies", int(doc.bodies.size())}, {"error", doc.error}};
}

json action_revolve(DesignPanel* panel, const json& params)
{
    const double angle = params.value("angle", 360.0);
    const int    axis  = params.value("axis", 0);          // 0 = plane X, 1 = plane Y
    const bool   flip  = params.value("flip", false);
    CadDocument& doc = panel->mcp_doc();
    SketchPlane pl = plane_from(params, doc);
    BooleanMode mode = bool_from(params.value("boolean", std::string("new")));

    const int sk = sketch_ref_arg(params, doc);
    SketchProfile prof;
    bool has_prof = sk < 0 && profile_from(params, prof);
    double w = 0, h = 0;
    if (!has_prof && sk < 0) {   // ponytail: rectangle centred on the axis may self-overlap; offset via `profile`
        w = params.value("width", 20.0); h = params.value("height", 10.0);
        if (w <= 0 || h <= 0) throw std::runtime_error("width and height must be > 0");
    }
    doc.checkpoint();
    int s = sk >= 0 ? sk
          : has_prof ? doc.add_sketch_profile(prof, pl, "Sketch")
                     : doc.add_sketch(SketchShape::Rectangle, pl, w, h, 0.0, "Sketch");
    int r = doc.add_revolve(s, angle, axis, flip, mode, "Revolve");
    bool ok = doc.recompute();
    if (!ok) { const std::string why = doc.error; doc.undo(); doc.error = why; }
    panel->mcp_after_change();
    return json{{"ok", ok}, {"sketch_index", s}, {"revolve_index", r},
                {"bodies", int(doc.bodies.size())}, {"error", doc.error}};
}

// Resolve an optional explicit body target. Default (no `body`, or <0) = last body, which is
// what the kernel picks anyway. Validated BEFORE any checkpoint so a bad index throws clean.
// A body by index, or by the name it carries (rename_body, or the label inspect_design shows): an index shifts when a boolean
// merges bodies or an earlier feature is undone, a name does not.
int body_by_name(const CadDocument& doc, const std::string& name)
{
    for (int i = 0; i < int(doc.bodies.size()); ++i)   // the stable id inspect_design shows ("f3.0")
        if (body_stable_id(doc, i) == name) return i;
    int found = -1;
    for (int i = 0; i < int(doc.bodies.size()); ++i) {
        const CadBody& b = doc.bodies[i];
        if ((b.has_user_name ? b.user_name : b.name) != name) continue;
        if (found >= 0) throw std::runtime_error("more than one body is called '" + name + "'; use its index or rename_body");
        found = i;
    }
    if (found < 0) throw std::runtime_error("no body called '" + name + "'");
    return found;
}

int target_body_arg(const json& params, const CadDocument& doc)
{
    int bi = params.contains("body") && params["body"].is_string() ? body_by_name(doc, params["body"].get<std::string>()) : params.value("body", -1);
    if (bi >= int(doc.bodies.size()))
        throw std::runtime_error("body index out of range (have " + std::to_string(doc.bodies.size()) + ")");
    return bi;   // <0 -> kernel uses the last body
}

// `where` instead of ids: the same filter as select_topology (normal, kind, radius, extreme, near...), resolved against the target body
// (the last one when `body` is omitted) in this same call, so a fillet or a shell is one call instead of select_topology + verb.
std::vector<int> ids_from_where(DesignPanel* panel, const json& params, const char* type, const char* verb)
{
    CadDocument& doc = panel->mcp_doc();
    if (doc.bodies.empty()) throw std::runtime_error(std::string(verb) + ": no body");
    json b = params.contains("body") ? params["body"] : json(-1);
    if (b.is_null() || (b.is_number_integer() && b.get<int>() < 0)) b = int(doc.bodies.size()) - 1;   // omitted = the last body, as fillet does
    const json q = {{"type", type}, {"where", params["where"]}, {"limit", params["where"].is_object() ? params["where"].value("limit", 1000) : 1000}, {"body", b}};
    const json r = action_select_topology(panel, q);
    std::vector<int> ids;
    for (const json& v : r["ids"]) ids.push_back(v.get<int>());
    if (ids.empty()) throw std::runtime_error(std::string(verb) + ": `where` matched no " + type + " on that body (select_topology shows what is there)");
    return ids;
}

// `edge` is one id or an array of ids; an array becomes ONE feature, every id resolved
// against the same body (a chain of single-edge features would see the ids drift).
std::vector<int> edge_ids_arg(DesignPanel* panel, const json& params, const char* verb)
{
    if (!params.contains("edge") && params.contains("where")) return ids_from_where(panel, params, "edge", verb);
    if (!params.contains("edge"))
        throw std::runtime_error(std::string(verb) + " needs 'edge' (id or array of ids from query_topology) or 'where' (a select_topology filter)");
    json e = params["edge"];
    // Some MCP clients (an LLM filling a one-type schema) send the list as text: "[3,6,9,11]", "3,6,9,11" or "3".
    if (e.is_string()) {
        std::string t = e.get<std::string>();
        if (!t.empty() && t.front() != '[') t = "[" + t + "]";
        e = json::parse(t, nullptr, false);
        if (e.is_discarded()) throw std::runtime_error(std::string(verb) + ": 'edge' must be an id or an array of ids");
    }
    std::vector<int> ids;
    if (e.is_array()) for (const json& v : e) ids.push_back(v.get<int>());
    else              ids.push_back(e.get<int>());
    if (ids.empty()) throw std::runtime_error(std::string(verb) + ": 'edge' is an empty array");
    return ids;
}

std::string dressup_hint(const std::string& why, const char* size_name)
{
    return why + ". Nothing was changed. Try a smaller " + size_name + ", or fewer edges per call to find the one that refuses (select_topology "
           "lists them with their ids). Keep the part as it is: do not undo or rebuild it";
}

json action_fillet(DesignPanel* panel, const json& params)
{
    const std::vector<int> edges = edge_ids_arg(panel, params, "fillet");
    const double radius = params.value("radius", 1.0);
    if (radius <= 0) throw std::runtime_error("radius must be > 0");
    CadDocument& doc = panel->mcp_doc();
    if (doc.bodies.empty()) throw std::runtime_error("no body to fillet");
    int bi = target_body_arg(params, doc);
    doc.checkpoint();
    int f = doc.add_fillet(radius, edges, "Fillet");
    if (bi >= 0) doc.features[f].target_body = bi;   // edge id resolved against THIS body's shape
    {   // size law: radius_end = a radius running linearly from `radius` (at the end nearest `start`) to this; chord = `radius` is a width
        CadFeature& cf = doc.features[f];
        if (params.contains("radius_end")) {
            if (!params["radius_end"].is_number() || params["radius_end"].get<double>() < 0) { doc.undo(); throw std::runtime_error("radius_end must be a number >= 0"); }
            cf.dressup_size2 = params["radius_end"].get<double>();
        }
        if (params.contains("radii") || params.contains("knots")) {
            auto nums = [&](const char* k) {
                std::vector<double> v;
                if (!params.contains(k) || !params[k].is_array() || params[k].empty() || params[k].size() > 64) { doc.undo(); throw std::runtime_error(std::string(k) + " must be a non-empty array of at most 64 numbers"); }
                for (const json& x : params[k]) { if (!x.is_number()) { doc.undo(); throw std::runtime_error(std::string(k) + " must hold numbers"); } v.push_back(x.get<double>()); }
                return v;
            };
            cf.dressup_radii = nums("radii");
            cf.dressup_knots = nums("knots");
        }
        cf.dressup_chord = params.value("chord", false);
        if (params.contains("fit")) {
            if (!params["fit"].is_string() || params["fit"].get<std::string>() != "taper") { doc.undo(); throw std::runtime_error("fit must be \"taper\""); }
            cf.dressup_fit_taper = true;
        }
        if (cf.dressup_chord && cf.dressup_size2 >= 0) { doc.undo(); throw std::runtime_error("chord and radius_end cannot be combined"); }
        if (params.contains("start")) {
            const json& s = params["start"];
            if (!s.is_array() || s.size() != 3 || !s[0].is_number() || !s[1].is_number() || !s[2].is_number()) { doc.undo(); throw std::runtime_error("start must be [x,y,z]"); }
            cf.dressup_has_start = true;
            cf.dressup_start     = Vec3d(s[0].get<double>(), s[1].get<double>(), s[2].get<double>());
        }
    }
    bool ok = doc.recompute();
    if (!ok) { const std::string why = dressup_hint(doc.error, "radius"); doc.undo(); doc.error = why; }
    panel->mcp_after_change();
    return json{{"ok", ok}, {"fillet_index", f}, {"body", bi < 0 ? int(doc.bodies.size()) - 1 : bi},
                {"bodies", int(doc.bodies.size())}, {"error", doc.error}};
}

json action_chamfer(DesignPanel* panel, const json& params)
{
    const std::vector<int> edges = edge_ids_arg(panel, params, "chamfer");
    const double dist = params.value("distance", 1.0);
    if (dist <= 0) throw std::runtime_error("distance must be > 0");
    CadDocument& doc = panel->mcp_doc();
    if (doc.bodies.empty()) throw std::runtime_error("no body to chamfer");
    int bi = target_body_arg(params, doc);
    doc.checkpoint();
    int c = doc.add_chamfer(dist, edges, "Chamfer");
    if (bi >= 0) doc.features[c].target_body = bi;   // edge id resolved against THIS body's shape
    bool ok = doc.recompute();
    if (!ok) { const std::string why = dressup_hint(doc.error, "distance"); doc.undo(); doc.error = why; }
    panel->mcp_after_change();
    return json{{"ok", ok}, {"chamfer_index", c}, {"body", bi < 0 ? int(doc.bodies.size()) - 1 : bi},
                {"bodies", int(doc.bodies.size())}, {"error", doc.error}};
}

json action_hole(DesignPanel* panel, const json& params)
{
    const double dia   = params.value("diameter", 5.0);
    const double depth = params.value("depth", 10.0);
    const bool   thru  = params.value("through", false);
    const double x = params.value("x", 0.0), y = params.value("y", 0.0);
    if (dia <= 0) throw std::runtime_error("diameter must be > 0");
    CadDocument& doc = panel->mcp_doc();
    if (doc.bodies.empty()) throw std::runtime_error("no body to drill");
    SketchPlane pl = hole_plane_from(params, doc);
    std::vector<std::pair<double, double>> pts;   // `points` [[x,y],...] = one hole each, one undo step; else the single x,y
    if (params.contains("points")) {
        if (!params["points"].is_array() || params["points"].empty()) throw std::runtime_error("'points' must be a non-empty [[x,y],...]");
        if (params["points"].size() > 500) throw std::runtime_error("at most 500 hole points per call");
        for (const json& p : params["points"]) {
            if (!p.is_array() || p.size() != 2 || !p[0].is_number() || !p[1].is_number()) throw std::runtime_error("each point must be [x, y]");
            pts.emplace_back(jn(p, 0), jn(p, 1));
        }
    } else pts.emplace_back(x, y);
    const int target = target_body_arg(params, doc);
    doc.checkpoint();
    int h = -1;
    const double tip = params.value("tip_angle", 0.0);
    if (tip < 0 || tip >= 180) throw std::runtime_error("tip_angle must be in [0, 180)");
    for (const auto& p : pts) { h = doc.add_hole(dia, depth, thru, p.first, p.second, pl, "Hole"); doc.features[size_t(h)].hole_tip_angle = tip; doc.features[size_t(h)].hole_teardrop = params.value("teardrop", false); doc.features[size_t(h)].hole_teardrop_flat = params.value("teardrop_flat", 0.0); doc.features[size_t(h)].hole_layer_h = params.value("layer_h", 0.2); attach_to_face(doc.features[size_t(h)], params, doc); bind_print_layers(doc, doc.features[size_t(h)], params, false); if (target >= 0) doc.features[size_t(h)].target_body = target; }
    bool ok = doc.recompute();
    if (!ok) { const std::string why = doc.error; doc.undo(); doc.error = why; }
    panel->mcp_after_change();
    return json{{"ok", ok}, {"hole_index", h}, {"bodies", int(doc.bodies.size())}, {"error", doc.error}};
}

json action_hole_styled(DesignPanel* panel, const json& params)
{
    const double dia   = params.value("diameter", 5.0);
    const double depth = params.value("depth", 10.0);
    const bool   thru  = params.value("through", true);
    const double x = params.value("x", 0.0), y = params.value("y", 0.0);
    const int    style          = params.value("style", 0);
    const double cbore_diameter = params.value("cbore_diameter", 0.0);
    const double cbore_depth    = params.value("cbore_depth", 0.0);
    const double csink_diameter = params.value("csink_diameter", 0.0);
    const double csink_angle    = params.value("csink_angle", 90.0);
    const std::string standard  = params.value("standard", std::string(""));
    if (dia <= 0) throw std::runtime_error("diameter must be > 0");
    CadDocument& doc = panel->mcp_doc();
    if (doc.bodies.empty()) throw std::runtime_error("no body to drill");
    SketchPlane pl = hole_plane_from(params, doc);
    std::vector<std::pair<double, double>> pts;   // `points` [[x,y],...] = one styled hole each, one undo step
    if (params.contains("points")) {
        if (!params["points"].is_array() || params["points"].empty()) throw std::runtime_error("'points' must be a non-empty [[x,y],...]");
        if (params["points"].size() > 500) throw std::runtime_error("at most 500 hole points per call");
        for (const json& p : params["points"]) {
            if (!p.is_array() || p.size() != 2 || !p[0].is_number() || !p[1].is_number()) throw std::runtime_error("each point must be [x, y]");
            pts.emplace_back(jn(p, 0), jn(p, 1));
        }
    } else pts.emplace_back(x, y);
    const double tip = params.value("tip_angle", 0.0);
    if (tip < 0 || tip >= 180) throw std::runtime_error("tip_angle must be in [0, 180)");
    doc.checkpoint();
    int h = -1;
    for (const auto& p : pts) {
        h = doc.add_hole_styled(dia, depth, thru, p.first, p.second, pl, style,
                                cbore_diameter, cbore_depth,
                                csink_diameter, csink_angle, standard, "Hole");
        doc.features[size_t(h)].hole_tip_angle = tip;
        doc.features[size_t(h)].hole_bridge_layer_h = params.value("bridge_layer_h", 0.0);
        doc.features[size_t(h)].hole_teardrop = params.value("teardrop", false);
        attach_to_face(doc.features[size_t(h)], params, doc);
        bind_print_layers(doc, doc.features[size_t(h)], params, true);
    }
    bool ok = doc.recompute();
    if (!ok) { const std::string why = doc.error; doc.undo(); doc.error = why; }
    panel->mcp_after_change();
    return json{{"ok", ok}, {"hole_index", h}, {"bodies", int(doc.bodies.size())}, {"error", doc.error}};
}

json action_hole_standard(DesignPanel* panel, const json& params)
{
    const std::string desig = params.value("designation", std::string(""));
    if (desig.empty()) throw std::runtime_error("designation is required");
    const int    style  = params.value("style", 0);
    const bool   thru   = params.value("through", true);
    const double depth  = params.value("depth", (desig.size() > 7 && desig.compare(desig.size() - 7, 7, " insert") == 0) ? 0.0 : 10.0);   // an insert pocket defaults to the insert length
    const double x = params.value("x", 0.0), y = params.value("y", 0.0);
    CadDocument& doc = panel->mcp_doc();
    if (doc.bodies.empty()) throw std::runtime_error("no body to drill");
    SketchPlane pl = hole_plane_from(params, doc);
    doc.checkpoint();
    try {
        int h = doc.add_hole_standard(desig, style, thru, depth, x, y, pl, "Hole");
        attach_to_face(doc.features[size_t(h)], params, doc);
        bool ok = doc.recompute();
        if (!ok) { const std::string why = doc.error; doc.undo(); doc.error = why; }
        panel->mcp_after_change();
        return json{{"ok", ok}, {"hole_index", h}, {"bodies", int(doc.bodies.size())}, {"error", doc.error}};
    } catch (const std::exception& ex) {
        doc.undo();
        panel->mcp_after_change();
        return json{{"ok", false}, {"error", ex.what()}};
    }
}

// Sheet metal: sm_rule | sm_base | sm_flange | sm_contour | sm_hem | sm_unfold | sm_refold
json action_sheet(DesignPanel* panel, const std::string& m, const json& params)
{
    CadDocument& doc = panel->mcp_doc();
    auto num = [&](const char* k, double def, double lo, double hi) {
        const double v = params.value(k, def);
        if (!(v >= lo && v <= hi)) throw std::runtime_error(std::string(k) + " must be between " + std::to_string(lo) + " and " + std::to_string(hi));
        return v;
    };
    const bool flip = params.value("flip", false);
    std::function<int()> make;
    if (m == "sm_rule") {
        const double t = num("thickness", 2.5, 1e-3, 1000), r = params.value("bend_radius", -1.0), k = num("k_factor", 0.44, 0.0, 1.0), g = num("gap", 0.01, 0.0, 100);
        make = [&, t, r, k, g] { return doc.add_sm_rule(t, r, k, g, "Sheet metal rule"); };
    } else if (m == "sm_base") {
        const int sk = sketch_ref_arg(params, doc);
        if (sk < 0) throw std::runtime_error("sm_base needs 'sketch' (a closed profile)");
        make = [&, sk] { return doc.add_sm_base(sk, flip, "Base flange"); };
    } else if (m == "sm_flange") {
        if (doc.bodies.empty()) throw std::runtime_error("no sheet body to flange");
        const std::vector<int> edges = edge_ids_arg(panel, params, "sm_flange");
        const double h = num("height", 20.0, 1e-3, 1e5), a = num("angle", 90.0, 1e-3, 170.0);
        make = [&, edges, h, a] { return doc.add_sm_edge_flange(edges, h, a, flip, "Edge flange"); };
    } else if (m == "sm_contour") {
        const int sk = sketch_ref_arg(params, doc);
        if (sk < 0) throw std::runtime_error("sm_contour needs 'sketch' (an open chain of lines)");
        const double w = num("width", 20.0, 1e-3, 1e5);
        make = [&, sk, w] { return doc.add_sm_contour_flange(sk, w, flip, "Contour flange"); };
    } else if (m == "sm_hem") {
        if (doc.bodies.empty()) throw std::runtime_error("no sheet body to hem");
        const std::vector<int> edges = edge_ids_arg(panel, params, "sm_hem");
        const double len = num("length", 8.0, 1e-3, 1e5);
        make = [&, edges, len] { return doc.add_sm_hem(edges.front(), len, "Hem"); };
    } else if (m == "sm_unfold") {
        make = [&] { return doc.add_sm_unfold("Unfold"); };
    } else {   // sm_refold
        const int u = params.value("unfold", -1);
        if (u < 0 || u >= int(doc.features.size()) || doc.features[size_t(u)].type != CadFeatureType::SmUnfold)
            throw std::runtime_error("sm_refold needs 'unfold': the index of an Unfold feature");
        make = [&, u] { return doc.add_sm_refold(u, "Refold"); };
    }
    const int bi = target_body_arg(params, doc);
    doc.checkpoint();
    const int idx = make();
    if (bi >= 0) doc.features[size_t(idx)].target_body = bi;
    bool ok = doc.recompute();
    if (!ok) { const std::string why = doc.error; doc.undo(); doc.error = why; }
    panel->mcp_after_change();
    return json{{"ok", ok}, {"feature_index", idx}, {"bodies", int(doc.bodies.size())}, {"error", doc.error}};
}

json action_boolean(DesignPanel* panel, const json& params)
{
    BooleanMode m = bool_from(params.value("op", std::string("subtract")));
    if (m == BooleanMode::New) throw std::runtime_error("op must be union | subtract | intersect");
    CadDocument& d0 = panel->mcp_doc();
    auto body_of = [&](const char* k, int dflt) { return !params.contains(k) ? dflt : params[k].is_string() ? body_by_name(d0, params[k].get<std::string>()) : params[k].get<int>(); };
    const int target = body_of("target", 0);
    const int tool   = body_of("tool", 1);
    const bool keep  = params.value("keep_tool", false);
    const double tol = params.value("tolerance", 0.0);
    const double clearance = params.value("clearance", 0.0);
    CadDocument& doc = panel->mcp_doc();
    int n = int(doc.bodies.size());
    if (target < 0 || target >= n || tool < 0 || tool >= n)
        throw std::runtime_error("target/tool body index out of range (have " + std::to_string(n) + ")");
    if (target == tool) throw std::runtime_error("target and tool must differ");
    doc.checkpoint();
    int b = doc.add_boolean(m, target, tool, keep, tol, -1, -1, "Boolean", clearance);
    bool ok = doc.recompute();
    if (!ok) { const std::string why = doc.error; doc.undo(); doc.error = why; }
    panel->mcp_after_change();
    return json{{"ok", ok}, {"boolean_index", b}, {"bodies", int(doc.bodies.size())}, {"error", doc.error}};
}

// Support fin (Slant3D / the Support Fins plugin, docs/FIN-SPEC.md): a thin wall standing off a near-vertical face by `gap`, and
// horizontal one-layer tines that cross the gap and fuse into the part, so the fin both props and holds. Built from the same
// features a person would use (a fin extrude, one extrude per row of tines, a union with the part), so the history stays editable.
// {body?, face, gap=0.2, thickness=1.2, tine_width=0.6, tine_height=0.2, tine_reach=0.5, tine_rows=5, tines_per_row=2, margin=1}
// Rows crowd toward the base and thin out with height; tines are one layer tall so each prints as a single bead.
json action_support_fin(DesignPanel* panel, const json& params)
{
    CadDocument& doc = panel->mcp_doc();
    if (!params.contains("face") || !params["face"].is_number_integer()) throw std::runtime_error("support_fin needs 'face' (id from query_topology or select_topology)");
    const int body = params.contains("body") ? (params["body"].is_string() ? body_by_name(doc, params["body"].get<std::string>()) : params["body"].get<int>()) : int(doc.bodies.size()) - 1;
    if (body < 0 || body >= int(doc.bodies.size())) throw std::runtime_error("no such body");
    const TopoDS_Face fc = GeometryEngine::face_by_index(doc.bodies[body].shape, params["face"].get<int>());
    if (fc.IsNull()) throw std::runtime_error("no such face on that body (ids expire when the model rebuilds)");
    if (BRepAdaptor_Surface(fc).GetType() != GeomAbs_Plane) throw std::runtime_error("the fin stands against a planar face");
    const Vec3d n = GeometryEngine::face_normal_world(fc).normalized();
    if (std::abs(n.z()) > 0.2) throw std::runtime_error("the fin stands against a near-vertical face (normal within 12 degrees of horizontal)");
    const double gap = params.value("gap", 0.2), thick = params.value("thickness", 1.2);
    const double tw = params.value("tine_width", 0.6), th = params.value("tine_height", 0.2), reach = params.value("tine_reach", 0.5);
    const int rows = params.value("tine_rows", 5), per = params.value("tines_per_row", 2);
    const double margin = params.value("margin", 1.0);
    if (gap < 0 || thick <= 0 || tw <= 0 || th <= 0 || reach < 0 || rows < 1 || per < 1) throw std::runtime_error("gap >= 0, thickness, tine_width, tine_height > 0, tine_rows and tines_per_row >= 1");

    // The plane frame exactly as plane_from builds it, so profile coordinates mean what extrude will read them as.
    const Vec3d h = std::abs(n.x()) < 0.9 ? Vec3d(1, 0, 0) : Vec3d(0, 1, 0);
    const Vec3d ax = (h - n * h.dot(n)).normalized(), ay = n.cross(ax);
    const Vec3d c = GeometryEngine::face_centroid_world(fc);
    Bnd_Box bb; BRepBndLib::Add(fc, bb);
    double x0, y0, z0, x1, y1, z1; bb.Get(x0, y0, z0, x1, y1, z1);
    double u0 = 1e300, u1 = -1e300, v0 = 1e300, v1 = -1e300;
    for (int i = 0; i < 8; ++i) {
        const Vec3d q((i & 1 ? x1 : x0), (i & 2 ? y1 : y0), (i & 4 ? z1 : z0));
        const double u = (q - c).dot(ax), v = (q - c).dot(ay);
        u0 = std::min(u0, u); u1 = std::max(u1, u); v0 = std::min(v0, v); v1 = std::max(v1, v);
    }
    if (u1 - u0 < 2 * margin + tw || v1 - v0 < 2 * margin) throw std::runtime_error("the face is too small for a fin with that margin");
    auto model_origin = [&](double shift) { const Vec3d o = c + n * shift - doc.modeling_origin; return json::array({o.x(), o.y(), o.z()}); };
    auto rect = [](double a0, double b0, double a1, double b1) { return json::array({json::array({a0, b0}), json::array({a1, b0}), json::array({a1, b1}), json::array({a0, b1})}); };
    const json nrm = json::array({n.x(), n.y(), n.z()});

    // 1. the fin: a wall at `gap` off the face, `thickness` out from it
    const int part_n = int(doc.bodies.size());
    json r = action_extrude(panel, json{{"normal", nrm}, {"origin", model_origin(gap)}, {"profile", rect(u0, v0, u1, v1)}, {"distance", thick}, {"boolean", "new"}});
    if (!r.value("ok", false)) return r;
    const int fin = int(doc.bodies.size()) - 1;
    if (fin < part_n) throw std::runtime_error("the fin did not make a body");

    // 2. a row of tines per station, from just inside the fin across the gap to `reach` into the part
    int tines = 0;
    for (int k = 0; k < rows; ++k) {
        const double f = rows == 1 ? 0.0 : std::pow(double(k) / double(rows - 1), 1.6);   // crowded at the base, sparser up the wall
        const double vz = v0 + margin + f * (v1 - v0 - 2 * margin - th);
        for (int j = 0; j < per; ++j) {
            const double uc = u0 + (u1 - u0) * (double(j) + 1.0) / (double(per) + 1.0);
            json t = action_extrude(panel, json{{"normal", nrm}, {"origin", model_origin(gap + 0.1)}, {"profile", rect(uc - 0.5 * tw, vz, uc + 0.5 * tw, vz + th)},
                                                {"distance", gap + 0.1 + reach}, {"flip", true}, {"boolean", "union"}, {"body", fin}});
            if (!t.value("ok", false)) return t;
            ++tines;
        }
    }
    // 3. the fin and the part become one solid through the tines
    json b = action_boolean(panel, json{{"op", "union"}, {"target", body}, {"tool", fin}});
    b["fin_body_was"] = fin; b["tines"] = tines; b["rows"] = rows;
    return b;
}

json action_pattern(DesignPanel* panel, const json& params)
{
    const bool   circular = params.value("circular", false);
    const int    count    = params.value("count", 3);
    const double spacing  = params.value("spacing", 10.0);   // linear step (mm)
    const int    dir      = params.value("dir", 0);          // 0 = plane X, 1 = plane Y
    const double angle    = params.value("angle", 360.0);    // circular total sweep (deg)
    if (count < 1) throw std::runtime_error("count must be >= 1");
    CadDocument& doc = panel->mcp_doc();
    if (doc.bodies.empty()) throw std::runtime_error("no body to pattern");
    int bi = target_body_arg(params, doc);
    doc.checkpoint();
    int p = doc.add_pattern(circular, count, spacing, dir, angle, bi, "Pattern");
    doc.features[p].plane = plane_from(params, doc);   // axis (circular) / step dirs (linear)
    if (params.contains("features")) {   // feature pattern: replays the effect of those features, with explicit world axes
        auto vec3 = [&](const char* k, const Vec3d& dflt) {
            if (!params.contains(k)) return dflt;
            const json& a = params[k];
            if (!a.is_array() || a.size() != 3 || !a[0].is_number() || !a[1].is_number() || !a[2].is_number()) { doc.undo(); throw std::runtime_error(std::string(k) + " must be [x,y,z]"); }
            return Vec3d(a[0].get<double>(), a[1].get<double>(), a[2].get<double>());
        };
        CadFeature& pf = doc.features[p];
        const json& fl = params["features"];
        if (!fl.is_array() || fl.empty() || fl.size() > 64) { doc.undo(); throw std::runtime_error("features must be a non-empty array of feature indices"); }
        for (const json& x : fl) {
            if (!x.is_number_integer() || x.get<int>() < 0 || x.get<int>() >= p) { doc.undo(); throw std::runtime_error("features: every index must name an earlier feature"); }
            pf.pattern_features.push_back(x.get<int>());
        }
        pf.pattern_axis    = vec3("axis", Vec3d(1, 0, 0));
        pf.pattern_origin  = vec3("origin", Vec3d(0, 0, 0)) + doc.modeling_origin;   // given in model coordinates, stored in world ones
        pf.pattern_axis2   = vec3("axis2", Vec3d(0, 1, 0));
        pf.pattern_mirror  = params.value("mirror", false);
        if (params.contains("path_sketch")) {   // spacing is then an arc length along that sketch curve
            const int ps = params["path_sketch"].get<int>(), pe = params.value("path_entity", 0);
            if (ps < 0 || ps >= p || doc.features[size_t(ps)].type != CadFeatureType::Sketch || pe < 0 || pe >= int(doc.features[size_t(ps)].entities.size())) {
                doc.undo(); throw std::runtime_error("path_sketch/path_entity must name an earlier sketch and one of its entities");
            }
            pf.pattern_curve_sketch = ps;
            pf.pattern_curve_entity = pe;
        }
        pf.pattern_count2  = std::clamp(params.value("count2", 1), 1, 500);
        pf.pattern_spacing2 = params.value("spacing2", 0.0);
    }
    bool ok = doc.recompute();
    if (!ok) { const std::string why = doc.error; doc.undo(); doc.error = why; }
    panel->mcp_after_change();
    return json{{"ok", ok}, {"pattern_index", p}, {"bodies", int(doc.bodies.size())}, {"error", doc.error}};
}

json action_pattern_on_curve(DesignPanel* panel, const json& params)
{
    const int count  = params.value("count", 3);
    if (count < 1) throw std::runtime_error("count must be >= 1");
    if (!params.contains("sketch")) throw std::runtime_error("pattern_on_curve needs 'sketch' (feature index)");
    if (!params.contains("entity")) throw std::runtime_error("pattern_on_curve needs 'entity' (entity index)");
    const int sketch = params["sketch"].get<int>();
    const int entity = params["entity"].get<int>();
    CadDocument& doc = panel->mcp_doc();
    if (doc.bodies.empty()) throw std::runtime_error("no body to pattern");
    int bi = target_body_arg(params, doc);
    doc.checkpoint();
    int p = doc.add_pattern_on_curve(count, sketch, entity, bi, "PatternOnCurve");
    bool ok = doc.recompute();
    if (!ok) { const std::string why = doc.error; doc.undo(); doc.error = why; }
    panel->mcp_after_change();
    return json{{"ok", ok}, {"pattern_index", p}, {"bodies", int(doc.bodies.size())}, {"error", doc.error}};
}

json action_shell(DesignPanel* panel, const json& params)
{
    const double thickness = params.value("thickness", 1.0);
    if (thickness <= 0) throw std::runtime_error("thickness must be > 0");
    const int face = params.value("face", -1);   // face id to leave open (-1 = closed hollow)
    CadDocument& doc = panel->mcp_doc();
    if (doc.bodies.empty()) throw std::runtime_error("no body to shell");
    int bi = target_body_arg(params, doc);
    doc.checkpoint();
    int s = doc.add_shell(thickness, face, bi, "Shell");
    if (params.contains("where") && face < 0 && !params.contains("faces")) {
        try { for (int id : ids_from_where(panel, params, "face", "shell")) doc.features[s].shell_faces.push_back(id); }
        catch (...) { doc.undo(); throw; }
    }
    if (params.contains("faces")) {
        if (!params["faces"].is_array() || params["faces"].size() > 64) { doc.undo(); throw std::runtime_error("faces must be an array of face ids"); }
        for (const json& x : params["faces"]) {
            if (!x.is_number_integer() || x.get<int>() < 0) { doc.undo(); throw std::runtime_error("faces must hold face ids"); }
            doc.features[s].shell_faces.push_back(x.get<int>());
        }
    }
    bool ok = doc.recompute();
    if (!ok) { const std::string why = doc.error; doc.undo(); doc.error = why; }
    panel->mcp_after_change();
    return json{{"ok", ok}, {"shell_index", s}, {"bodies", int(doc.bodies.size())}, {"error", doc.error}};
}

json action_rib(DesignPanel* panel, const json& params)
{
    if (!params.contains("sketch")) throw std::runtime_error("rib needs 'sketch' (feature index)");
    if (!params.contains("entity")) throw std::runtime_error("rib needs 'entity' (entity index)");
    CadDocument& doc = panel->mcp_doc();
    if (doc.bodies.empty()) throw std::runtime_error("no body to rib");
    int sketch    = params["sketch"].get<int>();
    int entity    = params["entity"].get<int>();
    double thickness = params.value("thickness", 2.0);
    double depth     = params.value("depth", 10.0);
    int bi = target_body_arg(params, doc);
    doc.checkpoint();
    int idx = doc.add_rib(sketch, entity, thickness, depth, bi, "Rib");
    bool ok = doc.recompute();
    if (!ok) { const std::string why = doc.error; doc.undo(); doc.error = why; }
    panel->mcp_after_change();
    return json{{"ok", ok}, {"rib_index", idx}, {"bodies", int(doc.bodies.size())}, {"error", doc.error}};
}

json action_surface_extrude(DesignPanel* panel, const json& params)
{
    if (!params.contains("sketch")) throw std::runtime_error("surface_extrude needs 'sketch' (feature index)");
    CadDocument& doc = panel->mcp_doc();
    int sketch = params["sketch"].get<int>();
    double distance = params.value("distance", 10.0);
    doc.checkpoint();
    int idx = doc.add_surface_extrude(sketch, distance, "SurfaceExtrude");
    bool ok = doc.recompute();
    if (!ok) { const std::string why = doc.error; doc.undo(); doc.error = why; }
    panel->mcp_after_change();
    return json{{"ok", ok}, {"feature_index", idx}, {"bodies", int(doc.bodies.size())}, {"error", doc.error}};
}

json action_surface_revolve(DesignPanel* panel, const json& params)
{
    if (!params.contains("sketch")) throw std::runtime_error("surface_revolve needs 'sketch' (feature index)");
    CadDocument& doc = panel->mcp_doc();
    int sketch = params["sketch"].get<int>();
    double angle = params.value("angle", 360.0);
    int axis = params.value("axis", 0);
    doc.checkpoint();
    int idx = doc.add_surface_revolve(sketch, angle, axis, "SurfaceRevolve");
    bool ok = doc.recompute();
    if (!ok) { const std::string why = doc.error; doc.undo(); doc.error = why; }
    panel->mcp_after_change();
    return json{{"ok", ok}, {"feature_index", idx}, {"bodies", int(doc.bodies.size())}, {"error", doc.error}};
}

json action_thicken_surface(DesignPanel* panel, const json& params)
{
    CadDocument& doc = panel->mcp_doc();
    if (doc.bodies.empty()) throw std::runtime_error("no sheet body to thicken");
    int bi = target_body_arg(params, doc);
    double thickness = params.value("thickness", 2.0);
    bool flip = params.value("flip", false);
    doc.checkpoint();
    int idx = doc.add_thicken_surface(bi, thickness, flip, "ThickenSurface");
    bool ok = doc.recompute();
    if (!ok) { const std::string why = doc.error; doc.undo(); doc.error = why; }
    panel->mcp_after_change();
    return json{{"ok", ok}, {"feature_index", idx}, {"bodies", int(doc.bodies.size())}, {"error", doc.error}};
}

json action_surface_offset(DesignPanel* panel, const json& params)
{
    CadDocument& doc = panel->mcp_doc();
    if (doc.bodies.empty()) throw std::runtime_error("no sheet body to offset");
    int bi = target_body_arg(params, doc);
    double offset = params.value("offset", 1.0);
    doc.checkpoint();
    int idx = doc.add_surface_offset(bi, offset, "SurfaceOffset");
    bool ok = doc.recompute();
    if (!ok) { const std::string why = doc.error; doc.undo(); doc.error = why; }
    panel->mcp_after_change();
    return json{{"ok", ok}, {"feature_index", idx}, {"bodies", int(doc.bodies.size())}, {"error", doc.error}};
}

json action_surface_loft(DesignPanel* panel, const json& params)
{
    if (!params.contains("profiles") || !params["profiles"].is_array())
        throw std::runtime_error("surface_loft needs 'profiles' (array of int feature indices)");
    CadDocument& doc = panel->mcp_doc();
    std::vector<int> profiles;
    for (const json& j : params["profiles"]) profiles.push_back(j.get<int>());
    bool ruled = params.value("ruled", false);
    doc.checkpoint();
    int idx = doc.add_surface_loft(profiles, ruled, "SurfaceLoft");
    bool ok = doc.recompute();
    if (!ok) { const std::string why = doc.error; doc.undo(); doc.error = why; }
    panel->mcp_after_change();
    return json{{"ok", ok}, {"feature_index", idx}, {"bodies", int(doc.bodies.size())}, {"error", doc.error}};
}

json action_surface_fill(DesignPanel* panel, const json& params)
{
    if (!params.contains("sketch")) throw std::runtime_error("surface_fill needs 'sketch' (feature index)");
    CadDocument& doc = panel->mcp_doc();
    int sketch = params["sketch"].get<int>();
    doc.checkpoint();
    int idx = doc.add_surface_fill(sketch, "SurfaceFill");
    bool ok = doc.recompute();
    if (!ok) { const std::string why = doc.error; doc.undo(); doc.error = why; }
    panel->mcp_after_change();
    return json{{"ok", ok}, {"feature_index", idx}, {"bodies", int(doc.bodies.size())}, {"error", doc.error}};
}

json action_draft(DesignPanel* panel, const json& params)
{
    if (!params.contains("face") && !params.contains("faces")) throw std::runtime_error("draft needs 'face' or 'faces' (ids from query_topology)");
    const double angle = params.value("angle", 5.0);
    CadDocument& doc = panel->mcp_doc();
    if (doc.bodies.empty()) throw std::runtime_error("no body to draft");
    int bi = target_body_arg(params, doc);
    doc.checkpoint();
    int d = doc.add_draft(angle, params.contains("face") ? params["face"].get<int>() : -1, bi, "Draft");
    {
        CadFeature& df = doc.features[d];
        auto vec3 = [&](const char* k) {
            const json& a = params[k];
            if (!a.is_array() || a.size() != 3 || !a[0].is_number() || !a[1].is_number() || !a[2].is_number()) { doc.undo(); throw std::runtime_error(std::string(k) + " must be [x,y,z]"); }
            return Vec3d(a[0].get<double>(), a[1].get<double>(), a[2].get<double>());
        };
        if (params.contains("faces")) {
            if (!params["faces"].is_array() || params["faces"].size() > 64) { doc.undo(); throw std::runtime_error("faces must be an array of face ids"); }
            for (const json& x : params["faces"]) {
                if (!x.is_number_integer() || x.get<int>() < 0) { doc.undo(); throw std::runtime_error("faces must hold face ids"); }
                df.draft_faces.push_back(x.get<int>());
            }
        }
        if (params.contains("pull") || params.contains("neutral")) {
            df.draft_has_neutral = true;
            if (params.contains("pull")) df.draft_pull = vec3("pull");
            df.draft_neutral = params.contains("neutral") ? vec3("neutral") + doc.modeling_origin : doc.modeling_origin;   // model coordinates -> world
        }
    }
    bool ok = doc.recompute();
    if (!ok) { const std::string why = doc.error; doc.undo(); doc.error = why; }
    panel->mcp_after_change();
    return json{{"ok", ok}, {"draft_index", d}, {"bodies", int(doc.bodies.size())}, {"error", doc.error}};
}

// ---- 2D sketch verbs --------------------------------------------------------------------
//
// The model is FreeCAD's Sketcher, adapted to this tab's right-click world. Three ideas are
// taken over deliberately:
//
//   * GEOMETRY IS SEPARATE FROM CONSTRAINTS. You add curves, then you constrain them; the
//     solver reports degrees of freedom and whether it is consistent. `sketch_describe` returns
//     both halves plus the DoF, which is the whole state a caller needs to reason about.
//   * A SKETCH IS JUDGED BY ITS LOOPS, not by its coordinates. FreeCAD asks whether the profile
//     is closed before it will build from it; `sketch_describe` answers that directly, listing
//     each closed loop, the loops it encloses as VOIDS, and — the actionable part — the exact
//     plane coordinates where a chain is still open.
//   * VALIDATE, THEN FIX. FreeCAD's ValidateSketch finds vertices that overlap within a
//     tolerance but carry no coincidence, and adds the missing ones. `sketch_validate` reports
//     them, `sketch_heal` welds and constrains them. That is what turns a loop that is closed by
//     floating-point luck into one that is closed by construction and stays closed through
//     every later solve.
//
// What is NOT taken over: FreeCAD's Sketcher is a modal dialog with its own toolbars. Here the
// vocabulary is the right-click offer, so these verbs are named after what the menu offers on a
// selection, and every one of them drives the SAME DesignSketchTool the mouse drives.

DesignSketchTool& mcp_sketch(DesignPanel* panel)
{
    DesignCanvas* vp = panel->mcp_viewport();
    if (vp == nullptr) throw std::runtime_error("no viewport");
    if (!vp->is_sketching())
        throw std::runtime_error("no sketch is open — call sketch_begin first");
    return vp->mcp_sketch_tool();
}

SketchEntity sketch_entity_from(const json& j)
{
    const std::string t = j.value("type", std::string(""));
    SketchEntity e;
    auto p = [&](const char* k, double dx, double dy) {
        if (!j.contains(k)) return Vec2d(dx, dy);
        const json& a = j.at(k);
        if (!a.is_array() || a.size() < 2) throw std::runtime_error(std::string(k) + " must be [x, y]");
        return Vec2d(jn(a, 0), jn(a, 1));
    };
    e.construction = j.value("construction", false);
    // A circle and an arc are defined BY their centre, so a request that does not carry one is
    // incomplete, not a request for a circle at the origin. Defaulting it silently put geometry
    // somewhere the caller never asked for and then reported perfectly consistent loops, areas
    // and hole attribution ABOUT THAT WRONG GEOMETRY — which is far more expensive to disbelieve
    // than an error would have been. `p0` is accepted as an alias because that is exactly what a
    // circle stores internally (e.p0 = e.center below), so a caller who writes p0 means centre.
    auto centre_of = [&](const char* what) {
        if (j.contains("center")) return p("center", 0, 0);
        if (j.contains("centre")) return p("centre", 0, 0);
        if (j.contains("p0"))     return p("p0", 0, 0);
        throw std::runtime_error(std::string(what) + " needs a 'center' (or 'p0')");
    };
    if (t == "line") {
        e.type = SketchEntity::Type::Line;
        e.p0 = p("p0", 0, 0); e.p1 = p("p1", 0, 0);
    } else if (t == "circle") {
        e.type   = SketchEntity::Type::Circle;
        e.center = centre_of("circle");
        e.radius = j.value("radius", 0.0);
        e.p0     = e.center;
        if (e.radius <= 0.0) throw std::runtime_error("circle needs a positive 'radius'");
    } else if (t == "arc") {
        e.type        = SketchEntity::Type::Arc;
        e.center      = centre_of("arc");
        e.radius      = j.value("radius", 0.0);
        e.start_angle = j.value("start_angle", 0.0);
        e.end_angle   = j.value("end_angle", 0.0);
        if (e.radius <= 0.0) throw std::runtime_error("arc needs a positive 'radius'");
        e.p0 = e.center + e.radius * Vec2d(std::cos(e.start_angle), std::sin(e.start_angle));
        e.p1 = e.center + e.radius * Vec2d(std::cos(e.end_angle),   std::sin(e.end_angle));
    } else if (t == "point") {
        e.type = SketchEntity::Type::Point;
        e.p0   = p("p", 0, 0);
    } else {
        throw std::runtime_error("unknown entity type '" + t + "' (line, arc, circle, point)");
    }
    return e;
}

json sketch_entity_to(const SketchEntity& e, int index)
{
    json j{{"index", index}, {"construction", e.construction}};
    switch (e.type) {
    case SketchEntity::Type::Line:
        j["type"] = "line";
        j["p0"] = json::array({e.p0.x(), e.p0.y()});
        j["p1"] = json::array({e.p1.x(), e.p1.y()});
        j["length"] = (e.p1 - e.p0).norm();
        break;
    case SketchEntity::Type::Circle:
        j["type"] = "circle";
        j["center"] = json::array({e.center.x(), e.center.y()});
        j["radius"] = e.radius;
        break;
    case SketchEntity::Type::Arc:
        j["type"] = "arc";
        j["center"] = json::array({e.center.x(), e.center.y()});
        j["radius"] = e.radius;
        j["start_angle"] = e.start_angle;
        j["end_angle"]   = e.end_angle;
        j["p0"] = json::array({e.p0.x(), e.p0.y()});
        j["p1"] = json::array({e.p1.x(), e.p1.y()});
        break;
    case SketchEntity::Type::Point:
        j["type"] = "point";
        j["p"] = json::array({e.p0.x(), e.p0.y()});
        break;
    // Ellipses and splines used to serialise as a TYPE NAME and nothing else, so every
    // parameter they have was invisible to the only read-back this project has. A ladder could
    // count them and grade the faceted area of the loop they close (2e-2, the faceting error) —
    // it could not check a single axis, angle or pole. "Precise definition of every aspect"
    // cannot be asserted about an entity whose aspects the instrument cannot see.
    case SketchEntity::Type::Ellipse:
        j["type"]     = "ellipse";
        j["center"]   = json::array({e.center.x(), e.center.y()});
        j["radius"]   = e.radius;     // semi-major (a)
        j["rminor"]   = e.rminor;     // semi-minor (b)
        j["rotation"] = e.rotation;   // major-axis angle, radians
        break;
    case SketchEntity::Type::EllipseArc:
        j["type"]        = "ellipse_arc";
        j["center"]      = json::array({e.center.x(), e.center.y()});
        j["radius"]      = e.radius;
        j["rminor"]      = e.rminor;
        j["rotation"]    = e.rotation;
        j["start_angle"] = e.start_angle;
        j["end_angle"]   = e.end_angle;
        j["p0"] = json::array({e.p0.x(), e.p0.y()});
        j["p1"] = json::array({e.p1.x(), e.p1.y()});
        break;
    case SketchEntity::Type::BSpline: {
        j["type"] = "spline";
        json poles = json::array();
        for (const Vec2d& c : e.ctrl) poles.push_back(json::array({c.x(), c.y()}));
        j["ctrl"] = poles;
        j["p0"] = json::array({e.p0.x(), e.p0.y()});
        j["p1"] = json::array({e.p1.x(), e.p1.y()});
        break;
    }
    }
    return j;
}

// Which entities a verb acts on: an explicit "entities" array, else the current selection,
// else — only where the verb says so — everything. Same precedence the menu uses: what you
// pointed at wins, and the menu never silently acts on the whole sketch.
std::vector<int> sketch_targets(const json& params, DesignSketchTool& t, bool all_if_empty)
{
    std::vector<int> out;
    if (params.contains("entities")) {
        for (const auto& v : params.at("entities")) out.push_back(v.get<int>());
        return out;
    }
    out = t.selection();
    if (out.empty() && all_if_empty)
        for (int i = 0; i < int(t.entities().size()); ++i) out.push_back(i);
    return out;
}

// The face a sketch being drawn is attached to; written onto the Sketch feature by sketch_commit.
struct PendingAttach { int body{-1}; int face{-1}; int datum{-1}; };
PendingAttach g_pending_attach;

json action_sketch_begin(DesignPanel* panel, const json& params)
{
    DesignCanvas* vp = panel->mcp_viewport();
    if (vp == nullptr) throw std::runtime_error("no viewport");
    if (vp->is_sketching()) throw std::runtime_error("a sketch is already open");
    const std::string pl = params.value("plane", std::string("XY"));
    SketchPlane plane = SketchPlane::XY();
    g_pending_attach = {};
    if (params.contains("face")) {   // sketch ON a planar face of a body: the sketch then follows that face through upstream edits
        CadDocument& doc = panel->mcp_doc();
        if (!params["face"].is_number_integer()) throw std::runtime_error("'face' must be a face id from query_topology");
        const int body = params.value("body", int(doc.bodies.size()) - 1), face = params["face"].get<int>();
        if (body < 0 || body >= int(doc.bodies.size())) throw std::runtime_error("body index out of range");
        const TopoDS_Face fc = GeometryEngine::face_by_index(doc.bodies[body].shape, face);
        if (fc.IsNull()) throw std::runtime_error("no such face on that body (ids expire when the model rebuilds)");
        if (!GeometryEngine::cylinder_of_face(fc).ok && GeometryEngine::face_normal_world(fc).norm() < 1e-9) throw std::runtime_error("face is not planar");
        BRepAdaptor_Surface surf(fc);
        if (surf.GetType() != GeomAbs_Plane) throw std::runtime_error("sketch_begin face: the face is not planar");
        Vec3d n = GeometryEngine::face_normal_world(fc).normalized();
        const Vec3d p = GeometryEngine::face_centroid_world(fc), mo = doc.modeling_origin;
        plane.normal = n;
        plane.origin = mo - n * ((mo - p).dot(n));           // the bed-centre point nearest the face, as every other plane
        Vec3d x = Vec3d(1, 0, 0) - n * n.x();
        if (x.norm() < 0.3) x = Vec3d(0, 1, 0) - n * n.y();
        x.normalize();
        plane.x_axis = x;
        plane.y_axis = n.cross(x);
        g_pending_attach = {body, face};
    }
    else if (pl == "XZ") plane = SketchPlane::XZ();
    else if (pl == "YZ") plane = SketchPlane::YZ();
    else if (pl.rfind("datum:", 0) == 0) {
        // "datum:N" = the Nth enabled datum plane, the same row (3+N) the Plane card's base combo names.
        const auto datums = panel->mcp_doc().resolve_datum_planes();
        const int  n      = std::atoi(pl.c_str() + 6);
        if (n < 0 || n >= int(datums.size())) throw std::runtime_error("no such datum plane: " + pl);
        plane = datums[n].second;
        int seen = 0;   // the Plane FEATURE behind that datum: the sketch follows it when the plane moves
        const CadDocument& dd = panel->mcp_doc();
        for (int j = 0; j < int(dd.features.size()); ++j)
            if (dd.features[j].type == CadFeatureType::Plane && dd.features[j].enabled && seen++ == n) { g_pending_attach.datum = j; break; }
    }
    else if (pl != "XY") throw std::runtime_error("plane must be XY, XZ, YZ or datum:N");
    // Every plane passes through modeling_origin (the bed centre), as the GUI's, the datum planes', extrude{profile}'s,
    // hole's and mirror's already do. sketch_begin alone used the world origin, so a sketch and its datum plane disagreed.
    if (pl.rfind("datum:", 0) != 0 && !params.contains("face")) plane.origin = panel->mcp_doc().modeling_origin;
    { PhaseLog t("sketch_begin.begin_sketch"); vp->begin_sketch(plane, DesignSketchTool::Mode::Select); }
    // The panel has to enter sketch mode too, or the app is half in it: the tool sketches, the
    // offer menu offers sketch verbs, and every sketch KEY is dead because key dispatch tests
    // m_ui_mode while the menu tests the viewport. Driving the socket must leave the GUI in the
    // state a user would be in, not a state only the socket can produce.
    { PhaseLog t("sketch_begin.set_mode"); panel->mcp_set_sketch_mode(true); }
    return json{{"ok", true}, {"plane", pl}};
}

json action_sketch_commit(DesignPanel* panel, const json& params)
{
    (void)params;
    DesignCanvas* vp = panel->mcp_viewport();
    if (vp == nullptr || !vp->is_sketching()) throw std::runtime_error("no sketch is open");
    { PhaseLog t("sketch_commit.finish"); vp->finish_sketch(); }
    { PhaseLog t("sketch_commit.set_mode"); panel->mcp_set_sketch_mode(false); }
    panel->mcp_after_change();
    CadDocument& cd = panel->mcp_doc();
    const int last = cd.last_added >= 0 && cd.last_added < int(cd.features.size()) ? cd.last_added : int(cd.features.size()) - 1;
    const bool is_sk = last >= 0 && cd.features[last].type == CadFeatureType::Sketch;
    if (is_sk && g_pending_attach.face >= 0) { cd.features[last].attach_body = g_pending_attach.body; cd.features[last].attach_face = g_pending_attach.face; }
    if (is_sk && g_pending_attach.datum >= 0) cd.features[last].attach_datum = g_pending_attach.datum;
    g_pending_attach = {};
    return json{{"ok", true}, {"features", int(cd.features.size())}, {"sketch_index", is_sk ? last : -1}};
}

// Reopen a committed entity sketch for editing, as a double-click on its tree row does.
json action_sketch_edit(DesignPanel* panel, const json& params)
{
    DesignCanvas* vp = panel->mcp_viewport();
    CadDocument& cd = panel->mcp_doc();
    const int sk = sketch_ref_arg(params, cd);
    if (vp == nullptr || sk < 0 || cd.features[sk].type != CadFeatureType::Sketch || cd.features[sk].entities.empty())
        throw std::runtime_error("sketch_edit needs 'sketch': the index of a committed entity sketch");
    if (vp->is_sketching()) throw std::runtime_error("a sketch is already open");
    panel->mcp_edit_feature(sk);
    return json{{"ok", true}, {"sketching", vp->is_sketching()}};
}

json action_sketch_cancel(DesignPanel* panel, const json& params)
{
    (void)params;
    DesignCanvas* vp = panel->mcp_viewport();
    if (vp == nullptr || !vp->is_sketching()) throw std::runtime_error("no sketch is open");
    vp->cancel_sketch();
    panel->mcp_set_sketch_mode(false);
    panel->mcp_end_sketch_edit();
    g_pending_attach = {};
    return json{{"ok", true}};
}

// The closed outlines a caller would otherwise hand-compute: {shape:"rounded_rect", rect:[x0,y0,x1,y1], radius},
// {shape:"slot", p0:[x,y], p1:[x,y], width} (centre to centre of the end arcs) and
// {shape:"trapezoid", base:[x0,x1], y, top_width, height, top_x0?} (top centred over the base unless top_x0 is given).
// Exact geometry, so the auto-constraint pass welds the corners and tangent joins and sets horizontal / vertical on its own.
std::vector<SketchEntity> sketch_shape_from(const json& params)
{
    const std::string shape = params.at("shape").get<std::string>();
    const bool cons = params.value("construction", false);
    std::vector<SketchEntity> out;
    auto line = [&](Vec2d a, Vec2d b) { SketchEntity e; e.type = SketchEntity::Type::Line; e.p0 = a; e.p1 = b; e.construction = cons; out.push_back(e); };
    auto arc = [&](Vec2d c, double r, double a0, double a1) {
        SketchEntity e; e.type = SketchEntity::Type::Arc; e.center = c; e.radius = r; e.start_angle = a0; e.end_angle = a1; e.construction = cons;
        e.p0 = c + r * Vec2d(std::cos(a0), std::sin(a0)); e.p1 = c + r * Vec2d(std::cos(a1), std::sin(a1));
        out.push_back(e);
    };
    auto pt = [&](const char* k) {
        if (!params.contains(k) || !params[k].is_array() || params[k].size() < 2) throw std::runtime_error(std::string("'") + k + "' must be [x, y]");
        return Vec2d(jn(params[k], 0), jn(params[k], 1));
    };
    const double H = M_PI / 2.0;
    if (shape == "rounded_rect") {
        if (!params.contains("rect") || !params["rect"].is_array() || params["rect"].size() < 4) throw std::runtime_error("rounded_rect needs 'rect' [x0, y0, x1, y1] and 'radius'");
        const double x0 = std::min(jn(params["rect"], 0), jn(params["rect"], 2)), x1 = std::max(jn(params["rect"], 0), jn(params["rect"], 2));
        const double y0 = std::min(jn(params["rect"], 1), jn(params["rect"], 3)), y1 = std::max(jn(params["rect"], 1), jn(params["rect"], 3));
        const double r = params.value("radius", 0.0);
        if (r <= 0 || 2 * r > (x1 - x0) + 1e-9 || 2 * r > (y1 - y0) + 1e-9) throw std::runtime_error("radius must be > 0 and at most half the shorter side");
        line({x0 + r, y0}, {x1 - r, y0}); arc({x1 - r, y0 + r}, r, -H, 0.0);
        line({x1, y0 + r}, {x1, y1 - r}); arc({x1 - r, y1 - r}, r, 0.0, H);
        line({x1 - r, y1}, {x0 + r, y1}); arc({x0 + r, y1 - r}, r, H, 2 * H);
        line({x0, y1 - r}, {x0, y0 + r}); arc({x0 + r, y0 + r}, r, 2 * H, 3 * H);
    } else if (shape == "slot") {
        const Vec2d a = pt("p0"), b = pt("p1");
        const double w = params.value("width", 0.0);
        if (w <= 0 || (b - a).norm() < 1e-9) throw std::runtime_error("slot needs two different centres and a positive 'width'");
        const Vec2d d = (b - a).normalized(), n(-d.y(), d.x());
        const double th = std::atan2(d.y(), d.x()), r = 0.5 * w;
        line(a + n * r, b + n * r); arc(b, r, th - H, th + H);
        line(b - n * r, a - n * r); arc(a, r, th + H, th + 3 * H);
    } else if (shape == "trapezoid") {
        if (!params.contains("base") || !params["base"].is_array() || params["base"].size() < 2) throw std::runtime_error("trapezoid needs 'base' [x0, x1], 'y', 'top_width' and 'height'");
        const double bx0 = jn(params["base"], 0), bx1 = jn(params["base"], 1), y = params.value("y", 0.0);
        const double tw = params.value("top_width", 0.0), h = params.value("height", 0.0);
        if (bx1 <= bx0 || tw <= 0 || h <= 0) throw std::runtime_error("trapezoid needs base x1 > x0, top_width > 0 and height > 0");
        const double tx0 = params.contains("top_x0") ? params["top_x0"].get<double>() : 0.5 * (bx0 + bx1) - 0.5 * tw;
        line({bx0, y}, {bx1, y}); line({bx1, y}, {tx0 + tw, y + h});
        line({tx0 + tw, y + h}, {tx0, y + h}); line({tx0, y + h}, {bx0, y});
    } else
        throw std::runtime_error("unknown shape '" + shape + "' (rounded_rect, slot, trapezoid)");
    return out;
}

json action_sketch_constrain(DesignPanel* panel, const json& params);   // defined below

json action_sketch_add(DesignPanel* panel, const json& params)
{
    DesignSketchTool& t = mcp_sketch(panel);
    std::vector<SketchEntity> ents;
    if (params.contains("entities")) {
        for (const auto& j : params.at("entities")) ents.push_back(sketch_entity_from(j));
    } else if (params.contains("shape")) {
        ents = sketch_shape_from(params);
    } else if (params.contains("type")) {
        ents.push_back(sketch_entity_from(params));      // single-entity shorthand
    } else if (params.contains("rect")) {
        // Corner rectangle as four shared-endpoint lines, so it arrives as ONE closed loop
        // rather than four segments that happen to touch.
        const json& r = params.at("rect");
        if (!r.is_array() || r.size() < 4) throw std::runtime_error("rect must be [x0, y0, x1, y1]");
        const double x0 = jn(r, 0), y0 = jn(r, 1);
        const double x1 = jn(r, 2), y1 = jn(r, 3);
        const bool c = params.value("construction", false);
        auto seg = [&](Vec2d a, Vec2d b) { SketchEntity e; e.type = SketchEntity::Type::Line;
                                           e.p0 = a; e.p1 = b; e.construction = c; return e; };
        ents.push_back(seg({x0, y0}, {x1, y0}));
        ents.push_back(seg({x1, y0}, {x1, y1}));
        ents.push_back(seg({x1, y1}, {x0, y1}));
        ents.push_back(seg({x0, y1}, {x0, y0}));
    } else {
        throw std::runtime_error("sketch_add needs 'entities', a single 'type', 'rect', or a 'shape' (rounded_rect, slot, trapezoid)");
    }
    int base;
    { PhaseLog p("sketch_add.add_entities"); base = t.add_entities_scripted(ents, params.value("infer", true)); }
    panel->mcp_viewport()->request_repaint();
    // A rounded outline: each line meets its arc tangentially (the inference welds the joints; tangency it does not set).
    json tangents = json::array();
    if (params.contains("shape") && base >= 0 && params.value("tangent", true)) {
        const std::string sh = params["shape"].get<std::string>();
        const int n = sh == "rounded_rect" ? 8 : sh == "slot" ? 4 : 0;
        for (int k = 0; k < n; ++k) tangents.push_back(json{{"type", "tangent"}, {"a", base + k}, {"b", base + (k + 1) % n}});
        if (!tangents.empty()) { try { action_sketch_constrain(panel, json{{"atomic", false}, {"constraints", tangents}}); } catch (const std::exception&) { /* geometry stays; dof reports what is free */ } }
    }
    int dof;
    { PhaseLog p("sketch_add.dof"); dof = t.dof(); }
    return json{{"ok", base >= 0}, {"first_index", base}, {"added", int(ents.size())},
                {"entities", int(t.entities().size())}, {"dof", dof}};
}

json action_sketch_select(DesignPanel* panel, const json& params)
{
    DesignSketchTool& t = mcp_sketch(panel);
    std::vector<int> idx;
    if (params.contains("entities"))
        for (const auto& v : params.at("entities")) idx.push_back(v.get<int>());
    const bool any = t.select_indices(idx);
    panel->mcp_viewport()->request_repaint();
    return json{{"ok", true}, {"selected", int(t.selection().size())}, {"any", any}};
}

json action_sketch_delete(DesignPanel* panel, const json& params)
{
    DesignSketchTool& t = mcp_sketch(panel);
    const std::vector<int> tgt = sketch_targets(params, t, false);
    if (tgt.empty()) throw std::runtime_error("nothing selected and no 'entities' given");
    const int before = int(t.entities().size());
    t.select_indices(tgt);
    t.delete_selected();
    panel->mcp_viewport()->request_repaint();
    return json{{"ok", true}, {"removed", before - int(t.entities().size())},
                {"entities", int(t.entities().size())}};
}

json action_sketch_construction(DesignPanel* panel, const json& params)
{
    DesignSketchTool& t = mcp_sketch(panel);
    const std::vector<int> tgt = sketch_targets(params, t, false);
    if (tgt.empty()) throw std::runtime_error("nothing selected and no 'entities' given");
    t.select_indices(tgt);
    const int n = t.toggle_selection_construction();
    panel->mcp_viewport()->request_repaint();
    return json{{"ok", n > 0}, {"changed", n}};
}

json action_sketch_offset(DesignPanel* panel, const json& params)
{
    if (!params.contains("distance")) throw std::runtime_error("sketch_offset needs 'distance'");
    DesignSketchTool& t = mcp_sketch(panel);
    const double d = params.at("distance").get<double>();
    const std::vector<int> tgt = sketch_targets(params, t, true);
    std::vector<SketchEntity> src;
    for (int i : tgt)
        if (i >= 0 && i < int(t.entities().size())) src.push_back(t.entities()[i]);
    if (src.empty()) throw std::runtime_error("nothing to offset");
    const auto out = SketchEngine::offset_entities(src, d);
    if (out.empty()) throw std::runtime_error("offset produced nothing (ellipses and splines are not offset)");
    const int base = t.add_entities_scripted(out);
    panel->mcp_viewport()->request_repaint();
    return json{{"ok", true}, {"first_index", base}, {"added", int(out.size())}, {"dof", t.dof()}};
}

json action_sketch_mirror(DesignPanel* panel, const json& params)
{
    DesignSketchTool& t = mcp_sketch(panel);
    auto pt = [&](const char* k, double dx, double dy) {
        if (!params.contains(k)) return Vec2d(dx, dy);
        const json& a = params.at(k);
        if (!a.is_array() || a.size() < 2) throw std::runtime_error(std::string(k) + " must be [x, y]");
        return Vec2d(jn(a, 0), jn(a, 1));
    };
    const Vec2d a = pt("axis_a", 0, 0), b = pt("axis_b", 0, 1);
    const std::vector<int> tgt = sketch_targets(params, t, true);
    std::vector<SketchEntity> src;
    for (int i : tgt)
        if (i >= 0 && i < int(t.entities().size())) src.push_back(t.entities()[i]);
    if (src.empty()) throw std::runtime_error("nothing to mirror");
    const auto out = SketchEngine::mirror_entities(src, a, b);
    const int base = t.add_entities_scripted(out);
    panel->mcp_viewport()->request_repaint();
    return json{{"ok", true}, {"first_index", base}, {"added", int(out.size())}, {"dof", t.dof()}};
}

// {op: trim|extend|fillet|chamfer|linear_pattern|circular_pattern, ...} on the open sketch, through the code the mouse tools use.
//  trim/extend: at:[x,y] (the point of the entity to cut / grow; the nearest one within tol, default 2 mm).
//  fillet/chamfer: a, b (line indices), radius | distance.
//  linear_pattern: entities, count, step:[dx,dy] (copies of the sources, the originals stay).
//  circular_pattern: entities, count, center:[x,y], angle (total deg, default 360 = evenly round).
json action_sketch_op(DesignPanel* panel, const json& params)
{
    DesignSketchTool& t = mcp_sketch(panel);
    const std::string op = params.value("op", std::string());
    auto pt = [&](const char* k) {
        if (!params.contains(k) || !params[k].is_array() || params[k].size() < 2) throw std::runtime_error(op + " needs '" + k + "': [x, y]");
        return Vec2d(jn(params[k], 0), jn(params[k], 1));
    };
    if (op == "trim" || op == "extend") {
        const bool ok = t.trim_scripted(pt("at"), params.value("tol", 2.0), op == "extend");
        panel->mcp_viewport()->request_repaint();
        return json{{"ok", ok}, {"entities", int(t.entities().size())}, {"dof", t.dof()},
                    {"error", ok ? "" : "nothing within tol of 'at' could be " + std::string(op == "trim" ? "trimmed (it crosses nothing)" : "extended (it meets nothing)")}};
    }
    if (op == "fillet" || op == "chamfer") {
        const bool f = op == "fillet";
        if (!params.contains("a") || !params.contains("b")) throw std::runtime_error(op + " needs 'a' and 'b' (line indices)");
        const char* key = f ? "radius" : "distance";
        if (!params.contains(key)) throw std::runtime_error(op + " needs '" + key + "'");
        const bool ok = t.apply_corner_scripted(params["a"].get<int>(), params["b"].get<int>(), params[key].get<double>(), f);
        panel->mcp_viewport()->request_repaint();
        return json{{"ok", ok}, {"entities", int(t.entities().size())}, {"dof", t.dof()},
                    {"error", ok ? "" : "need two lines that meet at a corner, and a value that does not overrun either"}};
    }
    if (op == "linear_pattern" || op == "circular_pattern") {
        const int count = params.value("count", 2);
        if (count < 2 || count > 500) throw std::runtime_error("count must be 2..500 (the sources count as the first)");
        std::vector<SketchEntity> src;
        for (int i : sketch_targets(params, t, true))
            if (i >= 0 && i < int(t.entities().size())) src.push_back(t.entities()[i]);
        if (src.empty()) throw std::runtime_error("nothing to pattern");
        std::vector<SketchEntity> out;
        const bool lin = op == "linear_pattern";
        const Vec2d step = lin ? pt("step") : Vec2d(0, 0), c = lin ? Vec2d(0, 0) : pt("center");
        const double total = params.value("angle", 360.0);
        const double da = (std::abs(total - 360.0) < 1e-9 ? total / count : total / (count - 1)) * M_PI / 180.0;
        for (int k = 1; k < count; ++k) {
            const auto cp = lin ? SketchEngine::transform_entities(src, step * k, 0.0, 1.0, Vec2d(0, 0))
                                : SketchEngine::transform_entities(src, Vec2d(0, 0), da * k, 1.0, c);
            out.insert(out.end(), cp.begin(), cp.end());
        }
        const int base = t.add_entities_scripted(out);
        panel->mcp_viewport()->request_repaint();
        return json{{"ok", true}, {"first_index", base}, {"added", int(out.size())}, {"dof", t.dof()}};
    }
    throw std::runtime_error("sketch_op: op must be trim | extend | fillet | chamfer | linear_pattern | circular_pattern");
}

json sketch_report(DesignSketchTool& t)
{
    const auto rep = t.loop_report();
    json loops = json::array();
    for (const auto& l : rep.loops) {
        json holes = json::array();
        for (int h : l.holes) holes.push_back(h);
        loops.push_back(json{{"entities", l.ents}, {"holes", holes},
                             {"closed", l.closed}, {"area", l.area}});
    }
    json open_ends = json::array();
    for (const Vec2d& p : rep.open_ends) open_ends.push_back(json::array({p.x(), p.y()}));
    // A profile is buildable when at least one loop closed, nothing is left dangling and no loop
    // crosses or folds back on itself.
    json defects = json::array();
    for (const auto& l : rep.loops)
        if (l.defect) defects.push_back(json::array({l.defect_at.x(), l.defect_at.y()}));
    const bool buildable = !rep.loops.empty() && rep.open_ends.empty() && defects.empty();
    return json{{"closed_loops", loops}, {"open_ends", open_ends}, {"defects", defects}, {"buildable", buildable}};
}

json action_sketch_describe(DesignPanel* panel, const json& params)
{
    (void)params;
    DesignSketchTool& t = mcp_sketch(panel);
    json ents = json::array();
    for (int i = 0; i < int(t.entities().size()); ++i)
        ents.push_back(sketch_entity_to(t.entities()[i], i));
    // The armed TOOL and its pending anchors. Without these the only way to tell which tool a
    // menu row actually armed is to draw with it and infer from what came out — which is how a
    // menu walk that lands one row off gets diagnosed as "the tool is broken".
    static const char* const kModeNames[] = {
        "select", "dimension", "polyline", "line", "rect_corner", "rect_center", "rect_oblique",
        "rect_rounded", "circle_center", "circle_2pt", "point",
        "circle_3pt", "arc_3pt", "arc_tangent", "arc_center", "slot", "slot_arc", "polygon",
        "ellipse", "ellipse_arc", "spline",
        "fillet", "chamfer", "offset", "mirror",
        "trim", "extend",
        "move", "rotate", "scale", "array", "array_polar",
        "transform_art",
        "constrain", "split" };
    const int mi = int(t.mode());
    json cons = json::array();                 // {type: SketchConstraintType as its int, ea, eb}: what a script reads to see WHICH constraints stayed
    for (const auto& c : t.constraints()) cons.push_back(json{{"type", int(c.type)}, {"ea", c.ea}, {"eb", c.eb}});
    json out{{"ok", true},
             {"entities", ents},
             {"constraints", int(t.constraints().size())},
             {"constraint_list", cons},
             {"dof", t.dof()},
             {"solve_ok", t.solve_ok()},
             {"tool", (mi >= 0 && mi < int(sizeof(kModeNames) / sizeof(kModeNames[0])))
                          ? kModeNames[mi] : "unknown"},
             {"pending", t.pending_points()},
             {"editing", t.value_field_open()},
             {"reference_quotes", t.reference_count()},
             {"hover_axis", t.hover_axis()},
             {"selection", t.selection()}};
    out.update(sketch_report(t));
    return out;
}

json action_sketch_validate(DesignPanel* panel, const json& params)
{
    DesignSketchTool& t = mcp_sketch(panel);
    const double tol = params.value("tolerance", 1e-3);
    json out{{"ok", true}, {"tolerance", tol}, {"dof", t.dof()}, {"solve_ok", t.solve_ok()}};
    out.update(sketch_report(t));
    return out;
}

json action_sketch_heal(DesignPanel* panel, const json& params)
{
    DesignSketchTool& t = mcp_sketch(panel);
    const double tol = params.value("tolerance", 1e-3);
    const bool   ic  = params.value("ignore_construction", true);
    const int welded = t.heal_coincidences(tol, ic);
    panel->mcp_viewport()->request_repaint();
    json out{{"ok", true}, {"welded", welded}, {"tolerance", tol},
             {"dof", t.dof()}, {"solve_ok", t.solve_ok()}};
    out.update(sketch_report(t));
    return out;
}

// Why sketch_set_value exists: committing a typed dimension could previously only be exercised
// by driving the in-canvas value field, and the rig's window manager never gives that frame
// keyboard focus, so the behaviour of apply_dimension on CONSTRAINED geometry was untestable.
// This calls the same function the widget calls, so the geometry can be asserted with no window
// manager involved. Note apply_dimension clears the selection.
json action_sketch_set_value(DesignPanel* panel, const json& params)
{
    DesignSketchTool& t = mcp_sketch(panel);
    if (!params.contains("value")) throw std::runtime_error("sketch_set_value needs 'value'");
    const double value = params["value"].get<double>();
    const DesignSketchTool::DimType kind = t.dimension_kind();
    if (kind == DesignSketchTool::DimType::None)
        throw std::runtime_error("the selection has no value to set — pick a line, an arc, a circle, or two entities");

    const char* kind_name = "none";
    switch (kind) {
    case DesignSketchTool::DimType::Length:         kind_name = "length"; break;
    case DesignSketchTool::DimType::Radius:         kind_name = "radius"; break;
    case DesignSketchTool::DimType::Diameter:       kind_name = "diameter"; break;
    case DesignSketchTool::DimType::Angle:          kind_name = "angle"; break;
    case DesignSketchTool::DimType::Distance:       kind_name = "distance"; break;
    case DesignSketchTool::DimType::DistanceToLine: kind_name = "distance_to_line"; break;
    default: break;
    }

    // Validate BEFORE apply_dimension, at the socket boundary. The tool only MOVES geometry when
    // the value passes its own per-case thresholds, but it records the driving constraint
    // UNCONDITIONALLY afterwards — a negative/zero/NaN value that moved nothing would still be
    // pushed to the solver as a constraint it must satisfy and cannot, silently corrupting the
    // sketch rather than failing. (apply_dimension has the same flaw for any other caller; this
    // guard protects the socket, not the tool.) Fail loudly instead of recording a poison value.
    if (!std::isfinite(value))
        throw std::runtime_error("dimension must be finite — NaN or infinity is not a dimension");
    switch (kind) {
    case DesignSketchTool::DimType::Length:
    case DesignSketchTool::DimType::Radius:
    case DesignSketchTool::DimType::Diameter:
        if (value <= 0.0)
            throw std::runtime_error(std::string(kind_name) + " must be positive (got " + std::to_string(value) + ")");
        break;
    case DesignSketchTool::DimType::Distance:
    case DesignSketchTool::DimType::DistanceToLine:
        if (value < 0.0)
            throw std::runtime_error(std::string(kind_name) + " must be >= 0 (zero means coincident / on the line)");
        break;
    case DesignSketchTool::DimType::Angle:
    default:
        break;   // any finite angle is valid
    }

    const double before = t.dimension_current();
    t.apply_dimension(value);
    panel->mcp_viewport()->request_repaint();

    json out{{"ok", true}, {"kind", kind_name}, {"before", before}, {"value", value},
             {"dof", t.dof()}, {"solve_ok", t.solve_ok()}};
    out.update(sketch_report(t));
    return out;
}

// Verbs whose handler opens a MODAL dialog. This matters more than it looks: the socket thread
// posts the call to the wx main thread and waits 15 s on a future, so a verb that blocks that
// thread inside ShowModal() times the RPC out AND leaves the main thread blocked until a human
// dismisses the dialog — every later call then times out too, 15 s at a time. Which is exactly
// the trap for the deck user this surface exists for: one button press and the app is modal,
// waiting for a mouse they may not be reaching for.
//
// So run_verb NEVER dispatches inline. The list here is only so list_verbs can label the keys
// that will want a mouse; re-derive it with
//     grep -n ShowModal src/slic3r/GUI/CAD/DesignPanel.cpp
// and map each handler back to its action string in DesignOffer.hpp.
bool verb_is_modal(const char* id)
{
    static const char* kModal[] = { "sk_text", "sk_svg", "colour" };
    for (const char* m : kModal)
        if (std::strcmp(m, id) == 0) return true;
    return false;
}

// Why list_verbs exists: the deck profile in VSD_n1_streamcontroller is built by parsing
// DesignPanel's key tables out of the SOURCE, so a verb without a keyboard shortcut is invisible
// to it. Serving the whole offer table over the socket lets the profile be generated from the
// running app instead, and lets a deck key name a verb rather than spend a letter.
json action_list_verbs(DesignPanel* panel, const json& params)
{
    const int      kind      = panel->mcp_offer_selection_kind();
    const uint32_t bit       = offer_bit(OfferSel(kind));
    const bool     applicable_only = params.value("applicable_only", false);
    const bool     has_sketch_mode = params.contains("sketch_mode");
    const bool     want_sketch_mode = has_sketch_mode && params["sketch_mode"].get<bool>();

    json verbs = json::array();
    for (int i = 0; i < kOfferVerbCount; ++i) {
        const OfferVerb& v = kOfferVerbs[i];
        const bool applies = (v.accepts & bit) != 0;
        if (applicable_only && !applies) continue;
        if (has_sketch_mode && v.sketch_mode != want_sketch_mode) continue;
        // Verbs whose action is nullptr exist in the vocabulary but have no GUI path yet — report
        // them with a null action rather than dropping them.
        verbs.push_back(json{
            {"id", v.id},
            {"name", v.name},
            {"row", v.row},
            {"row_name", kOfferRowNames[v.row]},
            {"key", v.key ? json(v.key) : json(nullptr)},
            {"action", v.action ? json(v.action) : json(nullptr)},
            {"sketch_mode", v.sketch_mode},
            {"applies", applies},
            {"modal", verb_is_modal(v.id)},   // opening a dialog: this key will want a mouse
            {"hint", v.hint ? json(v.hint) : json(nullptr)},
        });
    }
    return json{{"ok", true}, {"selection_kind", kind}, {"count", verbs.size()},
                {"verbs", std::move(verbs)}};
}

// One vocabulary for the agent: every tool (MCP method) and every offer verb (what the ribbon and the context menu run), with
// whether it can run now and, when it cannot, why - the same sentence the GUI shows.
json describe_tools();
json call_method(DesignPanel* panel, const std::string& method, const json& params);
json action_list_commands(DesignPanel* panel, const json& params)
{
    const std::string filter = params.value("filter", std::string());
    auto match = [&](const std::string& s) { return filter.empty() || s.find(filter) != std::string::npos; };
    json out = json::array();
    const json dt = describe_tools();
    for (const json& t : dt["tools"]) {
        const std::string n = t["name"].get<std::string>();
        if (n == "execute" || !match(n)) continue;
        out.push_back(json{{"command", n}, {"kind", "tool"}, {"summary", t.value("summary", std::string())}, {"read_only", t.value("readOnly", false)}, {"enabled", true}});
    }
    const int kind = panel->mcp_offer_selection_kind();
    const uint32_t bit = offer_bit(OfferSel(kind));
    for (int i = 0; i < kOfferVerbCount; ++i) {
        const OfferVerb& v = kOfferVerbs[i];
        if (!match(v.id) || v.action == nullptr) continue;
        const bool applies = (v.accepts & bit) != 0 || DesignPanel::offer_verb_opens_card(v);
        json e{{"command", std::string("verb:") + v.id}, {"kind", "verb"}, {"summary", v.hint ? v.hint : ""}, {"read_only", false}, {"enabled", applies}};
        if (!applies) e["reason"] = v.refusal ? v.refusal : "does not apply to the current selection";
        out.push_back(std::move(e));
    }
    return json{{"ok", true}, {"count", out.size()}, {"commands", std::move(out)}};
}

// {command, params, verbose}: a tool by name, or an offer verb by id (what the ribbon would run on the current selection).
json action_execute(DesignPanel* panel, const json& params)
{
    if (!params.contains("command") || !params["command"].is_string()) throw std::runtime_error("execute needs 'command' (see list_commands)");
    const std::string cmd = params["command"].get<std::string>();
    const json p = params.contains("params") ? params["params"] : json::object();
    if (!p.is_object()) throw std::runtime_error("'params' must be an object");
    if (cmd == "execute") throw std::runtime_error("execute cannot run itself");
    json r;
    const json dt = describe_tools();
    bool is_tool = false;
    for (const json& t : dt["tools"]) is_tool = is_tool || t["name"] == cmd;
    const bool prefixed = cmd.rfind("verb:", 0) == 0;
    const std::string vid = prefixed ? cmd.substr(5) : cmd;
    bool is_verb = false;
    for (int i = 0; i < kOfferVerbCount; ++i) is_verb = is_verb || (vid == kOfferVerbs[i].id);
    if (is_tool && !prefixed) r = call_method(panel, cmd, p);
    else if (is_verb)         { json vp = p; vp["verb"] = vid; r = call_method(panel, "run_verb", vp); }
    else throw std::runtime_error("unknown command '" + cmd + "' (list_commands lists them; ribbon verbs are \"verb:<id>\")");
    if (!params.value("verbose", true) && r.is_object()) return json{{"ok", r.value("ok", true)}, {"error", r.value("error", std::string())}};
    return r;
}

json action_run_verb(DesignPanel* panel, const json& params)
{
    if (!params.contains("verb")) throw std::runtime_error("run_verb needs 'verb' (an offer verb id)");
    const std::string verb = params["verb"].get<std::string>();

    // Scan the offer table BEFORE dispatching so the failure message can tell an unknown id from
    // one that exists in the vocabulary but has no GUI path (action == nullptr).
    bool known = false;
    bool has_action = false;
    const char* action = nullptr;
    for (int i = 0; i < kOfferVerbCount; ++i) {
        if (std::strcmp(kOfferVerbs[i].id, verb.c_str()) == 0) {
            known = true;
            has_action = (kOfferVerbs[i].action != nullptr);
            action = kOfferVerbs[i].action;
            break;
        }
    }

    if (!known)      throw std::runtime_error("run_verb: unknown verb '" + verb + "'");
    if (!has_action) throw std::runtime_error("run_verb: '" + verb + "' has no GUI path yet");

    // Whether the verb would be OFFERED for the current selection. Not a refusal: the GUI lets
    // you press a tool's shortcut whatever is selected, and refusing here would make the socket
    // stricter than the keyboard for no reason. Reported so a caller can tell "did nothing
    // because it did not apply" from "did nothing because it is broken".
    const int      kind    = panel->mcp_offer_selection_kind();
    const uint32_t bit     = offer_bit(OfferSel(kind));
    bool           applies = false;
    for (int i = 0; i < kOfferVerbCount; ++i)
        if (std::strcmp(kOfferVerbs[i].id, verb.c_str()) == 0) { applies = (kOfferVerbs[i].accepts & bit) != 0 || DesignPanel::offer_verb_opens_card(kOfferVerbs[i]); break; }

    // The rule is not "validate more", it is "the socket should offer exactly what the GUI
    // offers, no more and no less". A "btn:"/"fly:" verb is reachable in the GUI ONLY through
    // the offer menu, which GREYS its row when it does not apply to the current selection — so
    // a socket caller must not be able to fire it either. But a "key:" verb is reachable from
    // the KEYBOARD whatever is selected, and the app permits that, so refusing it would make
    // the socket stricter than the keyboard for no reason. Refuse only the menu-only verbs.
    if (!applies && action &&
        (std::strncmp(action, "btn:", 4) == 0 || std::strncmp(action, "fly:", 4) == 0)) {
        throw std::runtime_error("run_verb: '" + verb +
                                 "' does not apply to the current selection (selection_kind " +
                                 std::to_string(kind) + ")");
    }

    // Dispatch on the NEXT turn of the event loop, never inline. See verb_is_modal above: a verb
    // that opens a dialog would otherwise block the thread this call is running on. Deferring
    // costs the ability to report the verb's outcome — which run_offer_action never returned
    // anyway — and buys a socket that cannot be wedged by any verb in the table.
    wxGetApp().CallAfter([panel, verb]() { panel->mcp_run_verb(verb.c_str()); });

    return json{{"ok", true}, {"verb", verb}, {"dispatched", true},
                {"applies", applies}, {"modal", verb_is_modal(verb.c_str())},
                {"selection_kind", kind}};
}

json action_mirror(DesignPanel* panel, const json& params)
{
    std::string m_str = params.value("mode", std::string("new"));
    BooleanMode m = (m_str == "add") ? BooleanMode::Add : BooleanMode::New;
    CadDocument& doc = panel->mcp_doc();
    if (doc.bodies.empty()) throw std::runtime_error("no body to mirror");
    int bi = target_body_arg(params, doc);
    bool keep = params.value("keep_original", true);
    doc.checkpoint();
    int idx = doc.add_mirror(plane_from(params, doc), bi, m, "Mirror");
    doc.features[idx].mirror_keep_original = keep;
    bool ok = doc.recompute();
    if (!ok) { const std::string why = doc.error; doc.undo(); doc.error = why; }
    panel->mcp_after_change();
    return json{{"ok", ok}, {"mirror_index", idx}, {"bodies", int(doc.bodies.size())}, {"error", doc.error}};
}

json action_transform(DesignPanel* panel, const json& params)
{
    CadDocument& doc = panel->mcp_doc();
    if (doc.bodies.empty()) throw std::runtime_error("no body to transform");
    int bi = target_body_arg(params, doc);
    Vec3d translate(params.value("dx", 0.0), params.value("dy", 0.0), params.value("dz", 0.0));
    Vec3d axis(params.value("axis_x", 0.0), params.value("axis_y", 0.0), params.value("axis_z", 1.0));
    Vec3d pivot(params.value("pivot_x", 0.0), params.value("pivot_y", 0.0), params.value("pivot_z", 0.0));
    double angle = params.value("angle", 0.0);
    bool copy = params.value("copy", false);
    const double scale = params.value("scale", 1.0);   // uniform, about the pivot
    if (!(scale > 1e-6)) throw std::runtime_error("scale must be > 0");
    doc.checkpoint();
    int idx = doc.add_transform(bi, translate, axis, pivot, angle, copy, "Transform");
    if (idx >= 0) doc.features[size_t(idx)].xf_scale = scale;
    bool ok = doc.recompute();
    if (!ok) { const std::string why = doc.error; doc.undo(); doc.error = why; }
    panel->mcp_after_change();
    return json{{"ok", ok}, {"transform_index", idx}, {"bodies", int(doc.bodies.size())}, {"error", doc.error}};
}

// {a, b, tolerance=0.05, keep_tool=false} (body index or name; also accepts target/tool) -- stitch two sheets that meet along an edge into
// one: a Boolean union with a fuzzy tolerance, so it stays an editable Boolean feature. Edges closer than `tolerance` are merged.
json action_stitch(DesignPanel* panel, const json& params)
{
    json p = params;
    if (!p.contains("target") && p.contains("a")) p["target"] = p["a"];
    if (!p.contains("tool")   && p.contains("b")) p["tool"]   = p["b"];
    p["op"] = "union";
    if (!p.contains("tolerance")) p["tolerance"] = 0.05;
    return action_boolean(panel, p);
}

// Union the newest body into `body` with a fuzzy tolerance; true when it took. A failed stitch is rolled back, the caller's feature stays.
bool stitch_last_into(CadDocument& doc, int body, double tol)
{
    const int nb = int(doc.bodies.size());
    doc.add_boolean(BooleanMode::Add, body, nb - 1, false, tol, -1, -1, "Stitch");
    if (doc.recompute()) return true;
    const std::string why = doc.error;
    doc.undo(); doc.recompute(); doc.error = why;
    return false;
}

// The extension of a sheet past a CURVED free edge: the edge is sampled, at each point the direction across the edge in the surface's
// tangent plane (away from the face) is taken, and a ruled loft joins the edge to its copy moved `dist` along those directions.
// That is the tangent continuation of the sheet (a cylinder's rim goes on as a cylinder, a cone's as its straight generators), built
// from two 3D sketches and a surface loft, so it stays an editable history.
json extend_curved(DesignPanel* panel, CadDocument& doc, int body, const TopoDS_Edge&, const json& params, double dist)
{
    const int edge = params["edge"].get<int>(), face = params.value("face", -1), samples = params.value("samples", 48);
    doc.checkpoint();
    const int s1 = doc.add_edge_curve(body, {edge}, face, 0.0, samples, "Edge");
    const int s2 = doc.add_edge_curve(body, {edge}, face, dist, samples, "Extension edge");
    const int lf = doc.add_surface_loft({s1, s2}, true, "Extension");
    if (!doc.recompute()) {
        const std::string why = doc.error; doc.undo(); doc.error = why; panel->mcp_after_change();
        return json{{"ok", false}, {"error", why}};
    }
    const bool stitched = params.value("stitch", true) && stitch_last_into(doc, body, params.value("tolerance", 0.05));
    panel->mcp_after_change();
    return json{{"ok", true}, {"curved", true}, {"feature_index", lf}, {"stitched", stitched}, {"bodies", int(doc.bodies.size())}, {"error", doc.error}};
}

// {body?, edge, distance, face?, stitch=true, tolerance=0.05} -- grow a sheet past a straight free edge, in the plane of its (planar) face,
// away from the face. A line sketch standing on the edge, perpendicular to that direction, extruded as a surface and stitched on.
json action_surface_extend(DesignPanel* panel, const json& params)
{
    CadDocument& doc = panel->mcp_doc();
    if (!params.contains("edge") || !params["edge"].is_number_integer()) throw std::runtime_error("surface_extend needs 'edge' (id from query_topology)");
    const double dist = params.value("distance", 0.0);
    if (!(dist > 0)) throw std::runtime_error("surface_extend needs 'distance' > 0");
    int body = target_body_arg(params, doc);
    if (body < 0) body = int(doc.bodies.size()) - 1;   // omitted: the last one
    if (body < 0 || body >= int(doc.bodies.size())) throw std::runtime_error("no such body");
    const TopoDS_Shape sh = doc.bodies[body].shape;
    const TopoDS_Edge e = GeometryEngine::edge_by_index(sh, params["edge"].get<int>());
    if (e.IsNull()) throw std::runtime_error("no such edge on that body (ids expire when the model rebuilds)");
    return extend_curved(panel, doc, body, e, params, dist);   // two 3D sketches that follow the edge, and a ruled loft between them
}

// {body?, edges:[ids], samples=48, stitch=true, tolerance=0.05} -- close a hole: the edges that bound it (a closed loop, any order)
// become a 3D polyline sampled along them, a filling surface spans it, and the patch is stitched to the body. The boundary
// need not be planar; curved edges are followed by `samples` points each, so the patch edge is within the chord sag of the hole.
json action_surface_patch(DesignPanel* panel, const json& params)
{
    CadDocument& doc = panel->mcp_doc();
    if (!params.contains("edges") || !params["edges"].is_array() || params["edges"].empty()) throw std::runtime_error("surface_patch needs 'edges': the ids bounding the hole");
    int body = target_body_arg(params, doc);
    if (body < 0) body = int(doc.bodies.size()) - 1;   // omitted: the last one
    if (body < 0 || body >= int(doc.bodies.size())) throw std::runtime_error("no such body");
    std::vector<int> edges;
    for (const auto& id : params["edges"]) {
        if (GeometryEngine::edge_by_index(doc.bodies[body].shape, id.get<int>()).IsNull())
            throw std::runtime_error("no such edge " + std::to_string(id.get<int>()) + " (ids expire when the model rebuilds)");
        edges.push_back(id.get<int>());
    }
    doc.checkpoint();
    // one edge (a closed rim) or several that chain into a loop; the 3D sketch follows them
    const int sk = doc.add_edge_curve(body, edges, -1, 0.0, params.value("samples", 48), "Patch boundary");
    const int fi = doc.add_surface_fill(sk, "Patch");
    if (!doc.recompute()) {
        const std::string why = doc.error; doc.undo(); doc.error = why; panel->mcp_after_change();
        return json{{"ok", false}, {"error", why}};
    }
    const bool stitched = params.value("stitch", true) && stitch_last_into(doc, body, params.value("tolerance", 0.05));
    panel->mcp_after_change();
    return json{{"ok", true}, {"boundary_index", sk}, {"feature_index", fi}, {"stitched", stitched}, {"bodies", int(doc.bodies.size())}, {"error", doc.error}};
}

json distance_report(const TopoDS_Shape& a, const TopoDS_Shape& b);   // defined with the verification tools below

// {op: scan|limit|seek, name | mate (+field), from, to, steps?, a?, b?, target?, tol?, min_volume?} -- drive a joint through its range and
// ask the questions a mechanism needs answered. The driven value is a variable (`name`) or a mate feature's own angle / offset
// (`mate`, field angle for a revolute, offset otherwise). Every probe rebuilds the real model, so the pose of every body in a chain
// of mates is exact, and the design is put back as it was.
//   scan:  `steps` equal steps from..to; per step the centre of mass of every body and the overlapping pairs.
//   limit: from `from` toward `to`, the first value at which a pair NOT already overlapping at `from` starts to (restrict with a/b):
//          `free_to` is the last clear value and `contact` the first overlapping one, bisected to `tol`.
//   seek:  the value in from..to at which the distance between bodies a and b equals `target` (default 0, i.e. touching).
json action_joint_motion(DesignPanel* panel, const json& params)
{
    CadDocument& doc = panel->mcp_doc();
    const std::string op = params.value("op", std::string("scan"));
    if (op != "scan" && op != "limit" && op != "seek") throw std::runtime_error("joint_motion: op must be scan | limit | seek");
    if (!params.contains("from") || !params.contains("to")) throw std::runtime_error("joint_motion needs 'from' and 'to' (degrees for a revolute joint, mm for a slider)");
    const double v0 = params["from"].get<double>(), v1 = params["to"].get<double>();
    if (v0 == v1) throw std::runtime_error("'from' and 'to' are the same value");
    const std::string var = params.value("name", std::string());
    const int mate = params.value("mate", -1);
    std::string saved_expr;
    std::function<void(double)> set;
    if (!var.empty()) {
        if (!doc.variables.count(var)) throw std::runtime_error("no variable '" + var + "'");
        saved_expr = doc.variables[var];
        set = [&doc, var](double v) { std::ostringstream os; os.imbue(std::locale::classic()); os.precision(15); os << v; doc.variables[var] = os.str(); };
    } else if (mate >= 0) {
        if (mate >= int(doc.features.size()) || doc.features[size_t(mate)].type != CadFeatureType::Mate) throw std::runtime_error("'mate' is not a Mate feature index");
        const std::string field = params.value("field", doc.features[size_t(mate)].mate_kind == 2 ? std::string("angle") : std::string("offset"));
        if (field != "angle" && field != "offset") throw std::runtime_error("field is angle | offset (a field bound to a variable is driven through that variable: pass 'name')");
        set = [&doc, mate, field](double v) { (field == "angle" ? doc.features[size_t(mate)].mate_angle : doc.features[size_t(mate)].mate_offset) = v; };
    } else throw std::runtime_error("joint_motion needs 'name' (a variable bound to the joint) or 'mate' (a Mate feature index)");
    auto body_arg = [&](const char* k) -> int {
        if (!params.contains(k)) return -1;
        const json& v = params[k];
        return v.is_string() ? body_by_name(doc, v.get<std::string>()) : v.get<int>();
    };
    const int pa = body_arg("a"), pb = body_arg("b");
    const double min_vol = params.value("min_volume", 1e-6);   // as check_interference: a corner just past touching overlaps by ~1e-6 mm3
    const double tol = params.value("tol", 1e-3);
    auto eval = [&](double v) {
        set(v);
        try { return doc.recompute(); } catch (const std::exception& e) { doc.error = e.what(); return false; }
    };
    using Pair = std::pair<int, int>;
    auto hits = [&]() {
        std::map<Pair, double> m;
        for (const auto& h : doc.check_interference(min_vol)) {
            const Pair p(std::min(h.body_a, h.body_b), std::max(h.body_a, h.body_b));
            if (pa >= 0 && pb >= 0 && p != Pair(std::min(pa, pb), std::max(pa, pb))) continue;
            m[p] = h.volume;
        }
        return m;
    };
    auto at = [&](int k, int steps) { return v0 + (v1 - v0) * k / double(steps); };

    doc.checkpoint();
    auto run = [&]() -> json {
        if (op == "scan") {
            const int steps = std::max(1, std::min(200, params.value("steps", 10)));
            json rows = json::array();
            for (int k = 0; k <= steps; ++k) {
                const double v = at(k, steps);
                json row{{"value", v}};
                if (!eval(v)) { row["rebuilt"] = false; row["error"] = doc.error; rows.push_back(row); continue; }
                json bodies = json::array(), col = json::array();
                for (int i = 0; i < int(doc.bodies.size()); ++i) {
                    const auto mp = doc.body_mass_properties(i);
                    bodies.push_back(json{{"index", i}, {"center_of_mass", json::array({mp.center_of_mass.x(), mp.center_of_mass.y(), mp.center_of_mass.z()})}});
                }
                for (const auto& [p, vol] : hits()) col.push_back(json{{"a", p.first}, {"b", p.second}, {"volume", vol}});
                row["rebuilt"] = true; row["bodies"] = bodies; row["collisions"] = col;
                rows.push_back(row);
            }
            return json{{"ok", true}, {"op", op}, {"rows", rows}};
        }
        const int steps = std::max(2, std::min(400, params.value("steps", 36)));
        int evals = 0;
        if (op == "limit") {
            if (!eval(v0)) return json{{"ok", false}, {"error", "the model does not rebuild at 'from': " + doc.error}};
            const auto initial = hits();
            auto fresh = [&](double v, Pair& which, double& vol) {
                ++evals;
                if (!eval(v)) { which = Pair(-1, -1); vol = 0; return true; }   // a pose that cannot be built is a limit as well
                for (const auto& [p, x] : hits()) if (!initial.count(p)) { which = p; vol = x; return true; }
                return false;
            };
            Pair w; double vol = 0;
            for (int k = 1; k <= steps; ++k) {
                if (!fresh(at(k, steps), w, vol)) continue;
                double lo = at(k - 1, steps), hi = at(k, steps);
                for (int it = 0; it < 60 && std::abs(hi - lo) > tol; ++it) {
                    const double mid = 0.5 * (lo + hi);
                    Pair w2; double v2 = 0;
                    if (fresh(mid, w2, v2)) hi = mid; else lo = mid;
                }
                fresh(hi, w, vol);
                json ign = json::array();
                for (const auto& [p, x] : initial) ign.push_back(json::array({p.first, p.second}));
                return json{{"ok", true}, {"op", op}, {"free_to", lo}, {"contact", hi}, {"pair", json::array({w.first, w.second})},
                            {"volume_at_contact", vol}, {"ignored_overlaps_at_from", ign}, {"evaluations", evals},
                            {"note", w.first < 0 ? "the model stops rebuilding at 'contact'" : ""}};
            }
            return json{{"ok", true}, {"op", op}, {"contact", nullptr}, {"free_through_range", true}, {"evaluations", evals}};
        }
        // seek
        if (pa < 0 || pb < 0 || pa == pb) throw std::runtime_error("seek needs two different bodies 'a' and 'b'");
        const double target = params.value("target", 0.0);
        auto f = [&](double v, bool& ok) {
            ++evals; ok = eval(v);
            if (!ok || pa >= int(doc.bodies.size()) || pb >= int(doc.bodies.size())) { ok = false; return 0.0; }
            const json r = distance_report(doc.bodies[size_t(pa)].shape, doc.bodies[size_t(pb)].shape);
            return (r["distance"].is_number() ? r["distance"].get<double>() : 0.0) - target;
        };
        bool ok; double prev = f(v0, ok);
        if (!ok) return json{{"ok", false}, {"error", "the model does not rebuild at 'from': " + doc.error}};
        for (int k = 1; k <= steps; ++k) {
            const double cur = f(at(k, steps), ok);
            if (!ok) continue;
            if (prev * cur <= 0) {
                double lo = at(k - 1, steps), hi = at(k, steps), flo = prev;
                for (int it = 0; it < 60 && std::abs(hi - lo) > tol; ++it) {
                    const double mid = 0.5 * (lo + hi), fm = f(mid, ok);
                    if (!ok) break;
                    if (flo * fm <= 0) hi = mid; else { lo = mid; flo = fm; }
                }
                const double v = 0.5 * (lo + hi), fv = f(v, ok);
                return json{{"ok", true}, {"op", op}, {"value", v}, {"distance", fv + target}, {"target", target}, {"evaluations", evals}};
            }
            prev = cur;
        }
        return json{{"ok", true}, {"op", op}, {"value", nullptr}, {"error", "the distance does not reach the target within from..to"}, {"evaluations", evals}};
    };
    json out;
    auto restore = [&]() {
        if (!var.empty()) doc.variables[var] = saved_expr;
        doc.undo();
        if (!var.empty()) doc.variables[var] = saved_expr;
        try { doc.recompute(); } catch (const std::exception&) {}
        panel->mcp_after_change();
    };
    try { out = run(); } catch (...) { restore(); throw; }
    restore();
    return out;
}

// {face, body?, distance} -- press-pull: move a planar face along its normal. + grows the body out, - cuts it in (the kernel's face-extrude).
json action_push_pull(DesignPanel* panel, const json& params)
{
    if (!params.contains("face") || !params["face"].is_number_integer()) throw std::runtime_error("push_pull needs 'face' (id from query_topology)");
    const double d = params.value("distance", 0.0);
    if (std::abs(d) < 1e-9) throw std::runtime_error("push_pull needs a non-zero 'distance' (+ out of the body, - into it)");
    CadDocument& doc = panel->mcp_doc();
    if (doc.bodies.empty()) throw std::runtime_error("no body");
    const int bi = target_body_arg(params, doc);
    doc.checkpoint();
    const int idx = doc.add_extrude_face(params["face"].get<int>(), d, false, BooleanMode::Add, "Push/Pull");
    if (idx >= 0) doc.features[size_t(idx)].target_body = bi;
    bool ok = doc.recompute();
    if (!ok) { const std::string why = doc.error; doc.undo(); doc.error = why; }
    panel->mcp_after_change();
    return json{{"ok", ok}, {"feature_index", idx}, {"bodies", int(doc.bodies.size())}, {"error", doc.error}};
}

json action_thicken(DesignPanel* panel, const json& params)
{
    if (!params.contains("face")) throw std::runtime_error("thicken needs 'face' (id from query_topology)");
    CadDocument& doc = panel->mcp_doc();
    if (doc.bodies.empty()) throw std::runtime_error("no body to thicken");
    int bi = target_body_arg(params, doc);
    int face = params["face"].get<int>();
    double thickness = params.value("thickness", 2.0);
    bool flip = params.value("flip", false);
    doc.checkpoint();
    int idx = doc.add_thicken(bi, face, thickness, flip, "Thicken");
    bool ok = doc.recompute();
    if (!ok) { const std::string why = doc.error; doc.undo(); doc.error = why; }
    panel->mcp_after_change();
    return json{{"ok", ok}, {"thicken_index", idx}, {"bodies", int(doc.bodies.size())}, {"error", doc.error}};
}

json action_split(DesignPanel* panel, const json& params)
{
    if (!params.contains("face")) throw std::runtime_error("split needs 'face' (id from query_topology)");
    CadDocument& doc = panel->mcp_doc();
    if (doc.bodies.empty()) throw std::runtime_error("no body to split");
    int bi = target_body_arg(params, doc);
    int face_body = params.value("face_body", -1);
    int face = params["face"].get<int>();
    bool keep_upper = params.value("keep_upper", true);
    bool keep_lower = params.value("keep_lower", true);
    doc.checkpoint();
    int idx = doc.add_split_by_face(bi, face_body, face, keep_upper, keep_lower, "Split");
    bool ok = doc.recompute();
    if (!ok) { const std::string why = doc.error; doc.undo(); doc.error = why; }
    panel->mcp_after_change();
    return json{{"ok", ok}, {"split_index", idx}, {"bodies", int(doc.bodies.size())}, {"error", doc.error}};
}

json action_project(DesignPanel* panel, const json& params)
{
    CadDocument& doc = panel->mcp_doc();
    if (doc.bodies.empty()) throw std::runtime_error("no source body to project from");
    int source_body = params.value("source_body", -1);
    int face = params.value("face", -1);
    std::vector<int> edges;
    if (params.contains("edges") && params["edges"].is_array())
        for (const auto& v : params["edges"]) edges.push_back(v.get<int>());
    SketchPlane pl = plane_from(params, doc);
    doc.checkpoint();
    int idx = doc.add_project_edges(source_body, edges, face, pl, "Project");
    bool ok = doc.recompute();
    if (!ok) { const std::string why = doc.error; doc.undo(); doc.error = why; }
    panel->mcp_after_change();
    return json{{"ok", ok}, {"project_index", idx}, {"bodies", int(doc.bodies.size())}, {"error", doc.error}};
}

json action_delete_face(DesignPanel* panel, const json& params)
{
    if (!params.contains("faces")) throw std::runtime_error("delete_face needs 'faces' (array of face ids)");
    CadDocument& doc = panel->mcp_doc();
    if (doc.bodies.empty()) throw std::runtime_error("no body to delete faces from");
    int bi = target_body_arg(params, doc);
    std::vector<int> faces;
    if (params["faces"].is_array())
        for (const auto& v : params["faces"]) faces.push_back(v.get<int>());
    doc.checkpoint();
    int idx = doc.add_delete_face(bi, faces, "DeleteFace");
    bool ok = doc.recompute();
    if (!ok) { const std::string why = doc.error; doc.undo(); doc.error = why; }
    panel->mcp_after_change();
    return json{{"ok", ok}, {"feature_index", idx}, {"bodies", int(doc.bodies.size())}, {"error", doc.error}};
}

json action_bridge(DesignPanel* panel, const json& params)
{
    if (!params.contains("sketch")) throw std::runtime_error("bridge needs 'sketch' (feature index)");
    if (!params.contains("ent_a"))  throw std::runtime_error("bridge needs 'ent_a' (entity index)");
    if (!params.contains("ent_b"))  throw std::runtime_error("bridge needs 'ent_b' (entity index)");
    int sketch = params["sketch"].get<int>();
    int ent_a  = params["ent_a"].get<int>();
    int ent_b  = params["ent_b"].get<int>();
    int end_a  = params.value("end_a", 1);
    int end_b  = params.value("end_b", 0);
    CadDocument& doc = panel->mcp_doc();
    doc.checkpoint();
    int ei = doc.add_bridge(sketch, ent_a, end_a, ent_b, end_b, "Bridge");
    bool ok = doc.recompute();
    if (!ok) { const std::string why = doc.error; doc.undo(); doc.error = why; }
    panel->mcp_after_change();
    return json{{"ok", ok}, {"sketch_index", sketch}, {"entity_index", ei},
                {"bodies", int(doc.bodies.size())}, {"error", doc.error}};
}

json action_use(DesignPanel* panel, const json& params)
{
    CadDocument& doc = panel->mcp_doc();
    const int src = params.value("source_sketch", -1);
    if (src < 0 || src >= int(doc.features.size())) throw std::runtime_error("source_sketch must be a sketch feature index");
    const std::string pl = params.value("plane", std::string("XY"));
    SketchPlane plane = SketchPlane::XY();
    if      (pl == "XZ") plane = SketchPlane::XZ();
    else if (pl == "YZ") plane = SketchPlane::YZ();
    else if (pl.rfind("datum:", 0) == 0) {
        const auto datums = doc.resolve_datum_planes();
        const int  n      = std::atoi(pl.c_str() + 6);
        if (n < 0 || n >= int(datums.size())) throw std::runtime_error("no such datum plane: " + pl);
        plane = datums[n].second;
    } else if (pl != "XY") throw std::runtime_error("plane must be XY, XZ, YZ or datum:N");
    std::vector<int> ents;
    if (params.contains("entities"))
        for (const auto& v : params.at("entities")) ents.push_back(v.get<int>());
    doc.checkpoint();
    const int idx = doc.add_use_sketch(src, ents, plane, "Use");
    const bool ok = doc.recompute();
    panel->mcp_after_change();
    return json{{"ok", ok}, {"feature_index", idx}, {"error", doc.error},
                {"entities", ok ? int(doc.features[idx].entities.size()) : 0}};
}

json action_sketch3d(DesignPanel* panel, const json& params)
{
    CadDocument& doc = panel->mcp_doc();
    if (!params.contains("points") || !params["points"].is_array() || params["points"].size() < 2)
        throw std::runtime_error("sketch3d needs 'points': [[x,y,z], ...] with at least two points");
    std::vector<Vec3d> pts;
    for (const auto& p : params["points"]) {
        if (!p.is_array() || p.size() < 3) throw std::runtime_error("each point must be [x, y, z]");
        pts.emplace_back(jn(p, 0), jn(p, 1), jn(p, 2));
    }
    doc.checkpoint();
    const int idx = doc.add_sketch3d(pts, params.value("smooth", false), params.value("closed", false), "Sketch3D");
    const bool ok = doc.recompute();
    panel->mcp_after_change();
    return json{{"ok", ok}, {"feature_index", idx}, {"error", doc.error}};
}

json action_new_document(DesignPanel* panel, const json& params)
{
    CadDocument& doc = panel->mcp_doc();
    if ((!doc.features.empty() || !doc.variables.empty()) && !params.value("discard_changes", false))
        throw std::runtime_error("new_document would throw away " + std::to_string(doc.features.size()) + " features and " +
                                 std::to_string(doc.variables.size()) + " variables; to change the design edit it (set_feature_expr, "
                                 "sketch_edit), or pass discard_changes:true when the user wants a different part");
    doc.checkpoint();
    // "fresh": true also forgets the undo history. Without it new_document is itself an undoable step, and the stack is capped at
    // 200, so a script that counts undo steps (check-undo) starts from a full stack and sees every step as +0.
    if (params.value("fresh", false)) doc.drop_undo_to(0);
    doc.features.clear();
    doc.variables.clear();   // a new document starts with no variables and no history marker
    doc.drop_replay_cache();
    doc.rollback_index = -1;
    doc.recompute();
    panel->mcp_drop_selection();
    panel->mcp_reset_feature_counter();
    panel->mcp_after_change();
    return json{{"ok", true}, {"features", 0}};
}

json action_ui_option(DesignPanel* panel, const json& params)
{
    const std::string name = params.value("name", std::string());
    const bool        on   = params.value("value", false);
    if (name == "imgui_tree")   { panel->mcp_set_imgui_tree(on);   return json{{"ok", true}, {"imgui_tree", on}}; }
    if (name == "imgui_ribbon") { panel->mcp_set_imgui_ribbon(on); return json{{"ok", true}, {"imgui_ribbon", on}}; }
    if (name == "imgui_menu")   { panel->mcp_set_imgui_menu(on);   return json{{"ok", true}, {"imgui_menu", on}}; }
    if (name == "imgui_topbar") { panel->mcp_set_imgui_topbar(on); return json{{"ok", true}, {"imgui_topbar", on}}; }
    if (name == "print_check")  { if (DesignCanvas* vp = panel->mcp_viewport()) vp->set_print_check_on(on); return json{{"ok", true}, {"print_check", on}}; }
    throw std::runtime_error("unknown ui option: " + name + " (imgui_tree, imgui_ribbon, imgui_menu, imgui_topbar, print_check)");
}

json action_plane(DesignPanel* panel, const json& params)
{
    CadDocument& doc = panel->mcp_doc();
    // type: offset (default; base/datum offset + tilt, or `face` offset along its normal) | on_face (the face's own plane) |
    // at_angle (about `edge`, angle deg, from `face` or the base) | midplane (halfway between `face` and `face2`) |
    // tangent (to the cylindrical `face`, angle deg round it) | two_edges (the plane holding `edge` and `edge2`).
    // face/edge ids come from query_topology; `body`/`body2` name the bodies that own them (default the last).
    const std::string type = params.value("type", std::string("offset"));
    PlaneType pt = PlaneType::Offset;
    if      (type == "on_face")   pt = PlaneType::Coincident;
    else if (type == "at_angle")  pt = PlaneType::Angle;
    else if (type == "midplane")  pt = PlaneType::Midplane;
    else if (type == "tangent")   pt = PlaneType::Tangent;
    else if (type == "two_edges") pt = PlaneType::TwoEdges;
    else if (type != "offset")    throw std::runtime_error("plane type must be offset | on_face | at_angle | midplane | tangent | two_edges");
    const int last = int(doc.bodies.size()) - 1;
    auto need = [&](const char* k) {
        if (!params.contains(k) || !params[k].is_number_integer()) throw std::runtime_error(std::string("plane type ") + type + " needs '" + k + "'");
        return params[k].get<int>();
    };
    if (pt != PlaneType::Offset || params.contains("face")) {
        if ((pt == PlaneType::Coincident || pt == PlaneType::Midplane || pt == PlaneType::Tangent) && last < 0) throw std::runtime_error("no body to take a face from");
        if (pt == PlaneType::Coincident || pt == PlaneType::Midplane || pt == PlaneType::Tangent) need("face");
        if (pt == PlaneType::Midplane) need("face2");
        if (pt == PlaneType::Angle || pt == PlaneType::TwoEdges) need("edge");
        if (pt == PlaneType::TwoEdges) need("edge2");
    }
    doc.checkpoint();
    const int idx = doc.add_plane(params.value("base", 0), params.value("offset", 0.0),
                                  params.value("angle", params.value("tilt", 0.0)), params.value("axis", 0), doc.next_plane_name());
    if (idx >= 0) {
        CadFeature& pf = doc.features[size_t(idx)];
        pf.plane_type = pt;
        pf.plane_face_body  = params.value("body", last);  pf.plane_face  = params.value("face", -1);
        pf.plane_face2_body = params.value("body2", last); pf.plane_face2 = params.value("face2", -1);
        pf.plane_edge_body  = params.value("edge_body", params.value("body", last));   pf.plane_edge  = params.value("edge", -1);
        pf.plane_edge2_body = params.value("edge2_body", params.value("body", last));  pf.plane_edge2 = params.value("edge2", -1);
    }
    doc.recompute();   // datum-only docs yield no body; that is expected
    panel->mcp_after_change();
    const int datums = int(doc.resolve_datum_planes().size());
    return json{{"ok", idx >= 0}, {"plane_index", idx}, {"datum_planes", datums},
                {"newest_datum", datums - 1}};   // the ordinal sketch_begin's datum:N wants
}

json action_axis(DesignPanel* panel, const json& params)
{
    CadDocument& doc = panel->mcp_doc();
    std::string t = params.value("type", std::string("two_points"));
    AxisType at = AxisType::TwoPoints;
    if (t == "face_normal")        at = AxisType::FaceNormal;
    else if (t == "cylinder")      at = AxisType::CylinderCenterline;
    else if (t == "plane_intersection") at = AxisType::PlaneIntersection;
    else if (t == "along_edge")    at = AxisType::AlongEdge;
    else if (t != "two_points")    throw std::runtime_error("axis type must be two_points | face_normal | cylinder | plane_intersection | along_edge (got '" + t + "')");
    doc.checkpoint();
    int idx = doc.add_axis(at, "Axis");
    CadFeature& f = doc.features[idx];
    if (params.contains("p1") && params["p1"].is_array() && params["p1"].size() >= 3)
        f.axis_p1 = Vec3d(jn(params["p1"], 0), jn(params["p1"], 1), jn(params["p1"], 2));
    if (params.contains("p2") && params["p2"].is_array() && params["p2"].size() >= 3)
        f.axis_p2 = Vec3d(jn(params["p2"], 0), jn(params["p2"], 1), jn(params["p2"], 2));
    f.axis_body     = params.value("body", -1);
    f.axis_face     = params.value("face", -1);
    f.axis_edge     = params.value("edge", -1);
    f.axis_plane_a  = params.value("plane_a", -1);
    f.axis_plane_b  = params.value("plane_b", -1);
    // Datum features don't produce a body; check for an error returned by resolve.
    bool recompute_ok = doc.recompute();
    auto axes = doc.resolve_datum_axes();
    std::string err = doc.error;
    if (recompute_ok && err.empty() && !axes.empty() && !axes.back().error.empty())
        err = axes.back().error;
    panel->mcp_after_change();
    return json{{"ok", true}, {"axis_index", idx}, {"error", err}};
}

json action_coordsys(DesignPanel* panel, const json& params)
{
    CadDocument& doc = panel->mcp_doc();
    std::string t = params.value("type", std::string("point_world"));
    CoordSysType ct = CoordSysType::PointWorld;
    if (t == "face_and_direction") ct = CoordSysType::FaceAndDirection;
    else if (t != "point_world") throw std::runtime_error("coordsys type must be point_world | face_and_direction (got '" + t + "')");
    Vec3d pt(0, 0, 0);
    if (params.contains("point") && params["point"].is_array() && params["point"].size() >= 3)
        pt = Vec3d(jn(params["point"], 0), jn(params["point"], 1), jn(params["point"], 2));
    doc.checkpoint();
    int idx = doc.add_coordsys(ct, pt, "CoordSys");
    CadFeature& f = doc.features[idx];
    f.coordsys_body  = params.value("body", -1);
    f.coordsys_face  = params.value("face", -1);
    f.coordsys_edge  = params.value("edge", -1);
    if (params.contains("x_hint") && params["x_hint"].is_array() && params["x_hint"].size() >= 3)
        f.coordsys_x_hint = Vec3d(jn(params["x_hint"], 0), jn(params["x_hint"], 1), jn(params["x_hint"], 2));
    bool recompute_ok = doc.recompute();
    auto css = doc.resolve_datum_coordsys();
    std::string err = doc.error;
    if (recompute_ok && err.empty() && !css.empty() && !css.back().error.empty())
        err = css.back().error;
    panel->mcp_after_change();
    return json{{"ok", true}, {"coordsys_index", idx}, {"error", err}};
}

json action_helix(DesignPanel* panel, const json& params)
{
    const double radius      = params.value("radius", 10.0);
    const double pitch       = params.value("pitch", 5.0);
    const double height      = params.value("height", 20.0);
    const bool   left_handed = params.value("left_handed", false);
    const double taper       = params.value("taper_deg", 0.0);
    CadDocument& doc = panel->mcp_doc();
    doc.checkpoint();
    int idx = doc.add_helix(plane_from(params, doc), radius, pitch, height, left_handed, taper, "Helix");
    panel->mcp_after_change();
    return json{{"ok", true}, {"helix_index", idx}, {"bodies", int(doc.bodies.size())}, {"error", doc.error}};
}

json action_mate(DesignPanel* panel, const json& params)
{
    if (!params.contains("cs_a")) throw std::runtime_error("mate needs 'cs_a' (CoordSys feature index)");
    if (!params.contains("cs_b")) throw std::runtime_error("mate needs 'cs_b' (CoordSys feature index)");
    const int kind      = params.value("kind", 0);
    const int cs_a      = params["cs_a"].get<int>();
    const int cs_b      = params["cs_b"].get<int>();
    const double offset = params.value("offset", 0.0);
    const double angle  = params.value("angle", 0.0);
    const bool flip     = params.value("flip", false);
    CadDocument& doc = panel->mcp_doc();
    doc.checkpoint();
    int idx = doc.add_mate(kind, cs_a, cs_b, offset, angle, flip, "Mate");
    bool ok = doc.recompute();
    if (!ok) { const std::string why = doc.error; doc.undo(); doc.error = why; }
    panel->mcp_after_change();
    return json{{"ok", ok}, {"mate_index", idx}, {"bodies", int(doc.bodies.size())}, {"error", doc.error}};
}

// ---- verification without touching the design --------------------------------------------------------------------------
// {a, b, move_b?:[dx,dy,dz]}: two bodies (index or name) as they are, or with b moved: "does the lid clear the box if it sits
// 3 mm lower?" is answered here without transforming a copy, intersecting and undoing.
struct BodyPair { TopoDS_Shape a, b; int ia{-1}, ib{-1}; };

BodyPair pair_arg(DesignPanel* panel, const json& params, const char* what)
{
    CadDocument& doc = panel->mcp_doc();
    auto one = [&](const char* k) {
        if (!params.contains(k)) throw std::runtime_error(std::string(what) + " needs 'a' and 'b' (body index or name)");
        const json& v = params[k];
        const int i = v.is_string() ? body_by_name(doc, v.get<std::string>()) : v.is_number_integer() ? v.get<int>() : -1;
        if (i < 0 || i >= int(doc.bodies.size()) || doc.bodies[i].shape.IsNull()) throw std::runtime_error(std::string("'") + k + "' is not a body");
        return i;
    };
    BodyPair r;
    r.ia = one("a"); r.ib = one("b");
    if (r.ia == r.ib) throw std::runtime_error("'a' and 'b' are the same body");
    r.a = doc.bodies[r.ia].shape; r.b = doc.bodies[r.ib].shape;
    if (params.contains("move_b")) {
        if (!params["move_b"].is_array() || params["move_b"].size() != 3) throw std::runtime_error("'move_b' is [dx, dy, dz] in mm");
        gp_Trsf t; t.SetTranslation(gp_Vec(jn(params["move_b"], 0), jn(params["move_b"], 1), jn(params["move_b"], 2)));
        r.b = BRepBuilderAPI_Transform(r.b, t, true).Shape();
    }
    return r;
}

json distance_report(const TopoDS_Shape& a, const TopoDS_Shape& b)
{
    BRepExtrema_DistShapeShape d(a, b);
    if (!d.IsDone() || d.NbSolution() < 1) return json{{"distance", nullptr}};
    const gp_Pnt pa = d.PointOnShape1(1), pb = d.PointOnShape2(1);
    return json{{"distance", d.Value()}, {"point_a", {pa.X(), pa.Y(), pa.Z()}}, {"point_b", {pb.X(), pb.Y(), pb.Z()}}};
}

// Shortest distance between two bodies and where, 0 when they touch or overlap.
json action_min_distance(DesignPanel* panel, const json& params)
{
    const BodyPair p = pair_arg(panel, params, "min_distance");
    json r = distance_report(p.a, p.b);
    r["ok"] = true; r["a"] = p.ia; r["b"] = p.ib;
    return r;
}

// The overlap volume of one pair (with b optionally moved) and the gap: status is "interferes", "touching" or "clear".
json pair_interference(const BodyPair& p, double min_volume)
{
    double v = 0;
    BRepAlgoAPI_Common common(p.a, p.b);
    common.Build();
    if (common.IsDone() && !common.Shape().IsNull()) {
        GProp_GProps props; BRepGProp::VolumeProperties(common.Shape(), props);
        v = std::abs(props.Mass());
    }
    json r = distance_report(p.a, p.b);
    const double gap = r["distance"].is_number() ? r["distance"].get<double>() : 0.;
    r["volume"] = v; r["a"] = p.ia; r["b"] = p.ib;
    r["status"] = v > min_volume ? "interferes" : gap < 1e-6 ? "touching" : "clear";
    return r;
}

// {min_volume?} lists every overlapping pair; {a, b, move_b?} answers for that one pair, hypothetical placement included.
json action_check_interference(DesignPanel* panel, const json& params)
{
    const double min_volume = params.value("min_volume", 1e-6);
    if (params.contains("a") || params.contains("b")) {
        json r = pair_interference(pair_arg(panel, params, "check_interference"), min_volume);
        r["ok"] = true; return r;
    }
    CadDocument& doc = panel->mcp_doc();
    // Read-only: no checkpoint(), no recompute(), no mcp_after_change().
    const auto hits = doc.check_interference(min_volume);
    json arr = json::array();
    for (const auto& h : hits) {
        arr.push_back(json{{"body_a", h.body_a}, {"body_b", h.body_b}, {"volume", h.volume}});
    }
    return json{{"ok", true}, {"count", int(hits.size())}, {"interferences", arr}};
}

// {body, rotate?:[rx,ry,rz deg], overhang_angle?:45}: what a printer would meet with the body in that orientation, resting on
// its lowest point. Down-facing triangles steeper than the angle from vertical are overhangs; they are grouped by height so a
// flat pocket ceiling shows as one level with its area. Thin walls are not measured here.
// The extra DfAM checks on the print-oriented mesh `m` (sheet tips 1, 6, 8, 25). They append to suggestions / warnings and return the numbers.
json dfam_extras(const TriangleMesh& m, CadDocument& doc, double ang, double line_width, double clearance, double clear_xy, double clear_z, double bore_r, json& suggestions, json& warnings, json& notes, const Matrix3d& rot, const Vec3d& rot_c)
{
    json out = json::object();
    const auto& V = m.its.vertices;
    const auto& F = m.its.indices;
    const double cos_lim = std::cos((90.0 - ang) * M_PI / 180.0);
    auto add_note = [&](const char* kind, const char* severity, const std::string& text, const Vec3d& at_print, const Vec3d& n_model, const std::vector<int>& tris) {
        const Vec3d at = rot_c + rot.transpose() * (at_print - rot_c);   // back to the model frame the viewport draws in
        json j = json{{"kind", kind}, {"severity", severity}, {"text", text}, {"at", {at.x(), at.y(), at.z()}}};
        if (!n_model.isZero()) j["normal"] = json::array({n_model.x(), n_model.y(), n_model.z()});
        if (!tris.empty()) j["tris"] = json(tris);
        notes.push_back(std::move(j));
    };
    auto to_model_dir = [&](const Vec3d& d) { return rot.transpose() * d; };   // a direction: rotate by, no translation
    auto num = [](double v) { std::ostringstream os; os.imbue(std::locale::classic()); os.precision(3); if (std::abs(v) >= 1000) os << std::llround(v); else os << v; return os.str(); };

    // Tip 25: print orientation. The six axis-aligned ways up, ranked by overhang area (bed contact breaks ties).
    struct Ori { Vec3d up; double over, bed, h; };
    std::vector<Ori> os;
    for (const Vec3d& u : {Vec3d(0, 0, 1), Vec3d(0, 0, -1), Vec3d(1, 0, 0), Vec3d(-1, 0, 0), Vec3d(0, 1, 0), Vec3d(0, -1, 0)}) {
        double lo = 1e30, hi = -1e30;
        for (const Vec3f& v : V) { const double h = v.cast<double>().dot(u); lo = std::min(lo, h); hi = std::max(hi, h); }
        double over = 0, bed = 0;
        for (const stl_triangle_vertex_indices& f : F) {
            const Vec3d p0 = V[f(0)].cast<double>(), p1 = V[f(1)].cast<double>(), p2 = V[f(2)].cast<double>();
            const Vec3d n = (p1 - p0).cross(p2 - p0);
            const double nn = n.norm();
            if (nn < 1e-12) continue;
            const double nu = n.dot(u) / nn;
            if (nu >= -1e-9) continue;
            const double hc = ((p0 + p1 + p2) / 3.0).dot(u);
            if (hc - lo < 0.05 && -nu > 0.99) { bed += 0.5 * nn; continue; }
            if (-nu > cos_lim + 1e-3) over += 0.5 * nn;
        }
        os.push_back({u, over, bed, hi - lo});
    }
    size_t best = 0;
    for (size_t i = 1; i < os.size(); ++i)
        if (os[i].over < os[best].over - 1e-6 || (std::abs(os[i].over - os[best].over) < 1e-6 && os[i].bed > os[best].bed)) best = i;
    json ors = json::array();
    for (const Ori& o : os) ors.push_back(json{{"up", {o.up.x(), o.up.y(), o.up.z()}}, {"overhang_mm2", o.over}, {"bed_contact_mm2", o.bed}, {"height_mm", o.h}});
    out["orientations"] = ors;
    if (best != 0 && os[best].over < 0.7 * os[0].over - 1.0) {
        const std::string why = "printing with this model direction up cuts the overhang from " + num(os[0].over) + " to " + num(os[best].over) + " mm2";
        suggestions.push_back(json{{"kind", "orientation"}, {"turn_up_to", {os[best].up.x(), os[best].up.y(), os[best].up.z()}}, {"overhang_mm2", os[best].over}, {"overhang_now_mm2", os[0].over},
                                   {"why", why}});
        notes.push_back(json{{"kind", "orientation"}, {"severity", "suggestion"}, {"text", why}, {"at", nullptr}});   // global: no pin, no normal
    }

    // Tip 19/20: warping / mouse ears. A large flat first layer with sharp corners lifts at
    // the corners; round them (R >= 3 mm) or add mouse ears (disc 10 mm, 0.3 mm thick).
    // ponytail: hard thresholds for the heuristic; tune here if a real part mis-fires.
    constexpr double kWarpSpanMM = 50.0;        // max footprint span below which corners won't lift
    constexpr double kWarpAreaMM2 = 600.0;      // bed contact below which the risk is moot
    constexpr double kWarpSharpDeg = 120.0;     // hull corner below this counts as sharp
    {
        const double zmin = m.bounding_box().min.z();
        std::vector<Vec2d> pts;                 // bed footprint (x,y) in the print frame
        std::vector<int> bed_tris;
        double bed_area = 0.0;
        for (size_t i = 0; i < F.size(); ++i) {
            const stl_triangle_vertex_indices& f = F[i];
            const Vec3d p0 = V[f(0)].cast<double>(), p1 = V[f(1)].cast<double>(), p2 = V[f(2)].cast<double>();
            const Vec3d n = (p1 - p0).cross(p2 - p0);
            const double nn = n.norm();
            if (nn < 1e-12 || n.z() / nn > -0.99) continue;        // not facing the bed
            const Vec3d c = (p0 + p1 + p2) / 3.0;                  // same bed test the orientation block uses
            if (c.z() - zmin >= 0.05) continue;
            bed_area += 0.5 * nn;
            pts.emplace_back(p0.x(), p0.y()); pts.emplace_back(p1.x(), p1.y()); pts.emplace_back(p2.x(), p2.y());
            if (bed_tris.size() < 2000) bed_tris.push_back(int(i));
        }
        if (!pts.empty()) {
            double dx = 0, dy = 0;   // footprint bbox
            {
                double x0 = 1e30, y0 = 1e30, x1 = -1e30, y1 = -1e30;
                for (const Vec2d& p : pts) {
                    x0 = std::min(x0, p.x()); y0 = std::min(y0, p.y());
                    x1 = std::max(x1, p.x()); y1 = std::max(y1, p.y());
                }
                dx = x1 - x0; dy = y1 - y0;
            }
            // Convex hull of the bed footprint (monotone chain).
            std::vector<Vec2d> hull;
            if (pts.size() >= 3) {
                auto cross2 = [](const Vec2d& o, const Vec2d& a, const Vec2d& b) {
                    return (a.x() - o.x()) * (b.y() - o.y()) - (a.y() - o.y()) * (b.x() - o.x()); };
                std::sort(pts.begin(), pts.end(), [](const Vec2d& a, const Vec2d& b) {
                    return a.x() < b.x() || (a.x() == b.x() && a.y() < b.y()); });
                std::vector<Vec2d> h;
                h.reserve(pts.size());
                for (size_t j = 0; j < pts.size(); ++j) {
                    while (h.size() >= 2 && cross2(h[h.size() - 2], h.back(), pts[j]) <= 0) h.pop_back();
                    h.push_back(pts[j]);
                }
                const size_t lower = h.size() + 1;
                for (size_t j = pts.size(); j-- > 0;) {
                    while (h.size() >= lower && cross2(h[h.size() - 2], h.back(), pts[j]) <= 0) h.pop_back();
                    h.push_back(pts[j]);
                }
                h.pop_back();
                hull.swap(h);
            }
            // Interior angle at each hull vertex; a sharp corner can lift and warp.
            std::vector<Vec3d> sharp_pts;                         // print-frame (x, y, zmin) of every sharp corner
            size_t worst = 0; double worst_ang = 1e9;
            if (hull.size() >= 3) {
                for (size_t j = 0; j < hull.size(); ++j) {
                    const Vec2d& pa = hull[(j + hull.size() - 1) % hull.size()];
                    const Vec2d& pb = hull[j];
                    const Vec2d& pc = hull[(j + 1) % hull.size()];
                    const Vec2d u = pa - pb, v = pc - pb;
                    const double dot = u.x() * v.x() + u.y() * v.y();
                    const double corner_deg = std::acos(std::min(1.0, std::max(-1.0, dot / (u.norm() * v.norm())))) * 180.0 / M_PI;
                    if (corner_deg < worst_ang) { worst_ang = corner_deg; worst = j; }
                    if (corner_deg < kWarpSharpDeg) sharp_pts.emplace_back(pb.x(), pb.y(), zmin);
                }
            }
            const bool risk = !sharp_pts.empty() && std::max(dx, dy) >= kWarpSpanMM && bed_area >= kWarpAreaMM2;
            if (risk) {
                const std::string text = "Flat first layer " + num(dx) + " x " + num(dy) +
                    " mm with sharp corners: the corners may lift (warping). Round them (R >= 3 mm) or add mouse ears (disc 10 mm, 0.3 mm thick)";
                const Vec3d sharpest(hull[worst].x(), hull[worst].y(), zmin);
                add_note("warp_risk", "warning", text, sharpest, to_model_dir(Vec3d(0, 0, -1)), bed_tris);
                warnings.push_back(text);
                json corners = json::array();
                for (const Vec3d& p : sharp_pts) {
                    const Vec3d mp = rot_c + rot.transpose() * (p - rot_c);   // to the model frame, like add_note
                    corners.push_back(json::array({mp.x(), mp.y(), mp.z()}));
                }
                suggestions.push_back(json{{"kind", "mouse_ears"}, {"corners", corners}, {"disc_d_mm", 10.0}, {"thickness_mm", 0.3}, {"why", text}});
                out["warp"] = json{{"bed_mm", {dx, dy}}, {"bed_area_mm2", bed_area}, {"sharp_corners", int(sharp_pts.size())}};
            }
        }
    }

    // Tip 21: mesh integrity. Gaps (open edges), non-manifold edges, and reversed faces
    // (inconsistent winding) make the slicer fail or print holes.
    {
        // Weld vertices by quantised position (same trick as Tip 8).
        std::map<std::array<long, 3>, int> vid;
        std::vector<int> id(V.size());
        for (size_t i = 0; i < V.size(); ++i) {
            const std::array<long, 3> k{std::lround(V[i].x() * 1000.0), std::lround(V[i].y() * 1000.0), std::lround(V[i].z() * 1000.0)};
            id[i] = vid.emplace(k, int(vid.size())).first->second;
        }
        std::vector<Vec3d> pos(vid.size());
        for (size_t i = 0; i < V.size(); ++i) pos[id[i]] = V[i].cast<double>();
        // Per undirected edge (min,max): total traversals, forward count, one triangle index.
        struct EdgeC { int n = 0, fwd = 0, tri = -1; };
        std::map<std::pair<int, int>, EdgeC> edges;
        for (size_t i = 0; i < F.size(); ++i) {
            const stl_triangle_vertex_indices& f = F[i];
            const int a[3] = {id[f(0)], id[f(1)], id[f(2)]};
            for (int e = 0; e < 3; ++e) {
                const int u = a[e], v = a[(e + 1) % 3];
                if (u == v) continue;                 // degenerate edge
                const std::pair<int, int> key{std::min(u, v), std::max(u, v)};
                EdgeC& ec = edges[key];
                ++ec.n;
                if (u < v) ++ec.fwd;
                if (ec.tri < 0) ec.tri = int(i);
            }
        }
        int open = 0, nonmanifold = 0, flipped = 0;
        Vec3d first_at; bool have_first = false;
        std::vector<int> tris;
        for (const auto& kv : edges) {
            const EdgeC& ec = kv.second;
            const bool is_open = ec.n == 1, bad_manifold = ec.n > 2, bad_winding = !is_open && !bad_manifold && ec.fwd != 1;
            if (!is_open && !bad_manifold && !bad_winding) continue;
            if (is_open) ++open;
            if (bad_manifold) ++nonmanifold;
            if (bad_winding) ++flipped;
            if (!have_first) { first_at = (pos[kv.first.first] + pos[kv.first.second]) * 0.5; have_first = true; }
            if (tris.size() < 2000 && ec.tri >= 0) tris.push_back(ec.tri);
        }
        if (open + nonmanifold + flipped > 0) {
            std::string text = "Mesh problems: ";
            bool first_part = true;
            if (open) { if (!first_part) text += ", "; text += std::to_string(open) + " open edges (gaps)"; first_part = false; }
            if (nonmanifold) { if (!first_part) text += ", "; text += std::to_string(nonmanifold) + " non-manifold edges"; first_part = false; }
            if (flipped) { if (!first_part) text += ", "; text += std::to_string(flipped) + " reversed faces"; }
            text += " - the slicer may fail or print holes; repair before slicing";
            add_note("mesh_integrity", "warning", text, first_at, Vec3d::Zero(), tris);
            warnings.push_back(text);
            suggestions.push_back(json{{"kind", "mesh_repair"}, {"open_edges", open}, {"non_manifold_edges", nonmanifold}, {"reversed_faces", flipped}, {"why", text}});
            out["mesh_integrity"] = json{{"open_edges", open}, {"non_manifold_edges", nonmanifold}, {"reversed_faces", flipped}};
        }
    }

    // Tips 5 / 7 / 16: DfAM edge/curve geometry (print frame). One welded edge adjacency
    // built once, reused by the three checks. Only edges with exactly two triangles count;
    // convex vs concave is read from the dihedral sign s = (n1 x n2).(b-a), where n1/n2 are
    // the two face normals and a->b the edge as traversed by the first triangle. Convex -> s > 0,
    // concave -> s < 0 (a cube's outer corner gives +, an inside corner gives -).
    {
        // Weld vertices at 1e-3 mm (same trick as Tip 21).
        std::map<std::array<long, 3>, int> vid;
        std::vector<int> id(V.size());
        for (size_t i = 0; i < V.size(); ++i) {
            const std::array<long, 3> k{std::lround(V[i].x() * 1000.0), std::lround(V[i].y() * 1000.0), std::lround(V[i].z() * 1000.0)};
            id[i] = vid.emplace(k, int(vid.size())).first->second;
        }
        std::vector<Vec3d> pos(vid.size());
        for (size_t i = 0; i < V.size(); ++i) pos[size_t(id[i])] = V[i].cast<double>();
        // Per undirected edge: the up-to-two triangles and the directed edge a->b as traversed by the first.
        struct EdgeD { int n = 0, t1 = -1, t2 = -1; int a = -1, b = -1; };
        std::map<std::pair<int, int>, EdgeD> edges;
        for (size_t i = 0; i < F.size(); ++i) {
            const stl_triangle_vertex_indices& f = F[i];
            const int a[3] = {id[f(0)], id[f(1)], id[f(2)]};
            for (int e = 0; e < 3; ++e) {
                const int u = a[e], v = a[(e + 1) % 3];
                if (u == v) continue;                 // degenerate edge
                const std::pair<int, int> key{std::min(u, v), std::max(u, v)};
                EdgeD& ed = edges[key];
                ++ed.n;
                if (ed.t1 < 0) { ed.t1 = int(i); ed.a = u; ed.b = v; }
                else if (ed.t2 < 0 && ed.t1 != int(i)) ed.t2 = int(i);
                // a third triangle -> non-manifold; the edge is rejected by the n != 2 check below
            }
        }
        auto tri_normal = [&](int ti) -> Vec3d {
            const auto& f = F[size_t(ti)];
            const Vec3d p0 = V[f(0)].cast<double>(), p1 = V[f(1)].cast<double>(), p2 = V[f(2)].cast<double>();
            const Vec3d n = (p1 - p0).cross(p2 - p0);
            const double nn = n.norm();
            return nn > 1e-12 ? Vec3d(n / nn) : Vec3d(Vec3d::Zero());
        };
        const double part_h = m.bounding_box().max.z() - m.bounding_box().min.z();

        // The walls of a sealed cavity (a tie-rod pocket) are a shell of their own, wound inwards (negative volume):
        // nothing there can be rounded or seen, so the corner notes below skip them.
        std::vector<int> shell(F.size());
        std::iota(shell.begin(), shell.end(), 0);
        auto shell_of = [&](int t) { while (shell[size_t(t)] != t) t = shell[size_t(t)] = shell[size_t(shell[size_t(t)])]; return t; };
        for (const auto& kv : edges)
            if (kv.second.n == 2) shell[size_t(shell_of(kv.second.t1))] = shell_of(kv.second.t2);
        std::vector<double> shell_volume(F.size(), 0.0);
        for (int t = 0; t < int(F.size()); ++t)
            shell_volume[size_t(shell_of(t))] += V[F[size_t(t)](0)].cast<double>().dot(V[F[size_t(t)](1)].cast<double>().cross(V[F[size_t(t)](2)].cast<double>()));

        // Tip 5: vertical_edge (convex). Tip 7: base_corner (concave wall+floor junction).
        int vert_n = 0, base_n = 0;
        double vert_longest = -1.0, base_longest = -1.0;
        Vec3d vert_mid, vert_norm = Vec3d::Zero(), base_mid, base_floor = Vec3d::Zero();
        std::vector<int> vert_tris, base_tris;
        int foot_n = 0; Vec3d foot_mid = Vec3d::Zero(); std::vector<int> foot_tris;   // R9: sharp convex edges on the bed face
        const double zmin_b = m.bounding_box().min.z();
        int shelf_n = 0; Vec3d shelf_mid = Vec3d::Zero(); std::vector<int> shelf_tris;   // R7: wall-to-shelf-underside inside corners above the bed
        struct Join { Vec3d a, b, out; int under, wall; };
        std::vector<Join> joins;
        std::vector<Vec3d> brace_pts;   // vertices of 45 degree down-facing faces (gussets, chamfers)
        for (int t = 0; t < int(F.size()); ++t)
            if (const double z = tri_normal(t).z(); z < -0.6 && z > -0.8)
                for (int k = 0; k < 3; ++k) brace_pts.push_back(V[F[size_t(t)](k)].cast<double>());
        // 2: p is a corner of a 45 degree face; 1: such a face reaches the wall straight below p; 0: bare.
        auto braced = [&](const Vec3d& p) {
            int r = 0;
            for (const Vec3d& q : brace_pts) {
                const Vec3d d = q - p;
                if (d.squaredNorm() < 1e-6) return 2;
                if (std::hypot(d.x(), d.y()) < 1e-3 && d.z() < 0) r = 1;
            }
            return r;
        };
        int knife_n = 0; double knife_min_wedge = 180.0; Vec3d knife_mid, knife_norm = Vec3d::Zero(); std::vector<int> knife_tris;   // R5
        int in_n = 0; double in_longest = -1.0; Vec3d in_mid, in_norm = Vec3d::Zero(); std::vector<int> in_tris;   // R8: concave vertical edges
        for (const auto& kv : edges) {
            const EdgeD& ed = kv.second;
            if (ed.n != 2) continue;                  // needs exactly two triangles
            const Vec3d n1 = tri_normal(ed.t1), n2 = tri_normal(ed.t2);
            if (n1.isZero() || n2.isZero()) continue; // skip degenerate faces
            const Vec3d d = pos[size_t(ed.b)] - pos[size_t(ed.a)];
            const double L = d.norm();
            if (L < 1e-9) continue;
            const Vec3d e = d / L;
            const double theta = std::acos(std::max(-1.0, std::min(1.0, n1.dot(n2)))) * 180.0 / M_PI;
            const bool convex = (n1.cross(n2)).dot(d) > 0.0;   // convex -> + (see the sign note above)
            const Vec3d mid = (pos[size_t(ed.a)] + pos[size_t(ed.b)]) * 0.5;

            // R5: a knife edge. Wedge = 180 - theta between the faces; under 30 deg the material at one line width from the tip is
            // under 2*tan(15 deg) = 0.54 line widths, i.e. less than one extrusion line, so the tip is not printed. Smooth seams
            // (fillets, curved faces) have theta near 0 and a wedge near 180, so they never reach this branch.
            if (convex && theta >= 60.0 && L >= 5.0 && mid.z() - zmin_b < 0.05 && std::abs(e.z()) < 0.1
                && ((n1.z() < -0.95 && std::abs(n2.z()) < 0.1) || (n2.z() < -0.95 && std::abs(n1.z()) < 0.1))) {   // bed face meets a wall: the first layers squash out
                if (foot_n++ == 0) foot_mid = mid;
                if (foot_tris.size() < 2000) foot_tris.push_back(n1.z() < -0.95 ? ed.t2 : ed.t1);
            }
            if (!convex && theta >= 80.0 && theta <= 100.0 && L >= 5.0 && std::abs(e.z()) < 0.1 && mid.z() - zmin_b > 0.5
                && ((n1.z() < -0.95 && std::abs(n2.z()) < 0.1) || (n2.z() < -0.95 && std::abs(n1.z()) < 0.1))) {
                // Braced at both ends: the side of a gusset (one end on its 45 degree face), or a gap of at most 10 mm between two.
                const int b1 = braced(pos[size_t(ed.a)]), b2 = braced(pos[size_t(ed.b)]);
                if (b1 && b2 && (b1 == 2 || b2 == 2 || L <= 10.1)) continue;
                const bool first_under = n1.z() < -0.95;
                joins.push_back({pos[size_t(ed.a)], pos[size_t(ed.b)], first_under ? n2 : n1, first_under ? ed.t1 : ed.t2, first_under ? ed.t2 : ed.t1});
            }
            if (convex && theta > 150.0 && L >= 3.0) {
                ++knife_n;
                if (knife_tris.size() < 2000) knife_tris.push_back(ed.t1);
                if (knife_tris.size() < 2000 && ed.t2 != ed.t1) knife_tris.push_back(ed.t2);
                const double wedge = 180.0 - theta;
                if (wedge < knife_min_wedge) { knife_min_wedge = wedge; knife_mid = mid; knife_norm = (n1 + n2).normalized(); }
                continue;
            }
            if (shell_volume[size_t(shell_of(ed.t1))] < 0.0) continue;   // inside a sealed cavity
            if (convex && std::abs(e.z()) > 0.95 && theta >= 45.0 && L >= 8.0 && part_h >= 10.0) {
                ++vert_n;
                if (vert_tris.size() < 2000) vert_tris.push_back(ed.t1);
                if (vert_tris.size() < 2000 && ed.t2 != ed.t1) vert_tris.push_back(ed.t2);
                if (L > vert_longest) { vert_longest = L; vert_mid = mid; vert_norm = (n1 + n2).normalized(); }
            }
            else if (!convex && std::abs(e.z()) > 0.95 && theta >= 45.0 && L >= 3.0 && part_h >= 10.0) {   // R8: a square inside vertical corner (pocket, slot) is a stress riser; thresholds are guesses
                ++in_n;
                if (in_tris.size() < 2000) in_tris.push_back(ed.t1);
                if (in_tris.size() < 2000 && ed.t2 != ed.t1) in_tris.push_back(ed.t2);
                if (L > in_longest) { in_longest = L; in_mid = mid; in_norm = -(n1 + n2).normalized(); }   // the corner opens into the air: point away from the material
            }
            else if (!convex && theta >= 60.0 && L >= 8.0 && std::abs(e.z()) < 0.1) {
                const double z1 = n1.z(), z2 = n2.z();
                if ((z1 > 0.95 && std::abs(z2) < 0.1) || (z2 > 0.95 && std::abs(z1) < 0.1)) {   // one up-facing floor, one wall
                    ++base_n;
                    if (base_tris.size() < 2000) base_tris.push_back(ed.t1);
                    if (base_tris.size() < 2000 && ed.t2 != ed.t1) base_tris.push_back(ed.t2);
                    if (L > base_longest) { base_longest = L; base_mid = mid; base_floor = z1 > 0.95 ? n1 : n2; }
                }
            }
        }
        if (foot_n > 0 && doc.variable_value("print_elefant_comp", 0.0) <= 0.0) {
            const std::string text = "The part meets the bed with " + num(double(foot_n)) + " sharp edge(s): the first layers squash outward (elephant foot). Set the slicer's elephant foot compensation, or chamfer the bottom edge 0.2-0.4 mm. Variable print_elefant_comp > 0 silences this";
            add_note("elephant_foot", "suggestion", text, foot_mid, Vec3d(0, 0, -1), foot_tris);
            suggestions.push_back(json{{"kind", "elephant_foot"}, {"edges", foot_n}, {"why", text}});
        }
        if (!joins.empty()) {   // an underside with a facing wall across it (pocket ceiling, nut slot) bridges: a gusset there would fill the pocket
            std::vector<int> flat(F.size());   // flat-face id per triangle
            std::iota(flat.begin(), flat.end(), 0);
            auto root = [&](int t) { while (flat[size_t(t)] != t) t = flat[size_t(t)] = flat[size_t(flat[size_t(t)])]; return t; };
            for (const auto& kv : edges)
                if (kv.second.n == 2 && tri_normal(kv.second.t1).dot(tri_normal(kv.second.t2)) > 0.999)
                    flat[size_t(root(kv.second.t1))] = root(kv.second.t2);
            std::vector<Join> open_joins;
            for (const Join& j : joins) {
                const Vec3d dir = (j.b - j.a).normalized();
                const bool bridged = std::any_of(joins.begin(), joins.end(), [&](const Join& k) {
                    if (k.out.dot(j.out) > -0.99 || root(k.under) != root(j.under) || (k.a - j.a).dot(j.out) <= 0.0) return false;
                    const double p = (k.a - j.a).dot(dir), q = (k.b - j.a).dot(dir);   // the facing wall must run alongside
                    return std::max(p, q) > 0.0 && std::min(p, q) < (j.b - j.a).norm();
                });
                if (bridged) continue;
                open_joins.push_back(j);
                if (shelf_n++ == 0) shelf_mid = (j.a + j.b) * 0.5;
                if (shelf_tris.size() < 2000) shelf_tris.push_back(j.under);
            }
            joins.swap(open_joins);
        }
        json shelf;   // the pinned join, measured: ends, the way out from the wall, how far the underside reaches, how much wall is below
        if (!joins.empty()) {
            const Join& j0 = joins.front();
            const Vec3d dir = (j0.b - j0.a).normalized(), out = Vec3d(j0.out.x(), j0.out.y(), 0.0).normalized();
            double lo = 0.0, hi = (j0.b - j0.a).norm();   // the pieces of the join that lie on the same line
            for (const Join& j : joins)
                if ((j.a - j0.a).cross(dir).norm() < 1e-3 && (j.b - j0.a).cross(dir).norm() < 1e-3 && j.out.dot(j0.out) > 0.99)
                    for (const Vec3d& p : {j.a, j.b}) { lo = std::min(lo, (p - j0.a).dot(dir)); hi = std::max(hi, (p - j0.a).dot(dir)); }
            // flood the flat face a triangle belongs to
            std::vector<std::vector<int>> adj(F.size());
            for (const auto& kv : edges)
                if (kv.second.n == 2 && tri_normal(kv.second.t1).dot(tri_normal(kv.second.t2)) > 0.999) {
                    adj[size_t(kv.second.t1)].push_back(kv.second.t2);
                    adj[size_t(kv.second.t2)].push_back(kv.second.t1);
                }
            auto reach = [&](int seed, const Vec3d& axis) {
                double best = 0.0;
                std::vector<int>  todo{seed};
                std::vector<char> seen(F.size(), 0);
                seen[size_t(seed)] = 1;
                while (!todo.empty()) {
                    const int t = todo.back(); todo.pop_back();
                    for (int k = 0; k < 3; ++k) best = std::max(best, (V[F[size_t(t)](k)].cast<double>() - j0.a).dot(axis));
                    for (int u : adj[size_t(t)]) if (!seen[size_t(u)]) { seen[size_t(u)] = 1; todo.push_back(u); }
                }
                return best;
            };
            const Vec3d a = j0.a + dir * lo, b = j0.a + dir * hi;
            shelf = json{{"a", {a.x(), a.y(), a.z()}}, {"b", {b.x(), b.y(), b.z()}}, {"out", {out.x(), out.y(), out.z()}},
                         {"depth", reach(j0.under, out)}, {"drop", reach(j0.wall, Vec3d(0, 0, -1))}};
        }
        if (shelf_n > 0) {   // detection only: the chamfer/gusset needs the edge as a B-rep edge id, which the mesh edge does not give
            const std::string text = num(double(shelf_n)) + " shelf underside(s) meet a wall: a flat underside prints with sagging. Add a 45 deg chamfer along the join (small shelf) or a triangular gusset (deep shelf)";
            add_note("shelf_underside", "suggestion", text, shelf_mid, Vec3d(0, 0, -1), shelf_tris);
            if (!shelf.is_null()) notes.back()["shelf"] = shelf;
            suggestions.push_back(json{{"kind", "shelf_underside"}, {"edges", shelf_n}, {"why", text}});
        }
        if (knife_n > 0) {
            const std::string text = num(double(knife_n)) + " knife edge(s), sharpest " + num(knife_min_wedge) + " deg: the tip is thinner than one " + num(line_width)
                + " mm line and will not print. Truncate it to a flat of at least " + num(1.5 * line_width) + " mm";
            add_note("knife_edge", "warning", text, knife_mid, to_model_dir(knife_norm), knife_tris);
            warnings.push_back(text);
            suggestions.push_back(json{{"kind", "knife_edge_truncate"}, {"edges", knife_n}, {"min_tip_mm", 1.5 * line_width}, {"why", text}});
            out["knife_edges"] = knife_n;
        }
        if (vert_n > 0) {
            const std::string text = num(double(vert_n)) + " sharp vertical edge(s): fillet them (R >= 2 mm) to reduce ringing where the head changes direction";
            add_note("vertical_edge", "suggestion", text, vert_mid, to_model_dir(vert_norm), vert_tris);
            suggestions.push_back(json{{"kind", "vertical_edge_fillet"}, {"edges", vert_n}, {"why", text}});
            out["vertical_edges"] = vert_n;
        }
        if (in_n > 0) {
            const std::string text = num(double(in_n)) + " sharp inside vertical corner(s) (pocket or slot): round them (R >= 1 mm) so the corner does not start a crack under load";
            add_note("inside_vertical_edge", "suggestion", text, in_mid, to_model_dir(in_norm), in_tris);
            suggestions.push_back(json{{"kind", "inside_vertical_edge_fillet"}, {"edges", in_n}, {"why", text}});
            out["inside_vertical_edges"] = in_n;
        }
        if (base_n > 0) {
            const std::string text = num(double(base_n)) + " sharp inside corner(s) between a wall and a base: a fillet or 45 deg chamfer adds interface and strengthens the join";
            add_note("base_corner", "suggestion", text, base_mid, to_model_dir(base_floor), base_tris);
            suggestions.push_back(json{{"kind", "base_fillet"}, {"corners", base_n}, {"why", text}});
            out["base_corners"] = base_n;
        }

        // Tip 16: curve_axis. Group triangles into smooth components (union-find over the
        // 2-triangle edges with theta <= 25 deg); a cylinder-like component has a low-rank
        // normal covariance whose smallest eigenvalue (normalised) is ~0 and whose second is
        // substantial, and its axis is the corresponding eigenvector.
        std::vector<int> parent(F.size());
        for (size_t i = 0; i < parent.size(); ++i) parent[i] = int(i);
        std::function<int(int)> root = [&](int x) { while (parent[size_t(x)] != x) { parent[size_t(x)] = parent[size_t(parent[size_t(x)])]; x = parent[size_t(x)]; } return x; };
        for (const auto& kv : edges) {
            const EdgeD& ed = kv.second;
            if (ed.n != 2) continue;
            const Vec3d n1 = tri_normal(ed.t1), n2 = tri_normal(ed.t2);
            if (n1.isZero() || n2.isZero()) continue;
            if (std::acos(std::max(-1.0, std::min(1.0, n1.dot(n2)))) * 180.0 / M_PI <= 25.0) {
                const int r1 = root(ed.t1), r2 = root(ed.t2);
                if (r1 != r2) parent[size_t(r1)] = r2;
            }
        }
        struct CurveComp {
            double area{0}, s{0};      // s = sum of n.(tri centroid)
            Vec3d c{Vec3d::Zero()}, sn{Vec3d::Zero()};   // c: area-weighted centroid sum, sn: sum of normals
            Eigen::Matrix3d cov{Eigen::Matrix3d::Zero()};
            int biggest_tri{-1}; double big_area{0};
            std::vector<int> tris;
        };
        std::map<int, CurveComp> cs;
        for (size_t i = 0; i < F.size(); ++i) {
            const auto& f = F[i];
            const Vec3d p0 = V[f(0)].cast<double>(), p1 = V[f(1)].cast<double>(), p2 = V[f(2)].cast<double>();
            const Vec3d nraw = (p1 - p0).cross(p2 - p0);
            const double nn = nraw.norm();
            if (nn < 1e-12) continue;
            const double a = 0.5 * nn;
            const Vec3d n = nraw / nn;
            const Vec3d cen = (p0 + p1 + p2) / 3.0;
            CurveComp& cc = cs[root(int(i))];
            cc.area += a;
            cc.c += a * cen;
            cc.cov += a * (n * n.transpose());
            cc.s += n.dot(cen);
            cc.sn += n;
            if (a > cc.big_area) { cc.big_area = a; cc.biggest_tri = int(i); }
            if (cc.tris.size() < 2000) cc.tris.push_back(int(i));
        }
        int curve_count = 0;
        for (auto& kv : cs) {
            CurveComp& cc = kv.second;
            if (cc.area < 100.0) continue;
            cc.c /= cc.area;
            // Skip a concave (holed) surface: the mean of normal . (tri centroid - comp centroid) < 0.
            if (cc.s - cc.sn.dot(cc.c) < 0) continue;
            const Eigen::SelfAdjointEigenSolver<Eigen::Matrix3d> solver(cc.cov);
            const Eigen::Vector3d ev = solver.eigenvalues();
            const double tr = ev.sum();
            if (tr < 1e-12) continue;
            const double l0n = ev(0) / tr, l1n = ev(1) / tr;
            if (l0n > 0.02 || l1n < 0.15) continue;   // not cylinder-like
            const Eigen::Vector3d axis = solver.eigenvectors().col(0);
            if (std::abs(axis.z()) >= 0.9) {   // R11: a vertical cylinder that is long for its width is weakest across layers; advice only (the load direction is unknown)
                double zlo = 1e30, zhi = -1e30;
                for (int ti : cc.tris) for (int k = 0; k < 3; ++k) { const double z = V[F[size_t(ti)](k)].z(); zlo = std::min(zlo, z); zhi = std::max(zhi, z); }
                const double Lp = zhi - zlo, dia = Lp > 1e-6 ? cc.area / (M_PI * Lp) : 0.0;   // lateral area = pi * d * L
                if (Lp >= 15.0 && dia > 0.5 && Lp / dia >= 4.0) {
                    const auto& pf = F[size_t(cc.biggest_tri)];
                    const Vec3d ppin = (V[pf(0)].cast<double>() + V[pf(1)].cast<double>() + V[pf(2)].cast<double>()) / 3.0;
                    add_note("slender_peg", "suggestion", "Vertical peg " + num(dia) + " x " + num(Lp) + " mm: layers split across its width, so it snaps easily. If it carries load, print it lying down (or give it a flat so it can)",
                             ppin, to_model_dir(tri_normal(cc.biggest_tri)), cc.tris);
                }
                continue;
            }
            if (std::abs(axis.z()) >= 0.7) continue;   // axis near-vertical: stair-stepping is not an issue
            const double ang_from_z = std::acos(std::max(0.0, std::min(1.0, std::abs(axis.z())))) * 180.0 / M_PI;
            const Vec3d t_n = tri_normal(cc.biggest_tri);
            const auto& bf = F[size_t(cc.biggest_tri)];
            const Vec3d pin = (V[bf(0)].cast<double>() + V[bf(1)].cast<double>() + V[bf(2)].cast<double>()) / 3.0;
            const std::string text = "Curved surface with its axis " + num(ang_from_z) + " deg from Z: layer stair-steps show on it; orient the part so the axis is vertical if the finish matters";
            add_note("curve_axis", "suggestion", text, pin, to_model_dir(t_n), cc.tris);
            const Vec3d ax_model = to_model_dir(Vec3d(axis.x(), axis.y(), axis.z()));   // the unit axis, model frame
            notes.back()["axis"] = json::array({ax_model.x(), ax_model.y(), ax_model.z()});
            suggestions.push_back(json{{"kind", "curve_axis"}, {"angle_from_z_deg", ang_from_z}, {"area_mm2", cc.area}, {"why", text},
                                       {"axis", json::array({ax_model.x(), ax_model.y(), ax_model.z()})}});
            ++curve_count;
            if (curve_count >= 6) break;
        }
        if (curve_count > 0) out["curve_axes"] = curve_count;
    }

    // Floating parts and bed adhesion (print frame, bed = lowest z). Components = triangles joined by shared (welded) vertices.
    {
        double bed = 1e30;
        for (const Vec3f& v : V) bed = std::min(bed, double(v.z()));
        std::map<std::array<long, 3>, int> vid;
        std::vector<int> id(V.size());
        for (size_t i = 0; i < V.size(); ++i) {
            const std::array<long, 3> k{std::lround(V[i].x() * 1000.0), std::lround(V[i].y() * 1000.0), std::lround(V[i].z() * 1000.0)};
            id[i] = vid.emplace(k, int(vid.size())).first->second;
        }
        std::vector<int> par(vid.size());
        for (size_t i = 0; i < par.size(); ++i) par[i] = int(i);
        std::function<int(int)> fnd = [&](int a) { while (par[a] != a) a = par[a] = par[par[a]]; return a; };
        for (const stl_triangle_vertex_indices& f : F) { par[fnd(id[f(0)])] = fnd(id[f(1)]); par[fnd(id[f(1)])] = fnd(id[f(2)]); }
        struct Comp { double z0 = 1e30, z1 = -1e30, x0 = 1e30, x1 = -1e30, y0 = 1e30, y1 = -1e30; std::vector<int> tris; };
        std::map<int, Comp> comps;
        for (size_t i = 0; i < F.size(); ++i) {
            Comp& c = comps[fnd(id[F[i](0)])];
            c.tris.push_back(int(i));
            for (int k = 0; k < 3; ++k) {
                const Vec3f& v = V[F[i](k)];
                c.z0 = std::min(c.z0, double(v.z())); c.z1 = std::max(c.z1, double(v.z()));
                c.x0 = std::min(c.x0, double(v.x())); c.x1 = std::max(c.x1, double(v.x()));
                c.y0 = std::min(c.y0, double(v.y())); c.y1 = std::max(c.y1, double(v.y()));
            }
        }
        // A component floats when it is above the bed and no other component reaches up to its lowest point under its footprint.
        // ponytail: bounding-box footprint test; a component hooked over another's corner can be missed.
        int floating = 0;
        for (const auto& kv : comps) {
            const Comp& c = kv.second;
            if (c.z0 - bed < 0.1) continue;
            bool held = false;
            for (const auto& ov : comps) {
                if (ov.first == kv.first) continue;
                const Comp& o = ov.second;
                if (o.z1 >= c.z0 - 0.1 && o.z0 <= c.z0 && o.x0 <= c.x1 && o.x1 >= c.x0 && o.y0 <= c.y1 && o.y1 >= c.y0) { held = true; break; }
            }
            if (held || floating >= 6) continue;
            ++floating;
            std::vector<int> tr = c.tris;
            if (tr.size() > 2000) tr.resize(2000);
            add_note("floating_part", "warning",
                     "A part floats " + num(c.z0 - bed) + " mm above the bed with nothing under it: it will not print; connect it to the model or add a support",
                     Vec3d(0.5 * (c.x0 + c.x1), 0.5 * (c.y0 + c.y1), c.z0), to_model_dir(Vec3d(0, 0, -1)), tr);
        }
        if (floating > 0) out["floating_parts"] = floating;

        // Bed adhesion: the area (and narrowest side) of what touches the bed.
        double area = 0, x0 = 1e30, x1 = -1e30, y0 = 1e30, y1 = -1e30;
        Vec3d ctr(0, 0, 0);
        std::vector<int> btris;
        for (size_t i = 0; i < F.size(); ++i) {
            const Vec3d p0 = V[F[i](0)].cast<double>(), p1 = V[F[i](1)].cast<double>(), p2 = V[F[i](2)].cast<double>();
            if (std::max(std::max(p0.z(), p1.z()), p2.z()) - bed > 0.05) continue;
            const Vec3d nv = (p1 - p0).cross(p2 - p0);
            const double nn = nv.norm();
            if (nn < 1e-12 || nv.z() / nn > -0.99) continue;
            const double a = 0.5 * nn;
            area += a; ctr += a * ((p0 + p1 + p2) / 3.0);
            for (const Vec3d& q : {p0, p1, p2}) { x0 = std::min(x0, q.x()); x1 = std::max(x1, q.x()); y0 = std::min(y0, q.y()); y1 = std::max(y1, q.y()); }
            if (btris.size() < 2000) btris.push_back(int(i));
        }
        // ponytail: 100 mm2 / 3 mm are rule-of-thumb limits for PLA/PETG on a textured plate; the bbox side misjudges a ring.
        if (!F.empty() && (area < 100.0 || std::min(x1 - x0, y1 - y0) < 3.0)) {
            const Vec3d at = area > 1e-6 ? Vec3d(ctr.x() / area, ctr.y() / area, bed) : Vec3d(0.0, 0.0, bed);
            add_note("bed_adhesion", "warning",
                     area > 1e-6 ? "Only " + num(area) + " mm2 touches the bed (narrowest side " + num(std::min(x1 - x0, y1 - y0)) + " mm): it may peel off; use a brim, a wider base or a larger first-layer contact"
                                 : std::string("Nothing flat touches the bed: use a brim or a flat base"),
                     at, to_model_dir(Vec3d(0, 0, -1)), btris);
            out["bed_adhesion_mm2"] = area;
            if (area > 1e-6)
                suggestions.push_back(json{{"kind", "brim_pad"}, {"min", json::array({x0, y0})}, {"max", json::array({x1, y1})}, {"bed_z", bed},
                                           {"why", "a 0.3 mm sacrificial pad 3 mm wider than the contact patch, cut away after printing"}});
        }
    }

    // Tip 8: a rounded surface facing the bed. Overhanging triangles joined by shared vertices; a component whose slope varies a lot is a curve.
    {
        std::map<std::array<long, 3>, int> vid;
        std::vector<int> id(V.size());
        for (size_t i = 0; i < V.size(); ++i) {
            const std::array<long, 3> k{std::lround(V[i].x() * 1000.0), std::lround(V[i].y() * 1000.0), std::lround(V[i].z() * 1000.0)};
            id[i] = vid.emplace(k, int(vid.size())).first->second;
        }
        std::vector<int> parent(vid.size());
        for (size_t i = 0; i < parent.size(); ++i) parent[i] = int(i);
        std::function<int(int)> root = [&](int x) { while (parent[size_t(x)] != x) { parent[size_t(x)] = parent[size_t(parent[size_t(x)])]; x = parent[size_t(x)]; } return x; };
        const double zmin = m.bounding_box().min.z();
        struct Comp { double area{0}, a0{1e9}, a1{-1e9}, z0{1e30}, z1{-1e30}, pa{0}; Vec3d p{Vec3d::Zero()}, pn{Vec3d::Zero()}; std::vector<int> tris; };
        std::map<int, Comp> comps;
        std::vector<std::array<int, 4>> tris;   // v0, v1, v2, kept
        for (const stl_triangle_vertex_indices& f : F) {
            const Vec3d p0 = V[f(0)].cast<double>(), p1 = V[f(1)].cast<double>(), p2 = V[f(2)].cast<double>();
            const Vec3d n = (p1 - p0).cross(p2 - p0);
            const double nn = n.norm();
            const double nz = nn > 1e-12 ? n.z() / nn : 0.0;
            const bool keep = nn > 1e-12 && nz < 0 && -nz > cos_lim * 0.5 && !((p0.z() + p1.z() + p2.z()) / 3.0 - zmin < 0.05 && -nz > 0.99);
            tris.push_back({id[f(0)], id[f(1)], id[f(2)], keep ? 1 : 0});
            if (keep) { parent[size_t(root(id[f(1)]))] = root(id[f(0)]); parent[size_t(root(id[f(2)]))] = root(id[f(0)]); }
        }
        size_t ti = 0;
        for (const stl_triangle_vertex_indices& f : F) {
            const auto& t = tris[ti++];
            if (!t[3]) continue;
            const Vec3d p0 = V[f(0)].cast<double>(), p1 = V[f(1)].cast<double>(), p2 = V[f(2)].cast<double>();
            const Vec3d n = (p1 - p0).cross(p2 - p0);
            const double nn = n.norm(), a = 0.5 * nn, deg = std::acos(std::min(1.0, -n.z() / nn)) * 180.0 / M_PI;   // angle from straight down
            Comp& c = comps[root(t[0])];
            c.area += a; c.a0 = std::min(c.a0, deg); c.a1 = std::max(c.a1, deg);
            if (a > c.pa) { c.pa = a; c.p = (p0 + p1 + p2) / 3.0; c.pn = n / nn; }
            if (c.tris.size() < 2000) c.tris.push_back(int(ti - 1));
            c.z0 = std::min(c.z0, std::min({p0.z(), p1.z(), p2.z()})); c.z1 = std::max(c.z1, std::max({p0.z(), p1.z(), p2.z()}));
        }
        json cur = json::array();
        json chamfers = json::array();
        for (const auto& kv : comps) {
            const Comp& c = kv.second;
            // Tip 9/10: a planar sloped face (e.g. a chamfer) that is neither a flat roof
            // (<=3 deg from straight down) nor at/above the overhang limit is still an
            // overhang; a chamfer there must be 45 deg or steeper to print without support.
            // ponytail: reuse the component fields already gathered for the rounded branch.
            if (c.area >= 2.0 && c.a1 - c.a0 < 3.0 && c.a0 > 3.0 && c.a1 < 90.0 - ang - 0.5) {   // 0.5 deg slack: an exact 45 deg chamfer (our own elephant_foot fix) is the limit, not over it
                if (bore_r > 0 && c.z1 - c.z0 <= bore_r * 1.05) continue;   // the roof arc of a horizontal bore: under horizontal_holes
                const double from_vert = 90.0 - 0.5 * (c.a0 + c.a1);
                const std::string text = "Sloped face " + num(from_vert) + " deg from vertical overhangs (limit " + num(ang) + "): make this chamfer 45 deg or steeper so it prints without support";
                add_note("steep_chamfer", "warning", text, c.p, to_model_dir(c.pn), c.tris);
                warnings.push_back(text);
                suggestions.push_back(json{{"kind", "steep_chamfer"}, {"area_mm2", c.area}, {"from_vertical_deg", from_vert},
                                           {"z", {c.z0 - zmin, c.z1 - zmin}}, {"why", text}});
                chamfers.push_back(json{{"area_mm2", c.area}, {"from_vertical_deg", from_vert}, {"z", {c.z0 - zmin, c.z1 - zmin}}});
                continue;
            }
            if (c.area < 4.0 || c.a1 - c.a0 < 12.0 || c.a1 < 90.0 - ang) continue;   // flat, tiny, or never steep enough to matter
            if (bore_r > 0 && c.z1 - c.z0 <= bore_r * 1.05) continue;                 // the roof arc of a horizontal bore: reported under horizontal_holes
            add_note("fillet_from_below", "suggestion", "A rounded surface faces the bed: an equal 45 deg chamfer prints cleaner", c.p, to_model_dir(c.pn), c.tris);
            cur.push_back(json{{"area_mm2", c.area}, {"z", {c.z0 - zmin, c.z1 - zmin}}, {"slope_from_bed_deg", {c.a0, c.a1}}});
            suggestions.push_back(json{{"kind", "fillet_from_below"}, {"area_mm2", c.area}, {"z", {c.z0 - zmin, c.z1 - zmin}},
                                       {"why", "a rounded surface faces the bed (slope " + num(c.a0) + "-" + num(c.a1) + " deg from straight down): an equal 45 deg chamfer prints cleaner (a horizontal bore's roof is under horizontal_holes)"}});
        }
        out["curved_overhangs"] = cur;
        out["shallow_chamfers"] = chamfers;
    }

    // Tip 1: wall thickness against the extrusion line width. Rays from sampled side faces inward to the opposite surface,
    // plus downward-facing bore-roof faces: a horizontal bore under a flat top leaves a thin lid over the bore
    // that side-face rays miss (their normals are near-vertical).
    {
        AABBMesh am(m);
        const double zmin = m.bounding_box().min.z();
        auto is_roof = [&](const Vec3d& p0, const Vec3d& p1, const Vec3d& p2) {
            // a downward-facing (bore-roof) face off the bed: the roof arc of a horizontal bore
            const Vec3d n = (p1 - p0).cross(p2 - p0);
            const double nn = n.norm();
            if (nn < 1e-9) return false;
            const double nz_n = n.z() / nn;
            const Vec3d c = (p0 + p1 + p2) / 3.0;
            return nz_n < -0.3 && !(c.z() - zmin < 0.05 && -nz_n > 0.99);
        };
        size_t side = 0, roof = 0;
        for (const stl_triangle_vertex_indices& f : F) {
            const Vec3d p0 = V[f(0)].cast<double>(), p1 = V[f(1)].cast<double>(), p2 = V[f(2)].cast<double>();
            const Vec3d n = (p1 - p0).cross(p2 - p0);
            const double nn = n.norm();
            if (nn < 1e-9 || 0.5 * nn < 0.2) continue;
            if (std::abs(n.z()) / nn < 0.3) ++side;
            else if (is_roof(p0, p1, p2)) ++roof;
        }
        const size_t stride = std::max<size_t>(1, (side + roof) / 1200);
        size_t seen = 0, used = 0, thin = 0, off = 0, fi = 0;
        double tmin = 1e30;
        Vec3d tat = Vec3d::Zero(), tat_n = Vec3d::Zero();   // where the thinnest wall was measured
        std::vector<int> thin_tris;   // faces whose measured wall is under 2 line widths (first 2000)
        for (const stl_triangle_vertex_indices& f : F) {
            const size_t fidx = fi++;
            const Vec3d p0 = V[f(0)].cast<double>(), p1 = V[f(1)].cast<double>(), p2 = V[f(2)].cast<double>();
            const Vec3d n = (p1 - p0).cross(p2 - p0);
            const double nn = n.norm();
            if (nn < 1e-9 || 0.5 * nn < 0.2) continue;
            const double nz_n = n.z() / nn;
            if (std::abs(nz_n) >= 0.3 && !is_roof(p0, p1, p2)) continue;
            if (seen++ % stride) continue;
            const Vec3d nu = n / nn, c = (p0 + p1 + p2) / 3.0;
            // same query as side faces: offset slightly along the inward normal, cast the opposite way to the far surface
            const AABBMesh::hit_result h = am.query_ray_hit(c - nu * 0.02, -nu);
            if (!h.is_hit()) continue;
            const double t = h.distance() + 0.02;
            if (t > 10.0 * line_width) continue;   // a block, not a wall
            ++used; if (t < tmin) { tmin = t; tat = c; tat_n = nu; }
            // exactly 2 lines is solid; float mesh vertices measure it a hair under
            if (t < 2.0 * line_width - 1e-3) { ++thin; if (thin_tris.size() < 2000) thin_tris.push_back(int(fidx)); }
            const double k = t / line_width, r = std::round(k);
            if (r >= 1 && std::abs(k - r) > 0.25) ++off;
        }
        json w = json{{"line_width_mm", line_width}, {"samples", int(used)}};
        if (used > 0) {
            w["min_mm"] = tmin; w["thin_pct"] = 100.0 * thin / used; w["off_multiple_pct"] = 100.0 * off / used;
            if (thin > 0) {
                warnings.push_back("walls thinner than 2 line widths (" + num(2 * line_width) + " mm); the thinnest is " + num(tmin) + " mm");
                add_note("thin_wall", "warning", "Wall " + num(tmin) + " mm thick: under 2 line widths (" + num(2 * line_width) + " mm), it will not print solid", tat, to_model_dir(tat_n), thin_tris);
            }
            if (doc.variable_value("print_multiples", 0.0) > 0.5 && tmin >= 2.0 * line_width * 0.95 && tmin < 10.0 * line_width && std::abs(tmin / line_width - std::round(tmin / line_width)) > 0.1) {   // thinnest wall more than 0.1 line off a whole number   // R6: name the nearest whole-line walls; a fix only exists when ONE feature owns the wall, so none here
                const double lo = std::max(2.0, std::floor(tmin / line_width)), hi = lo + 1.0;
                add_note("wall_multiple", "suggestion", "Wall " + num(tmin) + " mm is not a whole number of " + num(line_width) + " mm lines: " + num(lo * line_width) + " or "
                         + num(hi * line_width) + " mm slice without gaps or over-fill", tat, to_model_dir(tat_n), {});
                notes.back()["wall_mm"] = tmin; notes.back()["line_width_mm"] = line_width;
            }
            if (100.0 * off / used > 20.0)
                suggestions.push_back(json{{"kind", "wall_thickness"}, {"line_width_mm", line_width}, {"off_multiple_pct", 100.0 * off / used},
                                           {"why", "most walls are not a whole number of lines: make them " + num(2 * line_width) + ", " + num(3 * line_width) + ", " + num(4 * line_width) + " mm ... for a clean slice"}});
        }
        out["walls"] = w;
    }

    // Tip 6: parts that fit each other need about 0.3 mm of clearance. Pairs closer than that but not touching.
    // Hoisted above the block: the tip 23 compliance advice below re-reads whether any tight pair fired.
    json pairs = json::array();
    {
        const size_t nb = std::min<size_t>(doc.bodies.size(), 12);
        for (size_t i = 0; i < nb; ++i)
            for (size_t j = i + 1; j < nb; ++j) {
                if (doc.bodies[i].shape.IsNull() || doc.bodies[j].shape.IsNull()) continue;
                const json r = distance_report(doc.bodies[i].shape, doc.bodies[j].shape);
                if (!r["distance"].is_number()) continue;
                const double d = r["distance"].get<double>();
                // R3: the gap is horizontal or vertical in the print frame. A horizontal gap needs clear_xy, a vertical one clear_z (layers are
                // thicker than the XY resolution). Only for an unrotated analysis; a rotated one keeps the single clearance. The nearest point
                // pair is one of possibly many (two parallel faces), which is fine for a face-to-face gap and a guess for a diagonal one.
                double need = clearance;
                const char* axis = nullptr;
                if (rot.isIdentity(1e-9) && r.contains("point_a") && r.contains("point_b")) {
                    const json& pa = r["point_a"]; const json& pb = r["point_b"];
                    const double dx = jn(pb, 0) - jn(pa, 0), dy = jn(pb, 1) - jn(pa, 1), dz = jn(pb, 2) - jn(pa, 2);
                    if (std::abs(dz) > std::hypot(dx, dy)) { need = clear_z; axis = "z"; } else { need = clear_xy; axis = "xy"; }
                }
                if (d > 1e-6 && d < need - 1e-9) {
                    pairs.push_back(json{{"a", int(i)}, {"b", int(j)}, {"gap_mm", d}});
                    const std::string w = "bodies " + std::to_string(i) + " and " + std::to_string(j) + " are " + num(d) + " mm apart"
                        + (axis ? std::string(axis[0] == 'z' ? " in Z" : " in XY") : std::string()) + ": fitted parts need about " + num(need) + " mm of clearance";
                    warnings.push_back(w);
                    json tp{{"kind", "tight_pair"}, {"severity", "warning"}, {"text", w}, {"at", nullptr}, {"a", int(i)}, {"b", int(j)}, {"gap_mm", d}, {"need_mm", need}};   // global: no pin, no normal
                    if (axis) tp["axis"] = axis;
                    notes.push_back(std::move(tp));
                }
            }
        out["tight_pairs"] = pairs;
        out["clearance_mm"] = clearance;
    }

    // Floating bodies: a whole body above the lowest body with no other body under its footprint (global note: it names the body, no pin).
    // ponytail: bounding boxes only, and only for an unrotated analysis; a body resting on a hooked or sloped neighbour can be missed.
    if (rot.isIdentity(1e-9) && doc.bodies.size() >= 2) {
        const size_t nb = std::min<size_t>(doc.bodies.size(), 12);
        std::vector<std::array<double, 6>> bx(nb, std::array<double, 6>{0, 0, 0, 0, 0, 0});
        std::vector<char> ok(nb, 0);
        double lowest = 1e30;
        for (size_t i = 0; i < nb; ++i) {
            if (doc.bodies[i].shape.IsNull()) continue;
            Bnd_Box bb; BRepBndLib::Add(doc.bodies[i].shape, bb);
            if (bb.IsVoid()) continue;
            bb.Get(bx[i][0], bx[i][1], bx[i][2], bx[i][3], bx[i][4], bx[i][5]);
            ok[i] = 1; lowest = std::min(lowest, bx[i][2]);
        }
        int fb = 0;
        for (size_t i = 0; i < nb; ++i) {
            if (!ok[i] || bx[i][2] - lowest < 0.1) continue;
            bool held = false;
            for (size_t j = 0; j < nb && !held; ++j)
                held = j != i && ok[j] && bx[j][5] >= bx[i][2] - 0.1 && bx[j][2] <= bx[i][2] && bx[j][0] <= bx[i][3] && bx[j][3] >= bx[i][0] && bx[j][1] <= bx[i][4] && bx[j][4] >= bx[i][1];
            if (held) continue;
            ++fb;
            notes.push_back(json{{"kind", "floating_part"}, {"severity", "warning"}, {"at", nullptr}, {"body", int(i)},
                                 {"text", "Body " + std::to_string(i) + " floats " + num(bx[i][2] - lowest) + " mm above the bed with nothing under it: it will not print; connect it to the model or add a support"}});
        }
        if (fb > 0) out["floating_bodies"] = fb;
    }

    // Tips 11 / 18 / 22 / 23 / 24: design-based global advice (from the document, no mesh).
    // Pin-less global notes only (no normal, no tris).
    json tips_advice = json::array();
    auto advise = [&](const char* kind, const std::string& text) {
        tips_advice.push_back(kind);
        notes.push_back(json{{"kind", kind}, {"severity", "suggestion"}, {"text", text}, {"at", nullptr}});
    };
    bool has_hole = false, has_text = false;
    for (const CadFeature& f : doc.features) {
        if (f.type == CadFeatureType::Hole || f.type == CadFeatureType::Thread) has_hole = true;   // hole, hole_styled and thread all bore into the body
        if (f.is_text()) has_text = true;
    }
    // An internal thread under M6 in plastic strips after a few turns: a heat-set insert holds. Advice only (a fix would
    // have to swap the thread for a hole on its plane); the note names the pocket so hole_standard "<size> insert" is one call.
    for (size_t i = 0; i < doc.features.size(); ++i) {
        const CadFeature& f = doc.features[i];
        std::string desig; double pocket = 0;
        if (f.type == CadFeatureType::Thread && f.thread_internal && f.enabled && f.thread_major_nominal
            && CadDocument::insert_pocket_for_thread(2.0 * f.thread_radius, desig, pocket)) {
            std::ostringstream os;
            os << "Internal " << desig << " thread in plastic wears out: use a heat-set insert (pocket " << std::fixed << std::setprecision(1) << pocket
               << " mm; hole_standard \"" << desig << " insert\")";
            tips_advice.push_back("thread_insert");
            notes.push_back(json{{"kind", "thread_insert"}, {"severity", "suggestion"}, {"text", os.str()}, {"at", nullptr}, {"feature", int(i)}, {"insert", desig}, {"pocket_mm", pocket}});
        }
    }
    if (doc.variables.empty() && doc.features.size() >= 3)
        advise("use_parameters", "No named variables: drive the key dimensions from variables so the design is easy to edit and iterate");
    if (has_hole && !doc.variables.count("print_hole_allow")) {
        // R9: the slicer may already compensate holes (xy_hole_compensation); this is the document-side alternative, one or the other, never both
        bool unbound = false;
        for (const CadFeature& f : doc.features)
            if (f.type == CadFeatureType::Hole && f.enabled && !f.expr.count("hole_diameter")) unbound = true;
        if (unbound)
            advise("hole_allowance", "Printed holes come out a little small. Define print_hole_allow (about 0.2 mm) and bind each hole diameter to its size + print_hole_allow; or set the slicer's XY hole compensation instead, not both");
    }
    if (has_hole)
        advise("slit_nut_trap", "A bore can take a slit with a bolt and a trapped nut so it clamps around another part");
    if (doc.bodies.size() >= 2)
        advise("test_fit", "Fitted parts: print a small test piece of the mating region first to check the fit before the full print");
    if (pairs.size() > 0)
        advise("compliance", "Parts that press together can use thin flexible tabs (compliance) for a push fit");
    bool raised_text = false;   // still standing proud, and not already made printable (shallow, undersides sloped)
    for (const CadFeature& f : doc.features) {
        if (f.type != CadFeatureType::Extrude || !f.enabled || f.mode != BooleanMode::Add) continue;
        if (f.sketch_ref < 0 || f.sketch_ref >= int(doc.features.size()) || !doc.features[size_t(f.sketch_ref)].is_text()) continue;
        if (!(f.distance <= 0.8 + 1e-6 && std::abs(f.taper_deg) >= 44.0)) raised_text = true;
    }
    if (raised_text)
        advise("text_indent", "Text reads best indented into a vertical face (cut, not raised): less overhang and better resolution");
    // R4a: strokes thinner than one extrusion line vanish in the slice. Open each glyph region by line_width (erode then dilate
    // by half of it): what the opening drops is what the nozzle cannot print. Fires when >=10 % of the glyph area is lost.
    for (size_t i = 0; i < doc.features.size(); ++i) {
        const CadFeature& f = doc.features[i];
        if (!f.is_text() || !f.enabled || f.imported_regions.empty() || line_width <= 0) continue;
        ExPolygons glyphs;
        for (const auto& region : f.imported_regions) {
            ExPolygon ex;
            for (size_t k = 0; k < region.size(); ++k) {
                Polygon pl;
                for (const Vec2d& v : region[k])
                    pl.points.emplace_back(coord_t(scale_(v.x() * f.import_scale_x + f.import_offset.x())), coord_t(scale_(v.y() * f.import_scale_y + f.import_offset.y())));
                if (pl.points.size() < 3) continue;
                if (k == 0) { ex.contour = pl; ex.contour.make_counter_clockwise(); }
                else        { ex.holes.push_back(pl); ex.holes.back().make_clockwise(); }
            }
            if (ex.contour.points.size() >= 3) glyphs.push_back(std::move(ex));
        }
        double a0 = 0; for (const ExPolygon& e : glyphs) a0 += e.area();
        if (a0 <= 0) continue;
        double a1 = 0; for (const ExPolygon& e : offset2_ex(glyphs, -float(scale_(line_width * 0.5)), float(scale_(line_width * 0.5)))) a1 += e.area();
        const double lost = 100.0 * (1.0 - a1 / a0);
        if (lost >= 10.0) {
            std::ostringstream os;
            os << "Text \"" << f.text_string << "\" has strokes thinner than the " << std::fixed << std::setprecision(2) << line_width
               << " mm line: " << std::setprecision(0) << lost << " % of the glyph area will not print. Use a bolder font or a larger text height";
            tips_advice.push_back("thin_text");
            notes.push_back(json{{"kind", "thin_text"}, {"severity", "warning"}, {"text", os.str()}, {"at", nullptr}, {"feature", int(i)}, {"lost_pct", lost}});
        }
    }
    // R13 step 1: does the part fit the bed? Bed from variables print_bed_x/y/z (defaults: a 256 x 256 x 256 printer), either way round in XY.
    {
        const Vec3d sz = m.bounding_box().size();
        const double bx = doc.variable_value("print_bed_x", 256.0), by = doc.variable_value("print_bed_y", 256.0), bz = doc.variable_value("print_bed_z", 256.0);
        const bool fits = ((sz.x() <= bx && sz.y() <= by) || (sz.x() <= by && sz.y() <= bx)) && sz.z() <= bz;
        if (!fits) {
            const std::string text = "The part (" + num(sz.x()) + " x " + num(sz.y()) + " x " + num(sz.z()) + " mm) does not fit the " + num(bx) + " x " + num(by) + " x " + num(bz)
                + " mm bed: split it (split verb) or lay it diagonal. Set print_bed_x/y/z variables for your printer";
            tips_advice.push_back("exceeds_bed");
            notes.push_back(json{{"kind", "exceeds_bed"}, {"severity", "warning"}, {"text", text}, {"at", nullptr},
                                 {"size", {sz.x(), sz.y(), sz.z()}}, {"bed", {bx, by, bz}}});
            warnings.push_back(text);
        }
        // R12: a long flat base on a warp-prone material (variable print_warp_prone = 1 for ABS/ASA/PC; R1 has no material field yet). Hypothesis, not measured.
        if (doc.variable_value("print_warp_prone", 0.0) > 0.5 && std::max(sz.x(), sz.y()) > 150.0 && fits) {
            const std::string text = "Long flat base (" + num(std::max(sz.x(), sz.y())) + " mm) in a warp-prone material: slots 1 mm wide, part-way through the base, may relieve the stress (hypothesis, not verified)";
            tips_advice.push_back("stress_relief_slots");
            notes.push_back(json{{"kind", "stress_relief_slots"}, {"severity", "suggestion"}, {"text", text}, {"at", nullptr}});
        }
    }
    if (!tips_advice.empty()) out["tips_advice"] = tips_advice;

    return out;
}

// Turn `analyze_printability`'s `notes` JSON into the viewport's PrintNote vector. `at:null` notes
// (orientation / tight_pair) are kept as pin-less global notes; `n` runs across ALL kept notes.
static void build_print_pins(const json& notes, bool warnings_only, std::vector<PrintNote>* pins)
{
    pins->clear();
    int n = 0;
    for (const json& j : notes) {
        const bool warn = j.value("severity", std::string()) == "warning";
        if (warnings_only && !warn) continue;
        PrintNote p;
        if (j.contains("at") && !j["at"].is_null()) {
            p.has_pin = true;
            p.at = Vec3d(j["at"][0].get<double>(), j["at"][1].get<double>(), j["at"][2].get<double>());
        } else {
            p.has_pin = false;   // a global note (orientation / tight_pair): listed in the sidebar, no pin
        }
        p.kind = j.value("kind", std::string());
        p.text = j.value("text", std::string());
        p.warning = warn;
        if (j.contains("fix") && j["fix"].is_object()) {
            p.fix_label = j["fix"].value("label", std::string());
            p.fix_short = j["fix"].value("short", std::string());
            if (j["fix"].contains("steps")) p.fix_json = j["fix"]["steps"].dump();   // {"method","params"} steps for run_print_fix
        }
        if (j.contains("fix2") && j["fix2"].is_object()) {
            p.fix2_label = j["fix2"].value("label", std::string());
            p.fix2_short = j["fix2"].value("short", std::string());
            if (j["fix2"].contains("steps")) p.fix2_json = j["fix2"]["steps"].dump();
        }
        if (j.contains("normal")) { p.normal = Vec3d(j["normal"][0].get<double>(), j["normal"][1].get<double>(), j["normal"][2].get<double>()); p.has_normal = true; }
        if (j.contains("tris")) for (const json& t : j["tris"]) p.tris.push_back(t.get<int>());
        p.n = ++n;
        pins->push_back(std::move(p));
    }
}

// ponytail: the inscribed-circle diameter of a flat roof. A strip bridges its width whatever its length, an
// L or a ring bridge their narrowest corridor. Rasterise on a grid, chamfer distance transform to the nearest
// empty cell, double the largest distance = the circle diameter.
static double inscribed_span(const std::vector<std::array<float, 6>>& xy, double x0, double y0, double x1, double y1)
{
    if (xy.empty()) return std::min(x1 - x0, y1 - y0);   // fall back to the bbox short side
    const double sx = x1 - x0, sy = y1 - y0;
    double cell = std::max(sx, sy) / 200.0;
    if (cell < 0.05) cell = 0.05;
    int W = int(std::ceil(sx / cell)) + 3;   // 1-cell border of empty cells each side
    int H = int(std::ceil(sy / cell)) + 3;
    if (W > 260) W = 260;
    if (H > 260) H = 260;
    std::vector<double> dist(size_t(W) * size_t(H), 0.0);   // filled start at 1e9, empty at 0
    const double BIG = 1e9;
    for (const auto& t : xy) {   // rasterise: mark every cell whose centre lies inside a triangle
        const double ax = t[0], ay = t[1], bx = t[2], by = t[3], cx = t[4], cy = t[5];
        // grid cell i covers x0 + (i - 1) * cell: index 0 is the empty border on the low side
        const int i0 = std::max(1, int(std::floor((std::min({ax, bx, cx}) - x0) / cell)) + 1);
        const int i1 = std::min(W - 2, int(std::ceil((std::max({ax, bx, cx}) - x0) / cell)) + 1);
        const int j0 = std::max(1, int(std::floor((std::min({ay, by, cy}) - y0) / cell)) + 1);
        const int j1 = std::min(H - 2, int(std::ceil((std::max({ay, by, cy}) - y0) / cell)) + 1);
        const double v0x = bx - ax, v0y = by - ay, v1x = cx - ax, v1y = cy - ay;
        const double denom = v0x * v1y - v0y * v1x;
        if (denom == 0.0) continue;
        for (int j = j0; j <= j1; ++j) {
            const double py = y0 + (j - 0.5) * cell;
            for (int i = i0; i <= i1; ++i) {
                const double px = x0 + (i - 0.5) * cell;
                const double v2x = px - ax, v2y = py - ay;
                const double u = (v2x * v1y - v2y * v1x) / denom;
                const double v = (v0x * v2y - v0y * v2x) / denom;
                if (u >= -1e-9 && v >= -1e-9 && u + v <= 1.0 + 1e-9)
                    dist[size_t(j) * size_t(W) + size_t(i)] = BIG;
            }
        }
    }
    // two-pass chamfer distance transform to the nearest empty cell (orthogonal 1, diagonal 1.4142)
    for (int j = 0; j < H; ++j)
        for (int i = 0; i < W; ++i) {
            double& d = dist[size_t(j) * size_t(W) + size_t(i)];
            if (d <= 0) continue;
            const double up = j > 0 ? dist[size_t(j - 1) * size_t(W) + size_t(i)] + 1.0 : BIG;
            const double lf = i > 0 ? dist[size_t(j) * size_t(W) + size_t(i - 1)] + 1.0 : BIG;
            const double ul = (j > 0 && i > 0) ? dist[size_t(j - 1) * size_t(W) + size_t(i - 1)] + 1.4142 : BIG;
            const double ur = (j > 0 && i < W - 1) ? dist[size_t(j - 1) * size_t(W) + size_t(i + 1)] + 1.4142 : BIG;
            const double dl = (j < H - 1 && i > 0) ? dist[size_t(j + 1) * size_t(W) + size_t(i - 1)] + 1.4142 : BIG;
            d = std::min(d, std::min({up, lf, ul, ur, dl}));
        }
    for (int j = H - 1; j >= 0; --j)
        for (int i = W - 1; i >= 0; --i) {
            double& d = dist[size_t(j) * size_t(W) + size_t(i)];
            if (d <= 0) continue;
            const double dn = j < H - 1 ? dist[size_t(j + 1) * size_t(W) + size_t(i)] + 1.0 : BIG;
            const double rt = i < W - 1 ? dist[size_t(j) * size_t(W) + size_t(i + 1)] + 1.0 : BIG;
            const double lr = (j < H - 1 && i < W - 1) ? dist[size_t(j + 1) * size_t(W) + size_t(i + 1)] + 1.4142 : BIG;
            const double ll = (j < H - 1 && i > 0) ? dist[size_t(j + 1) * size_t(W) + size_t(i - 1)] + 1.4142 : BIG;
            const double lu = (j > 0 && i < W - 1) ? dist[size_t(j - 1) * size_t(W) + size_t(i + 1)] + 1.4142 : BIG;
            d = std::min(d, std::min({dn, rt, lr, ll, lu}));
        }
    double maxd = 0.0;
    for (double v : dist) maxd = std::max(maxd, v);
    return std::max(2.0 * maxd * cell, cell);
}

// The centre of body `i` in the model frame (from the tessellated display mesh, else the solid's bbox).
static Vec3d body_bbox_center(const CadDocument& doc, int i)
{
    if (i >= 0 && i < int(doc.display_body_meshes.size()) && !doc.display_body_meshes[i].empty())
        return doc.display_body_meshes[i].bounding_box().center();
    if (i >= 0 && i < int(doc.bodies.size()) && !doc.bodies[i].shape.IsNull()) {
        Bnd_Box bb; BRepBndLib::Add(doc.bodies[i].shape, bb);
        return Vec3d(0.5 * (bb.CornerMin().X() + bb.CornerMax().X()),
                     0.5 * (bb.CornerMin().Y() + bb.CornerMax().Y()),
                     0.5 * (bb.CornerMin().Z() + bb.CornerMax().Z()));
    }
    return Vec3d::Zero();
}

// Attach an automatic "fix" (label + steps of existing MCP verbs) to every note that can be
// auto-corrected. The note producers stay untouched; this walks the final notes/suggestions.
// Geometry fixes are only valid in the unrotated model frame (`rot_id`), because the analysis
// detects them in the print frame; with a rotation the model-frame edge/position selectors would
// address the wrong geometry.
static void attach_print_fixes(json& notes, const json& suggestions, const CadDocument& doc, int body, bool rot_id, double clearance, double bed_z)
{
    const Vec3d mo = doc.modeling_origin;   // extrude_circle's x/y are relative to it, per the sketch-plane convention
    std::vector<Vec3d> ear_corners;         // model-frame corners from the mouse_ears suggestion
    if (rot_id)
        for (const json& s : suggestions)
            if (s.value("kind", std::string()) == "mouse_ears" && s.contains("corners") && s["corners"].is_array())
                for (const json& c : s["corners"])
                    if (c.is_array() && c.size() >= 3)
                        ear_corners.emplace_back(jn(c, 0), jn(c, 1), jn(c, 2));
    for (json& n : notes) {
        const std::string kind = n.value("kind", std::string());
        std::string label, short_label, alt_label, alt_short = "Round";
        json steps = json::array(), alt_steps = json::array();
        if ((kind == "vertical_edge" || kind == "inside_vertical_edge") && rot_id) {
            label = "Fillet the vertical edges (R 2 mm)";
            steps.push_back(json{{"method", "fillet"}, {"params", {{"where", json{{"kind", "line"}, {"parallel", "z"}}}, {"radius", 2.0}, {"body", body}}}});
        } else if (kind == "base_corner" && rot_id) {
            double z = 0.0;
            if (n.contains("at") && !n["at"].is_null()) z = jn(n["at"], 2);
            label = "Chamfer the inside corners (2 mm)";
            steps.push_back(json{{"method", "chamfer"}, {"params", {{"where", json{{"kind", "line"}, {"z", z}}}, {"distance", 2.0}, {"body", body}}}});
        } else if (kind == "thread_insert" && n.contains("feature") && n["feature"].is_number_integer()) {
            label = "Replace the thread with a " + n.value("insert", std::string("heat-set")) + " insert pocket";
            steps.push_back(json{{"method", "thread_to_insert"}, {"params", {{"feature", n["feature"].get<int>()}}}});
        } else if ((kind == "z_height_multiple" || kind == "wall_multiple") && rot_id) {
            // One blind extrude (or, for a wall, shell) whose value IS the measured height / wall owns the dimension: set it to the whole-layer / whole-line value.
            // Two candidates, or none (a wall made by a pocket or a sketch width), and there is no honest single change: advice only.
            const bool wall = kind == "wall_multiple";
            const double cur = wall ? n.value("wall_mm", 0.0) : n.value("height_mm", 0.0);
            const double lw = n.value("line_width_mm", 0.4);
            const double target = wall ? std::max(2.0, std::round(cur / lw)) * lw : n.value("target_mm", 0.0);
            int owner = -1, cnt = 0;
            const char* field = "distance";
            for (size_t i = 0; i < doc.features.size(); ++i) {
                const CadFeature& f = doc.features[i];
                if (!f.enabled) continue;
                if (f.type == CadFeatureType::Extrude && f.extrude_end == ExtrudeEnd::Blind && f.mode != BooleanMode::Cut && std::abs(f.distance - cur) < 0.02) { owner = int(i); field = "distance"; ++cnt; }
                else if (wall && f.type == CadFeatureType::Shell && std::abs(f.shell_thickness - cur) < 0.02) { owner = int(i); field = "shell_thickness"; ++cnt; }
            }
            if (cnt != 1 || !(target > 0) || !(cur > 0)) continue;
            std::ostringstream os; os.imbue(std::locale::classic()); os.precision(6); os << target;
            label = std::string(wall ? "Set the wall to " : "Set the height to ") + os.str() + " mm";
            steps.push_back(json{{"method", "set_feature_expr"}, {"params", {{"feature", owner}, {"field", field}, {"expr", os.str()}}}});
        } else if (kind == "hole_allowance") {
            label = "Define print_hole_allow (0.2 mm) and bind the hole diameters to it";
            steps.push_back(json{{"method", "set_variable"}, {"params", {{"name", "print_hole_allow"}, {"expr", "0.2"}}}});
            for (size_t i = 0; i < doc.features.size() && steps.size() < 12; ++i) {
                const CadFeature& f = doc.features[i];
                if (f.type != CadFeatureType::Hole || !f.enabled || f.expr.count("hole_diameter")) continue;
                std::ostringstream os; os.imbue(std::locale::classic()); os.precision(6); os << f.hole_diameter << " + print_hole_allow";
                steps.push_back(json{{"method", "set_feature_expr"}, {"params", {{"feature", int(i)}, {"field", "hole_diameter"}, {"expr", os.str()}}}});
            }
            if (steps.size() < 2) continue;
        } else if (kind == "elephant_foot" && rot_id) {
            // R9: a 0.3 mm chamfer on the edges that meet the bed, so the squashed first layers have room
            label = "Chamfer the bed edges (0.3 mm)";
            steps.push_back(json{{"method", "chamfer"}, {"params", {{"where", json{{"kind", "line"}, {"z", bed_z}}}, {"distance", 0.3}, {"body", body}}}});
        } else if (kind == "shelf_underside" && rot_id && n.contains("at") && !n["at"].is_null()) {
            // R7: the nearest edge to the pin is the shelf-to-wall join; a 1.5 mm chamfer there fills the corner so the underside leans at 45 deg
            label = "Chamfer the shelf join (1.5 mm)";
            steps.push_back(json{{"method", "chamfer"}, {"params", {{"where", json{{"kind", "line"}, {"near", n["at"]}, {"limit", 1}}}, {"distance", 1.5}, {"body", body}}}});
            // A deep shelf is out of a 1.5 mm chamfer's reach: triangular 45 deg gussets under it, no more than 10 mm apart.
            if (n.contains("shelf") && n["shelf"].value("depth", 0.0) > 3.0) {
                const json& sh = n["shelf"];
                const Vec3d a(jn(sh["a"], 0), jn(sh["a"], 1), jn(sh["a"], 2)), b(jn(sh["b"], 0), jn(sh["b"], 1), jn(sh["b"], 2));
                const Vec3d out(jn(sh["out"], 0), jn(sh["out"], 1), jn(sh["out"], 2));
                const double leg = std::min(sh.value("depth", 0.0), sh.value("drop", 0.0));
                const double len = (b - a).norm(), t = std::min(len, std::max(1.2, 3.0 * doc.variable_value("print_line_w", 0.42)));
                if (leg > 1.5 && len > 1e-6) {
                    const int    count = len > 2.0 * t ? std::min(8, std::max(2, int(std::ceil((len - t) / (10.0 + t))) + 1)) : 1;
                    const Vec3d  dir = (b - a) / len;
                    const Vec3d  hx = std::abs(dir.x()) < 0.9 ? Vec3d(1, 0, 0) : Vec3d(0, 1, 0);   // plane_from()'s frame for this normal
                    const Vec3d  ax = (hx - dir * hx.dot(dir)).normalized(), ay = dir.cross(ax);
                    const Vec3d  to_out = out * leg, down(0, 0, -leg);
                    json ribs = json::array();
                    for (int k = 0; k < count; ++k) {
                        const Vec3d o = a + dir * (count > 1 ? (len - t) * k / (count - 1) : 0.0) - doc.modeling_origin;
                        ribs.push_back(json{{"method", "extrude"}, {"params", {
                            {"normal", {dir.x(), dir.y(), dir.z()}}, {"origin", {o.x(), o.y(), o.z()}},
                            {"profile", json::array({json::array({0.0, 0.0}), json::array({to_out.dot(ax), to_out.dot(ay)}),
                                                     json::array({down.dot(ax), down.dot(ay)})})},
                            {"distance", t}, {"boolean", "union"}, {"body", body}}}});
                    }
                    alt_steps = std::move(steps); alt_label = label; alt_short = "Chamfer";
                    steps = std::move(ribs);
                    short_label = "Gusset";
                    label = "Add " + std::to_string(count) + " triangular gusset(s) under the shelf (45 deg)";
                }
            }
        } else if (kind == "warp_risk" && rot_id) {
            label = "Add mouse ears (disc 10 mm, 0.3 mm)";
            short_label = "Ears";
            // the note's other option: round the vertical edges (R 3 mm) so the corners are no longer sharp
            alt_label = "Round the vertical edges (R 3 mm)";
            alt_steps.push_back(json{{"method", "fillet"}, {"params", {{"where", json{{"kind", "line"}, {"parallel", "z"}}}, {"radius", 3.0}, {"body", body}}}});
            for (const Vec3d& c : ear_corners) {
                if (std::abs(c.z() - bed_z) >= 0.1) continue;   // only ears on the bed help
                steps.push_back(json{{"method", "extrude_circle"}, {"params", {{"plane", "XY"}, {"diameter", 10.0},
                                     {"x", c.x() - mo.x()}, {"y", c.y() - mo.y()}, {"distance", 0.3}, {"boolean", "union"}, {"body", body}}}});
            }
            if (steps.empty()) { steps = std::move(alt_steps); label = alt_label; short_label.clear(); alt_steps = json::array(); }   // no corner on the bed: only the rounding is left
        } else if (kind == "warp_tie_rod") {
            label = "Add a tie bar (steel, sealed inside)";
            short_label = "Rod";
            steps.push_back(json{{"method", "tie_rod"}, {"params", {{"body", body}, {"face", n.value("face", -1)}}}});
            if (n.contains("face2")) {
                label = "Add two tie bars (steel, sealed inside)";
                steps.push_back(json{{"method", "tie_rod"}, {"params", {{"body", body}, {"face", n.value("face2", -1)}}}});
            }
        } else if (kind == "tight_pair") {
            if (!n.contains("a") || !n.contains("b") || !n.contains("gap_mm")) continue;
            const int a = n["a"].get<int>(), b = n["b"].get<int>();
            const double dist = n.value("need_mm", clearance) - n["gap_mm"].get<double>();
            if (dist <= 0) continue;
            Vec3d dir = body_bbox_center(doc, b) - body_bbox_center(doc, a);
            const double L = dir.norm();
            if (L < 1e-9) continue;
            dir /= L;
            label = "Move the parts apart to the clearance";
            steps.push_back(json{{"method", "transform"}, {"params", {{"body", b}, {"dx", dir.x() * dist}, {"dy", dir.y() * dist}, {"dz", dir.z() * dist}}}});
        } else if (kind == "long_bridge" && rot_id) {
            // One rib per gap: a thin wall across the roof's X span, spaced along Y at the suggestion's pitch.
            if (!n.contains("roof") || !n.contains("ribs")) continue;
            const json& rf = n["roof"]; const json& rb = n["ribs"];
            if (!rf.contains("z") || !rf.contains("min") || !rf.contains("max") || !rb.contains("count") || !rb.contains("pitch_mm")) continue;
            const int cnt = rb["count"].get<int>();
            const double pitch = rb["pitch_mm"].get<double>();
            if (cnt <= 0 || pitch <= 0) continue;
            const double rz = rf["z"].get<double>();
            const double minx = jn(rf["min"], 0), maxx = jn(rf["max"], 0), miny = jn(rf["min"], 1);
            label = "Add sacrificial ribs under the roof";
            for (int i = 0; i < cnt; ++i) {
                const double y = miny + (i + 1) * pitch;   // model frame; profile coords are relative to modeling_origin
                steps.push_back(json{{"method", "extrude"}, {"params", {{"plane", "XY"},
                    {"profile", json::array({json::array({minx - mo.x(), y - 0.4 - mo.y()}),
                                             json::array({maxx - mo.x(), y - 0.4 - mo.y()}),
                                             json::array({maxx - mo.x(), y + 0.4 - mo.y()}),
                                             json::array({minx - mo.x(), y + 0.4 - mo.y()})})},
                    {"distance", rz}, {"boolean", "union"}, {"body", body}}}});
            }
        } else if (kind == "sacrificial_layer" && rot_id) {
            // A thin plate directly under the roof: a datum plane at (roof z - layer height), a rect sketch on it, extruded up.
            if (!n.contains("roof")) continue;
            const json& rf = n["roof"];
            if (!rf.contains("z") || !rf.contains("min") || !rf.contains("max")) continue;
            const double layer_h = n.value("layer_h", 0.4);
            const double zoff = rf["z"].get<double>() - layer_h;
            if (zoff < 0) continue;
            const double minx = jn(rf["min"], 0), maxx = jn(rf["max"], 0), miny = jn(rf["min"], 1), maxy = jn(rf["max"], 1);
            label = "Add a one-layer sacrificial membrane under the roof";
            steps.push_back(json{{"method", "plane"}, {"params", {{"type", "offset"}, {"base", 0}, {"offset", zoff}}}});
            steps.push_back(json{{"method", "sketch_begin"}, {"params", {{"plane", "datum:{prev.newest_datum}"}}}});
            steps.push_back(json{{"method", "sketch_add"}, {"params", {{"rect", json::array({minx - mo.x(), miny - mo.y(), maxx - mo.x(), maxy - mo.y()})}}}});
            steps.push_back(json{{"method", "sketch_commit"}, {"params", json::object()}});
            steps.push_back(json{{"method", "extrude"}, {"params", {{"sketch", "{prev.sketch_index}"}, {"distance", layer_h}, {"boolean", "union"}, {"body", body}}}});
        } else if (kind == "bed_adhesion" && rot_id) {
            // A sacrificial pad under the footprint: a rect 3 mm wider on every side, one layer pair (0.3 mm) thick, fused to the base.
            const json* bp = nullptr;
            for (const json& sg : suggestions) if (sg.value("kind", std::string()) == "brim_pad") bp = &sg;
            if (!bp || bp->value("bed_z", 0.0) < -0.05) continue;
            const double m3 = 3.0, th = 0.3, zb = std::max(0.0, bp->value("bed_z", 0.0));
            const double minx = jn((*bp)["min"], 0) - m3, miny = jn((*bp)["min"], 1) - m3, maxx = jn((*bp)["max"], 0) + m3, maxy = jn((*bp)["max"], 1) + m3;
            label = "Add a 0.3 mm sacrificial brim pad (cut it away after printing)";
            steps.push_back(json{{"method", "plane"}, {"params", {{"type", "offset"}, {"base", 0}, {"offset", zb}}}});
            steps.push_back(json{{"method", "sketch_begin"}, {"params", {{"plane", "datum:{prev.newest_datum}"}}}});
            steps.push_back(json{{"method", "sketch_add"}, {"params", {{"shape", "rounded_rect"}, {"rect", json::array({minx - mo.x(), miny - mo.y(), maxx - mo.x(), maxy - mo.y()})},
                                 {"radius", std::min(m3, 0.5 * std::min(maxx - minx, maxy - miny) - 0.01)}}}});   // rounded corners: a square pad corner lifts first
            steps.push_back(json{{"method", "sketch_commit"}, {"params", json::object()}});
            steps.push_back(json{{"method", "extrude"}, {"params", {{"sketch", "{prev.sketch_index}"}, {"distance", th}, {"boolean", "union"}, {"body", body}}}});
        } else if (kind == "fillet_from_below" && rot_id) {
            // The last disabled Fillet feature is the bed fillet: suppress it, then chamfer the bed edges at its radius.
            int fidx = -1;
            for (int i = int(doc.features.size()) - 1; i >= 0; --i)
                if (doc.features[size_t(i)].type == CadFeatureType::Fillet && doc.features[size_t(i)].enabled) { fidx = i; break; }
            if (fidx < 0) continue;
            const double frad = doc.features[size_t(fidx)].dressup_size;
            if (!(frad > 0)) continue;
            label = "Replace the bed fillet with a 45 deg chamfer";
            steps.push_back(json{{"method", "suppress"}, {"params", {{"feature", fidx}, {"suppressed", true}}}});
            steps.push_back(json{{"method", "chamfer"}, {"params", {{"where", json{{"kind", "line"}, {"z", bed_z}}}, {"distance", frad}, {"body", body}}}});
        } else if (kind == "steep_chamfer" && rot_id) {
            // A sloped face from a tapered extrude: set that feature's taper to 45 deg. With more than one
            // tapered extrude the note's face cannot be tied to a source, so skip.
            std::vector<int> tap;
            for (size_t i = 0; i < doc.features.size(); ++i)
                if (doc.features[i].type == CadFeatureType::Extrude && doc.features[i].enabled && std::abs(doc.features[i].taper_deg) > 1e-9)
                    tap.push_back(int(i));
            if (tap.size() != 1) continue;
            label = "Make the slope 45 deg";
            steps.push_back(json{{"method", "set_feature_expr"}, {"params", {{"feature", tap[0]}, {"field", "taper_deg"}, {"expr", "45"}}}});
        } else if (kind == "horizontal_hole" && rot_id) {
            // Every enabled plain Hole of the noted diameter (parsed from "d=<mm>") gets its teardrop flag on;
            // a vertical hole of the same size ignores the flag, so the match needs no axis test.
            double d = 0;
            const std::string t = n.value("text", std::string());
            if (const size_t k = t.find("d="); k != std::string::npos) d = std::atof(t.c_str() + k + 2);
            if (!(d > 0)) continue;
            for (size_t i = 0; i < doc.features.size() && steps.size() < 6; ++i) {
                const CadFeature& f = doc.features[i];
                if (f.type == CadFeatureType::Hole && f.enabled && !f.hole_teardrop && std::abs(f.hole_diameter - d) <= std::max(0.06, 0.02 * d))   // the note's d comes from the tessellated bore (49.9 for a 50 mm hole)
                    steps.push_back(json{{"method", "set_feature_expr"}, {"params", {{"feature", int(i)}, {"field", "hole_teardrop"}, {"expr", "1"}}}});
            }
            if (steps.empty()) continue;
            label = "Make the hole a teardrop";
        } else if (kind == "orientation" && rot_id) {
            // Turn every body about the origin so the suggested model direction becomes +Z (the analysis is relative to the lowest point, so no drop-to-bed is needed).
            Vec3d up(0, 0, 1);
            for (const json& sg : suggestions)
                if (sg.value("kind", std::string()) == "orientation" && sg.contains("turn_up_to") && sg["turn_up_to"].is_array() && sg["turn_up_to"].size() >= 3)
                    up = Vec3d(jn(sg["turn_up_to"], 0), jn(sg["turn_up_to"], 1), jn(sg["turn_up_to"], 2));
            if (up.norm() < 1e-9) continue;
            up.normalize();
            if (up.z() > 0.9999) continue;
            Vec3d u = up.cross(Vec3d::UnitZ());
            u = u.norm() < 1e-9 ? Vec3d::UnitX() : Vec3d(u.normalized());   // straight down: any horizontal axis turns it over
            const double ang = std::acos(std::max(-1.0, std::min(1.0, up.dot(Vec3d::UnitZ())))) * 180.0 / M_PI;
            label = "Rotate the part to the suggested orientation";
            for (size_t i = 0; i < doc.bodies.size(); ++i)
                steps.push_back(json{{"method", "transform"}, {"params", {{"body", int(i)},
                    {"axis_x", u.x()}, {"axis_y", u.y()}, {"axis_z", u.z()}, {"angle", ang},
                    {"pivot_x", 0.0}, {"pivot_y", 0.0}, {"pivot_z", 0.0}}}});
        } else if (kind == "exceeds_bed" && rot_id && body >= 0 && body < int(doc.bodies.size()) && !doc.bodies[size_t(body)].shape.IsNull()
                   && n.contains("size") && n.contains("bed")) {
            // R13 step 2: ONE planar cut across the axis that overruns the bed, placed where the cross-section is smallest (the
            // glue/dowel face) among the positions that leave both halves inside the bed. Sampled by the volume of a thin slab.
            Bnd_Box bb; BRepBndLib::Add(doc.bodies[size_t(body)].shape, bb);
            double lo[3], hi[3]; bb.Get(lo[0], lo[1], lo[2], hi[0], hi[1], hi[2]);
            int axis = 0; double worst = 0;
            for (int a = 0; a < 3; ++a) { const double r = jn(n["size"], a) / std::max(1e-9, jn(n["bed"], a)); if (r > worst) { worst = r; axis = a; } }
            const double L = jn(n["size"], axis), B = jn(n["bed"], axis);
            if (L > B && L - B <= B) {   // one cut can do it
                const double s_lo = L - B, s_hi = B;
                double best_s = 0.5 * L, best_a = 1e300;
                const int samples = 9;
                for (int k = 0; k < samples; ++k) {
                    const double sp = s_lo + (s_hi - s_lo) * (samples == 1 ? 0.5 : double(k) / (samples - 1));
                    double c0[3] = {lo[0] - 1, lo[1] - 1, lo[2] - 1}, c1[3] = {hi[0] + 1, hi[1] + 1, hi[2] + 1};
                    c0[axis] = lo[axis] + sp - 0.2; c1[axis] = lo[axis] + sp + 0.2;
                    try {
                        BRepAlgoAPI_Common cm(doc.bodies[size_t(body)].shape, BRepPrimAPI_MakeBox(gp_Pnt(c0[0], c0[1], c0[2]), gp_Pnt(c1[0], c1[1], c1[2])).Shape());
                        if (!cm.IsDone()) continue;
                        GProp_GProps g; BRepGProp::VolumeProperties(cm.Shape(), g);
                        const double a = g.Mass() / 0.4;
                        if (a < best_a - 1e-6 || (std::abs(a - best_a) <= 1e-6 && std::abs(sp - 0.5 * L) < std::abs(best_s - 0.5 * L))) { best_a = a; best_s = sp; }
                    } catch (const Standard_Failure&) {}
                }
                if (best_a < 1e299) {
                    Vec3d org((lo[0] + hi[0]) * 0.5, (lo[1] + hi[1]) * 0.5, (lo[2] + hi[2]) * 0.5);
                    org[axis] = lo[axis] + best_s;
                    org -= doc.modeling_origin;   // plane_from adds it back
                    Vec3d nrm = Vec3d::Zero(); nrm[axis] = 1.0;
                    std::ostringstream os; os.imbue(std::locale::classic()); os.precision(3);
                    os << "Split across " << "XYZ"[axis] << " at " << best_s << " mm from the low end (" << (L - best_s) << " mm left): the smallest cross-section, " << best_a << " mm2, that keeps both halves in the bed";
                    label = os.str();
                    const json cut_step = json{{"method", "cut"}, {"params", {{"origin", {org.x(), org.y(), org.z()}}, {"normal", {nrm.x(), nrm.y(), nrm.z()}}, {"keep", "both"}, {"body", body}}}};
                    bool cut_pushed = false;
                    n["split"] = json{{"axis", std::string(1, "XYZ"[axis])}, {"offset_from_low_mm", best_s}, {"cross_section_mm2", best_a}};
                    // R13 step 3: alignment dowels. Sockets d + 2 x clear_xy wide (the R3 horizontal clearance, variable print_clear_xy, default 0.2),
                    // 2 x d deep in each half, and one rod per socket, d wide and shorter by 2 x clear_z so it never bottoms out. Only when the
                    // cut face is at least 8 mm each way. The `hole` verb with an explicit origin is centred on the plane, so its depth is
                    // twice the socket depth: each half only has material on its own side.
                    const int a1 = (axis + 1) % 3, a2 = (axis + 2) % 3;
                    const double e1 = hi[a1] - lo[a1], e2 = hi[a2] - lo[a2], emin = std::min(e1, e2);
                    if (emin >= 8.0) {
                        const double cxy = doc.variable_value("print_clear_xy", 0.2), cz = doc.variable_value("print_clear_z", 0.25);
                        const double d = std::max(3.0, std::min(8.0, std::floor(0.25 * emin * 2.0) / 2.0));
                        const double Ld = std::max(2.0 * d, 6.0);
                        const int a_long = e1 >= e2 ? a1 : a2;
                        const double e_long = std::max(e1, e2);
                        std::vector<double> offs;   // offsets from the cut-face centre along the longer in-plane axis
                        if (e_long >= 4.0 * d) offs = {-0.25 * e_long, 0.25 * e_long}; else offs = {0.0};
                        // The sockets are drilled BEFORE the cut, straddling the plane in the one body, so no body index of the second half is needed
                        // (a hole aimed at body 1 inside the same call missed it). A `hole` with an explicit origin/normal drills only toward its
                        // normal side (measured), so each socket is two holes, one per side, each Ld deep.
                        for (double o : offs) {
                            Vec3d off = Vec3d::Zero(); off[a_long] = o;
                            for (double sgn : {1.0, -1.0}) {
                                const Vec3d nv = nrm * sgn, hv = std::abs(nv.x()) < 0.9 ? Vec3d(1, 0, 0) : Vec3d(0, 1, 0);   // the frame plane_from builds
                                const Vec3d xa = (hv - nv * hv.dot(nv)).normalized(), ya = nv.cross(xa);
                                steps.push_back(json{{"method", "hole"}, {"params", {{"diameter", d + 2.0 * cxy}, {"depth", Ld}, {"origin", {org.x(), org.y(), org.z()}},
                                                     {"normal", {nv.x(), nv.y(), nv.z()}}, {"x", off.dot(xa)}, {"y", off.dot(ya)}, {"body", body}}}});
                            }
                        }
                        steps.push_back(cut_step); cut_pushed = true;
                        // one upright rod per socket (it prints standing), parked beside the part
                        for (size_t k = 0; k < offs.size(); ++k) {
                            const Vec3d at = Vec3d(hi[0] + 10.0 + (d + 4.0) * double(k), lo[1], lo[2]) - doc.modeling_origin;
                            steps.push_back(json{{"method", "primitive"}, {"params", {{"shape", "cylinder"}, {"at", {at.x(), at.y(), at.z()}}, {"radius", 0.5 * d},
                                                 {"height", 2.0 * Ld - 2.0 * cz}, {"boolean", "new"}}}});
                        }
                        n["dowels"] = json{{"count", int(offs.size())}, {"diameter_mm", d}, {"socket_diameter_mm", d + 2.0 * cxy}, {"socket_depth_mm", Ld}, {"rod_length_mm", 2.0 * Ld - 2.0 * cz}};
                        label += "; " + std::to_string(offs.size()) + " dowel(s) d" + [&]{ std::ostringstream o; o.imbue(std::locale::classic()); o << d; return o.str(); }() + " with matching sockets";
                    }
                    if (!cut_pushed) steps.push_back(cut_step);
                }
            }
        } else if (kind == "text_indent") {
            // Raised text (an Add extrude of a text sketch) becomes a cut of the same depth into the face: mode -> Cut, direction flipped.
            for (size_t i = 0; i < doc.features.size() && steps.size() < 12; ++i) {
                const CadFeature& f = doc.features[i];
                if (f.type != CadFeatureType::Extrude || !f.enabled || f.mode != BooleanMode::Add) continue;
                if (f.sketch_ref < 0 || f.sketch_ref >= int(doc.features.size()) || !doc.features[size_t(f.sketch_ref)].is_text()) continue;
                // Face-aware depth: a vertical wall takes 0.4-0.8 mm (a cut deeper than that weakens the wall); a text on the bed
                // plane is a first-layers engraving, 2 layers deep. Other faces keep their depth.
                const SketchPlane& pl = doc.features[size_t(f.sketch_ref)].plane;
                double depth = f.distance;
                if (std::abs(pl.normal.z()) < 0.3)                      depth = std::max(0.4, std::min(0.8, f.distance));
                else if (std::abs(pl.normal.z()) > 0.95 && pl.origin.z() < 0.01) depth = 2.0 * doc.variable_value("print_layer_h", 0.2);
                if (std::abs(depth - f.distance) > 1e-6)
                    steps.push_back(json{{"method", "set_feature_expr"}, {"params", {{"feature", int(i)}, {"field", "distance"}, {"expr", [&]{ std::ostringstream o; o.imbue(std::locale::classic()); o << depth; return o.str(); }()}}}});
                // flip first: a Cut that still points outward removes nothing and the recompute refuses it
                steps.push_back(json{{"method", "set_feature_expr"}, {"params", {{"feature", int(i)}, {"field", "extrude_flip"}, {"expr", f.flip ? "0" : "1"}}}});
                steps.push_back(json{{"method", "set_feature_expr"}, {"params", {{"feature", int(i)}, {"field", "extrude_mode"}, {"expr", "2"}}}});
            }
            if (steps.empty()) continue;   // the text is already cut (or has no extrude)
            // The other way: leave wall text raised, 0.4-0.8 mm proud, undersides sloped 45 deg.
            for (size_t i = 0; i < doc.features.size() && alt_steps.size() < 12; ++i) {
                const CadFeature& f = doc.features[i];
                if (f.type != CadFeatureType::Extrude || !f.enabled || f.mode != BooleanMode::Add) continue;
                if (f.sketch_ref < 0 || f.sketch_ref >= int(doc.features.size()) || !doc.features[size_t(f.sketch_ref)].is_text()) continue;
                if (std::abs(doc.features[size_t(f.sketch_ref)].plane.normal.z()) >= 0.3) continue;
                std::ostringstream o; o.imbue(std::locale::classic()); o << std::max(0.4, std::min(0.8, f.distance));
                alt_steps.push_back(json{{"method", "set_feature_expr"}, {"params", {{"feature", int(i)}, {"field", "distance"}, {"expr", o.str()}}}});
                alt_steps.push_back(json{{"method", "set_feature_expr"}, {"params", {{"feature", int(i)}, {"field", "taper_deg"}, {"expr", "45"}}}});
            }
            if (!alt_steps.empty()) { alt_label = "Keep the text raised: 0.4-0.8 mm proud, undersides sloped 45 deg"; alt_short = "Raised"; short_label = "Cut"; }
            label = "Cut the text into the face instead of raising it (cut_depth set by the face: 0.4-0.8 mm on walls, 2 layers on the bed)";
        } else if (kind == "curve_axis" && rot_id) {
            // Rotate every body about the origin so the curve's (sign-flipped, up-pointing) axis maps to +Z.
            // A verb to drop the result back onto the bed does not exist; the transform is reported as-is.
            if (!n.contains("axis") || !n["axis"].is_array() || n["axis"].size() < 3) continue;
            Vec3d ax(jn(n["axis"], 0), jn(n["axis"], 1), jn(n["axis"], 2));
            const double L = ax.norm();
            if (L < 1e-9) continue;
            ax /= L;
            if (ax.z() < 0) ax = -ax;   // eigenvector sign is arbitrary; aim for +Z
            if (std::abs(ax.z()) > 0.9999) continue;   // already near-vertical
            const Vec3d u = ax.cross(Vec3d::UnitZ()).normalized();
            const double ang = std::acos(std::max(-1.0, std::min(1.0, ax.dot(Vec3d::UnitZ())))) * 180.0 / M_PI;
            label = "Stand the curve upright (rotate the part)";
            for (size_t i = 0; i < doc.bodies.size(); ++i)
                steps.push_back(json{{"method", "transform"}, {"params", {{"body", int(i)},
                    {"axis_x", u.x()}, {"axis_y", u.y()}, {"axis_z", u.z()}, {"angle", ang},
                    {"pivot_x", 0.0}, {"pivot_y", 0.0}, {"pivot_z", 0.0}}}});
        } else if (kind == "use_parameters") {
            // Advice: create depth_<n> variables for the (up to 6) extrudes with a literal distance and bind them.
            label = "Create variables for the extrude depths";
            int made = 0;
            for (size_t i = 0; i < doc.features.size() && made < 6; ++i) {
                const CadFeature& f = doc.features[i];
                if (f.type != CadFeatureType::Extrude || !f.enabled || !(f.distance > 0)) continue;
                if (f.expr.count("distance")) continue;   // already bound
                const std::string vname = "depth_" + std::to_string(made + 1);
                std::ostringstream os; os.imbue(std::locale::classic()); os.precision(9); os << f.distance;
                steps.push_back(json{{"method", "set_variable"}, {"params", {{"name", vname}, {"expr", os.str()}}}});
                steps.push_back(json{{"method", "set_feature_expr"}, {"params", {{"feature", int(i)}, {"field", "distance"}, {"expr", vname}}}});
                ++made;
            }
            if (made == 0) continue;
        } else {
            continue;   // no automatic fix for this kind
        }
        n["fix"] = json{{"label", label}, {"steps", std::move(steps)}};
        if (!short_label.empty()) n["fix"]["short"] = short_label;
        if (!alt_steps.empty()) n["fix2"] = json{{"label", alt_label}, {"short", alt_short}, {"steps", std::move(alt_steps)}};
    }
}

json action_analyze_printability(DesignPanel* panel, const json& params)
{
    CadDocument& doc = panel->mcp_doc();
    const int b = params.contains("body") && params["body"].is_string() ? body_by_name(doc, params["body"].get<std::string>()) : params.value("body", 0);
    if (b < 0 || b >= int(doc.bodies.size()) || b >= int(doc.display_body_meshes.size())) throw std::runtime_error("no body " + std::to_string(b));
    const double ang = params.value("overhang_angle", 45.0);
    if (ang <= 0 || ang >= 90) throw std::runtime_error("overhang_angle is in (0, 90) degrees from vertical");
    TriangleMesh m = doc.display_body_meshes[b];
    Matrix3d rot = Matrix3d::Identity();   // the print orientation, to turn cylinder axes the same way as the mesh
    Vec3d rot_c = Vec3d::Zero();           // the centre it turned about
    if (params.contains("rotate")) {
        if (!params["rotate"].is_array() || params["rotate"].size() != 3) throw std::runtime_error("'rotate' is [rx, ry, rz] in degrees");
        const double k = M_PI / 180.0;
        const Vec3d c = m.bounding_box().center();
        rot_c = c;
        Transform3d t = Transform3d::Identity();
        t.translate(c);
        rot = (Eigen::AngleAxisd(jn(params["rotate"], 2) * k, Vec3d::UnitZ()) * Eigen::AngleAxisd(jn(params["rotate"], 1) * k, Vec3d::UnitY()) * Eigen::AngleAxisd(jn(params["rotate"], 0) * k, Vec3d::UnitX())).toRotationMatrix();
        t.rotate(rot);
        t.translate(-c);
        m.transform(t);
    }
    const BoundingBoxf3 bb = m.bounding_box();
    const double zmin = bb.min.z();
    const double cos_lim = std::cos((90.0 - ang) * M_PI / 180.0);   // a down-facing normal with -nz > cos_lim overhangs by more than `ang`
    double area = 0, bed = 0, over = 0;
    struct Level { std::array<double, 13> d; std::vector<int> tris; std::vector<std::array<float, 6>> xy; };   // d: area, x0, y0, x1, y1, z, biggest tri area, its centroid x y z, its normal x y z; xy: every tri's x0,y0,x1,y1,x2,y2 (uncapped, for the inscribed-circle span)
    std::map<long, Level> levels;
    size_t fi = 0;
    for (const stl_triangle_vertex_indices& f : m.its.indices) {
        const size_t fidx = fi++;
        const Vec3f& p0 = m.its.vertices[f(0)]; const Vec3f& p1 = m.its.vertices[f(1)]; const Vec3f& p2 = m.its.vertices[f(2)];
        const Vec3d n = (p1 - p0).cast<double>().cross((p2 - p0).cast<double>());
        const double nn = n.norm();
        const double a = 0.5 * nn;
        if (a < 1e-12) continue;
        area += a;
        const double nz = n.z() / nn;
        if (nz >= -1e-9) continue;
        const double zc = (p0.z() + p1.z() + p2.z()) / 3.0;
        if (zc - zmin < 0.05 && -nz > 0.99) { bed += a; continue; }   // flat on the bed: contact, not an overhang
        if (-nz <= cos_lim + 1e-3) continue;   // a face at exactly the limit (a 45 deg gusset, chamfer, sheared letter) prints
        over += a;
        auto& lev = levels[std::lround(zc * 10.0)];
        auto& L = lev.d; auto& btris = lev.tris;
        if (L[0] == 0) L = {0, 1e30, 1e30, -1e30, -1e30, zc, 0, 0, 0, 0, 0, 0, 0};
        L[0] += a;
        if (a > L[6]) { L[6] = a; L[7] = (p0.x() + p1.x() + p2.x()) / 3.0; L[8] = (p0.y() + p1.y() + p2.y()) / 3.0; L[9] = zc; L[10] = n.x() / nn; L[11] = n.y() / nn; L[12] = n.z() / nn; }
        if (btris.size() < 2000) btris.push_back(int(fidx));
        lev.xy.push_back({p0.x(), p0.y(), p1.x(), p1.y(), p2.x(), p2.y()});   // every tri, uncapped: feeds the inscribed-circle span
        for (const Vec3f* q : {&p0, &p1, &p2}) { L[1] = std::min<double>(L[1], q->x()); L[2] = std::min<double>(L[2], q->y()); L[3] = std::max<double>(L[3], q->x()); L[4] = std::max<double>(L[4], q->y()); }
    }
    std::vector<Level> top;
    for (auto& kv : levels) top.push_back(std::move(kv.second));
    std::sort(top.begin(), top.end(), [](const Level& x, const Level& y) { return x.d[0] > y.d[0]; });
    json lv = json::array();
    const double bridge_max = params.value("bridge_max", 20.0);   // sheet tip 12: printers bridge ~2 cm
    json warnings = json::array();
    json suggestions = json::array();   // sheet tips 12-14 and the bridging ones: what to add under a roof, with numbers; analysis only, nothing is built
    const double layer_h = params.value("layer_h", doc.variable_value("print_layer_h", 0.4));   // print profile (R1) when the call omits it
    bool layer_done = false;
    int small_marked = 0;
    auto num = [](double v) { std::ostringstream os; os.imbue(std::locale::classic()); os.precision(3); if (std::abs(v) >= 1000) os << std::llround(v); else os << v; return os.str(); };
    json notes = json::array();   // the issues that have a place on the part: the viewport pins each one there (model frame)
    auto to_model = [&](const Vec3d& p) { return Vec3d(rot_c + rot.transpose() * (p - rot_c)); };
    auto to_model_dir = [&](const Vec3d& d) { return rot.transpose() * d; };   // a direction: rotate only, no translation
    auto note = [&](const char* kind, const char* severity, const std::string& text, const Vec3d& at, const Vec3d& n_model, const std::vector<int>& tris) {
        json j = json{{"kind", kind}, {"severity", severity}, {"text", text}, {"at", {at.x(), at.y(), at.z()}}};
        if (!n_model.isZero()) j["normal"] = json::array({n_model.x(), n_model.y(), n_model.z()});
        if (!tris.empty()) j["tris"] = json(tris);
        notes.push_back(std::move(j));
    };
    for (size_t i = 0; i < top.size() && i < 6; ++i) {
        // ponytail: span = the inscribed-circle diameter of the roof (a strip bridges its width whatever its
        // length; an L or a ring bridge their narrowest corridor). Fall back to the bbox short side if empty.
        const double span = top[i].xy.empty()
            ? std::min(top[i].d[3] - top[i].d[1], top[i].d[4] - top[i].d[2])
            : inscribed_span(top[i].xy, top[i].d[1], top[i].d[2], top[i].d[3], top[i].d[4]);
        lv.push_back(json{{"z", top[i].d[5] - zmin}, {"area_mm2", top[i].d[0]}, {"min", {top[i].d[1], top[i].d[2]}}, {"max", {top[i].d[3], top[i].d[4]}},
                          {"span_mm", span}, {"too_long_to_bridge", span > bridge_max}});
        const Vec3d lvl_n = to_model_dir(Vec3d(top[i].d[10], top[i].d[11], top[i].d[12]));   // the level's biggest triangle normal, model frame
        if (span > bridge_max) {
            warnings.push_back("flat roof at z=" + num(top[i].d[5] - zmin) + " spans " + num(span) + " mm, over " + num(bridge_max) + ": stagger triangles under it or add sacrificial ribs");
            note("long_bridge", "warning", "Flat roof spans " + num(span) + " mm (over " + num(bridge_max) + "): add ribs or staggered triangles under it",
                 to_model(Vec3d(top[i].d[7], top[i].d[8], top[i].d[9])), lvl_n, top[i].tris);
            // Carry the roof geometry to the post-pass fix (model frame; valid because fixes are unrotated-only).
            const int nbr = int(std::ceil(span / bridge_max)) - 1;
            const double pitchr = span / (nbr + 1);
            notes.back()["roof"] = json{{"z", top[i].d[5] - zmin}, {"min", {top[i].d[1], top[i].d[2]}}, {"max", {top[i].d[3], top[i].d[4]}}};
            notes.back()["ribs"] = json{{"count", nbr}, {"pitch_mm", pitchr}};
        }
        // ponytail: thresholds are the sheet's rule of thumb (a printer bridges ~2 cm easily); 5 mm below which nothing is worth adding.
        const json at = json{{"level", int(i)}, {"z", top[i].d[5] - zmin}, {"min", {top[i].d[1], top[i].d[2]}}, {"max", {top[i].d[3], top[i].d[4]}}, {"span_mm", span}};
        auto add = [&](const char* kind, json extra) { json j = at; j["kind"] = kind; for (auto it = extra.begin(); it != extra.end(); ++it) j[it.key()] = it.value(); suggestions.push_back(j); };
        if (span > 5.0 && span <= bridge_max && !layer_done) {
            layer_done = true;   // levels are sorted by area: the biggest roof gets the suggestion, a curve's slices do not each get one
            note("sacrificial_layer", "suggestion", "A " + num(span) + " mm roof: a one-layer sacrificial membrane under it bridges cleanly",
                 to_model(Vec3d(top[i].d[7], top[i].d[8], top[i].d[9])), lvl_n, top[i].tris);
            add("sacrificial_layer", json{{"layer_h", layer_h}, {"why", "thin one-layer membrane under the roof, cut away after printing"}});
            notes.back()["roof"] = json{{"z", top[i].d[5] - zmin}, {"min", {top[i].d[1], top[i].d[2]}}, {"max", {top[i].d[3], top[i].d[4]}}};
            notes.back()["layer_h"] = layer_h;
        }
        // Small flat roofs (span <= 5 mm) bridge with no help; mark them so the user sees where overhangs are, capped at 3 pins.
        else if (span > 0.5 && span <= 5.0 && small_marked < 3) {
            ++small_marked;
            note("small_overhang", "suggestion", "A " + num(span) + " mm overhang: it bridges without support",
                 to_model(Vec3d(top[i].d[7], top[i].d[8], top[i].d[9])), lvl_n, top[i].tris);
        }
        if (span > bridge_max) {
            const int n = int(std::ceil(span / bridge_max)) - 1;   // ribs so that every gap is within bridge_max
            const double pitch = span / (n + 1);
            add("sacrificial_ribs", json{{"count", n}, {"pitch_mm", pitch}, {"angle_deg", 0}, {"why", "perpendicular ribs under the roof; each gap bridges"}});
            add("diagonal_ribs", json{{"count", n}, {"pitch_mm", pitch}, {"angle_deg", 45}, {"why", "diagonal ribs bridge between them; good inside a model"}});
            add("staggered_triangles", json{{"rows", n + 1}, {"base_mm", pitch}, {"why", "triangles staggered under a large roof so each bridge stays short"}});
            add("stepped_bridge_lip", json{{"step_mm", layer_h}, {"steps", 2}, {"why", "thin stepped ledge at both ends of the span; the first bridge layers have something to land on"}});
        }
    }
    // Horizontal holes (sheet tip 3): a bore whose axis lies near the bed plane prints with a sagging roof unless teardrop-shaped.
    // A bore is split into several cylinder faces (seams, a teardrop's cut-away): group the faces that share one axis line and radius,
    // and compare their summed area to the full cylinder. About 3/4 left = a teardrop is already cut in, so no suggestion.
    struct Bore { Vec3d base, ax; double r, lo, hi, area; };   // lo/hi: the bore's extent along its axis (faces may be split lengthwise)
    std::vector<Bore> bores;
    for (const TopoDS_Face& f : GeometryEngine::faces_of(doc.bodies[b].shape)) {
        const GeometryEngine::CylinderFace cyl = GeometryEngine::cylinder_of_face(f);
        if (!cyl.ok || !cyl.internal) continue;
        const Vec3d ax = (rot * cyl.axis).normalized();
        if (std::abs(ax.z()) > 0.5) continue;   // closer to vertical than horizontal: prints round
        GProp_GProps sp; BRepGProp::SurfaceProperties(f, sp);
        bool merged = false;
        for (Bore& o : bores) {
            const Vec3d d = cyl.base - o.base;
            if (std::abs(o.ax.dot(ax)) > 0.999 && std::abs(o.r - cyl.radius) < 1e-6 && (d - o.ax * d.dot(o.ax)).norm() < 1e-4) { o.area += sp.Mass(); o.lo = std::min(o.lo, std::min(d.dot(o.ax), (d + ax * cyl.height).dot(o.ax))); o.hi = std::max(o.hi, std::max(d.dot(o.ax), (d + ax * cyl.height).dot(o.ax))); merged = true; break; }
        }
        if (!merged) bores.push_back({cyl.base, ax, cyl.radius, 0.0, cyl.height, sp.Mass()});
    }
    json holes = json::array();
    double bore_r_max = 0;
    for (const Bore& o : bores) bore_r_max = std::max(bore_r_max, o.r);
    for (const Bore& o : bores) {
        const double full = 2 * M_PI * o.r * (o.hi - o.lo);
        const bool teardrop_done = full > 0 && o.area < 0.9 * full;   // ponytail: assumes equal-length faces; a stepped bore may misread
        holes.push_back(json{{"diameter_mm", 2 * o.r}, {"teardrop_suggested", !teardrop_done}, {"has_teardrop", teardrop_done}, {"bore_fraction", full > 0 ? o.area / full : 0.0}});
        if (!teardrop_done) {
            warnings.push_back("horizontal hole d=" + num(2 * o.r) + " mm: use a teardrop profile");
            // the pin sits on the roof of the bore, halfway along it (model frame: the axis turned back, "up" is the print's +Z turned back)
            note("horizontal_hole", "warning", "Horizontal hole d=" + num(2 * o.r) + " mm: use a teardrop profile",
                 Vec3d(o.base + (rot.transpose() * o.ax) * (0.5 * (o.lo + o.hi)) + (rot.transpose() * Vec3d::UnitZ()) * o.r),
                 -(rot.transpose() * Vec3d::UnitZ()), {});   // the roof faces down into the bore; no tris on a bore
        }
    }

    // Sacrificial geometry is marked in (kept in the part): list the features that added it, so a caller knows what to cut away after printing.
    json sacrificial = json::array();
    for (size_t i = 0; i < doc.features.size(); ++i)
        if (doc.features[i].type == CadFeatureType::Hole && doc.features[i].hole_bridge_layer_h > 1e-6)
            sacrificial.push_back(json{{"feature", int(i)}, {"kind", "hole bridge layers"}, {"layer_h", doc.features[i].hole_bridge_layer_h}, {"layers", 2}});
    const json extras = dfam_extras(m, doc, ang, params.value("line_width", doc.variable_value("print_line_w", doc.variable_value("print_nozzle", 0.0) > 0.0 ? 1.05 * doc.variable_value("print_nozzle", 0.0) : 0.4)), params.value("clearance", 0.3), params.value("clearance_xy", params.value("clearance", 0.2)), params.value("clearance_z", params.value("clearance", 0.25)), bore_r_max, suggestions, warnings, notes, rot, rot_c);
    // R6: a height that is not a whole number of layers prints short or with a thin last layer. Judged only when the document or the call sets a layer height.
    if (doc.variable_value("print_multiples", 0.0) > 0.5 && (doc.variables.count("print_layer_h") || params.contains("layer_h"))) {
        const double k = bb.size().z() / layer_h, r = std::round(k);
        if (r >= 2 && std::abs(k - r) > 0.05) {
            std::ostringstream os; os.imbue(std::locale::classic()); os.precision(4);
            os << "Height " << bb.size().z() << " mm is not a whole number of " << layer_h << " mm layers: " << r * layer_h << " mm prints as designed";
            notes.push_back(json{{"kind", "z_height_multiple"}, {"severity", "suggestion"}, {"text", os.str()}, {"at", nullptr},
                                 {"height_mm", bb.size().z()}, {"target_mm", r * layer_h}, {"layer_h", layer_h}});
        }
    }
    const bool rot_id = !params.contains("rotate")
        || (jn(params["rotate"], 0) == 0.0 && jn(params["rotate"], 1) == 0.0 && jn(params["rotate"], 2) == 0.0);
    // A long part at risk of warping can be held flat by a sealed tie rod: offer one where it fits.
    if (rot_id && std::any_of(notes.begin(), notes.end(), [](const json& n) { return n.value("kind", std::string()) == "warp_risk"; }) &&
        std::none_of(doc.features.begin(), doc.features.end(), [b](const CadFeature& f) {
            return f.type == CadFeatureType::TieRod && f.enabled && f.target_body == b; })) {
        double span = 0;
        const int face = CadDocument::tie_rod_auto_face(CadFeature(), doc.bodies[size_t(b)].shape, &span);
        if (face >= 0 && span >= 100.0 && span <= 350.0) {
            // A second direction (the other arm of an L): looked for in the part as the first rod leaves it, so the face
            // number is the one the second fix step will see.
            int    face2 = -1;
            double span2 = 0;
            try {
                const TopoDS_Shape& whole = doc.bodies[size_t(b)].shape;
                CadFeature          first;
                double              unused = 0;
                if (CadDocument::tie_rod_on_face(first, whole, b, face)) {
                    BRepAlgoAPI_Cut rest(whole, CadDocument::tie_rod_void(first, whole, unused));
                    if (rest.IsDone()) face2 = CadDocument::tie_rod_auto_face(CadFeature(), rest.Shape(), &span2);
                }
            } catch (const Standard_Failure&) {
            } catch (const std::exception&) {
            }
            const bool two = face2 >= 0 && span2 >= 100.0 && span2 <= 350.0;
            std::ostringstream os;
            os.imbue(std::locale::classic());
            if (two)
                os << "Long in two directions (" << std::lround(span) << " and " << std::lround(span2)
                   << " mm): a tie bar in each would hold it flat. Two steel bars with end plates drop in during a print pause";
            else
                os << "Long part (" << std::lround(span) << " mm): a tie bar would hold it flat. A steel bar with two end plates drops in during a print pause";
            json note{{"kind", "warp_tie_rod"}, {"severity", "warning"}, {"text", os.str()}, {"at", nullptr}, {"face", face}};
            if (two) note["face2"] = face2;
            notes.push_back(std::move(note));
        }
    }
    attach_print_fixes(notes, suggestions, doc, b, rot_id, params.value("clearance", 0.3), m.bounding_box().min.z());
    int solids = 0;
    for (TopExp_Explorer ex(doc.bodies[b].shape, TopAbs_SOLID); ex.More(); ex.Next()) ++solids;
    if (solids > 1) warnings.push_back("the body is " + std::to_string(solids) + " disconnected solids");
    // The analyze verb is a print check too: feed the viewport so the pins, red tint and side list
    // reflect this analysis (the harness inspects them right after analyze_printability).
    if (DesignCanvas* v = panel->mcp_viewport()) {
        std::vector<PrintNote> pnl;
        build_print_pins(notes, false, &pnl);
        v->set_print_notes(std::move(pnl), &doc.display_body_meshes[b], b);
    }
    return json{{"ok", true}, {"body", b}, {"height_mm", bb.size().z()}, {"footprint_mm", {bb.size().x(), bb.size().y()}},
                {"bed_contact_mm2", bed}, {"overhang_mm2", over}, {"overhang_pct", area > 0 ? 100.0 * over / area : 0.0},
                {"overhang_angle", ang}, {"overhang_levels", lv}, {"horizontal_holes", holes}, {"solids", solids},
                {"sacrificial", sacrificial}, {"suggestions", suggestions}, {"warnings", warnings}, {"extras", extras}, {"notes", notes}};
}

// {name, values:[expr...], expect?:{bodies, volume_min, volume_max, size_max:[x,y,z], size_min:[x,y,z], no_interference}}
// A parametric regression run: for each value the variable is set, the model rebuilt, and volume, bounding size and overlapping
// pairs recorded; `expect` turns that into pass/fail per value. The design is put back as it was, whatever happens.
json action_sweep_variable(DesignPanel* panel, const json& params)
{
    CadDocument& doc = panel->mcp_doc();
    const std::string name = params.value("name", std::string());
    if (!doc.variables.count(name)) throw std::runtime_error("no variable '" + name + "'");
    if (!params.contains("values") || !params["values"].is_array() || params["values"].empty() || params["values"].size() > 100)
        throw std::runtime_error("'values' is 1-100 expressions or numbers");
    const json expect = params.value("expect", json::object());
    const std::string saved = doc.variables[name];
    doc.checkpoint();
    json rows = json::array();
    int failed = 0;
    for (const json& v : params["values"]) {
        std::string expr;
        if (v.is_string()) expr = v.get<std::string>();
        else { std::ostringstream os; os.imbue(std::locale::classic()); os << v.get<double>(); expr = os.str(); }   // not to_string: it writes "10,000000" under it_IT
        doc.variables[name] = expr;
        json row{{"value", v}};
        bool ok = false;
        try { ok = doc.recompute(); } catch (const std::exception& e) { doc.error = e.what(); }
        row["rebuilt"] = ok;
        std::vector<std::string> why;
        if (!ok) { row["error"] = doc.error; why.push_back("rebuild failed: " + doc.error); }
        else {
            double vol = 0;
            for (int i = 0; i < int(doc.bodies.size()); ++i) vol += std::abs(doc.body_mass_properties(i).volume);
            BoundingBoxf3 bb;
            for (const TriangleMesh& m : doc.display_body_meshes) if (!m.empty()) bb.merge(m.bounding_box());
            const Vec3d sz = bb.defined ? bb.size() : Vec3d::Zero();
            const int pairs = int(doc.check_interference().size());
            row["bodies"] = int(doc.bodies.size()); row["volume"] = vol; row["size"] = {sz.x(), sz.y(), sz.z()}; row["interferences"] = pairs;
            if (expect.contains("bodies") && int(doc.bodies.size()) != expect["bodies"].get<int>()) why.push_back("bodies " + std::to_string(doc.bodies.size()) + " != " + std::to_string(expect["bodies"].get<int>()));
            if (expect.contains("volume_min") && vol < expect["volume_min"].get<double>()) why.push_back("volume below volume_min");
            if (expect.contains("volume_max") && vol > expect["volume_max"].get<double>()) why.push_back("volume above volume_max");
            for (int k = 0; k < 3; ++k) {
                if (expect.contains("size_max") && sz[k] > expect["size_max"][k].get<double>() + 1e-6) why.push_back("size above size_max on axis " + std::to_string(k));
                if (expect.contains("size_min") && sz[k] < expect["size_min"][k].get<double>() - 1e-6) why.push_back("size below size_min on axis " + std::to_string(k));
            }
            if (expect.value("no_interference", false) && pairs > 0) why.push_back(std::to_string(pairs) + " overlapping pairs");
        }
        row["pass"] = why.empty();
        if (!why.empty()) { ++failed; row["why"] = why; }
        rows.push_back(row);
    }
    doc.variables[name] = saved;   // put it back: the checkpoint's undo restores the features, this the variable
    doc.undo();
    doc.variables[name] = saved;
    bool back = false;
    try { back = doc.recompute(); } catch (const std::exception&) {}
    panel->mcp_after_change();
    return json{{"ok", back}, {"variable", name}, {"restored", saved}, {"failed", failed}, {"rows", rows}};
}

json action_set_variable(DesignPanel* panel, const json& params)
{
    // {variables: {name: expr, ...}}: any number of variables in one command and one rebuild (all or nothing).
    if (params.contains("variables")) {
        if (!params["variables"].is_object() || params["variables"].empty()) throw std::runtime_error("'variables' is an object {name: expression, ...}");
        CadDocument& doc = panel->mcp_doc();
        std::vector<std::pair<std::string, std::string>> todo;   // validated first: a refusal must leave the document untouched
        for (const auto& [k, v] : params["variables"].items()) {
            if (std::string why; !doc.can_set_variable(k, why)) throw std::runtime_error(why);
            if (v.is_string()) todo.emplace_back(k, v.get<std::string>());
            else if (v.is_number()) { std::ostringstream os; os.imbue(std::locale::classic()); os.precision(15); os << v.get<double>(); todo.emplace_back(k, os.str()); }
            else throw std::runtime_error("variable '" + k + "': the value is an expression string or a number");
        }
        doc.checkpoint();
        for (const auto& kv : todo) doc.variables[kv.first] = kv.second;
        bool ok = false;
        try { ok = doc.recompute(); } catch (const std::exception& e) { doc.error = e.what(); }
        if (!ok) { const std::string why = doc.error; doc.undo(); doc.error = why; }
        panel->mcp_after_change();
        return json{{"ok", ok}, {"set", int(params["variables"].size())}, {"error", doc.error}};
    }
    if (!params.contains("name")) throw std::runtime_error("set_variable needs 'name'");
    if (!params.contains("expr")) throw std::runtime_error("set_variable needs 'expr'");
    CadDocument& doc = panel->mcp_doc();
    std::string name = params["name"].get<std::string>();
    std::string expr = params["expr"].get<std::string>();
    if (std::string why; !doc.can_set_variable(name, why)) return json{{"ok", false}, {"name", name}, {"error", why}};
    { PhaseLog t("checkpoint"); doc.checkpoint(); }
    doc.variables[name] = expr;
    bool ok;
    { PhaseLog t("recompute"); ok = doc.recompute(); }
    // undo() recomputes, which succeeds and clears doc.error; carry the reason across so
    // the JSON reply below reports why the edit was rejected instead of an empty string.
    if (!ok) { const std::string why = doc.error; doc.undo(); doc.error = why; }
    panel->mcp_after_change();
    return json{{"ok", ok}, {"name", name}, {"error", doc.error}};
}

// The fields set_feature_expr takes: the bindable names, plus what a feature has bound now and its sketch dimensions.
json action_sketch_dimensions(DesignPanel* panel, const json& params);

json action_list_fields(DesignPanel* panel, const json& params)
{
    CadDocument& doc = panel->mcp_doc();
    json out = {{"ok", true}, {"fields", CadDocument::bindable_fields()}, {"sketch_dimension_fields", "dim:<index>, see sketch_dimensions"}, {"bound", json::object()}};
    if (params.contains("feature")) {
        const int fi = params["feature"].get<int>();
        if (fi < 0 || fi >= (int)doc.features.size()) return json{{"ok", false}, {"error", "feature index out of range"}};
        const CadFeature& f = doc.features[fi];
        for (const auto& kv : f.expr) out["bound"][kv.first] = kv.second;
        out["values"] = CadDocument::field_values(f);
        if (f.type == CadFeatureType::Sketch)
            out["dimensions"] = action_sketch_dimensions(panel, json{{"sketch", fi}})["dimensions"];
    }
    return out;
}

json action_set_feature_expr(DesignPanel* panel, const json& params)
{
    if (!params.contains("feature")) throw std::runtime_error("set_feature_expr needs 'feature' index");
    if (!params.contains("field"))   throw std::runtime_error("set_feature_expr needs 'field' name");
    if (!params.contains("expr"))    throw std::runtime_error("set_feature_expr needs 'expr' string");
    CadDocument& doc = panel->mcp_doc();
    int fi = params["feature"].get<int>();
    if (fi < 0 || fi >= (int)doc.features.size())
        return json{{"ok", false}, {"error", "feature index out of range"}};
    std::string field = params["field"].get<std::string>();
    std::string expr  = params["expr"].get<std::string>();
    if (field.rfind("dim:", 0) == 0 && field.size() > 4 && field.find_first_not_of("0123456789", 4) != std::string::npos) {
        // "dim:<name>": a dimension named with name_dimension
        const std::string nm = field.substr(4);
        int hit = -1;
        for (const auto& kv : doc.features[fi].dim_names) if (kv.second == nm) hit = kv.first;
        if (hit < 0) {
            std::string have;
            for (const auto& kv : doc.features[fi].dim_names) have += (have.empty() ? "" : ", ") + kv.second;
            return json{{"ok", false}, {"feature", fi}, {"field", field}, {"error", "no dimension named '" + nm + "' on feature " + std::to_string(fi) + (have.empty() ? " (name one with name_dimension)" : "; named: " + have)}};
        }
        field = "dim:" + std::to_string(hit);
    }
    // A name the evaluator does not know would break every later recompute, so it is refused before anything is touched.
    if (!CadDocument::is_bindable_field(field)) {
        std::string names;
        for (const std::string& n : CadDocument::bindable_fields()) names += (names.empty() ? "" : ", ") + n;
        return json{{"ok", false}, {"feature", fi}, {"field", field},
                    {"error", "'" + field + "' is not a field an expression can drive (see list_fields {feature}); bindable: " + names + ", dim:<n>"}};
    }
    doc.checkpoint();
    doc.features[fi].expr[field] = expr;
    bool ok = false;
    std::string thrown;
    try { ok = doc.recompute(); } catch (const std::exception& e) { thrown = e.what(); }
    if (!thrown.empty()) doc.error = thrown;
    // undo() recomputes, which succeeds and clears doc.error; carry the reason across so
    // the JSON reply below reports why the edit was rejected instead of an empty string.
    if (!ok) { const std::string why = doc.error; doc.undo(); doc.error = why; }
    panel->mcp_after_change();
    return json{{"ok", ok}, {"feature", fi}, {"field", field}, {"error", doc.error}};
}

// ---- sketch_constrain ------------------------------------------------------------------------------------------
// "3" (entity), "3.start" / "3.end" / "3.center" / "3.point" (an entity's point), "origin", "x_axis", "y_axis".
struct SketchRefTok { int e{-1}; SketchPointRole r{SketchPointRole::P0}; bool has_role{false}; };

SketchRefTok sketch_ref_tok(const json& j, size_t n_entities)
{
    SketchRefTok t;
    std::string s = j.is_number_integer() ? std::to_string(j.get<int>()) : j.is_string() ? j.get<std::string>() : std::string();
    if (s.empty()) throw std::runtime_error("a constraint reference must be an entity index or a string like \"3.end\"");
    if      (s == "origin") { t.e = kSketchRefOrigin; t.has_role = true; return t; }
    else if (s == "x_axis") { t.e = kSketchRefAxisX;  return t; }
    else if (s == "y_axis") { t.e = kSketchRefAxisY;  return t; }
    const size_t dot = s.find('.');
    const std::string idx = s.substr(0, dot);
    if (idx.empty() || idx.find_first_not_of("0123456789") != std::string::npos)
        throw std::runtime_error("bad constraint reference '" + s + "'");
    t.e = std::atoi(idx.c_str());
    if (t.e >= int(n_entities)) throw std::runtime_error("constraint reference '" + s + "': no such entity (sketch has " + std::to_string(n_entities) + ")");
    if (dot != std::string::npos) {
        const std::string r = s.substr(dot + 1);
        t.has_role = true;
        if      (r == "start" || r == "point") t.r = SketchPointRole::P0;
        else if (r == "end")                   t.r = SketchPointRole::P1;
        else if (r == "center")                t.r = SketchPointRole::Center;
        else throw std::runtime_error("bad point role '" + r + "' (start, end, center, point)");
    }
    return t;
}

// One {type, a, b, c, value[, orientation]} -> the solver's constraint record. Angles are degrees on the wire.
SketchEntityConstraintDef sketch_constraint_from(const json& j, const std::vector<SketchEntity>& ents)
{
    using CT = SketchConstraintType;
    const std::string ty = j.value("type", std::string());
    auto ref = [&](const char* k) {
        if (!j.contains(k)) throw std::runtime_error(ty + " needs '" + k + "'");
        return sketch_ref_tok(j.at(k), ents.size());
    };
    auto point = [&](const char* k) {   // a bare entity names its natural point
        SketchRefTok t = ref(k);
        if (!t.has_role) throw std::runtime_error(ty + ": '" + std::string(k) + "' must name a point (\"3.start\", \"3.end\", \"3.center\", \"origin\")");
        return t;
    };
    auto is_line  = [&](int i) { return i >= 0 && ents[i].type == SketchEntity::Type::Line; };
    auto is_round = [&](int i) { return i >= 0 && (ents[i].type == SketchEntity::Type::Circle || ents[i].type == SketchEntity::Type::Arc); };
    auto value = [&]() {
        if (!j.contains("value") || !j["value"].is_number()) throw std::runtime_error(ty + " needs a numeric 'value'");
        const double v = j["value"].get<double>();
        if (!std::isfinite(v)) throw std::runtime_error(ty + ": value must be finite");
        return v;
    };
    SketchEntityConstraintDef d;
    auto pts2 = [&](CT t) { auto a = point("a"), b = point("b"); d.type = t; d.ea = a.e; d.ra = a.r; d.eb = b.e; d.rb = b.r; };
    auto ents2 = [&](CT t) { d.type = t; d.ea = ref("a").e; d.eb = ref("b").e; };
    if (ty == "coincident" && j.contains("b") && !sketch_ref_tok(j.at("b"), ents.size()).has_role) {
        auto a = point("a"); auto b = ref("b");   // a point and a bare curve: the point lies on it
        d.type = is_line(b.e) ? CT::PointOnLine : CT::PointOnObject; d.ea = a.e; d.ra = a.r; d.eb = b.e;
    }
    else if (ty == "coincident")         pts2(CT::Coincident);
    else if (ty == "horizontal_points")  pts2(CT::Horizontal);
    else if (ty == "vertical_points")    pts2(CT::Vertical);
    else if (ty == "horizontal" || ty == "vertical") {   // one line: its two ends
        const SketchRefTok a = ref("a");
        if (!is_line(a.e)) throw std::runtime_error(ty + " needs a line (use " + ty + "_points for two points)");
        d.type = ty == "horizontal" ? CT::Horizontal : CT::Vertical;
        d.ea = d.eb = a.e; d.ra = SketchPointRole::P0; d.rb = SketchPointRole::P1;
    }
    else if (ty == "distance") {
        pts2(CT::Distance);
        const std::string o = j.value("orientation", std::string("aligned"));
        if      (o == "horizontal") d.type = CT::DistanceX;
        else if (o == "vertical")   d.type = CT::DistanceY;
        else if (o != "aligned")    throw std::runtime_error("orientation must be aligned, horizontal or vertical");
        d.value = value();
        if (d.type == CT::Distance && d.value < 0.0) throw std::runtime_error("an aligned distance must be >= 0 (horizontal/vertical distances are signed: b - a)");
    }
    else if (ty == "fix")     { auto a = point("a"); d.type = CT::Fix;   d.ea = a.e; d.ra = a.r; }
    else if (ty == "lock_x")  { auto a = point("a"); d.type = CT::LockX; d.ea = a.e; d.ra = a.r; d.value = value(); }
    else if (ty == "lock_y")  { auto a = point("a"); d.type = CT::LockY; d.ea = a.e; d.ra = a.r; d.value = value(); }
    else if (ty == "equal") {
        ents2(CT::EqualLength);
        if (is_round(d.ea) && is_round(d.eb)) d.type = CT::EqualRadius;
        else if (!is_line(d.ea) || !is_line(d.eb)) throw std::runtime_error("equal needs two lines or two circles/arcs");
    }
    else if (ty == "parallel")      ents2(CT::Parallel);
    else if (ty == "perpendicular") ents2(CT::Perpendicular);
    else if (ty == "collinear")     ents2(CT::Collinear);
    else if (ty == "tangent")       ents2(CT::Tangent);
    else if (ty == "concentric")    ents2(CT::Concentric);
    else if (ty == "midpoint")      { auto a = point("a"); auto b = ref("b"); d.type = CT::Midpoint; d.ea = a.e; d.ra = a.r; d.eb = b.e; }
    else if (ty == "symmetric")     { pts2(CT::Symmetric); d.ec = ref("c").e; }
    else if (ty == "symmetric_x")   pts2(CT::SymmetricAboutX);
    else if (ty == "symmetric_y")   pts2(CT::SymmetricAboutY);
    else if (ty == "point_on_line" || ty == "point_on_object") {
        auto a = point("a"); auto b = ref("b");
        d.type = ty == "point_on_line" ? CT::PointOnLine : CT::PointOnObject; d.ea = a.e; d.ra = a.r; d.eb = b.e;
        if (j.contains("value")) d.value = value();
    }
    else if (ty == "radius" || ty == "diameter") {
        d.ea = ref("a").e; d.type = ty == "radius" ? CT::Radius : CT::Diameter;
        if (!is_round(d.ea)) throw std::runtime_error(ty + " needs a circle or arc");
        d.value = value();
        if (d.value <= 0.0) throw std::runtime_error(ty + " must be positive");
    }
    else if (ty == "angle") {
        ents2(CT::Angle);
        if (!is_line(d.ea) || !is_line(d.eb)) throw std::runtime_error("angle needs two lines");
        d.value = value() * M_PI / 180.0;   // the model stores radians
    }
    else throw std::runtime_error("unknown constraint type '" + ty + "' (coincident, horizontal, vertical, horizontal_points, vertical_points, distance, fix, lock_x, lock_y, equal, parallel, perpendicular, collinear, tangent, concentric, midpoint, symmetric, symmetric_x, symmetric_y, point_on_line, point_on_object, radius, diameter, angle)");
    return d;
}

// Why the solver refuses `extra` on top of the sketch's constraints: the raw libslvs result and the conflicting
// constraints, so an agent can tell a redundant constraint from an unsolvable one.
std::string solver_why(const DesignSketchTool& t, const std::vector<SketchEntityConstraintDef>& extra)
{
    std::vector<SketchEntity> ents = t.entities();
    std::vector<SketchEntityConstraintDef> cons = t.constraints();
    const int base = int(cons.size());
    cons.insert(cons.end(), extra.begin(), extra.end());
    const SketchSolveResult r = sketch_solve(ents, cons);
    std::string s = "rejected by the solver (result " + std::to_string(r.result) + ": 1 inconsistent or redundant, 2 did not converge, 3 too many unknowns)";
    for (size_t i = 0; i < r.bad.size(); ++i)
        s += (i == 0 ? "; conflicting: " : ", ") + (r.bad[i] >= base ? "new#" + std::to_string(r.bad[i] - base) : "existing#" + std::to_string(r.bad[i]));
    return s;
}

// {constraints:[{type, a, b, c, value, orientation}], atomic:true}. atomic (default): all or nothing, solved as ONE
// system like the GUI's own batches. atomic:false: each is added and solved on its own, so one that conflicts is
// rejected alone (named in `rejected`) and the rest are kept. Unparseable entries are always reported.
json action_sketch_constrain(DesignPanel* panel, const json& params)
{
    DesignSketchTool& t = mcp_sketch(panel);
    if (!params.contains("constraints") || !params["constraints"].is_array())
        throw std::runtime_error("sketch_constrain needs 'constraints': [{type, a, b, value}, ...]");
    const bool atomic = params.value("atomic", true);
    json rejected = json::array();
    std::vector<SketchEntityConstraintDef> defs;
    std::vector<int> def_index;
    const json& list = params["constraints"];
    for (size_t i = 0; i < list.size(); ++i) {
        try { defs.push_back(sketch_constraint_from(list[i], t.entities())); def_index.push_back(int(i)); }
        catch (const std::exception& e) { rejected.push_back(json{{"index", int(i)}, {"error", e.what()}}); }
    }
    int added = 0;
    if (atomic) {
        if (!rejected.empty()) { /* a malformed entry: add nothing */ }
        else if ([&] { PhaseLog p("sketch_constrain.try_add"); return t.try_add_constraints(defs); }()) added = int(defs.size());
        else rejected.push_back(json{{"index", -1}, {"error", solver_why(t, defs) + " (atomic: none of the " + std::to_string(defs.size()) + " were added; atomic:false keeps the consistent ones)"}});
    } else {
        for (size_t k = 0; k < defs.size(); ++k) {
            if (t.try_add_constraints({defs[k]})) ++added;
            else rejected.push_back(json{{"index", def_index[k]}, {"error", solver_why(t, {defs[k]})}});
        }
    }
    panel->mcp_viewport()->request_repaint();
    int dof_now;
    { PhaseLog p("sketch_constrain.dof"); dof_now = t.dof(); }
    return json{{"ok", rejected.empty()}, {"added", added}, {"rejected", rejected}, {"dof", dof_now}, {"solved", t.solve_ok()},
                {"error", rejected.empty() ? std::string() : std::string("some constraints were rejected; see 'rejected'")}};
}

// ---- export ----------------------------------------------------------------------------------------------------
// Where an agent may write. ponytail: absolute path under $HOME or /tmp, no `..`, existing directory, canonicalised
// so a symlink cannot lead out; the --allow-path / per-launch scope of SolidCraft's MCP is a later slice.
// Roots an agent may read or write: $ORCA_CAD_MCP_ALLOW (colon separated), default $HOME and /tmp. The directory is
// canonicalised first, so `..` and symlinks cannot lead out.
bool path_in_scope(const std::string& dir)
{
    std::vector<std::string> roots;
    if (const char* a = std::getenv("ORCA_CAD_MCP_ALLOW"); a && *a) {
        std::string cur;
        for (const char* c = a;; ++c) {
            if (*c == ':' || *c == 0) { if (!cur.empty()) roots.push_back(cur); cur.clear(); if (!*c) break; }
            else cur.push_back(*c);
        }
    } else {
        roots.push_back("/tmp");
        if (const char* h = std::getenv("HOME")) roots.push_back(h);
    }
    for (const std::string& r0 : roots) {
        boost::system::error_code ec;
        const std::string r = boost::filesystem::canonical(r0, ec).string();
        if (!ec && !r.empty() && (dir == r || dir.rfind(r + "/", 0) == 0)) return true;
    }
    return false;
}

std::string checked_out_path(const json& params, const char* what)
{
    const std::string raw = params.value("path", std::string());
    if (raw.empty()) throw std::runtime_error(std::string(what) + " needs 'path'");
    namespace fs = boost::filesystem;
    const fs::path p(raw);
    if (!p.is_absolute()) throw std::runtime_error("path must be absolute");
    for (const auto& c : p) if (c == "..") throw std::runtime_error("path must not contain '..'");
    boost::system::error_code ec;
    const fs::path dir = fs::canonical(p.parent_path(), ec);
    if (ec) throw std::runtime_error("directory does not exist: " + p.parent_path().string());
    if (!path_in_scope(dir.string())) throw std::runtime_error("path is outside the allowed roots (default $HOME and /tmp; ORCA_CAD_MCP_ALLOW overrides)");
    return (dir / p.filename()).string();
}

// {path, format?, bodies?:[ids], rotate?:[rx,ry,rz deg], drop_to_bed?, plate?:{gap}}
// The format comes from the extension (.step/.stp, .iges/.igs, .stl, .obj); an explicit `format` that disagrees with it is
// refused, because a STEP in a file called .stl opens as nothing. `bodies` exports just those bodies (a STEP of all of them
// is one compound, which a viewer may show fused). `rotate` turns each body about its own centre, `drop_to_bed` then sets
// its lowest point on z=0, and `plate` lays the bodies out in a row along X on the bed, `gap` mm apart (default 5).
json action_export(DesignPanel* panel, const json& params)
{
    bool xf_note_welded = false;
    const std::string path = checked_out_path(params, "export");
    const std::string ext  = boost::algorithm::to_lower_copy(boost::filesystem::path(path).extension().string());
    std::string by_ext;
    if (ext == ".step" || ext == ".stp") by_ext = "step";
    else if (ext == ".iges" || ext == ".igs") by_ext = "iges";
    else if (ext == ".stl") by_ext = "stl";
    else if (ext == ".obj") by_ext = "obj";
    const std::string fmt = params.contains("format") ? params["format"].get<std::string>() : by_ext;
    if (fmt != "step" && fmt != "iges" && fmt != "stl" && fmt != "obj") throw std::runtime_error("format must be step, iges, stl or obj (the project itself is `save`); give it, or end the path in .step/.iges/.stl/.obj");
    if (!by_ext.empty() && by_ext != fmt) throw std::runtime_error("format '" + fmt + "' does not match the extension '" + ext + "'");
    CadDocument& doc = panel->mcp_doc();
    if (doc.bodies.empty()) throw std::runtime_error("nothing to export - the design has no bodies");

    std::vector<int> ids;
    if (params.contains("bodies")) {
        for (const json& v : params["bodies"]) {
            const int i = v.get<int>();
            if (i < 0 || i >= int(doc.bodies.size())) throw std::runtime_error("no body " + std::to_string(i));
            ids.push_back(i);
        }
        if (ids.empty()) throw std::runtime_error("'bodies' is empty");
    } else
        for (int i = 0; i < int(doc.bodies.size()); ++i) ids.push_back(i);

    // A copy that holds only the chosen bodies; the writers need nothing else of the document.
    CadDocument out;
    for (int i : ids) out.bodies.push_back(doc.bodies[i]);

    // What a slicer would meet in them: a body that is several disconnected solids, or a mesh with open edges.
    json warnings = json::array();
    for (size_t k = 0; k < out.bodies.size(); ++k) {
        int solids = 0;
        for (TopExp_Explorer ex(out.bodies[k].shape, TopAbs_SOLID); ex.More(); ex.Next()) ++solids;
        if (solids > 1) warnings.push_back("body " + std::to_string(ids[k]) + " is " + std::to_string(solids) + " disconnected solids");
        if (ids[k] < int(doc.display_body_meshes.size()) && (fmt == "stl" || fmt == "obj")) {
            const int open = doc.display_body_meshes[ids[k]].stats().open_edges;
            if (open > 0) warnings.push_back("body " + std::to_string(ids[k]) + "'s mesh has " + std::to_string(open) + " open edges (not watertight)");
        }
    }
    // weld:true fuses the chosen bodies that touch into one solid, so a print is one part, not two that merely meet.
    if (params.value("weld", false) && out.bodies.size() > 1) {
        TopoDS_Shape acc = out.bodies[0].shape;
        for (size_t k = 1; k < out.bodies.size(); ++k) {
            BRepAlgoAPI_Fuse fuse(acc, out.bodies[k].shape);
            fuse.Build();
            if (!fuse.IsDone()) throw std::runtime_error("could not weld body " + std::to_string(ids[k]));
            acc = fuse.Shape();
        }
        CadBody w = out.bodies[0];
        w.shape = acc;
        out.bodies.assign(1, w);
        xf_note_welded = true;
    }

    // Bodies as modelled, no Move-gizmo offsets, unless a print orientation or a plate layout was asked for.
    std::vector<Transform3d> xf(out.bodies.size(), Transform3d::Identity());
    const bool plate = params.contains("plate");
    if (params.contains("rotate") || params.value("drop_to_bed", false) || plate) {
        Vec3d rot = Vec3d::Zero();
        if (params.contains("rotate")) {
            if (!params["rotate"].is_array() || params["rotate"].size() != 3) throw std::runtime_error("'rotate' is [rx, ry, rz] in degrees");
            for (int k = 0; k < 3; ++k) rot[k] = params["rotate"][k].get<double>() * M_PI / 180.0;
        }
        const double gap = plate && params["plate"].is_object() ? params["plate"].value("gap", 5.0) : 5.0;
        double cursor = 0.;
        for (size_t i = 0; i < out.bodies.size(); ++i) {
            auto box = [&](const Transform3d& m) {
                gp_Trsf t;
                t.SetValues(m(0,0), m(0,1), m(0,2), m(0,3), m(1,0), m(1,1), m(1,2), m(1,3), m(2,0), m(2,1), m(2,2), m(2,3));
                Bnd_Box bb; BRepBndLib::Add(BRepBuilderAPI_Transform(out.bodies[i].shape, t, true).Shape(), bb);
                Vec3d lo, hi; bb.Get(lo.x(), lo.y(), lo.z(), hi.x(), hi.y(), hi.z());
                return std::pair<Vec3d, Vec3d>(lo, hi);
            };
            const auto [lo0, hi0] = box(Transform3d::Identity());
            const Vec3d c = 0.5 * (lo0 + hi0);
            Transform3d m = Transform3d::Identity();   // about the centre: -c, rotate, +c
            m.translate(c);
            m.rotate(Eigen::AngleAxisd(rot.z(), Vec3d::UnitZ()) * Eigen::AngleAxisd(rot.y(), Vec3d::UnitY()) * Eigen::AngleAxisd(rot.x(), Vec3d::UnitX()));
            m.translate(-c);
            const auto [lo, hi] = box(m);
            Vec3d shift = Vec3d::Zero();
            if (params.value("drop_to_bed", false) || plate) shift.z() = -lo.z();
            if (plate) { shift.x() = cursor - lo.x(); shift.y() = -lo.y(); cursor += (hi.x() - lo.x()) + gap; }
            xf[i] = Eigen::Translation3d(shift) * m;
        }
    }
    std::string err;
    const bool ok = fmt == "step" ? out.export_step(path, xf, err) : out.export_other(fmt, path, xf, err);
    return json{{"ok", ok}, {"format", fmt}, {"path", path}, {"bodies", int(out.bodies.size())}, {"body_ids", ids}, {"welded", xf_note_welded}, {"warnings", warnings}, {"error", err}};
}

// ---- sweep / loft / thread / cut -----------------------------------------------------------------------------
// A Sketch feature index in params[key], checked before any checkpoint.
int sketch_index_at(const json& v, const CadDocument& doc, const char* what)
{
    if (!v.is_number_integer()) throw std::runtime_error(std::string(what) + " must be a Sketch feature index (sketch_commit returns it as sketch_index)");
    const int s = v.get<int>();
    if (s < 0 || s >= int(doc.features.size()) || doc.features[s].type != CadFeatureType::Sketch)
        throw std::runtime_error(std::string(what) + " must be the index of a Sketch feature");
    return s;
}

// Run the just-added feature; on failure drop it (undo) and keep the reason.
json finish_feature(DesignPanel* panel, CadDocument& doc, json out)
{
    const bool ok = doc.recompute();
    if (!ok) { const std::string why = doc.error; doc.undo(); doc.error = why; }
    panel->mcp_after_change();
    out["ok"] = ok; out["bodies"] = int(doc.bodies.size()); out["error"] = doc.error;
    return out;
}

// {profile:<sketch idx>, path:<sketch idx>, boolean}
json action_sweep(DesignPanel* panel, const json& params)
{
    CadDocument& doc = panel->mcp_doc();
    if (!params.contains("profile") || !params.contains("path")) throw std::runtime_error("sweep needs 'profile' and 'path' (Sketch feature indices)");
    const int pr = sketch_index_at(params["profile"], doc, "'profile'");
    int pa = -1;   // the path is a sketch, a helix or a 3D curve
    if (params["path"].is_number_integer() && params["path"].get<int>() >= 0 && params["path"].get<int>() < int(doc.features.size())
        && (doc.features[size_t(params["path"].get<int>())].type == CadFeatureType::Helix || doc.features[size_t(params["path"].get<int>())].type == CadFeatureType::Sketch3D))
        pa = params["path"].get<int>();
    else
        pa = sketch_index_at(params["path"], doc, "'path'");
    doc.checkpoint();
    const int i = doc.add_sweep(pr, pa, bool_from(params.value("boolean", std::string("new"))), "Sweep");
    return finish_feature(panel, doc, json{{"sweep_index", i}});
}

// {profiles:[<sketch idx>,...] (>=2, in order), ruled, boolean}
json action_loft(DesignPanel* panel, const json& params)
{
    CadDocument& doc = panel->mcp_doc();
    if (!params.contains("profiles") || !params["profiles"].is_array() || params["profiles"].size() < 2)
        throw std::runtime_error("loft needs 'profiles': at least two Sketch feature indices, in order");
    std::vector<int> refs;
    for (const json& v : params["profiles"]) refs.push_back(sketch_index_at(v, doc, "each 'profiles' entry"));
    doc.checkpoint();
    const int i = doc.add_loft(refs, params.value("ruled", false), bool_from(params.value("boolean", std::string("new"))), "Loft");
    return finish_feature(panel, doc, json{{"loft_index", i}});
}

// {shape: box|cylinder|sphere|cone|torus, at:[x,y,z], boolean, body} -- SolidCraft/FreeCAD primitives in ONE call. Built from the
// same Sketch + Extrude/Revolve features the GUI makes, so the result stays editable and parametric (no new recipe type).
//   box      width (x), depth (y), height (z): footprint centred on `at`, grows up from at.z
//   cylinder radius|diameter, height:        base centred on `at`, grows up
//   cone     radius|diameter (base), radius2|diameter2 (top, default 0 = a point), height: base centred on `at`
//   sphere   radius|diameter:                centred on `at`
//   torus    radius|diameter (ring centre line), tube_radius|tube_diameter: centred on `at`, ring in XY
json action_primitive(DesignPanel* panel, const json& params)
{
    const std::string shape = params.value("shape", std::string());
    CadDocument& doc = panel->mcp_doc();
    auto pos = [&](const char* k, double dflt) {
        const double v = params.value(k, dflt);
        if (!(v > 0.0) || v > 1e6) throw std::runtime_error(std::string(k) + " must be > 0");
        return v;
    };
    auto rad = [&](const char* r, const char* d, double dflt) {   // radius, or diameter/2
        if (params.contains(r)) return pos(r, dflt);
        if (params.contains(d)) return 0.5 * pos(d, dflt * 2.0);
        return dflt;
    };
    const BooleanMode mode   = bool_from(params.value("boolean", std::string("new")));
    const int         target = target_body_arg(params, doc);
    json pj{{"origin", params.contains("at") ? params["at"] : json::array({0, 0, 0})}};

    if (shape != "box" && shape != "cylinder" && shape != "sphere" && shape != "cone" && shape != "torus")
        throw std::runtime_error("primitive needs shape: box | cylinder | sphere | cone | torus");

    // extruded shapes sketch on XY (grow along +Z); revolved ones on a vertical plane whose y axis is world Z, revolved about it
    const bool extruded = shape == "box" || shape == "cylinder";
    pj["normal"] = extruded ? json::array({0, 0, 1}) : json::array({0, -1, 0});
    const SketchPlane pl = plane_from(pj, doc);

    auto circle = [&](Vec2d c, double r) {
        SketchEntity e; e.type = SketchEntity::Type::Circle; e.center = c; e.p0 = c; e.radius = r; return e;
    };
    auto line = [&](Vec2d a, Vec2d b) { SketchEntity e; e.type = SketchEntity::Type::Line; e.p0 = a; e.p1 = b; return e; };

    // validate every size BEFORE the checkpoint, so a bad value leaves the document untouched
    double w = 0, d = 0, h = 0, r = 0, r2 = 0, tube = 0;
    if (shape == "box")      { w = pos("width", 20); d = pos("depth", 20); h = pos("height", 10); }
    if (shape == "cylinder") { r = rad("radius", "diameter", 5); h = pos("height", 10); }
    if (shape == "cone")     { r = rad("radius", "diameter", 5); h = pos("height", 10);
                               r2 = params.contains("radius2") || params.contains("diameter2") ? rad("radius2", "diameter2", 0) : 0.0; }
    if (shape == "sphere")   r = rad("radius", "diameter", 5);
    if (shape == "torus")  { r = rad("radius", "diameter", 10); tube = rad("tube_radius", "tube_diameter", 2);
                             if (tube >= r) throw std::runtime_error("torus tube radius must be smaller than the ring radius"); }

    doc.checkpoint();
    int s = -1, f = -1;
    if (shape == "box") {
        SketchProfile p; p.closed = true;
        p.points = {Vec2d(-w / 2, -d / 2), Vec2d(w / 2, -d / 2), Vec2d(w / 2, d / 2), Vec2d(-w / 2, d / 2)};
        s = doc.add_sketch_profile(p, pl, "Sketch");
        f = doc.add_extrude(s, h, false, mode, "Box");
    } else if (shape == "cylinder") {
        s = doc.add_sketch_entities({circle(Vec2d(0, 0), r)}, pl, "Sketch");
        f = doc.add_extrude(s, h, false, mode, "Cylinder");
    } else if (shape == "sphere") {
        SketchEntity arc; arc.type = SketchEntity::Type::Arc; arc.center = Vec2d(0, 0); arc.radius = r;
        arc.start_angle = 0; arc.end_angle = M_PI;
        arc.p0 = Vec2d(r, 0); arc.p1 = Vec2d(-r, 0);
        s = doc.add_sketch_entities({arc, line(Vec2d(-r, 0), Vec2d(r, 0))}, pl, "Sketch");
        f = doc.add_revolve(s, 360.0, 0, false, mode, "Sphere");   // about the diameter along the plane's x
    } else if (shape == "cone") {
        SketchProfile p; p.closed = true;
        p.points = r2 > 0 ? std::vector<Vec2d>{Vec2d(0, 0), Vec2d(r, 0), Vec2d(r2, h), Vec2d(0, h)}
                          : std::vector<Vec2d>{Vec2d(0, 0), Vec2d(r, 0), Vec2d(0, h)};
        s = doc.add_sketch_profile(p, pl, "Sketch");
        f = doc.add_revolve(s, 360.0, 1, false, mode, "Cone");     // about the plane's y = world Z
    } else {   // torus
        s = doc.add_sketch_entities({circle(Vec2d(r, 0), tube)}, pl, "Sketch");
        f = doc.add_revolve(s, 360.0, 1, false, mode, "Torus");
    }
    if (target >= 0) doc.features[size_t(f)].target_body = target;
    return finish_feature(panel, doc, json{{"shape", shape}, {"sketch_index", s}, {"feature_index", f}});
}

// {radius, pitch, height, wire_radius|wire_diameter, plane, left_handed, boolean} -- a spring/coil in one call: a helix, a round
// wire profile standing across its start and perpendicular to it, and a sweep of the one along the other.
json action_coil(DesignPanel* panel, const json& params)
{
    CadDocument& doc = panel->mcp_doc();
    // No defaults: a spring is the heaviest thing a single command builds (a helical sweep keeps 100-300 MB), so empty or junk parameters
    // are refused instead of quietly building a default coil (a loop of them took the app to 42 GB).
    for (const char* k : {"radius", "pitch", "height"})
        if (!params.contains(k) || !params[k].is_number()) throw std::runtime_error(std::string("coil needs '") + k + "' (mm); there is no default");
    if (!((params.contains("wire_radius") && params["wire_radius"].is_number()) || (params.contains("wire_diameter") && params["wire_diameter"].is_number())))
        throw std::runtime_error("coil needs 'wire_radius' or 'wire_diameter' (mm); there is no default");
    const double R = params.value("radius", 10.0), P = params.value("pitch", 5.0), H = params.value("height", 20.0);
    const double wr = params.contains("wire_radius") ? params.value("wire_radius", 1.0) : 0.5 * params.value("wire_diameter", 2.0);
    if (!(R > 0) || !(P > 0) || !(H > 0) || !(wr > 0)) throw std::runtime_error("radius, pitch, height and the wire size must be > 0");
    if (wr >= P * 0.5 && P < 2 * wr) throw std::runtime_error("the wire is thicker than the pitch: neighbouring turns would overlap");
    const bool lh = params.value("left_handed", false);
    const SketchPlane hp = plane_from(params, doc);
    doc.checkpoint();
    const int hx = doc.add_helix(hp, R, P, H, lh, 0.0, "Helix");
    // the helix starts at origin + R x and runs along (y * 2 pi R, +-) + normal * pitch
    const Vec3d y = hp.normal.cross(hp.x_axis);
    SketchPlane pl;
    pl.origin = hp.origin + hp.x_axis * R;
    pl.normal = (y * (lh ? -2.0 : 2.0) * M_PI * R + hp.normal * P).normalized();
    pl.x_axis = hp.x_axis;                 // radial, so perpendicular to the tangent
    pl.y_axis = pl.normal.cross(pl.x_axis);
    SketchEntity c; c.type = SketchEntity::Type::Circle; c.center = Vec2d(0, 0); c.p0 = c.center; c.radius = wr;
    const int sk = doc.add_sketch_entities({c}, pl, "Wire");
    const int sw = doc.add_sweep(sk, hx, bool_from(params.value("boolean", std::string("new"))), "Coil");
    return finish_feature(panel, doc, json{{"helix_index", hx}, {"sketch_index", sk}, {"sweep_index", sw}});
}

// {points:[[x,y,z],...] (world mm, like sketch3d), radius|diameter, smooth, boolean} -- a round pipe along a 3D polyline or spline.
json action_pipe(DesignPanel* panel, const json& params)
{
    CadDocument& doc = panel->mcp_doc();
    if (!params.contains("points") || !params["points"].is_array() || params["points"].size() < 2)
        throw std::runtime_error("pipe needs 'points': [[x,y,z], ...] with at least two points");
    std::vector<Vec3d> pts;
    for (const auto& p : params["points"]) {
        if (!p.is_array() || p.size() < 3) throw std::runtime_error("each point must be [x, y, z]");
        pts.emplace_back(jn(p, 0), jn(p, 1), jn(p, 2));
    }
    const double r = params.contains("radius") ? params.value("radius", 1.0) : 0.5 * params.value("diameter", 2.0);
    if (!(r > 0)) throw std::runtime_error("radius must be > 0");
    const Vec3d t = pts[1] - pts[0];
    if (t.norm() < 1e-9) throw std::runtime_error("the first two points coincide");
    doc.checkpoint();
    const int path = doc.add_sketch3d(pts, params.value("smooth", false), false, "Path");
    SketchPlane pl;
    pl.origin = pts[0];
    pl.normal = t.normalized();
    const Vec3d h = std::abs(pl.normal.x()) < 0.9 ? Vec3d(1, 0, 0) : Vec3d(0, 1, 0);
    pl.x_axis = (h - pl.normal * h.dot(pl.normal)).normalized();
    pl.y_axis = pl.normal.cross(pl.x_axis);
    SketchEntity c; c.type = SketchEntity::Type::Circle; c.center = Vec2d(0, 0); c.p0 = c.center; c.radius = r;
    const int sk = doc.add_sketch_entities({c}, pl, "Pipe section");
    const int sw = doc.add_sweep(sk, path, bool_from(params.value("boolean", std::string("new"))), "Pipe");
    return finish_feature(panel, doc, json{{"path_index", path}, {"sketch_index", sk}, {"sweep_index", sw}});
}

// {radius (major), pitch, height, depth, internal, x, y, plane}
json action_thread(DesignPanel* panel, const json& params)
{
    CadDocument& doc = panel->mcp_doc();
    if (doc.bodies.empty()) throw std::runtime_error("no body to thread");
    const double r = params.value("radius", 5.0), pitch = params.value("pitch", 2.0), h = params.value("height", 10.0), d = params.value("depth", 1.0);
    if (r <= 0 || pitch <= 0 || h <= 0 || d <= 0) throw std::runtime_error("radius, pitch, height and depth must be > 0");
    SketchPlane pl = thread_plane_from(params, doc);
    doc.checkpoint();
    const int i = doc.add_thread(r, pitch, h, d, params.value("internal", false), params.value("x", 0.0), params.value("y", 0.0), pl, "Thread");
    doc.features[i].thread_major_nominal = true;
    attach_to_face(doc.features[size_t(i)], params, doc);
    return finish_feature(panel, doc, json{{"thread_index", i}});
}

// {plane, offset, flip, keep: "upper"|"lower"|"both", body}: trim a body by a plane (Onshape split by plane).
json action_cut(DesignPanel* panel, const json& params)
{
    CadDocument& doc = panel->mcp_doc();
    if (doc.bodies.empty()) throw std::runtime_error("no body to cut");
    const std::string keep = params.value("keep", std::string("upper"));
    if (keep != "upper" && keep != "lower" && keep != "both") throw std::runtime_error("keep must be upper, lower or both");
    SketchPlane pl = plane_from(params, doc);
    const int bi = target_body_arg(params, doc);
    doc.checkpoint();
    const int i = doc.add_cut(pl, params.value("offset", 0.0), params.value("flip", false), keep != "lower", keep != "upper", bi, "Cut");
    return finish_feature(panel, doc, json{{"cut_index", i}});
}

// ---- save / open / screenshot ----------------------------------------------------------------------------------
// The recipe travels inside the project 3MF, so saving the project saves the design.
// The 3MF carries the feature history (so Orca CAD reopens it editable) AND the bodies as printable objects, so a slicer
// opens it too. The bodies reach the plate the way Commit sends them, once: a plate that already holds objects is left alone
// (mesh:false skips it, mesh:true commits even then).
json action_save(DesignPanel* panel, const json& params)
{
    const std::string path = checked_out_path(params, "save");
    if (boost::algorithm::to_lower_copy(boost::filesystem::path(path).extension().string()) != ".3mf") throw std::runtime_error("path must end in .3mf");
    Plater* pl = wxGetApp().plater();
    bool committed = false;
    const bool want_mesh = params.contains("mesh") && params["mesh"].is_boolean() ? params["mesh"].get<bool>() : pl->model().objects.empty();
    if (want_mesh && !panel->mcp_doc().bodies.empty()) {
        const size_t before = pl->model().objects.size();
        panel->mcp_commit_meshes();
        committed = pl->model().objects.size() > before;
    }
    const int rc = pl->export_3mf(path);
    return json{{"ok", rc == 0}, {"path", path}, {"mesh_committed", committed}, {"objects", int(pl->model().objects.size())},
                {"error", rc == 0 ? std::string() : "export_3mf returned " + std::to_string(rc)}};
}

// {body, name}: the name travels with the body across recomputes and into the saved project.
json action_rename_body(DesignPanel* panel, const json& params)
{
    CadDocument& doc = panel->mcp_doc();
    if (!params.contains("body") || !(params["body"].is_number_integer() || params["body"].is_string())) throw std::runtime_error("rename_body needs 'body' (index, id or name)");
    const int b = params["body"].is_string() ? body_by_name(doc, params["body"].get<std::string>()) : params["body"].get<int>();
    if (b < 0 || b >= int(doc.bodies.size())) throw std::runtime_error("no body " + std::to_string(b));
    const std::string name = params.value("name", std::string());
    if (name.empty() || name.size() > 80) throw std::runtime_error("'name' must be 1-80 characters");
    for (int i = 0; i < int(doc.bodies.size()); ++i)
        if (i != b && (doc.bodies[i].has_user_name ? doc.bodies[i].user_name : doc.bodies[i].name) == name)
            throw std::runtime_error("body " + std::to_string(i) + " is already called '" + name + "'");
    doc.checkpoint();
    doc.bodies[b].has_user_name = true;
    doc.bodies[b].user_name     = name;
    panel->mcp_after_change();
    return json{{"ok", true}, {"body", b}, {"name", name}};
}

// ---- viewport: what the GUI shows per body, the same state its eye / colour / section buttons set ----------------------
int body_arg(DesignPanel* panel, const json& params, const char* what)
{
    if (!params.contains("body") || !(params["body"].is_number_integer() || params["body"].is_string())) throw std::runtime_error(std::string(what) + " needs 'body' (an index, id or name from inspect_design)");
    const int b = params["body"].is_string() ? body_by_name(panel->mcp_doc(), params["body"].get<std::string>()) : params["body"].get<int>();
    if (b < 0 || b >= int(panel->mcp_doc().bodies.size())) throw std::runtime_error("no body " + std::to_string(b));
    return b;
}

json view_state(DesignPanel* panel)
{
    json vis = json::array();
    for (bool v : panel->mcp_visible_flags()) vis.push_back(v);
    return json{{"visible", vis}, {"section", json{{"on", panel->mcp_section_on()}, {"plane", "z"}, {"offset", panel->mcp_section_z()},
                                                   {"side", panel->mcp_section_upper() ? "upper" : "lower"}}}};
}

json action_set_body_visible(DesignPanel* panel, const json& params)
{
    const int b = body_arg(panel, params, "set_body_visible");
    panel->mcp_body_visible(b, params.value("visible", true));
    json r = view_state(panel); r["ok"] = true; return r;
}

// {body} hides every other body; no body (or show_all) shows them all again.
json action_isolate_body(DesignPanel* panel, const json& params)
{
    const int n = int(panel->mcp_doc().bodies.size());
    const bool all = params.value("show_all", false) || !params.contains("body");
    const int keep = all ? -1 : body_arg(panel, params, "isolate_body");
    for (int i = 0; i < n; ++i) panel->mcp_body_visible(i, all || i == keep);
    json r = view_state(panel); r["ok"] = true; return r;
}

ColorRGBA color_arg(const json& c)
{
    auto byte = [](double v) { return (unsigned char)std::lround(std::max(0., std::min(255., v))); };
    if (c.is_string()) {
        std::string h = c.get<std::string>();
        if (!h.empty() && h[0] == '#') h.erase(0, 1);
        if (h.size() != 6 || h.find_first_not_of("0123456789abcdefABCDEF") != std::string::npos) throw std::runtime_error("color is '#rrggbb' or [r,g,b] (0-255)");
        const unsigned long v = std::stoul(h, nullptr, 16);
        return ColorRGBA(byte((v >> 16) & 255), byte((v >> 8) & 255), byte(v & 255), (unsigned char)255);
    }
    if (c.is_array() && c.size() == 3) return ColorRGBA(byte(c[0].get<double>()), byte(c[1].get<double>()), byte(c[2].get<double>()), (unsigned char)255);
    throw std::runtime_error("color is '#rrggbb' or [r,g,b] (0-255)");
}

// {body, color?, opacity?}: opacity 0..1 (1 solid) goes on the colour's alpha, so it keeps the colour the body has now.
json action_set_body_color(DesignPanel* panel, const json& params)
{
    const int b = body_arg(panel, params, "set_body_color");
    if (!params.contains("color") && !params.contains("opacity")) throw std::runtime_error("set_body_color needs 'color' and/or 'opacity'");
    ColorRGBA c = panel->mcp_viewport()->body_color(b);
    if (params.contains("color")) c = color_arg(params["color"]);
    if (params.contains("opacity")) {
        const double o = params["opacity"].get<double>();
        if (o < 0. || o > 1.) throw std::runtime_error("opacity is 0..1");
        c.a(float(o));
    }
    panel->mcp_body_color(b, c);
    return json{{"ok", true}, {"body", b}, {"color", json::array({c.r_uchar(), c.g_uchar(), c.b_uchar()})}, {"opacity", c.a()}};
}

// {distance mm}: bodies spread out from the middle of the whole (display only); 0 puts them back.
json action_explode(DesignPanel* panel, const json& params)
{
    panel->mcp_explode(params.value("distance", 0.0));
    return json{{"ok", true}, {"distance", params.value("distance", 0.0)}};
}

// {on?, offset (mm along z), side lower|upper}: the section view the toolbar toggles. Only horizontal cuts are supported.
json action_section_set(DesignPanel* panel, const json& params)
{
    if (params.value("plane", std::string("z")) != "z") throw std::runtime_error("section_set cuts along z only (plane: \"z\")");
    const bool on = params.value("on", true);
    const std::string side = params.value("side", std::string("lower"));
    if (side != "lower" && side != "upper") throw std::runtime_error("side is lower or upper");
    panel->mcp_section(on, params.value("offset", panel->mcp_viewport()->model_mid_z()), side == "upper");
    json r = view_state(panel); r["ok"] = true; return r;
}

// Replaces the open project. Refused while it has unsaved changes unless discard:true, because the app would ask.
json action_open(DesignPanel*, const json& params)
{
    const std::string raw = params.value("path", std::string());
    if (raw.empty()) throw std::runtime_error("open needs 'path'");
    boost::system::error_code ec;
    const boost::filesystem::path p = boost::filesystem::canonical(raw, ec);
    if (ec || !boost::filesystem::is_regular_file(p)) throw std::runtime_error("no such file: " + raw);
    if (!path_in_scope(p.parent_path().string())) throw std::runtime_error("path is outside the allowed roots (default $HOME and /tmp; ORCA_CAD_MCP_ALLOW overrides)");
    if (boost::algorithm::to_lower_copy(p.extension().string()) != ".3mf") throw std::runtime_error("only .3mf projects can be opened");
    Plater* pl = wxGetApp().plater();
    const bool discard = params.value("discard", false);
    // The same predicate load_project asks before it opens its "save changes?" dialog, which would block the app.
    if (!pl->up_to_date(false, false) && !discard) throw std::runtime_error("the open project has unsaved changes: save first, or pass discard:true");
    wxGetApp().CallAfter([pl, p, discard]() {   // may rebuild the panel: not inline
        AppConfig* cfg = wxGetApp().app_config;
        const std::string prev = cfg->get("save_project_choise");
        if (discard) cfg->set("save_project_choise", "no");   // "remembered choice: don't save" for the duration of this one load
        pl->load_project(wxString::FromUTF8(p.string()));
        if (discard) cfg->set("save_project_choise", prev);
    });
    return json{{"ok", true}, {"path", p.string()}, {"dispatched", true}};
}

// PNG of the design viewport, read back from the screen. ponytail: X11 only (a Wayland compositor returns black);
// the window must be visible. Camera control: `view` (iso/top/front/...) and `fit`.
json action_screenshot(DesignPanel* panel, const json& params)
{
    DesignCanvas* v = panel->mcp_viewport();
    if (!v->IsShownOnScreen()) {   // the Design tab is not the front page: bring it up and let it lay out first
        wxGetApp().mainframe->select_tab(wxString(TAB_ID_DESIGN));
        if (wxEventLoopBase* loop = wxEventLoopBase::GetActive()) loop->YieldFor(wxEVT_CATEGORY_UI);
    }
    if (params.contains("view")) v->set_view(params["view"].get<std::string>());
    if (params.value("fit", false)) v->fit_view();
    const wxSize sz = v->GetClientSize();
    if (sz.x < 8 || sz.y < 8) throw std::runtime_error("the design viewport is not visible");
    // The frame comes from GL itself (the canvas's back buffer, just before it is presented), not from the X screen: reading
    // the screen returned a blank PNG whenever the window was covered or the display would not share its pixels.
    auto frame = std::make_shared<std::tuple<bool, std::vector<unsigned char>, int, int>>(false, std::vector<unsigned char>(), 0, 0);
    v->gl_canvas()->capture_next_frame([frame](std::vector<unsigned char>&& px, int w, int h) { *frame = {true, std::move(px), w, h}; });
    for (int i = 0; i < 40 && !std::get<0>(*frame); ++i) {   // paint, then let the event loop run until the frame arrives (<= ~2 s)
        v->render_now(); v->Refresh(); v->Update();
        if (wxEventLoopBase* loop = wxEventLoopBase::GetActive()) loop->YieldFor(wxEVT_CATEGORY_UI);
        if (!std::get<0>(*frame)) wxMilliSleep(50);
    }
    if (!std::get<0>(*frame)) { v->gl_canvas()->capture_next_frame(nullptr); throw std::runtime_error("the viewport did not render a frame (is the Design tab shown?)"); }
    const int fw = std::get<2>(*frame), fh = std::get<3>(*frame);
    if (fw <= 0 || fh <= 0) throw std::runtime_error("the viewport rendered an empty frame");
    wxImage img(fw, fh, false);
    unsigned char* rgb = (unsigned char*) malloc(size_t(fw) * size_t(fh) * 3);
    const std::vector<unsigned char>& px = std::get<1>(*frame);
    size_t lit = 0;
    for (size_t i = 0, n = size_t(fw) * size_t(fh); i < n; ++i) {
        rgb[3 * i] = px[4 * i]; rgb[3 * i + 1] = px[4 * i + 1]; rgb[3 * i + 2] = px[4 * i + 2];
        if (px[4 * i] || px[4 * i + 1] || px[4 * i + 2]) ++lit;
    }
    img.SetData(rgb);
    const std::string path = checked_out_path(params, "screenshot");
    const bool ok = img.SaveFile(wxString::FromUTF8(path), wxBITMAP_TYPE_PNG);
    json r{{"ok", ok}, {"path", path}, {"width", fw}, {"height", fh}, {"non_black_pct", 100.0 * double(lit) / double(size_t(fw) * size_t(fh))},
           {"error", ok ? std::string() : "could not write the PNG"}};
    if (params.value("inline", false)) {   // the picture itself, base64 PNG, scaled to max_width (default 800) so the reply stays small
        const int mw = std::max(64, std::min(2000, params.value("max_width", 800)));
        wxImage small = img;
        if (fw > mw) small = img.Scale(mw, std::max(1, fh * mw / fw), wxIMAGE_QUALITY_HIGH);
        wxMemoryOutputStream out;
        small.SaveFile(out, wxBITMAP_TYPE_PNG);
        std::vector<unsigned char> bytes(out.GetSize());
        out.CopyTo(bytes.data(), bytes.size());
        r["png_base64"] = wxBase64Encode(bytes.data(), bytes.size()).ToStdString();
        r["inline_width"] = small.GetWidth(); r["inline_height"] = small.GetHeight();
    }
    return r;
}

// ---- ui.* : synthetic input, through the same handlers a real mouse and keyboard reach --------------------------------
// ui.move/click/drag/key/text/worldToScreen/inspect. The events are built as wx events and processed by the live widgets
// on the MAIN thread, one step at a time with a pause between steps, so ImGui renders the frames it needs to see a press
// before its release. The pauses are why this runs on the client's thread, not inside one main-thread call.
// Everything the lambda uses is captured BY VALUE: after the 15 s timeout it may still be queued, and it is then dropped
// unrun (the same queued / running / abandoned state as dispatch_once) rather than reading the caller's freed locals.
template<class F> auto on_main(F f) -> decltype(f())
{
    using R = decltype(f());
    auto prom  = std::make_shared<std::promise<R>>();
    auto fut   = prom->get_future();
    auto state = std::make_shared<std::atomic<int>>(0);   // 0 queued, 1 running, 2 abandoned
    wxGetApp().CallAfter([prom, state, f]() mutable {
        int queued = 0;
        if (!state->compare_exchange_strong(queued, 1)) return;
        try { if constexpr (std::is_void_v<R>) { f(); prom->set_value(); } else prom->set_value(f()); }
        catch (...) { prom->set_exception(std::current_exception()); }
    });
    if (fut.wait_for(std::chrono::seconds(15)) != std::future_status::ready) {
        int queued = 0;
        if (state->compare_exchange_strong(queued, 2)) throw std::runtime_error("main-thread timeout: the command was NOT run");
        fut.wait();   // already running: wait for it
    }
    return fut.get();
}

struct UiState { int buttons{0}; };   // bit 0 left, 1 middle, 2 right: held, so a drag's motion events carry them
UiState g_ui;

void ui_mouse(DesignPanel* panel, int kind /*0 move,1 down,2 up,3 dclick*/, int button /*1 L,2 M,3 R*/, int x, int y, int mods, int clicks)
{
    wxWindow* w = panel->mcp_viewport()->input_window();
    if (!w) throw std::runtime_error("no viewport");
    const int bit = button == 1 ? 1 : button == 2 ? 2 : 4;
    if (kind == 1 || kind == 3) g_ui.buttons |= bit;
    if (kind == 2) g_ui.buttons &= ~bit;
    wxEventType t = wxEVT_MOTION;
    if (kind != 0) {
        const bool L = button == 1, M = button == 2;
        t = kind == 1 ? (L ? wxEVT_LEFT_DOWN : M ? wxEVT_MIDDLE_DOWN : wxEVT_RIGHT_DOWN)
          : kind == 2 ? (L ? wxEVT_LEFT_UP   : M ? wxEVT_MIDDLE_UP   : wxEVT_RIGHT_UP)
                      : (L ? wxEVT_LEFT_DCLICK : M ? wxEVT_MIDDLE_DCLICK : wxEVT_RIGHT_DCLICK);
    }
    wxMouseEvent e(t);
    e.SetEventObject(w); e.SetId(w->GetId()); e.SetPosition(wxPoint(x, y));
    e.m_leftDown = g_ui.buttons & 1; e.m_middleDown = g_ui.buttons & 2; e.m_rightDown = g_ui.buttons & 4;
    e.SetShiftDown(mods & 1); e.SetControlDown(mods & 2); e.SetAltDown(mods & 4);
    e.m_clickCount = clicks;
    panel->mcp_viewport()->tree_overlay().test_mods = mods;   // ImGui takes modifiers from key events, which a synthetic click has none of
    e.SetTimestamp(long(wxGetLocalTimeMillis().GetLo()));
    w->GetEventHandler()->ProcessEvent(e);
    panel->mcp_viewport()->request_repaint();   // a person moving the mouse repaints; ImGui samples the pointer once per frame
}

int ui_keycode(const std::string& k)
{
    static const std::map<std::string, int> names = {
        {"Escape", WXK_ESCAPE}, {"Esc", WXK_ESCAPE}, {"Enter", WXK_RETURN}, {"Return", WXK_RETURN}, {"Tab", WXK_TAB}, {"Backspace", WXK_BACK},
        {"Delete", WXK_DELETE}, {"Space", WXK_SPACE}, {"Left", WXK_LEFT}, {"Right", WXK_RIGHT}, {"Up", WXK_UP}, {"Down", WXK_DOWN},
        {"Home", WXK_HOME}, {"End", WXK_END}, {"PageUp", WXK_PAGEUP}, {"PageDown", WXK_PAGEDOWN},
        {"F1", WXK_F1}, {"F2", WXK_F2}, {"F3", WXK_F3}, {"F4", WXK_F4}, {"F5", WXK_F5}, {"F6", WXK_F6}, {"F7", WXK_F7}, {"F8", WXK_F8}, {"F9", WXK_F9}, {"F10", WXK_F10}, {"F11", WXK_F11}, {"F12", WXK_F12}};
    auto it = names.find(k);
    if (it != names.end()) return it->second;
    if (k.size() == 1) return std::toupper(static_cast<unsigned char>(k[0]));
    throw std::runtime_error("unknown key '" + k + "' (a single character, or Escape/Enter/Tab/Backspace/Delete/Space/arrows/Home/End/PageUp/PageDown/F1-F12)");
}

// One key press as the keyboard delivers it: CHAR_HOOK first (the panel's shortcut gate lives there); if nobody takes it,
// KEY_DOWN, CHAR, KEY_UP go to the focused window. `unicode` != 0 sends text instead (CHAR only).
// phase: 0 = press and release together, 1 = press only, 2 = release only. ImGui samples keys once per frame,
// so a press that is released before the next frame is invisible to it: ui.key holds the key across a frame.
void ui_key(DesignPanel* panel, int code, int unicode, int mods, int phase = 0)
{
    wxWindow* w = wxWindow::FindFocus();
    if (!w) w = panel->mcp_viewport()->input_window();
    // wx's FindFocus() is a record of focus EVENTS; on a rig with no window manager it can lag the real GTK focus (a real
    // key goes to GTK's focus widget, which open_palette/the inline editor moved to the canvas). While ImGui holds a text
    // field, the canvas is where a real key would land, so that is where the synthetic one goes.
    if (wxGetApp().imgui() && wxGetApp().imgui()->want_text_input() && panel->mcp_viewport()->input_window())
        w = panel->mcp_viewport()->input_window();
    auto make = [&](wxEventType t) {
        wxKeyEvent e(t);
        e.SetEventObject(w); e.SetId(w->GetId());
        e.m_keyCode = code; e.m_uniChar = unicode ? unicode : (code < 128 && std::isalpha(code) && !(mods & 1) ? std::tolower(code) : code);
        e.m_shiftDown = mods & 1; e.m_controlDown = mods & 2; e.m_altDown = mods & 4;
        e.SetTimestamp(long(wxGetLocalTimeMillis().GetLo()));
        return e;
    };
    if (phase == 2) {   // the release also drops the modifiers, as a real keyboard does (ImGui reads Ctrl/Shift off the key events)
        wxKeyEvent up = make(wxEVT_KEY_UP);
        up.m_shiftDown = up.m_controlDown = up.m_altDown = false;
        w->GetEventHandler()->ProcessEvent(up);
        return;
    }
    if (!unicode) {
        wxKeyEvent hook = make(wxEVT_CHAR_HOOK);
        if (w->GetEventHandler()->ProcessEvent(hook) && !hook.GetSkipped()) return;   // consumed as a shortcut
        wxKeyEvent down = make(wxEVT_KEY_DOWN);
        w->GetEventHandler()->ProcessEvent(down);
    }
    wxKeyEvent ch = make(wxEVT_CHAR);
    if (unicode) { ch.m_keyCode = unicode; ch.m_uniChar = unicode; }
    w->GetEventHandler()->ProcessEvent(ch);
    if (!unicode && phase == 0) { wxKeyEvent up = make(wxEVT_KEY_UP); w->GetEventHandler()->ProcessEvent(up); }
}

int ui_mods(const json& p)
{
    int m = 0;
    if (p.contains("mods")) {
        if (!p["mods"].is_array()) throw std::runtime_error("'mods' must be an array of shift|ctrl|alt");
        for (const json& v : p["mods"]) { const std::string s = v.is_string() ? v.get<std::string>() : ""; m |= s == "shift" ? 1 : s == "ctrl" ? 2 : s == "alt" ? 4 : 0; }
    }
    return m;
}
int ui_int(const json& a, size_t i) { return int(std::lround(jn(a, i))); }

json ui_card_state(DesignPanel* panel)
{
    return json{{"tool", panel->mcp_active_tool()}, {"confirm", panel->mcp_confirm_enabled()}, {"status", panel->mcp_status()}, {"rollback", panel->mcp_doc().rollback_index}};
}

json ui_inspect(DesignPanel* panel)
{
    DesignCanvas* v = panel->mcp_viewport();
    wxWindow* in = v ? v->input_window() : nullptr;
    wxWindow* f = wxWindow::FindFocus();
    json out{{"ok", true}, {"sketch_open", v != nullptr && v->is_sketching()}, {"selection_kind", panel->mcp_offer_selection_kind()}};
    out["focus"] = {{"class", f ? wxString(f->GetClassInfo()->GetClassName()).utf8_string() : std::string()}, {"is_canvas", f != nullptr && f == in},
                    {"text_entry", f != nullptr && (dynamic_cast<wxTextCtrl*>(f) != nullptr)}};
    {   // who has the keyboard, innermost first, and whether the canvas believes it is focusable: for focus bug reports
        std::string chain;
        for (wxWindow* c = f; c != nullptr; c = c->GetParent()) chain += (chain.empty() ? "" : " < ") + wxString(c->GetClassInfo()->GetClassName()).utf8_string() + (c == in ? "*" : "");
        out["focus"]["chain"] = chain;
        if (in) out["focus"]["canvas_accepts"] = in->AcceptsFocus();
    }
    out["card"] = ui_card_state(panel);
    if (auto* ig = wxGetApp().imgui())
        out["imgui"] = {{"want_text_input", ig->want_text_input()}, {"want_keyboard", ig->want_keyboard()}, {"want_mouse", ig->want_mouse()}};
    if (v) {
        const DesignPalette& pal = v->palette();
        json labels = json::object();
        for (const std::string& id : pal.shown()) labels[id] = pal.label_of(id);   // translated: a rig test types from these
        out["palette"] = {{"open", pal.is_open()}, {"query", pal.query()}, {"shown", pal.shown()}, {"labels", labels}, {"cursor", pal.cursor()}};
    }
    if (v) {   // what is picked on the solid right now: lets a rig test see click cycling move
        json faces = json::array();
        for (const auto& bf : v->mcp_sketch_tool().selected_faces()) faces.push_back({bf.first, bf.second});
        const DesignCandidateMenu& om = const_cast<DesignCanvas*>(v)->other_menu();
        out["other_menu"] = {{"open", om.is_open()}, {"labels", om.labels()}, {"hover", om.hovered()}};
        out["solid_selection"] = {{"kind", v->mcp_sketch_tool().solid_sel_kind()}, {"faces", faces}, {"edges", v->mcp_sketch_tool().selected_edges()}};
    }
    if (v) out["hud"] = v->readout();
    if (v) {
        json hits = json::array();
        for (const auto& hh : v->select_panel_hits()) hits.push_back(json::array({hh.first, hh.second}));
        out["select_panel"] = {{"checks", hits}};
    }
    if (v) {   // the last print check's notes (global ones included), one entry per note
        json pnl = json::array();
        for (const PrintNote& pnpt : v->print_notes())
            pnl.push_back({{"n", pnpt.n}, {"open", pnpt.open}, {"resolved", pnpt.resolved}, {"tinted_tris", pnpt.tinted_tris},
                           {"visible", pnpt.visible}, {"has_pin", pnpt.has_pin}, {"kind", pnpt.kind}});
        out["print_notes"] = pnl;
        out["print_check_on"] = v->print_check_on();
    }
    if (v && v->tree_overlay_on()) {   // the on-canvas tree: where each row is, so a rig test can drag one
        const DesignTreeOverlay& to = const_cast<DesignCanvas*>(v)->tree_overlay();
        out["tree"] = {{"rows_y", to.row_mids()}, {"x", to.row_x()}, {"selected", panel->mcp_tree_selection()}};
    }
    if (in) {
        const wxSize sz = in->GetClientSize();
        out["canvas"] = {{"width", sz.x}, {"height", sz.y}, {"shown", in->IsShownOnScreen()}};
        if (v) {
            out["canvas"]["covered_left"]  = v->covered_left();
            out["canvas"]["covered_right"] = v->covered_right(sz.x);
        }
    }
    return out;
}

json ui_dispatch(const std::string& method, const json& p)
{
    auto pause = [](int ms) { std::this_thread::sleep_for(std::chrono::milliseconds(ms)); };
    auto panelp = []() { DesignPanel* d = DesignPanel::ensure(); if (!d) throw std::runtime_error("Design panel not ready"); return d; };
    const int mods = ui_mods(p);
    if (method == "ui.inspect") return on_main([=]() { return ui_inspect(panelp()); });
    if (method == "ui.candidates") {   // what a click at "at" could take, nearest first; and sets the click mode / SELECT filter
        return on_main([=]() {
            DesignCanvas* v = panelp()->mcp_viewport();
            if (!v) throw std::runtime_error("no viewport");
            DesignSketchTool& t = v->mcp_sketch_tool();
            if (p.contains("filter")) {
                const json f = p["filter"];
                t.set_pick_filter({f.value("face", true), f.value("edge", true), f.value("vertex", true)});
            }
            if (p.contains("cycle")) t.set_click_cycle(p["cycle"].get<bool>());
            if (p.contains("other_hover"))  v->other_menu().request_hover(p["other_hover"].get<int>());    // drive a Select Other row
            if (p.contains("other_choose")) v->other_menu().request_choose(p["other_choose"].get<int>());
            json list = json::array();
            if (p.contains("at")) {
                const json at = p["at"];
                for (const auto& c : v->pick_candidates(jn(at, 0), jn(at, 1)))
                    list.push_back({{"kind", c.kind == 4 ? "vertex" : c.kind == 3 ? "edge" : c.kind == 2 ? "face" : "body"},
                                    {"body", c.body}, {"face", c.face}, {"edge", c.edge}});
            }
            return json{{"ok", true}, {"candidates", list}, {"cycle", t.click_cycle()},
                        {"filter", {{"face", t.pick_filter().face}, {"edge", t.pick_filter().edge}, {"vertex", t.pick_filter().vertex}}}};
        });
    }
    if (method == "ui.worldToScreen") {
        const Vec3d w(jn(p.value("point", json()), 0), jn(p.value("point", json()), 1), jn(p.value("point", json()), 2));
        return on_main([=]() {
            const Camera& cam = wxGetApp().plater()->get_camera();
            const Vec4d c = cam.get_projection_matrix().matrix() * cam.get_view_matrix().matrix() * Vec4d(w.x(), w.y(), w.z(), 1.0);
            if (std::abs(c.w()) < 1e-12) throw std::runtime_error("point is on the camera plane");
            const auto& vp = cam.get_viewport();
            return json{{"ok", true}, {"x", (c.x() / c.w() + 1.0) * 0.5 * vp[2]}, {"y", (1.0 - c.y() / c.w()) * 0.5 * vp[3]}, {"in_front", c.w() > 0}};
        });
    }
    if (method == "ui.move" || method == "ui.click" || method == "ui.drag") {
        const json& at = method == "ui.drag" ? p.value("from", json()) : p;
        const int x = ui_int(method == "ui.drag" ? at : p.value("at", json()), 0), y = ui_int(method == "ui.drag" ? at : p.value("at", json()), 1);
        const int button = p.value("button", 1), clicks = p.value("count", 1);
        if (button < 1 || button > 3 || clicks < 1 || clicks > 2) throw std::runtime_error("button is 1|2|3 and count is 1|2");
        auto mouse = [&](int kind, int bx, int by, int n = 1) { on_main([=]() { ui_mouse(panelp(), kind, button, bx, by, mods, n); }); };
        mouse(0, x, y); pause(60);
        if (method == "ui.move") return json{{"ok", true}};
        if (method == "ui.click") {
            mouse(1, x, y); pause(std::clamp(p.value("hold_ms", 60), 0, 5000)); mouse(2, x, y); pause(60);
            if (clicks == 2) { mouse(3, x, y, 2); pause(30); mouse(2, x, y); pause(60); }
            return json{{"ok", true}};
        }
        const int tx = ui_int(p.value("to", json()), 0), ty = ui_int(p.value("to", json()), 1), steps = std::clamp(p.value("steps", 8), 1, 200);
        const int step_ms = std::clamp(p.value("step_ms", 25), 5, 1000);   // ImGui reads the pointer once per painted frame: slow software GL needs longer
        pause(step_ms); mouse(0, x, y); pause(step_ms);   // a frame must see the pointer over the start before the press, or ImGui presses whatever it hovered last
        mouse(1, x, y); pause(std::max(60, step_ms));
        for (int i = 1; i <= steps; ++i) { mouse(0, x + (tx - x) * i / steps, y + (ty - y) * i / steps); pause(step_ms); }
        pause(step_ms); mouse(2, tx, ty); pause(60);
        return json{{"ok", true}};
    }
    if (method == "ui.tree") {   // rig driver for the tree's row commands: {event: copy|paste|delete|toggle, row}
        const std::string ev = p.value("event", std::string());
        if (ev != "copy" && ev != "paste" && ev != "delete" && ev != "toggle") throw std::runtime_error("ui.tree event: copy | paste | delete | toggle");
        const int row = p.value("row", -1);
        const bool discard = p.value("discard_changes", false);
        const std::string refused = on_main([=]() { return panelp()->mcp_tree_event(ev, row, discard); });
        if (!refused.empty()) throw std::runtime_error(refused);
        pause(150);
        return json{{"ok", true}};
    }
    if (method == "ui.card") {   // rig driver for the wx feature cards: open one, set fields, commit
        if (p.contains("open") && !(p["open"].is_string() && on_main([=]() { return panelp()->mcp_card_open(p["open"].get<std::string>()); })))
            throw std::runtime_error("ui.card open: dressup | extrude | revolve | surface_revolve | shell | draft | pattern | sheet[:0-6]");
        if (p.contains("set")) {
            if (!p["set"].is_object()) throw std::runtime_error("ui.card set must be an object {field: number}");
            for (auto it = p["set"].begin(); it != p["set"].end(); ++it) {
                if (!it.value().is_number()) throw std::runtime_error("ui.card set values are numbers");
                const std::string k = it.key();
                const double      v = it.value().get<double>();
                if (!on_main([=]() { return panelp()->mcp_card_set(k, v); })) throw std::runtime_error("ui.card: unknown field or bad choice: " + k);
            }
        }
        if (p.contains("check")) {
            if (!p["check"].is_array()) throw std::runtime_error("ui.card check must be an array of feature indices");
            for (const json& x : p["check"])
                if (!x.is_number_integer() || !on_main([=]() { return panelp()->mcp_card_check_feature(x.get<int>(), true); })) throw std::runtime_error("ui.card check: not a repeatable feature");
        }
        bool confirmed = true;
        if (p.value("confirm", false)) {
            for (int i = 0; i < 50 && !on_main([=]() { return panelp()->mcp_card_confirm_enabled(); }); ++i) pause(100);   // the preview settles first
            confirmed = on_main([=]() { return panelp()->mcp_card_confirm(); });
        }
        return json{{"ok", confirmed}, {"card", ui_card_state(panelp())}};
    }
    if (method == "ui.key") {
        if (!p.contains("key") || !p["key"].is_string()) throw std::runtime_error("ui.key needs 'key'");
        const int code = ui_keycode(p["key"].get<std::string>());
        on_main([=]() { ui_key(panelp(), code, 0, mods, 1); });
        pause(120);   // long enough for a paint: ImGui reads the key state per frame
        on_main([=]() { ui_key(panelp(), code, 0, mods, 2); });
        pause(60);
        return json{{"ok", true}};
    }
    if (method == "ui.text") {
        if (!p.contains("text") || !p["text"].is_string()) throw std::runtime_error("ui.text needs 'text'");
        const std::string t = p["text"].get<std::string>();
        if (t.size() > 4096) throw std::runtime_error("text is limited to 4096 characters");
        for (const wxUniChar c : wxString::FromUTF8(t)) { const int u = int(c.GetValue()); on_main([=]() { ui_key(panelp(), u, u, 0); }); pause(25); }
        return json{{"ok", true}};
    }
    throw std::runtime_error("unknown ui method '" + method + "' (ui.inspect, ui.candidates, ui.worldToScreen, ui.move, ui.click, ui.drag, ui.key, ui.text, ui.tree, ui.card)");
}

// ---- variables, sketch dimensions, suppression, rollback ---------------------------------------------------------
json action_rename_variable(DesignPanel* panel, const json& params)
{
    if (!params.contains("from") || !params.contains("to") || !params["from"].is_string() || !params["to"].is_string())
        throw std::runtime_error("rename_variable needs 'from' and 'to' (names)");
    CadDocument& doc = panel->mcp_doc();
    doc.checkpoint();
    std::string err;
    bool ok = doc.rename_variable(params["from"].get<std::string>(), params["to"].get<std::string>(), err);
    if (ok) { ok = doc.recompute(); if (!ok) err = doc.error; }
    if (!ok) { doc.undo(); doc.error = err; }
    panel->mcp_after_change();
    return json{{"ok", ok}, {"error", err}};
}

// CSV of the variables: returned, and written to `path` when given.
json action_variables_export(DesignPanel* panel, const json& params)
{
    const std::string csv = panel->mcp_doc().variables_csv();
    json out{{"ok", true}, {"csv", csv}, {"count", int(panel->mcp_doc().variables.size())}};
    if (params.contains("path")) {
        const std::string path = checked_out_path(params, "variables_export");
        std::ofstream f(path, std::ios::binary);
        if (!f) throw std::runtime_error("cannot write " + path);
        f << csv;
        out["path"] = path;
    }
    return out;
}

// Adds or replaces variables from `csv` (text) or `path` (a file). All rows are checked before any is kept.
json action_variables_import(DesignPanel* panel, const json& params)
{
    std::string csv;
    if (params.contains("csv") && params["csv"].is_string()) csv = params["csv"].get<std::string>();
    else if (params.contains("path")) {
        const std::string path = checked_out_path(params, "variables_import");
        std::ifstream f(path, std::ios::binary);
        if (!f) throw std::runtime_error("cannot read " + path);
        csv.assign((std::istreambuf_iterator<char>(f)), std::istreambuf_iterator<char>());
    } else throw std::runtime_error("variables_import needs 'csv' or 'path'");
    if (csv.size() > (1u << 20)) throw std::runtime_error("CSV is limited to 1 MB");
    CadDocument& doc = panel->mcp_doc();
    doc.checkpoint();
    std::string err;
    const int n = doc.variables_from_csv(csv, err);
    bool ok = err.empty();
    if (ok) { ok = doc.recompute(); if (!ok) err = doc.error; }
    if (!ok) { doc.undo(); doc.error = err; }
    panel->mcp_after_change();
    return json{{"ok", ok}, {"imported", ok ? n : 0}, {"error", err}};
}

// The dimensions of a committed sketch: index (for set_feature_expr field "dim:<index>"), kind, value, bound expression.
json action_sketch_dimensions(DesignPanel* panel, const json& params)
{
    CadDocument& doc = panel->mcp_doc();
    const int sk = sketch_ref_arg(params, doc);
    if (sk < 0) throw std::runtime_error("sketch_dimensions needs 'sketch' (a Sketch feature index)");
    const CadFeature& f = doc.features[sk];
    json dims = json::array();
    for (size_t i = 0; i < f.entity_constraints.size(); ++i) {
        const auto& c = f.entity_constraints[i];
        using T = SketchConstraintType;
        if (c.type != T::Distance && c.type != T::DistanceX && c.type != T::DistanceY && c.type != T::Angle && c.type != T::Radius && c.type != T::Diameter) continue;
        const std::string field = "dim:" + std::to_string(i);
        const char* kind = c.type == T::Angle ? "angle" : c.type == T::Radius ? "radius" : c.type == T::Diameter ? "diameter" : c.type == T::DistanceX ? "distance_x" : c.type == T::DistanceY ? "distance_y" : "distance";
        dims.push_back(json{{"index", int(i)}, {"field", field}, {"name", f.dim_names.count(int(i)) ? f.dim_names.at(int(i)) : std::string()}, {"kind", kind}, {"value", c.value}, {"expr", f.expr.count(field) ? f.expr.at(field) : std::string()}});
    }
    return json{{"ok", true}, {"sketch", sk}, {"dimensions", dims}};
}

// {sketch, index, name}: give a dimension a name; set_feature_expr then takes field "dim:<name>". name "" removes it.
json action_name_dimension(DesignPanel* panel, const json& params)
{
    CadDocument& doc = panel->mcp_doc();
    const int sk = sketch_ref_arg(params, doc);
    if (sk < 0) throw std::runtime_error("name_dimension needs 'sketch' (a Sketch feature index)");
    if (!params.contains("index") || !params["index"].is_number_integer()) throw std::runtime_error("name_dimension needs 'index' (from sketch_dimensions)");
    const int idx = params["index"].get<int>();
    CadFeature& f = doc.features[sk];
    if (idx < 0 || idx >= int(f.entity_constraints.size())) throw std::runtime_error("no dimension " + std::to_string(idx) + " on that sketch");
    const std::string nm = params.value("name", std::string());
    if (!nm.empty()) {
        if (nm.find_first_not_of("0123456789") == std::string::npos) throw std::runtime_error("a name cannot be only digits (that is an index)");
        for (char ch : nm) if (!(std::isalnum(static_cast<unsigned char>(ch)) || ch == '_')) throw std::runtime_error("a name is letters, digits and _");
        for (const auto& kv : f.dim_names) if (kv.second == nm && kv.first != idx) throw std::runtime_error("the name '" + nm + "' is already on dimension " + std::to_string(kv.first));
    }
    doc.checkpoint();
    if (nm.empty()) f.dim_names.erase(idx); else f.dim_names[idx] = nm;
    panel->mcp_after_change();
    return json{{"ok", true}, {"sketch", sk}, {"index", idx}, {"name", nm}};
}

// Suppress (disable) or restore a feature; downstream features rebuild without it.
json action_suppress(DesignPanel* panel, const json& params)
{
    CadDocument& doc = panel->mcp_doc();
    if (!params.contains("feature") || !params["feature"].is_number_integer()) throw std::runtime_error("suppress needs 'feature' (index)");
    const int fi = params["feature"].get<int>();
    if (fi < 0 || fi >= int(doc.features.size())) throw std::runtime_error("feature index out of range");
    const bool suppressed = params.value("suppressed", true);
    doc.checkpoint();
    doc.features[fi].enabled = !suppressed;
    bool ok = doc.recompute();
    if (!ok) { const std::string why = doc.error; doc.undo(); doc.error = why; }
    panel->mcp_after_change();
    return json{{"ok", ok}, {"feature", fi}, {"suppressed", suppressed}, {"error", doc.error}};
}

json action_thread_to_insert(DesignPanel* panel, const json& params)
{
    CadDocument& doc = panel->mcp_doc();
    if (!params.contains("feature") || !params["feature"].is_number_integer()) throw std::runtime_error("thread_to_insert needs 'feature' (index of an internal thread)");
    const int fi = params["feature"].get<int>();
    if (fi < 0 || fi >= int(doc.features.size())) throw std::runtime_error("feature index out of range");
    const CadFeature src = doc.features[size_t(fi)];
    std::string desig; double pocket = 0;
    if (src.type != CadFeatureType::Thread || !src.thread_internal || !src.thread_major_nominal || !CadDocument::insert_pocket_for_thread(2.0 * src.thread_radius, desig, pocket))
        throw std::runtime_error("feature " + std::to_string(fi) + " is not an internal metric thread under M6 that a heat-set insert replaces");
    doc.checkpoint();
    try {
        // the thread is suppressed (not deleted, so it can be restored) and an insert pocket opens on the same plane at the same spot
        const int h = doc.add_hole_standard(desig + " insert", 0, false, 0.0, src.thread_x, src.thread_y, src.plane, "Insert pocket");
        doc.features[size_t(h)].target_body = src.target_body;
        doc.features[size_t(fi)].enabled = false;
        const bool ok = doc.recompute();
        if (!ok) { const std::string why = doc.error; doc.undo(); doc.error = why; }
        panel->mcp_after_change();
        return json{{"ok", ok}, {"hole_index", h}, {"suppressed", fi}, {"insert", desig}, {"pocket_mm", pocket}, {"error", doc.error}};
    } catch (const std::exception& ex) {
        doc.undo();
        panel->mcp_after_change();
        return json{{"ok", false}, {"error", ex.what()}};
    }
}

// Captive nut trap (CadDocument::add_nut_trap; sizes and their sources are in the kernel): the pocket is s + 2 x print_clear_xy
// across the flats and m + print_clear_z deep; the slot runs along +x of the plane for `slot` mm from the centre.
json action_nut_trap(DesignPanel* panel, const json& params)
{
    const std::string desig = params.value("designation", std::string());
    CadDocument& doc = panel->mcp_doc();
    double af = 0, thick = 0;
    if (!CadDocument::nut_size(desig, af, thick)) {
        std::string all;
        for (const std::string& n : CadDocument::nut_sizes()) all += (all.empty() ? "" : ", ") + n;
        throw std::runtime_error("nut_trap needs 'designation' one of " + all);
    }
    const double slot = params.value("slot", 0.0), lh = params.value("bridge_layer_h", 0.0);
    if (slot < 0 || lh < 0) throw std::runtime_error("slot and bridge_layer_h must be >= 0");
    const bool bolt = params.value("bolt", false);
    if (doc.bodies.empty()) throw std::runtime_error("no body to cut");
    const SketchPlane pl = hole_plane_from(params, doc);   // `face`: into the body, x,y from the face centre
    int target = target_body_arg(params, doc);
    int face_body, face_i; TopoDS_Face fc;
    if (face_of_params(params, doc, face_body, face_i, fc)) target = face_body;
    doc.checkpoint();
    try {
        const int e = doc.add_nut_trap(desig, params.value("x", 0.0), params.value("y", 0.0), slot, pl, target,
                                       params.value("flip", false), bolt, lh);
        const bool ok = doc.recompute();
        if (!ok) { const std::string why = doc.error; doc.undo(); doc.error = why; }
        panel->mcp_after_change();
        return json{{"ok", ok}, {"extrude_index", e}, {"sketch_index", e - 1}, {"bodies", int(doc.bodies.size())}, {"nut", desig},
                    {"across_flats_mm", af + 2.0 * doc.variable_value("print_clear_xy", 0.2)},
                    {"depth_mm", thick + doc.variable_value("print_clear_z", 0.25)}, {"error", doc.error}};
    } catch (const std::exception& ex) {
        doc.undo();
        panel->mcp_after_change();
        return json{{"ok", false}, {"error", ex.what()}};
    }
}

json action_tie_rod(DesignPanel* panel, const json& params)
{
    CadDocument& doc = panel->mcp_doc();
    int body, face; TopoDS_Face fc;
    if (!face_of_params(params, doc, body, face, fc)) throw std::runtime_error("tie_rod needs 'face': the flat end face the bar enters from");
    CadFeature f;
    f.tr_floor    = params.value("floor", f.tr_floor);
    f.tr_end_wall = params.value("end_wall", f.tr_end_wall);
    f.tr_xy       = params.value("xy_clearance", f.tr_xy);
    f.tr_z        = params.value("z_clearance", f.tr_z);
    f.tr_relief   = params.value("relief", f.tr_relief);
    f.tr_offset   = params.value("offset", f.tr_offset);
    f.tr_plate_w  = params.value("plate_width", f.tr_plate_w);
    f.tr_plate_h  = params.value("plate_height", f.tr_plate_h);
    f.tr_plate_t  = params.value("plate_thickness", f.tr_plate_t);
    f.tr_bar_w    = params.value("bar_width", f.tr_bar_w);
    f.tr_bar_h    = params.value("bar_height", f.tr_bar_h);
    f.tr_bar_wall = params.value("bar_wall", f.tr_bar_wall);
    const TopoDS_Shape shape = doc.bodies[size_t(body)].shape;   // the part before the cut: the numbers come from it
    doc.checkpoint();
    try {
        const int fi = doc.add_tie_rod(body, face, f, "Tie rod");
        const bool ok = doc.recompute();
        if (!ok) {
            const std::string why = doc.error;
            doc.undo();
            panel->mcp_after_change();
            return json{{"ok", false}, {"error", why}};
        }
        double span = 0;
        CadDocument::tie_rod_void(doc.features[size_t(fi)], shape, span);
        const auto l = CadDocument::tie_rod_layout(doc.features[size_t(fi)], span);
        json warnings = json::array();
        for (const auto& w : doc.feature_warnings)
            if (w.first == fi) warnings.push_back(w.second);
        panel->mcp_after_change();
        return json{{"ok", true}, {"feature_index", fi}, {"span_mm", span}, {"bar_cut_length_mm", l.bar_len}, {"between_plates_mm", l.plate_gap},
                    {"assembly", "tape a plate on its edge against each end of the bar; the plates are as high as the bar; lower it in level at the pause"},
                    {"pocket_length_mm", l.pocket_len}, {"pocket_width_mm", l.pocket_width}, {"slot_width_mm", l.slot_width}, {"axis_height_mm", l.axis_h},
                    {"pause_height_mm", l.top_h},
                    {"warnings", warnings}};
    } catch (const std::exception& ex) {
        doc.undo();
        panel->mcp_after_change();
        return json{{"ok", false}, {"error", ex.what()}};
    }
}

json action_rename_feature(DesignPanel* panel, const json& params)
{
    CadDocument& doc = panel->mcp_doc();
    if (!params.contains("feature") || !params["feature"].is_number_integer() || !params.contains("name") || !params["name"].is_string())
        throw std::runtime_error("rename_feature needs 'feature' (index) and 'name'");
    const int fi = params["feature"].get<int>();
    if (fi < 0 || fi >= int(doc.features.size())) throw std::runtime_error("feature index out of range");
    const std::string name = params["name"].get<std::string>();
    if (name.empty() || name.size() > 128) throw std::runtime_error("name must be 1..128 characters");
    doc.checkpoint();
    doc.features[fi].name = name;
    panel->mcp_after_change();
    return json{{"ok", true}, {"feature", fi}, {"name", name}};
}

// Move a feature to history position `to`, one checked step at a time; stops (ok:false) where a dependency forbids the next step.
json action_move_feature(DesignPanel* panel, const json& params)
{
    CadDocument& doc = panel->mcp_doc();
    if (!params.contains("feature") || !params["feature"].is_number_integer() || !params.contains("to") || !params["to"].is_number_integer())
        throw std::runtime_error("move_feature needs 'feature' and 'to' (indices)");
    int cur = params["feature"].get<int>();
    const int to = params["to"].get<int>(), n = int(doc.features.size());
    if (cur < 0 || cur >= n || to < 0 || to >= n) throw std::runtime_error("feature index out of range");
    doc.checkpoint();
    bool ok = true;
    while (cur != to) {
        const int step = to > cur ? 1 : -1;
        if (!doc.move_feature(cur, step)) { ok = false; break; }
        cur += step;
    }
    const std::string why = ok ? std::string() : doc.error;
    panel->mcp_after_change();
    return json{{"ok", ok}, {"feature", cur}, {"error", why}};
}

// Roll the history back to just after feature `index` (later features are kept, not built); index -1 = the full history.
json action_rollback(DesignPanel* panel, const json& params)
{
    CadDocument& doc = panel->mcp_doc();
    if (!params.contains("index") || !params["index"].is_number_integer()) throw std::runtime_error("rollback needs 'index' (-1 = full history)");
    const int idx = params["index"].get<int>();
    if (idx < -1 || idx >= int(doc.features.size())) throw std::runtime_error("index out of range");
    doc.rollback_index = idx;
    const bool ok = doc.recompute();
    panel->mcp_after_change();
    return json{{"ok", ok}, {"rollback_index", doc.rollback_index}, {"bodies", int(doc.bodies.size())}, {"error", doc.error}};
}

// ---- undo / redo / inspect_design / batch ----------------------------------------------------------------
struct MethodNotFound {};
json        call_method(DesignPanel* panel, const std::string& method, const json& params);   // below
std::string refuse_reason(DesignPanel* panel, const std::string& method, const json& params = json());   // below

json undo_redo_state(DesignPanel* panel, bool did)
{
    const CadDocument& doc = panel->mcp_doc();
    return json{{"ok", true}, {"did", did}, {"features", int(doc.features.size())}, {"bodies", int(doc.bodies.size())},
                {"undo_depth", int(doc.undo_depth())}, {"redo_depth", int(doc.redo_depth())}, {"error", doc.error}};
}
// A client that "starts over" with `while ...: undo` and replays its script loses the history the user edits, so the third undo in a
// row is refused, whatever it would remove. The run starts again after anything else that moved the history: a new change checkpoints;
// a redo, an open or the user's own Ctrl+Z change the depth. Reads do not. With nothing to undo the call stays a plain did:false.
struct UndoRun { uint64_t checkpoints{0}; size_t depth{0}; int steps{0}; };
UndoRun g_undo_run;

json action_undo(DesignPanel* panel, const json& params)
{
    CadDocument& doc = panel->mcp_doc();
    UndoRun& run = g_undo_run;
    if (run.steps == 0 || doc.checkpoint_count != run.checkpoints || doc.undo_depth() != run.depth)
        run = {doc.checkpoint_count, doc.undo_depth(), 0};
    if (run.steps >= 2 && doc.can_undo() && !params.value("discard_changes", false))
        throw std::runtime_error("undo refused: " + std::to_string(run.steps) + " undos in a row have already run. Do not undo and rebuild: to add a "
                                 "fillet call fillet on the design as it is; to change a value use set_feature_expr (list_fields shows the values). redo "
                                 + std::to_string(run.steps) + " times brings back what this run removed. Only when the user wants more steps undone, "
                                 "pass discard_changes:true");
    bool did;
    { PhaseLog t("undo"); did = doc.undo(); }
    run.depth = doc.undo_depth();
    ++run.steps;
    panel->mcp_after_change();
    return undo_redo_state(panel, did);
}
json action_redo(DesignPanel* panel, const json&) { bool did; { PhaseLog t("redo"); did = panel->mcp_doc().redo(); } panel->mcp_after_change(); return undo_redo_state(panel, did); }

// One call that answers "what is the state of this design": scene + variables + per-body mass properties and
// topology counts (the numbers an agent checks after every step), plus undo depth and whether a sketch is open.
long process_rss_mb();   // defined with memory_guard below

json action_inspect_design(DesignPanel* panel, const json& params)
{
    CadDocument& doc = panel->mcp_doc();
    json out = describe_scene(panel);
    const bool measure = params.value("measure", true);
    for (size_t i = 0; i < doc.bodies.size() && i < out["bodies"].size(); ++i) {
        const TopoDS_Shape& shape = doc.bodies[i].shape;
        if (shape.IsNull()) continue;
        json& b = out["bodies"][i];
        b["faces"] = int(GeometryEngine::faces_of(shape).size());
        b["edges"] = int(GeometryEngine::edges_of(shape).size());
        if (!measure) continue;
        const auto mp = GeometryEngine::mass_properties(shape);
        if (!mp.valid) continue;
        b["is_solid"] = mp.is_solid;
        b["surface_area"] = mp.surface_area;
        if (mp.is_solid) {
            b["volume"] = mp.volume;
            b["center_of_mass"] = json::array({mp.center_of_mass.x(), mp.center_of_mass.y(), mp.center_of_mass.z()});
        }
    }
    json vars = json::object();
    for (const auto& kv : doc.variables) vars[kv.first] = kv.second;
    out["variables"]     = std::move(vars);
    out["error_feature"] = doc.error_feature;
    out["memory_mb"] = process_rss_mb();   // resident set of the whole app: a loop can watch it and stop before the guard does
    out["undo_depth"]    = int(doc.undo_depth());
    out["redo_depth"]    = int(doc.redo_depth());
    out["recompute"]     = {{"replayed", doc.replay_stats.replayed}, {"restored", doc.replay_stats.restored}, {"feature_ms", doc.replay_stats.feature_ms}, {"mesh_ms", doc.replay_stats.mesh_ms}};
    DesignCanvas* vp = panel->mcp_viewport();
    out["sketch_open"] = vp != nullptr && vp->is_sketching();
    return out;
}

void inflight_step(const std::string& step);   // the watchdog block below

// {commands:[{command, params}, ...], rollback:true, verbose:true}. Runs the calls in order on the main thread,
// stops at the first refusal or error and (rollback) restores the features and variables it started with.
// ponytail: the restore is a copy, not an undo walk, so it is exact even past the 200-step undo cap, but the undo
// stack keeps the batch's intermediate steps. Sketch-session methods (sketch_begin ...) are not rolled back; run
// sketches to completion (sketch_commit) inside the batch.
json action_batch(DesignPanel* panel, const json& params)
{
    if (!params.contains("commands") || !params["commands"].is_array())
        throw std::runtime_error("batch needs 'commands': [{command, params}, ...]");
    const json& cmds = params["commands"];
    if (cmds.size() > 10000) throw std::runtime_error("batch is limited to 10000 commands");
    const bool rollback = params.value("rollback", true);
    const bool verbose  = params.value("verbose", true);
    CadDocument& doc = panel->mcp_doc();
    const auto saved_features  = doc.features;
    const auto saved_variables = doc.variables;
    const size_t undo_at_start = doc.undo_depth();
    json results = json::array(), failed;
    const auto t_start = std::chrono::steady_clock::now();
    const double budget_s = params.value("time_budget_s", 30.0);   // the window is frozen while a batch runs: bound it
    struct Defer { DesignPanel* p; explicit Defer(DesignPanel* q) : p(q) { p->mcp_defer_begin(); } ~Defer() { p->mcp_defer_end(); } } defer(panel);   // one UI refresh for the whole batch
    for (size_t i = 0; i < cmds.size() && failed.is_null(); ++i) {
        const json& c = cmds[i];
        const std::string name = c.is_object() ? c.value("command", c.value("method", std::string())) : std::string();
        const json p = (c.is_object() && c.contains("params")) ? c["params"] : json::object();
        std::string err;
        json r;
        const auto t_cmd = std::chrono::steady_clock::now();
        inflight_step(std::to_string(i + 1) + "/" + std::to_string(cmds.size()) + " " + name);
        if (i > 0 && std::chrono::duration<double>(std::chrono::steady_clock::now() - t_start).count() > budget_s)
            err = "time budget of " + std::to_string(int(budget_s)) + " s used up (the UI is frozen while a batch runs); "
                  + std::to_string(cmds.size() - i) + " commands were not run: send them in a new batch, or pass a larger time_budget_s";
        else if (name.empty() || name == "batch") err = "each entry needs a 'command' (and a batch cannot nest)";
        else if (!(err = refuse_reason(panel, name, p)).empty()) {}
        else {
            try { r = call_method(panel, name, p); }
            catch (const MethodNotFound&)    { err = "unknown command: " + name; }
            catch (const Standard_Failure& e) { err = std::string("OCCT: ") + (*e.what() ? e.what() : "failure"); }
            catch (const std::exception& e)   { err = e.what(); }
        }
        if (err.empty() && r.is_object() && r.contains("ok") && r["ok"] == false)
            err = r.value("error", std::string("refused"));
        if (!err.empty()) failed = json{{"index", int(i)}, {"command", name}, {"error", err}};
        else {
            if (verbose && r.is_object()) r["ms"] = std::round(std::chrono::duration<double, std::milli>(std::chrono::steady_clock::now() - t_cmd).count() * 10) / 10;   // where a batch's time goes, per step
            results.push_back(verbose ? r : json{{"ok", true}});
        }
    }
    bool undone = false;
    if (!failed.is_null() && rollback) {
        while (doc.undo_depth() < undo_at_start && doc.redo()) {}   // an undo inside the batch is taken back too
        doc.features = saved_features;
        doc.variables = saved_variables;
        doc.drop_undo_to(undo_at_start);   // the steps the failed batch pushed describe a history that no longer happened
        doc.recompute();
        panel->mcp_after_change();
        undone = true;
    }
    json out{{"ok", failed.is_null()}, {"completed", int(results.size())}, {"results", std::move(results)}, {"rolled_back", undone}};
    if (!failed.is_null()) out["failed"] = failed;
    return out;
}

json call_method_core(DesignPanel* panel, const std::string& method, const json& params);
json action_apply_print_fix(DesignPanel* panel, const json& params);   // defined after the dispatcher

// The one dispatch point: the socket handler and `batch` both come through here. A call that changes the design
// reports WHAT it changed - created/changed/removed bodies, features added, warnings - so a caller need not diff
// describe_scene after every step.
// {plane="XY"|"datum:N", width, height, distance, boolean, width_expr?, height_expr?, sketch_as?, + bind / as for the extrude}
// A centred, fully constrained rectangle sketch, its two sizes bound to the expressions, extruded: one command for what takes
// sketch_begin, sketch_add, sketch_constrain, sketch_commit, sketch_dimensions, a binding per size and the extrude. The sketch and
// the extrude are ordinary features (editable, in the history). Nothing is left behind if any step is refused.
json action_extrude_rect(DesignPanel* panel, const json& params)
{
    if (!params.contains("width") || !params["width"].is_number() || !params.contains("height") || !params["height"].is_number())
        throw std::runtime_error("extrude_rect needs 'width' and 'height' (mm)");
    const double L = params["width"].get<double>(), W = params["height"].get<double>();
    if (!(L > 0) || !(W > 0)) throw std::runtime_error("width and height must be > 0");
    if (!params.contains("distance") || !params["distance"].is_number() || !(params["distance"].get<double>() > 0)) throw std::runtime_error("extrude_rect needs 'distance' > 0");
    CadDocument& doc = panel->mcp_doc();
    DesignCanvas* vp = panel->mcp_viewport();
    if (vp == nullptr || vp->is_sketching()) throw std::runtime_error("a sketch is already open: commit or cancel it first");
    const auto saved_features = doc.features;
    const auto saved_variables = doc.variables;
    auto undo_all = [&]() {
        if (vp->is_sketching()) { try { action_sketch_cancel(panel, json::object()); } catch (const std::exception&) {} }
        doc.features = saved_features; doc.variables = saved_variables;
        try { doc.recompute(); } catch (const std::exception&) {}
        panel->mcp_after_change();
    };
    try {
        action_sketch_begin(panel, json{{"plane", params.value("plane", std::string("XY"))}});
        action_sketch_add(panel, json{{"rect", json::array({-L / 2, -W / 2, L / 2, W / 2})}});
        const json cons = json::array({
            json{{"type", "distance"}, {"a", "0.start"}, {"b", "0.end"}, {"value", L}, {"orientation", "horizontal"}},
            json{{"type", "distance"}, {"a", "1.start"}, {"b", "1.end"}, {"value", W}, {"orientation", "vertical"}},
            json{{"type", "distance"}, {"a", "origin"}, {"b", "0.start"}, {"value", -L / 2}, {"orientation", "horizontal"}},
            json{{"type", "distance"}, {"a", "origin"}, {"b", "0.start"}, {"value", -W / 2}, {"orientation", "vertical"}}});
        action_sketch_constrain(panel, json{{"atomic", false}, {"constraints", cons}});
        const json c = action_sketch_commit(panel, json::object());
        const int si = c.at("sketch_index").get<int>();
        if (params.contains("sketch_as") && params["sketch_as"].is_string() && !params["sketch_as"].get<std::string>().empty()) doc.features[size_t(si)].name = params["sketch_as"].get<std::string>();
        const std::string we = params.value("width_expr", std::string()), he = params.value("height_expr", std::string());
        if (!we.empty() || !he.empty()) {
            const json dims = action_sketch_dimensions(panel, json{{"sketch", si}}).at("dimensions");
            for (const json& d : dims) {
                const double v = d.value("value", 0.0);
                std::string e;
                if (std::abs(v - L) < 1e-9) e = we;
                else if (std::abs(v - W) < 1e-9) e = he;
                else if (std::abs(v + L / 2) < 1e-9 && !we.empty()) e = "-(" + we + ")/2";
                else if (std::abs(v + W / 2) < 1e-9 && !he.empty()) e = "-(" + he + ")/2";
                if (e.empty()) continue;
                const json b = action_set_feature_expr(panel, json{{"feature", si}, {"field", "dim:" + std::to_string(d.at("index").get<int>())}, {"expr", e}});
                if (!b.value("ok", false)) throw std::runtime_error("binding a size failed: " + b.value("error", std::string("refused")));
            }
        }
        json ep = json::object();
        for (const char* k : {"distance", "boolean", "end", "distance2", "taper", "flip"})
            if (params.contains(k)) ep[k] = params[k];
        ep["sketch"] = si;
        json r = action_extrude(panel, ep);
        r["sketch_index"] = si;
        if (r.contains("ok") && !r["ok"].get<bool>()) { undo_all(); }
        return r;
    } catch (...) { undo_all(); throw; }
}

// A face may be given by geometry instead of by id: {"normal":[x,y,z], "pick":"max_z|min_z|max_x|min_x|max_y|min_y|largest|smallest", "body":n}.
// `normal` keeps the faces whose outward normal points that way (within ~2 deg); `pick` chooses among them by position or area; a
// single match needs no pick. `body` defaults to the call's `body`, else the last one. Resolved to the id query_topology reports, before
// the verb runs, for every parameter called face / face2 / up_to_face, so a call never needs a query_topology first.
json resolve_face_selectors(DesignPanel* panel, const json& params)
{
    if (!params.is_object()) return params;
    bool any = false;
    for (const char* k : {"face", "face2", "up_to_face"}) if (params.contains(k) && params[k].is_object()) any = true;
    if (!any) return params;
    CadDocument& doc = panel->mcp_doc();
    json out = params;
    for (const char* k : {"face", "face2", "up_to_face"}) {
        if (!params.contains(k) || !params[k].is_object()) continue;
        const json& sel = params[k];
        int body = sel.contains("body") && sel["body"].is_number_integer() ? sel["body"].get<int>()
                 : params.contains("body") && params["body"].is_number_integer() ? params["body"].get<int>() : int(doc.bodies.size()) - 1;
        if (body < 0 || body >= int(doc.bodies.size()) || doc.bodies[size_t(body)].shape.IsNull()) throw std::runtime_error(std::string("'") + k + "': no such body to pick a face from");
        const std::vector<TopoDS_Face> faces = GeometryEngine::faces_of(doc.bodies[size_t(body)].shape);
        Vec3d want(0, 0, 0); const bool use_n = sel.contains("normal") && sel["normal"].is_array() && sel["normal"].size() == 3;
        if (use_n) { want = Vec3d(jn(sel["normal"], 0), jn(sel["normal"], 1), jn(sel["normal"], 2)); if (want.norm() < 1e-9) throw std::runtime_error("'normal' must not be zero"); want.normalize(); }
        struct Cand { int id; Vec3d c; double area; };
        std::vector<Cand> cands;
        for (size_t i = 0; i < faces.size(); ++i) {
            if (faces[i].IsNull()) continue;
            if (use_n) { const Vec3d n = GeometryEngine::face_normal_world(faces[i]); if (n.norm() < 1e-9 || n.normalized().dot(want) < 0.9994) continue; }
            GProp_GProps gp; BRepGProp::SurfaceProperties(faces[i], gp);
            cands.push_back({int(i), GeometryEngine::face_centroid_world(faces[i]), std::abs(gp.Mass())});
        }
        if (cands.empty()) throw std::runtime_error(std::string("'") + k + "': no face of body " + std::to_string(body) + " has that normal");
        const std::string pick = sel.value("pick", std::string());
        auto best = [&](auto key) { return std::max_element(cands.begin(), cands.end(), [&](const Cand& a, const Cand& b) { return key(a) < key(b); })->id; };
        int id = -1;
        if (pick.empty()) { if (cands.size() > 1) throw std::runtime_error(std::string("'") + k + "': " + std::to_string(cands.size()) + " faces match; add \"pick\": max_z|min_z|max_x|min_x|max_y|min_y|largest|smallest"); id = cands[0].id; }
        else if (pick == "max_z") id = best([](const Cand& c) { return c.c.z(); });
        else if (pick == "min_z") id = best([](const Cand& c) { return -c.c.z(); });
        else if (pick == "max_x") id = best([](const Cand& c) { return c.c.x(); });
        else if (pick == "min_x") id = best([](const Cand& c) { return -c.c.x(); });
        else if (pick == "max_y") id = best([](const Cand& c) { return c.c.y(); });
        else if (pick == "min_y") id = best([](const Cand& c) { return -c.c.y(); });
        else if (pick == "largest") id = best([](const Cand& c) { return c.area; });
        else if (pick == "smallest") id = best([](const Cand& c) { return -c.area; });
        else throw std::runtime_error("pick is max_z|min_z|max_x|min_x|max_y|min_y|largest|smallest");
        out[k] = id;
        if (!out.contains("body") && sel.contains("body")) out["body"] = body;   // the verb works on the body the face came from
    }
    return out;
}

// {plane, diameter, x, y, distance, boolean, diameter_expr?, x_expr?, y_expr?, sketch_as?} + bind / as / body_as for the extrude
// The circle counterpart of extrude_rect: a circle of that diameter centred at (x, y) in the sketch plane, its three numbers bound to
// the expressions, extruded. One command instead of ten; every piece an ordinary feature; nothing left behind if a step is refused.
json action_extrude_circle(DesignPanel* panel, const json& params)
{
    if (!params.contains("diameter") || !params["diameter"].is_number()) throw std::runtime_error("extrude_circle needs 'diameter' (mm)");
    const double D = params["diameter"].get<double>();
    const double X = params.contains("x") && params["x"].is_number() ? params["x"].get<double>() : 0.0;
    const double Y = params.contains("y") && params["y"].is_number() ? params["y"].get<double>() : 0.0;
    if (!(D > 0)) throw std::runtime_error("diameter must be > 0");
    if (!params.contains("distance") || !params["distance"].is_number() || !(params["distance"].get<double>() > 0)) throw std::runtime_error("extrude_circle needs 'distance' > 0");
    CadDocument& doc = panel->mcp_doc();
    DesignCanvas* vp = panel->mcp_viewport();
    if (vp == nullptr || vp->is_sketching()) throw std::runtime_error("a sketch is already open: commit or cancel it first");
    const auto saved_features = doc.features;
    const auto saved_variables = doc.variables;
    auto undo_all = [&]() {
        if (vp->is_sketching()) { try { action_sketch_cancel(panel, json::object()); } catch (const std::exception&) {} }
        doc.features = saved_features; doc.variables = saved_variables;
        try { doc.recompute(); } catch (const std::exception&) {}
        panel->mcp_after_change();
    };
    try {
        action_sketch_begin(panel, json{{"plane", params.value("plane", std::string("XY"))}});
        action_sketch_add(panel, json{{"entities", json::array({json{{"type", "circle"}, {"center", json::array({X, Y})}, {"radius", D / 2}}})}});
        json cons = json::array({json{{"type", "diameter"}, {"a", "0"}, {"value", D}}});
        if (std::abs(X) > 1e-9) cons.push_back(json{{"type", "distance"}, {"a", "origin"}, {"b", "0.center"}, {"value", X}, {"orientation", "horizontal"}});
        else cons.push_back(json{{"type", "vertical_points"}, {"a", "origin"}, {"b", "0.center"}});
        if (std::abs(Y) > 1e-9) cons.push_back(json{{"type", "distance"}, {"a", "origin"}, {"b", "0.center"}, {"value", Y}, {"orientation", "vertical"}});
        else cons.push_back(json{{"type", "horizontal_points"}, {"a", "origin"}, {"b", "0.center"}});
        action_sketch_constrain(panel, json{{"atomic", false}, {"constraints", cons}});
        const json c = action_sketch_commit(panel, json::object());
        const int si = c.at("sketch_index").get<int>();
        if (params.contains("sketch_as") && params["sketch_as"].is_string() && !params["sketch_as"].get<std::string>().empty()) doc.features[size_t(si)].name = params["sketch_as"].get<std::string>();
        const std::string de = params.value("diameter_expr", std::string()), xe = params.value("x_expr", std::string()), ye = params.value("y_expr", std::string());
        if (!de.empty() || !xe.empty() || !ye.empty()) {
            const json dims = action_sketch_dimensions(panel, json{{"sketch", si}}).at("dimensions");
            for (const json& d : dims) {
                const double v = d.value("value", 0.0);
                const std::string kind = d.value("kind", std::string());
                std::string e;
                if (kind == "diameter") e = de;
                else if (kind == "distance_x") e = xe;
                else if (kind == "distance_y") e = ye;
                if (e.empty()) continue;
                const json b = action_set_feature_expr(panel, json{{"feature", si}, {"field", "dim:" + std::to_string(d.at("index").get<int>())}, {"expr", e}});
                if (!b.value("ok", false)) throw std::runtime_error("binding a size failed: " + b.value("error", std::string("refused")));
                (void)v;
            }
        }
        json ep = json::object();
        for (const char* k : {"distance", "boolean", "end", "distance2", "taper", "flip"})
            if (params.contains(k)) ep[k] = params[k];
        ep["sketch"] = si;
        json r = action_extrude(panel, ep);
        r["sketch_index"] = si;
        if (r.contains("ok") && !r["ok"].get<bool>()) { undo_all(); }
        return r;
    } catch (...) { undo_all(); throw; }
}

// The headless Text tool: builds the Text sketch feature the GUI dialog makes (sketch -> imported
// regions -> optional extrude) straight from the params, no dialog — typing into the dialog over the
// socket never worked. One undo boundary around the whole verb. Shared vectorisation: vectorise_text.
json action_add_text(DesignPanel* panel, const json& params)
{
    if (!params.contains("text") || !params["text"].is_string())
        throw std::runtime_error("add_text needs 'text' (a string)");
    const std::string text = params["text"].get<std::string>();
    if (text.empty()) throw std::runtime_error("text must not be empty");
    if (text.size() > 200) throw std::runtime_error("text is limited to 200 characters");

    const double height = params.value("height", 6.0);
    if (!(height > 0)) throw std::runtime_error("height must be > 0");
    const std::string font = params.value("font", std::string());

    CadDocument& doc = panel->mcp_doc();
    DesignCanvas* vp = panel->mcp_viewport();
    if (vp == nullptr || vp->is_sketching()) throw std::runtime_error("a sketch is already open: commit or cancel it first");

    // Vectorise BEFORE touching the document, so a bad font / no outline throws clean.
    const ImportRegions regions = vectorise_text(text, font, height);
    if (regions.empty())
        throw std::runtime_error(font.empty()
            ? "could not vectorise the text: missing font or no outline for these glyphs"
            : "could not vectorise the text with font '" + font + "': missing font or no outline for these glyphs");

    // plane_from silently falls back to XY, so reject an unknown plane name up front.
    if (params.contains("plane") && !params.contains("face")) {
        const std::string ps = params["plane"].is_string() ? params["plane"].get<std::string>() : std::string();
        if (ps != "XY" && ps != "XZ" && ps != "YZ" && ps.rfind("datum:", 0) != 0)
            throw std::runtime_error("plane is XY, XZ, YZ or datum:N");
    }
    // Plane or picked face, resolved (read-only) before the checkpoint, like sketch_begin / the dialog.
    SketchPlane pl;
    Vec2d off(0, 0);
    bool on_face = false; int face_body = -1;
    int body_i = -1, face_i = -1; TopoDS_Face fc;
    if (face_of_params(params, doc, body_i, face_i, fc)) {
        pl = CadDocument::text_plane_on_face(fc);
        off = pl.project(GeometryEngine::face_centroid_world(fc), pl.normal);
        on_face = true; face_body = body_i;
    } else {
        pl = plane_from(params, doc);
        off = Vec2d(params.value("x", 0.0), params.value("y", 0.0));
    }

    // Chained extrude params, validated before any mutation.
    const bool has_extrude = params.contains("extrude_distance");
    double d = 0, distance2 = 0;
    BooleanMode mode = BooleanMode::Add;
    ExtrudeEnd end = ExtrudeEnd::Blind;
    if (has_extrude) {
        d = params["extrude_distance"].get<double>();
        if (!(d > 0)) throw std::runtime_error("extrude_distance must be > 0");
        mode = bool_from(params.value("boolean", std::string("union")));
        const std::string end_s = params.value("end", std::string("blind"));
        if (end_s == "two_sided")      { end = ExtrudeEnd::TwoSided; distance2 = params.value("distance2", d); }
        else if (end_s == "symmetric")   end = ExtrudeEnd::Symmetric;
        else if (end_s == "through_all") end = ExtrudeEnd::ThroughAll;
        else if (end_s == "up_to_face")  end = ExtrudeEnd::UpToFace;
        else if (end_s != "blind") throw std::runtime_error("end is blind|two_sided|symmetric|through_all|up_to_face");
    }

    doc.checkpoint();   // one undo boundary around the whole verb
    CadFeature f;
    f.type             = CadFeatureType::Sketch;
    f.name             = panel->mcp_new_feature_name(wxString("Text"));
    f.plane            = pl;
    f.import_offset    = off;
    f.import_on_face   = on_face;
    f.import_face_body = face_body;
    f.imported_regions = regions;
    f.text_string      = text;
    f.text_font        = font;
    f.text_height      = height;
    const int si = doc.append_feature(f);

    int ei = -1;
    if (has_extrude) {
        ei = doc.add_extrude(si, d, /*symmetric*/false, mode, "Extrude");
        CadFeature& fe = doc.features[size_t(ei)];
        fe.extrude_end = end;
        fe.distance2 = distance2;
        const int target = target_body_arg(params, doc);
        if (target >= 0) fe.target_body = target;
    }
    bool ok = doc.recompute();
    if (!ok) { const std::string why = doc.error; doc.undo(); doc.error = why; }
    panel->mcp_after_change();
    json r{{"ok", ok}, {"text_index", si}, {"bodies", int(doc.bodies.size())}, {"error", doc.error}};
    if (ei >= 0) r["extrude_index"] = ei;
    return r;
}

// Memory guard. A command that builds geometry can use hundreds of MB (a helical sweep keeps 100-300 MB of triangulation), and a loop of
// them once took the app to 42 GB and an OOM kill. Past the limit, commands that add or rebuild geometry are refused with the reason;
// reads, undo/redo, new_document, open, save and export keep working so the caller can recover. Limit: ORCA_CAD_MCP_MAX_RSS_MB (default 6144, 0 = off).
long process_rss_mb()
{
    std::ifstream f("/proc/self/status");
    std::string l;
    while (std::getline(f, l)) if (l.rfind("VmRSS:", 0) == 0) return std::atol(l.c_str() + 6) / 1024;
    return -1;
}

void memory_guard(const std::string& method, const CadDocument& doc)
{
    static const long limit = [] { const char* e = std::getenv("ORCA_CAD_MCP_MAX_RSS_MB"); return e ? std::atol(e) : 6144L; }();
    if (limit <= 0 || read_only_method(method) || method == "undo" || method == "redo" || method == "new_document" || method == "open"
        || method == "save" || method == "export" || method == "batch" || method == "suppress" || method.rfind("sketch_", 0) == 0 || method.rfind("ui.", 0) == 0) return;
    const long rss = process_rss_mb();
    if (rss > limit)
        throw std::runtime_error("memory guard: the app is using " + std::to_string(rss) + " MB (limit " + std::to_string(limit)
                                 + " MB, set by ORCA_CAD_MCP_MAX_RSS_MB). Undo, start a new document or restart before building more");
    // The document's own size: a loop that keeps adding bodies or features grows the replay cost with every call (each rebuild replays the
    // whole history) as well as the memory. Past a cap a call that could add more is refused; undo, redo, suppress, new_document and every
    // read still pass, so the caller can always get back under it.
    static const long max_bodies   = [] { const char* e = std::getenv("ORCA_CAD_MCP_MAX_BODIES");   return e ? std::atol(e) : 200L; }();
    static const long max_features = [] { const char* e = std::getenv("ORCA_CAD_MCP_MAX_FEATURES"); return e ? std::atol(e) : 2000L; }();
    if (method == "suppress" || method == "rollback" || method == "set_variable" || method == "set_parameter" || method == "set_feature_expr") return;
    if (max_bodies > 0 && long(doc.bodies.size()) >= max_bodies)
        throw std::runtime_error("size guard: the document has " + std::to_string(doc.bodies.size()) + " bodies (limit " + std::to_string(max_bodies)
                                 + ", ORCA_CAD_MCP_MAX_BODIES). Undo, delete or start a new document before adding more");
    if (max_features > 0 && long(doc.features.size()) >= max_features)
        throw std::runtime_error("size guard: the document has " + std::to_string(doc.features.size()) + " features (limit " + std::to_string(max_features)
                                 + ", ORCA_CAD_MCP_MAX_FEATURES). Undo or start a new document before adding more");
}

// Any verb that adds a feature accepts `bind: {field: expr, ...}` (an expression per field, as set_feature_expr) and `as: "name"`
// (the feature's name): the new feature is bound and named in the same command, so building a parametric part is one command per
// feature instead of three. Applied to the feature the verb added (doc.last_added); a refused binding is listed in `bind_errors`
// and the feature stays. Works inside a batch too (batch calls call_method).
void apply_feature_extras(DesignPanel* panel, const json& params, size_t features_before, size_t bodies_before, json& r)
{
    if (!params.is_object() || (!params.contains("bind") && !params.contains("as") && !params.contains("body_as"))) return;
    CadDocument& doc = panel->mcp_doc();
    if (doc.features.size() <= features_before || doc.last_added < 0 || doc.last_added >= int(doc.features.size())) return;
    const int idx = doc.last_added;
    // `body_as`: names the body the command made (else the body it worked on), the same as rename_body
    if (params.contains("body_as") && params["body_as"].is_string() && !params["body_as"].get<std::string>().empty()) {
        const int nb = int(doc.bodies.size());
        const int body = nb > int(bodies_before) ? nb - 1 : params.contains("body") && params["body"].is_number_integer() ? params["body"].get<int>() : -1;
        if (body >= 0 && body < nb) call_method_core(panel, "rename_body", json{{"body", body}, {"name", params["body_as"]}});
    }
    if (params.contains("as") && params["as"].is_string()) {
        const std::string n = params["as"].get<std::string>();
        if (!n.empty() && n.size() <= 128) { doc.features[size_t(idx)].name = n; panel->mcp_after_change(); }
    }
    if (params.contains("bind") && params["bind"].is_object()) {
        json errs = json::array();
        for (const auto& [field, e] : params["bind"].items()) {
            if (!e.is_string()) { errs.push_back(field + ": the expression must be a string"); continue; }
            const json b = action_set_feature_expr(panel, json{{"feature", idx}, {"field", field}, {"expr", e.get<std::string>()}});
            if (!b.value("ok", false)) errs.push_back(field + ": " + b.value("error", std::string("refused")));
        }
        if (!errs.empty()) r["bind_errors"] = errs;
    }
    r["bound_feature"] = idx;
}

json call_method(DesignPanel* panel, const std::string& method, const json& params)
{
    memory_guard(method, panel->mcp_doc());
    CadDocument& doc = panel->mcp_doc();
    auto bodies_now = [&]() { std::vector<const void*> v; for (const CadBody& b : doc.bodies) v.push_back(b.shape.IsNull() ? nullptr : b.shape.TShape().get()); return v; };
    const size_t nf = doc.features.size();
    const std::vector<const void*> before = bodies_now();
    const json resolved = resolve_face_selectors(panel, params);   // a face given by geometry becomes its id; a refusal throws before anything changed
    // A refused call leaves the document as it was. Several verbs add their feature first and read a parameter afterwards, and a wrong type
    // there throws (nlohmann type_error): the error then arrived with the feature already in the history (found by the fuzz: plane, axis,
    // coordsys). Verbs that change the document checkpoint first, so a change in the undo depth says something was touched; then the
    // features and variables saved here are put back before the error goes out.
    const bool tx = !read_only_method(method) && method != "batch" && method != "undo" && method != "redo" && method != "open" && method != "new_document"
                 && method.rfind("sketch_", 0) != 0 && method.rfind("ui.", 0) != 0 && method != "run_verb" && method != "execute";
    std::vector<CadFeature> saved_features;
    decltype(doc.variables) saved_vars;
    const size_t depth0 = doc.undo_depth();
    const uint64_t checkpoints0 = doc.checkpoint_count;
    if (tx) { saved_features = doc.features; saved_vars = doc.variables; }
    json r;
    try { r = call_method_core(panel, method, resolved); }
    catch (...) {
        // Keyed on checkpoint_count, not on the undo depth: once the stack is full (200 steps) checkpoint() drops the oldest as it adds one, so the
        // depth stops changing and a test on it would stop restoring in any long session. A verb that touches the document checkpoints first; a
        // refusal before that (most junk) changes nothing and must not pay for a rebuild and a GUI refresh (8 s each in a long fuzz session).
        if (tx && doc.checkpoint_count != checkpoints0) {
            doc.features = saved_features; doc.variables = saved_vars;
            if (doc.undo_depth() > depth0) doc.drop_undo_to(depth0);   // the refused call leaves no undo step either
            try { doc.recompute(); } catch (const std::exception&) {}
            panel->mcp_after_change();
        }
        throw;
    }
    if (r.is_object() && r.value("ok", false) && !read_only_method(method)) apply_feature_extras(panel, resolved, nf, before.size(), r);
    if (!r.is_object() || !r.contains("ok") || read_only_method(method) || method.rfind("sketch_", 0) == 0 || method == "batch" || method == "undo" || method == "redo"
        || method == "open" || method == "new_document" || method == "run_verb" || method == "execute")
        return r;
    const std::vector<const void*> after = bodies_now();
    json created = json::array(), changed = json::array();
    for (size_t i = 0; i < after.size(); ++i) {
        if (i >= before.size()) created.push_back(int(i));
        else if (after[i] != before[i]) changed.push_back(int(i));
    }
    json warn = json::array();
    // An edit of a variable or a field rebuilds features that already existed: a reference one of them could not follow
    // (it "may point elsewhere") is what the caller most needs to hear, so those calls report every warning, named by feature.
    const bool edits_existing = method == "set_variable" || method == "set_parameter" || method == "set_feature_expr" || method == "rename_variable"
        || method == "variables_import" || method == "suppress" || method == "move_feature" || method == "rollback";
    for (const auto& w : doc.feature_warnings) {
        if (w.first >= int(nf)) warn.push_back(w.second);
        else if (edits_existing) warn.push_back("feature " + std::to_string(w.first) + ": " + w.second);
    }
    r["delta"] = {{"features_added", int(doc.features.size()) - int(nf)}, {"created_bodies", created}, {"changed_bodies", changed},
                  {"removed_bodies", before.size() > after.size() ? int(before.size() - after.size()) : 0}, {"warnings", warn}};
    return r;
}

json call_method_core(DesignPanel* panel, const std::string& method, const json& params)
{
    if (method == "describe_tools") return describe_tools();
    if (method == "describe_scene") return describe_scene(panel);
    if (method == "query_topology") return query_topology(panel, params);
    if (method == "measure")        return measure(panel, params);
    if (method == "mass_properties") return mass_properties(panel, params);
    if (method == "slice_body")     return slice_body(panel, params);
    if (method == "import_step")    return import_step(panel, params);
    if (method == "import_mesh")    return import_mesh(panel, params);
    if (method == "validate_against") return validate_against(panel, params);
    if (method == "extrude")        return action_extrude(panel, params);
    if (method == "revolve")        return action_revolve(panel, params);
    if (method == "fillet")         return action_fillet(panel, params);
    if (method == "chamfer")        return action_chamfer(panel, params);
    if (method == "hole")           return action_hole(panel, params);
    if (method == "hole_styled")   return action_hole_styled(panel, params);
    if (method == "hole_standard") return action_hole_standard(panel, params);
    if (method == "boolean")        return action_boolean(panel, params);
    if (method == "pattern")        return action_pattern(panel, params);
    if (method == "pattern_on_curve") return action_pattern_on_curve(panel, params);
    if (method == "shell")          return action_shell(panel, params);
    if (method == "rib")            return action_rib(panel, params);
    if (method == "tie_rod")        return action_tie_rod(panel, params);
    if (method == "draft")          return action_draft(panel, params);
    if (method == "mirror")         return action_mirror(panel, params);
    if (method == "sketch_begin")   return action_sketch_begin(panel, params);
    if (method == "sketch_commit")  return action_sketch_commit(panel, params);
    if (method == "sketch_cancel")  return action_sketch_cancel(panel, params);
    if (method == "sketch_edit")    return action_sketch_edit(panel, params);
    if (method == "sketch_add")     return action_sketch_add(panel, params);
    if (method == "sketch_select")  return action_sketch_select(panel, params);
    if (method == "sketch_delete")  return action_sketch_delete(panel, params);
    if (method == "sketch_construction") return action_sketch_construction(panel, params);
    if (method == "sketch_offset")  return action_sketch_offset(panel, params);
    if (method == "sketch_mirror")  return action_sketch_mirror(panel, params);
    if (method == "sketch_describe") return action_sketch_describe(panel, params);
    if (method == "sketch_validate") return action_sketch_validate(panel, params);
    if (method == "sketch_heal")    return action_sketch_heal(panel, params);
    if (method == "sketch_set_value") return action_sketch_set_value(panel, params);
    if (method == "list_verbs")     return action_list_verbs(panel, params);
    if (method == "run_verb")       return action_run_verb(panel, params);
    if (method == "transform")      return action_transform(panel, params);
    if (method == "thicken")        return action_thicken(panel, params);
    if (method == "split")          return action_split(panel, params);
    if (method == "project")        return action_project(panel, params);
    if (method == "delete_face")    return action_delete_face(panel, params);
    if (method == "bridge")         return action_bridge(panel, params);
    if (method == "plane")          return action_plane(panel, params);
    if (method == "ui_option")      return action_ui_option(panel, params);
    if (method == "sketch_constrain") return action_sketch_constrain(panel, params);
    if (method == "extrude_rect")   return action_extrude_rect(panel, params);
    if (method == "extrude_circle") return action_extrude_circle(panel, params);
    if (method == "add_text")       return action_add_text(panel, params);
    if (method == "export")         return action_export(panel, params);
    if (method == "list_commands")  return action_list_commands(panel, params);
    if (method == "execute")        return action_execute(panel, params);
    if (method == "set_parameter") {   // set_variable, plus how much of the model the change rebuilt
        json r = action_set_variable(panel, params);
        const CadDocument& d = panel->mcp_doc();
        r["recomputed"] = d.replay_stats.replayed;
        r["restored"]   = d.replay_stats.restored;
        return r;
    }
    if (method == "rename_variable")   return action_rename_variable(panel, params);
    if (method == "variables_export")  return action_variables_export(panel, params);
    if (method == "variables_import")  return action_variables_import(panel, params);
    if (method == "sketch_dimensions") return action_sketch_dimensions(panel, params);
    if (method == "suppress")          return action_suppress(panel, params);
    if (method == "thread_to_insert")  return action_thread_to_insert(panel, params);
    if (method == "nut_trap")          return action_nut_trap(panel, params);
    if (method == "rename_feature")    return action_rename_feature(panel, params);
    if (method == "move_feature")      return action_move_feature(panel, params);
    if (method == "rollback")          return action_rollback(panel, params);
    if (method == "sweep")          return action_sweep(panel, params);
    if (method == "loft")           return action_loft(panel, params);
    if (method == "thread")         return action_thread(panel, params);
    if (method == "primitive")      return action_primitive(panel, params);
    if (method == "coil")           return action_coil(panel, params);
    if (method == "push_pull")      return action_push_pull(panel, params);
    if (method == "joint_motion")   return action_joint_motion(panel, params);
    if (method == "stitch")         return action_stitch(panel, params);
    if (method == "surface_extend") return action_surface_extend(panel, params);
    if (method == "surface_patch")  return action_surface_patch(panel, params);
    if (method == "sketch_op")      return action_sketch_op(panel, params);
    if (method == "pipe")           return action_pipe(panel, params);
    if (method == "sm_rule" || method == "sm_base" || method == "sm_flange" || method == "sm_contour" || method == "sm_hem"
        || method == "sm_unfold" || method == "sm_refold")
        return action_sheet(panel, method, params);
    if (method == "cut")            return action_cut(panel, params);
    if (method == "save")           return action_save(panel, params);
    if (method == "rename_body")    return action_rename_body(panel, params);
    if (method == "set_body_visible") return action_set_body_visible(panel, params);
    if (method == "isolate_body")   return action_isolate_body(panel, params);
    if (method == "set_body_color" || method == "set_body_opacity") return action_set_body_color(panel, params);
    if (method == "explode")        return action_explode(panel, params);
    if (method == "section_set")    return action_section_set(panel, params);
    if (method == "open")           return action_open(panel, params);
    if (method == "screenshot")     return action_screenshot(panel, params);
    if (method == "undo")           return action_undo(panel, params);
    if (method == "redo")           return action_redo(panel, params);
    if (method == "inspect_design") return action_inspect_design(panel, params);
    if (method == "batch")          return action_batch(panel, params);
    if (method == "new_document")   return action_new_document(panel, params);
    if (method == "sketch3d")       return action_sketch3d(panel, params);
    if (method == "use")            return action_use(panel, params);
    if (method == "axis")           return action_axis(panel, params);
    if (method == "coordsys")       return action_coordsys(panel, params);
    if (method == "helix")          return action_helix(panel, params);
    if (method == "set_variable")     return action_set_variable(panel, params);
    if (method == "set_feature_expr") return action_set_feature_expr(panel, params);
    if (method == "list_fields")      return action_list_fields(panel, params);
    if (method == "surface_extrude")  return action_surface_extrude(panel, params);
    if (method == "surface_revolve")  return action_surface_revolve(panel, params);
    if (method == "thicken_surface")  return action_thicken_surface(panel, params);
    if (method == "surface_offset")   return action_surface_offset(panel, params);
    if (method == "surface_loft")    return action_surface_loft(panel, params);
    if (method == "surface_fill")    return action_surface_fill(panel, params);
    if (method == "mate")          return action_mate(panel, params);
    if (method == "check_interference") return action_check_interference(panel, params);
    if (method == "min_distance")       return action_min_distance(panel, params);
    if (method == "name_dimension")     return action_name_dimension(panel, params);
    if (method == "support_fin")        return action_support_fin(panel, params);
    if (method == "select_topology")    return action_select_topology(panel, params);
    if (method == "sweep_variable")     return action_sweep_variable(panel, params);
    if (method == "analyze_printability") return action_analyze_printability(panel, params);
    if (method == "apply_print_fix") return action_apply_print_fix(panel, params);
    throw MethodNotFound{};
}

// Run one automatic fix: each step goes through the same dispatcher the socket uses (call_method_core),
// so behaviour is identical to a user calling the verb. The first failing step stops the fix, rolls the
// already-applied steps back (features/variables restored, exactly as the atomic verbs and call_method's
// transaction do) and rethrows the verb's message. Returns {ok, applied_label, steps}.
json run_print_fix_impl(DesignPanel* panel, const json& fix)
{
    CadDocument& doc = panel->mcp_doc();
    if (!fix.is_object() || !fix.contains("steps") || !fix["steps"].is_array())
        throw std::runtime_error("the fix has no steps");
    const std::string label = fix.value("label", std::string());
    const auto saved_features = doc.features;
    const auto saved_vars = doc.variables;
    int applied = 0;
    json prev_result = json::object();   // the previous step's result, for {prev.<key>} step chaining
    try {
        for (size_t si = 0; si < fix["steps"].size(); ++si) {
            const json& st = fix["steps"][si];
            if (!st.is_object() || !st.contains("method") || !st["method"].is_string())
                throw std::runtime_error("a fix step has no 'method'");
            const std::string method = st["method"].get<std::string>();
            json params = st.value("params", json::object());
            // Step chaining: replace {prev.<key>} (bare, or embedded in a string) with the previous step's
            // result value for that key. A bare placeholder keeps the number a JSON number; a missing key fails the step.
            if (si > 0) {
                std::function<json(const json&)> subst = [&](const json& v) -> json {
                    if (v.is_string()) {
                        const std::string s = v.get<std::string>();
                        std::string out = s; size_t pos = 0; bool changed = false;
                        while (pos < out.size()) {
                            const size_t p = out.find("{prev.", pos);
                            if (p == std::string::npos) break;
                            const size_t q = out.find('}', p);
                            if (q == std::string::npos) break;
                            const std::string key = out.substr(p + 6, q - (p + 6));
                            if (!prev_result.contains(key))
                                throw std::runtime_error(method + " step references missing previous-result key '" + key + "'");
                            const json& rv = prev_result[key];
                            if (p == 0 && q == out.size() - 1) return rv;   // whole string: number stays a number
                            const std::string rep = rv.is_string() ? rv.get<std::string>()
                                : rv.is_number() ? (std::ostringstream() << rv.get<double>()).str() : rv.dump();
                            out.replace(p, q - p + 1, rep);
                            pos = p + rep.size(); changed = true;
                        }
                        return changed ? json(out) : v;
                    }
                    if (v.is_array()) { json a = v; for (auto& e : a) e = subst(e); return a; }
                    if (v.is_object()) { json o = v; for (auto it = o.begin(); it != o.end(); ++it) it.value() = subst(it.value()); return o; }
                    return v;
                };
                params = subst(params);
            }
            json r;
            try { r = call_method_core(panel, method, params); }
            catch (const MethodNotFound&) { throw std::runtime_error("unknown fix verb: " + method); }
            catch (const std::exception& e) { throw std::runtime_error("fix step " + std::to_string(si + 1) + " of " + std::to_string(fix["steps"].size()) + ": " + e.what()); }
            if (!r.is_object() || !r.value("ok", false))
                throw std::runtime_error("fix step " + std::to_string(si + 1) + " of " + std::to_string(fix["steps"].size()) + " (" + method + " " + params.dump().substr(0, 160) + "): " + r.value("error", std::string("failed")));
            prev_result = r;
            ++applied;
        }
    } catch (...) {
        doc.features = saved_features; doc.variables = saved_vars;
        try { doc.recompute(); } catch (const std::exception&) {}
        throw;
    }
    return json{{"ok", true}, {"applied_label", label}, {"steps", applied}};
}

// apply_print_fix: analyse `body` (rotate identity), pick the first note of `kind` (or `index`) that has
// a fix, run it, and report the note kinds left after a fresh analysis. Refuses when the note has no fix.
json action_apply_print_fix(DesignPanel* panel, const json& params)
{
    CadDocument& doc = panel->mcp_doc();
    const int b = params.contains("body") && params["body"].is_string() ? body_by_name(doc, params["body"].get<std::string>()) : params.value("body", 0);
    const std::string kind = params.value("kind", std::string());
    const int index = params.value("index", -1);
    if (kind.empty() && index < 0) throw std::runtime_error("apply_print_fix needs 'kind' (note kind) or 'index' (note index)");
    const json an = action_analyze_printability(panel, json{{"body", b}});
    const json& notes = an["notes"];
    int target = -1;
    if (index >= 0) { if (index < int(notes.size())) target = index; }
    else { for (size_t i = 0; i < notes.size(); ++i) if (notes[i].value("kind", std::string()) == kind) { target = int(i); break; } }
    if (target < 0) throw std::runtime_error(index >= 0 ? "no note at that index" : "no note of kind '" + kind + "'");
    const json& n = notes[size_t(target)];
    const bool alt = params.value("alt", 0) == 1;
    const char* fkey = alt ? "fix2" : "fix";
    if (!n.contains(fkey) || !n[fkey].is_object())
        throw std::runtime_error("note '" + n.value("kind", std::string()) + "' has no automatic " + (alt ? "alternative " : "") + "fix");
    const json r = run_print_fix_impl(panel, n[fkey]);
    const json an2 = action_analyze_printability(panel, json{{"body", b}});
    json remaining = json::array();
    std::set<std::string> seen;
    for (const json& nn : an2["notes"]) { const std::string k = nn.value("kind", std::string()); if (seen.insert(k).second) remaining.push_back(k); }
    json out = r;
    out["remaining"] = std::move(remaining);
    return out;
}

// Why `method` may not run now ("" = it may). Methods that only LOOK always may. Everything else changes the document
// or the live sketch, and must not do it under a GUI editor, a sketch session it does not own, or a rebuild in
// progress (the GUI's worker thread holds the document then).
std::string refuse_reason(DesignPanel* panel, const std::string& method, const json& params)
{
    if (read_only_method(method)) return "";
    // a sketch-mode verb (a relation, a drawing tool) works ON the open sketch, like the sketch_* methods do
    bool sketchish = method.rfind("sketch_", 0) == 0;
    if (method == "run_verb" && params.is_object() && params.contains("verb") && params["verb"].is_string()) {
        const std::string id = params["verb"].get<std::string>();
        for (int i = 0; i < kOfferVerbCount; ++i) if (id == kOfferVerbs[i].id && kOfferVerbs[i].sketch_mode) sketchish = true;
    }
    std::string why;
    return panel->mcp_busy(sketchish, why) ? "Design tab busy: " + why : std::string();
}

// ---- is the UI thread still answering, and what was it doing? --------------------------------------------------------
// Every MCP method runs on the UI thread, so a slow one freezes the window. GNOME offers "Wait / Force Quit" after about 5 s,
// and the kill that follows leaves no log line, no core and no kernel message. So each call is logged with its duration, the
// call in flight is remembered (a batch names the command it is on), and a watchdog thread says what was running when the
// UI stopped answering, with the thread's kernel state and, on Linux, its stack. The watchdog makes no wx calls: it only
// reads a clock that a timer on the UI thread keeps fresh.
struct InFlight {
    std::mutex m;
    std::string method, step;
    std::chrono::steady_clock::time_point since;
};
InFlight g_inflight;
std::atomic<int64_t> g_ui_alive_ms{0};   // last time the UI thread's timer fired

int64_t steady_ms()
{
    return std::chrono::duration_cast<std::chrono::milliseconds>(std::chrono::steady_clock::now().time_since_epoch()).count();
}

void inflight_step(const std::string& step)
{
    std::lock_guard<std::mutex> l(g_inflight.m);
    g_inflight.step = step;
}

// handle_on_main() with the call remembered while it runs and logged when it ends (slow ones as a warning).
std::string handle_on_main(const std::string& method, const json& params, const json& id);
std::string timed_handle(const std::string& method, const json& params, const json& id)
{
    struct Scope {
        explicit Scope(const std::string& m) {
            std::lock_guard<std::mutex> l(g_inflight.m);
            g_inflight.method = m; g_inflight.step.clear(); g_inflight.since = std::chrono::steady_clock::now();
        }
        ~Scope() {
            std::lock_guard<std::mutex> l(g_inflight.m);
            g_inflight.method.clear(); g_inflight.step.clear();
        }
    } scope(method);
    const auto t0 = std::chrono::steady_clock::now();
    std::string reply = handle_on_main(method, params, id);
    const auto ms = std::chrono::duration_cast<std::chrono::milliseconds>(std::chrono::steady_clock::now() - t0).count();
    std::string what = method;
    if (method == "batch" && params.is_object() && params.contains("commands") && params["commands"].is_array())
        what += " (" + std::to_string(params["commands"].size()) + " commands)";
    if (ms >= 2000) BOOST_LOG_TRIVIAL(warning) << "MCP: " << what << " took " << ms << " ms on the UI thread (" << reply.size() << " bytes)";
    else            BOOST_LOG_TRIVIAL(info)    << "MCP: " << what << " " << ms << " ms (" << reply.size() << " bytes)";
    return reply;
}

#ifdef __linux__
long      g_main_tid = 0;
pthread_t g_main_pthread{};
int       g_stall_fd = -1;
int       g_stall_sig = 0;
// Async-signal-safe enough for a diagnostic: backtrace() is primed once at install time so it does not allocate here.
void stall_stack_handler(int) { void* f[40]; const int n = backtrace(f, 40); if (g_stall_fd >= 0) backtrace_symbols_fd(f, n, g_stall_fd); }

std::string proc_text(const std::string& path)
{
    std::ifstream in(path);
    std::string t;
    std::getline(in, t);
    return t;
}
#endif

class UiBeat : public wxTimer {
public:
    void Notify() override { g_ui_alive_ms = steady_ms(); }
};

// MCP work for the UI thread goes through this FIFO, one call per timer tick, instead of one wxApp::CallAfter per call.
// wx drains its whole pending-event list before it returns to the GTK main loop, and a client (or four) that sends the next
// call as soon as it has the last reply refills that list as fast as it empties: timers, repaints and the user's keys and
// mouse then wait for as long as the flood lasts, and the window is "not responding". A tick per call leaves the loop a turn
// in between, at a cost of about a millisecond a call.
class MainPump : public wxTimer {
public:
    void post(std::function<void()> f)
    {
        bool kick;
        { std::lock_guard<std::mutex> l(m_m); m_q.push_back(std::move(f)); kick = !m_armed; m_armed = true; }
        if (kick) wxGetApp().CallAfter([this] { StartOnce(1); });   // a wxTimer is started on the UI thread
    }
    void Notify() override
    {
        std::function<void()> f;
        bool more;
        {
            std::lock_guard<std::mutex> l(m_m);
            if (m_q.empty()) { m_armed = false; return; }
            f = std::move(m_q.front()); m_q.pop_front(); more = !m_q.empty(); if (!more) m_armed = false;
        }
        if (more) StartOnce(1);
        f();
    }
private:
    std::mutex m_m;
    std::deque<std::function<void()>> m_q;
    bool m_armed{false};   // a tick is already scheduled
};
MainPump* g_main_pump = nullptr;   // created on the UI thread by install_ui_watchdog()

void ui_watchdog()
{
    bool reported = false;
    int64_t next_report = 0, worst = 0;
    for (;;) {
        std::this_thread::sleep_for(std::chrono::seconds(1));
        const int64_t now = steady_ms(), silent = now - g_ui_alive_ms.load();
        if (silent < 5000) {
            if (reported) BOOST_LOG_TRIVIAL(warning) << "UI: the main thread answers again (it was silent for about " << worst / 1000 << " s)";
            reported = false; worst = 0;
            continue;
        }
        worst = std::max(worst, silent);
        if (reported && now < next_report) continue;
        std::string what = "no MCP call in flight";
        {
            std::lock_guard<std::mutex> l(g_inflight.m);
            if (!g_inflight.method.empty())
                what = "MCP call in flight: " + g_inflight.method + (g_inflight.step.empty() ? "" : " [" + g_inflight.step + "]")
                     + ", running for " + std::to_string(std::chrono::duration_cast<std::chrono::seconds>(std::chrono::steady_clock::now() - g_inflight.since).count()) + " s";
        }
        std::string kernel;
#ifdef __linux__
        const std::string tid = std::to_string(g_main_tid);
        const std::string stat = proc_text("/proc/self/task/" + tid + "/stat");
        const size_t rp = stat.rfind(')');
        kernel = "; main thread state " + (rp != std::string::npos && rp + 2 < stat.size() ? std::string(1, stat[rp + 2]) : std::string("?"))
               + " (R running, S/D waiting), waiting in " + proc_text("/proc/self/task/" + tid + "/wchan");
#endif
        BOOST_LOG_TRIVIAL(warning) << "UI: the main thread has not answered for " << silent / 1000 << " s; " << what << kernel;
#ifdef __linux__
        if (!reported && g_stall_fd >= 0 && g_stall_sig > 0) {   // the stack, once per stall
            const off_t from = ::lseek(g_stall_fd, 0, SEEK_END);
            ::pthread_kill(g_main_pthread, g_stall_sig);
            std::this_thread::sleep_for(std::chrono::milliseconds(300));
            char buf[4096];
            const ssize_t n = from >= 0 ? ::pread(g_stall_fd, buf, sizeof(buf) - 1, from) : -1;
            if (n > 0) { buf[n] = 0; BOOST_LOG_TRIVIAL(warning) << "UI: main thread stack (resolve with addr2line -f -C -e orca-slicer):\n" << buf; }
            else       BOOST_LOG_TRIVIAL(warning) << "UI: the main thread did not run the stack handler (blocked in the kernel or with signals masked)";
        }
#endif
        reported = true; next_report = now + 30000;
    }
}

// Called once, on the UI thread.
void install_ui_watchdog()
{
    g_ui_alive_ms = steady_ms();
    (new UiBeat)->Start(1000);   // leaked on purpose: it lives as long as the application
    g_main_pump = new MainPump;  // likewise
#ifdef __linux__
    g_main_tid = long(::syscall(SYS_gettid));
    g_main_pthread = ::pthread_self();
    g_stall_sig = SIGRTMIN + 4;   // glibc keeps the first few real-time signals for itself
    const std::string path = "/tmp/orca-cad-stall-" + std::to_string(::getpid()) + ".txt";
    g_stall_fd = ::open(path.c_str(), O_RDWR | O_CREAT | O_APPEND | O_CLOEXEC, 0600);
    if (g_stall_fd >= 0) ::unlink(path.c_str());   // the watchdog reads the stack back through the fd and logs it: nothing is left in /tmp
    void* prime[1]; (void) ::backtrace(prime, 1);
    struct sigaction sa{};
    sa.sa_handler = stall_stack_handler;
    sa.sa_flags = SA_RESTART;
    ::sigemptyset(&sa.sa_mask);
    if (g_stall_fd < 0 || ::sigaction(g_stall_sig, &sa, nullptr) != 0) g_stall_sig = 0;
#endif
    std::thread(ui_watchdog).detach();
}

// Dispatch one parsed request ON THE MAIN THREAD. Returns a JSON-RPC reply string.
std::string handle_on_main(const std::string& method, const json& params, const json& id)
{
    // The panel is built on first use, and in a headless session nobody clicks the tab that
    // would build it -- so build it here rather than refusing. Safe: this runs on the main
    // thread (see the CallAfter that dispatches us).
    DesignPanel* panel = DesignPanel::ensure();
    if (!panel)
        return rpc_error(id, -32001, "Design panel not ready");
    // A project opened without ever showing the Design tab has its recipe only in the Model;
    // load it, as showing the tab would, before anything reads or writes the document.
    panel->hydrate_from_model();

    if (const std::string why = refuse_reason(panel, method, params); !why.empty())
        return rpc_error(id, -32002, why, busy_data(why));

    // Stale-id guard, checked here rather than in each handler.
    //
    // Global face and edge ids are indices into TopExp::MapShapes, valid only against the
    // topology that produced them. Every dress-up rewrites those maps, so the natural way to
    // drive this socket — read the scene once, then issue several operations — silently
    // addresses the WRONG edge on every call after the first. Measured on a box: four chamfers
    // with ids re-read each time remove 0.400/0.397/0.397/0.395 mm3; the same four with ids
    // captured up front remove 0.400/0.008/0.397/0.280. Neither run errors, because a stale id
    // still resolves to a real edge — just not the one that was asked for.
    //
    // So a caller may pass back the "generation" it got from describe_scene or query_topology,
    // and a mismatch is refused instead of silently obeyed. Optional by design: omitting it
    // keeps every existing script working exactly as before, and supplying it is what buys the
    // guarantee. One check at the dispatcher rather than one per handler, so a method added
    // later cannot forget it.
    //
    // The type check is not decoration: this runs OUTSIDE the try below, and a bare
    // get<uint64_t>() on `"generation": "x"` throws nlohmann::type_error straight out of
    // the CallAfter lambda that invoked us — through a wx event loop, which does not catch,
    // so the whole GUI went down on one malformed line. Refuse it as a parameter error.
    if (params.is_object() && params.contains("generation")) {
        if (!params["generation"].is_number_unsigned())
            return rpc_error(id, -32602, "generation must be an unsigned integer");
        const uint64_t want = params["generation"].get<uint64_t>();
        const uint64_t have = panel->mcp_doc().topo_generation;
        if (want != have)
            return rpc_error(id, -32010,
                "stale face/edge ids: they were read at generation " + std::to_string(want)
                + " but the model is now at " + std::to_string(have)
                + ". Re-read query_topology and use the new ids — the old ones still name real "
                  "edges, just not the ones you measured.");
    }

    try {
        return rpc_result(id, call_method(panel, method, params));
    } catch (const MethodNotFound&) {
        return rpc_error(id, -32601, "Unknown method: " + method);
    } catch (const Standard_Failure& ex) {   // derives from std::exception, so it comes first
        return rpc_error(id, -32000, std::string("OCCT: ") + (*ex.what() ? ex.what() : "failure"));
    } catch (const std::exception& ex) {
        return rpc_error(id, -32000, ex.what());
    }
}

std::string dispatch_once(const std::string& method, const json& params, const json& id);

// Background jobs (async:true), the newest 50 kept.
struct McpJob { std::string method, reply; unsigned seq{0}; bool done{false}; std::chrono::steady_clock::time_point t0, t_end; };
std::mutex g_jobs_mtx;
std::map<std::string, McpJob> g_jobs;
unsigned g_job_seq = 0;

// Marshal a request to the main thread and block (with a timeout) for the reply.
std::string dispatch_request(const std::string& line)
{
    // Nesting is bounded BEFORE parsing: copying or destroying a document a few hundred thousand levels deep recurses
    // off the end of the thread's stack, and the app dies. No real request nests past a handful of levels.
    {
        int depth = 0; bool in_str = false;
        for (size_t i = 0; i < line.size(); ++i) {
            const char c = line[i];
            if (in_str) { if (c == '\\') ++i; else if (c == '"') in_str = false; }
            else if (c == '"') in_str = true;
            else if (c == '[' || c == '{') { if (++depth > 64) return rpc_error(nullptr, -32600, "request nests deeper than 64 levels"); }
            else if (c == ']' || c == '}') --depth;
        }
    }
    json req;
    try { req = json::parse(line); }
    catch (const std::exception& ex) { return rpc_error(nullptr, -32700, std::string("parse error: ") + ex.what()); }

    // A request that parses but is not shaped like one ({"method": 5}, a bare number, ...) must be refused, not thrown:
    // this runs on a detached client thread, where an escaping exception is std::terminate.
    if (!req.is_object()) return rpc_error(nullptr, -32600, "a request must be a JSON object");
    json id = req.contains("id") ? req["id"] : json(nullptr);
    if (!req.contains("method") || !req["method"].is_string()) return rpc_error(id, -32600, "'method' must be a string");
    std::string method = req["method"].get<std::string>();
    json params        = req.contains("params") ? req["params"] : json::object();
    if (method.empty()) return rpc_error(id, -32600, "missing method");
    // Optional per-launch secret: when ORCA_CAD_MCP_TOKEN is set every request must carry it as "token". The socket's
    // 0600 mode already keeps other users out; this also keeps out other processes of the same user that were not told.
    if (const char* tok = std::getenv("ORCA_CAD_MCP_TOKEN"); tok && *tok && (req.contains("token") && req["token"].is_string() ? req["token"].get<std::string>() : std::string()) != tok)
        return rpc_error(id, -32003, "unauthorized: this app was launched with ORCA_CAD_MCP_TOKEN; send it as \"token\"");
    // A transient refusal (a rebuild in progress) is waited out here, on the client's own thread, never on the UI thread.
    if (method.rfind("ui.", 0) == 0 && method != "ui.screenshot") {
        if (const char* on = std::getenv("ORCA_CAD_MCP_UI"); on == nullptr || std::string(on) != "1")   // synthetic input is for test rigs, not for every agent on the socket
            return rpc_error(id, -32601, "the ui.* test drivers are off: start the app with ORCA_CAD_MCP_UI=1");
        try { return json{{"jsonrpc", "2.0"}, {"id", id}, {"result", ui_dispatch(method, params)}}.dump(); }
        catch (const std::exception& ex) { return rpc_error(id, -32000, ex.what()); }
    }
    if (method == "ui.screenshot") method = "screenshot";
    // Long operations: {"async": true} in the params answers at once with a job id and runs the call in the background;
    // job_status {job} says running or done and carries the reply when it is. These two are answered here, on the client's own
    // thread, so they respond even while the UI thread is busy with the job. (Progress is elapsed time only: the kernel
    // reports none from inside a rebuild.)
    if (method == "job_status") {
        const std::string jid = params.value("job", std::string());
        std::lock_guard<std::mutex> lk(g_jobs_mtx);
        auto it = g_jobs.find(jid);
        if (it == g_jobs.end()) return rpc_error(id, -32000, "no such job '" + jid + "' (the last 50 are kept)");
        const double el = std::chrono::duration<double>((it->second.done ? it->second.t_end : std::chrono::steady_clock::now()) - it->second.t0).count();
        json res{{"job", jid}, {"method", it->second.method}, {"state", it->second.done ? "done" : "running"}, {"elapsed_s", el}};
        if (it->second.done) { try { res["reply"] = json::parse(it->second.reply); } catch (const std::exception&) { res["reply"] = it->second.reply; } }
        return json{{"jsonrpc", "2.0"}, {"id", id}, {"result", res}}.dump();
    }
    if (params.is_object() && params.value("async", false)) {
        json inner = params; inner.erase("async");
        std::string jid;
        {
            std::lock_guard<std::mutex> lk(g_jobs_mtx);
            jid = "j" + std::to_string(++g_job_seq);
            McpJob j; j.method = method; j.seq = g_job_seq; j.t0 = std::chrono::steady_clock::now();
            g_jobs[jid] = j;
            while (g_jobs.size() > 50) { auto old = g_jobs.begin(); for (auto q = g_jobs.begin(); q != g_jobs.end(); ++q) if (q->second.seq < old->second.seq) old = q; g_jobs.erase(old); }
        }
        std::thread([jid, method, inner, id]() {
            std::string r;
            try { r = dispatch_once(method, inner, id); } catch (...) { r = rpc_error(id, -32000, "internal error"); }
            std::lock_guard<std::mutex> lk(g_jobs_mtx);
            auto it = g_jobs.find(jid);
            if (it != g_jobs.end()) { it->second.reply = std::move(r); it->second.t_end = std::chrono::steady_clock::now(); it->second.done = true; }
        }).detach();
        return json{{"jsonrpc", "2.0"}, {"id", id}, {"result", json{{"job", jid}, {"state", "running"}, {"poll", "job_status {job}"}}}}.dump();
    }
    const auto t0 = std::chrono::steady_clock::now();
    for (;;) {
        std::string r = dispatch_once(method, params, id);
        if (r.find("\"transient\":true") == std::string::npos || std::chrono::steady_clock::now() - t0 > std::chrono::seconds(15)) return r;
        std::this_thread::sleep_for(std::chrono::milliseconds(100));
    }
}

std::string dispatch_once(const std::string& method, const json& params, const json& id)
{
    auto prom = std::make_shared<std::promise<std::string>>();
    auto fut  = prom->get_future();
    // 0 = queued, 1 = running, 2 = abandoned. A request that timed out while still QUEUED must
    // never run: the client has been told it failed, and a retry would otherwise apply it twice.
    auto state = std::make_shared<std::atomic<int>>(0);
    // Nothing may escape this lambda. It is invoked by the wx event loop, which has no
    // handler of its own, so an escaping exception is std::terminate — the socket would
    // become a way for any client to kill the application. handle_on_main() catches what
    // it knows about; this catches what it does not, and still answers the caller.
    auto run = [prom, state, method, params, id]() {
        int queued = 0;
        if (!state->compare_exchange_strong(queued, 1)) return;   // abandoned by a timeout
        try {
            prom->set_value(timed_handle(method, params, id));
        } catch (const std::exception& ex) {
            prom->set_value(rpc_error(id, -32000, std::string("internal error: ") + ex.what()));
        } catch (...) {
            prom->set_value(rpc_error(id, -32000, "internal error: unknown exception"));
        }
    };
    if (g_main_pump != nullptr) g_main_pump->post(std::move(run));   // one call per event-loop turn
    else                        wxGetApp().CallAfter(std::move(run));
    if (fut.wait_for(std::chrono::seconds(15)) != std::future_status::ready) {
        int queued = 0;
        if (state->compare_exchange_strong(queued, 2))
            return rpc_error(id, -32000, "main-thread timeout: the command was NOT run");
        // Already running: it will finish, so wait for its real answer rather than report a
        // failure for a command that is in fact being applied.
        fut.wait();
    }
    return fut.get();
}

// Read newline-delimited requests off one client connection until EOF. A line may not grow
// past kMaxLine: a client that never sends a newline would otherwise grow this buffer until the
// process runs out of memory.
void serve_client(int cfd)
{
    constexpr size_t kMaxLine = 16u << 20;   // 16 MB — far above any real request
    std::string buf;
    char chunk[4096];
    for (;;) {
        ssize_t n = ::read(cfd, chunk, sizeof(chunk));
        if (n <= 0) break;
        buf.append(chunk, size_t(n));
        if (buf.size() > kMaxLine && buf.find('\n') == std::string::npos) {
            BOOST_LOG_TRIVIAL(error) << "MCP: request line over " << kMaxLine << " bytes; closing the connection";
            return;
        }
        size_t nl;
        while ((nl = buf.find('\n')) != std::string::npos) {
            std::string line = buf.substr(0, nl);
            buf.erase(0, nl + 1);
            if (line.empty()) continue;
            std::string reply;
            try { reply = dispatch_request(line); }
            catch (...) { reply = rpc_error(nullptr, -32603, "internal error"); }   // a client thread must never throw
            reply.push_back('\n');
            // Never a bare write(): a client that hangs up between its request and our
            // reply raises SIGPIPE, whose default action kills the process — so closing
            // a socket mid-call would take the GUI with it.
#ifdef MSG_NOSIGNAL
            if (::send(cfd, reply.data(), reply.size(), MSG_NOSIGNAL) < 0) return;
#else
            if (::write(cfd, reply.data(), reply.size()) < 0) return;   // SO_NOSIGPIPE set at accept
#endif
        }
    }
}

// Where the socket lives, for the exit handler.
std::string g_sock_path;

void remove_socket_at_exit()
{
    struct stat st{};
    if (!g_sock_path.empty() && ::lstat(g_sock_path.c_str(), &st) == 0 && S_ISSOCK(st.st_mode))
        ::unlink(g_sock_path.c_str());
}

void server_thread(std::string sock_path)
{
    // Clear a stale socket from an earlier run — and ONLY a socket. ORCA_CAD_MCP names a path,
    // and unlinking it unconditionally deleted whatever file that path happened to be.
    {
        struct stat st{};
        if (::lstat(sock_path.c_str(), &st) == 0) {
            if (!S_ISSOCK(st.st_mode)) {
                BOOST_LOG_TRIVIAL(error) << "MCP: " << sock_path << " exists and is not a socket; refusing to replace it";
                return;
            }
            // A socket that still answers belongs to a running process: never take its path over.
            const int probe = ::socket(AF_UNIX, SOCK_STREAM, 0);
            if (probe >= 0) {
                sockaddr_un pa{};
                pa.sun_family = AF_UNIX;
                std::strncpy(pa.sun_path, sock_path.c_str(), sizeof(pa.sun_path) - 1);
                const bool live = ::connect(probe, reinterpret_cast<sockaddr*>(&pa), sizeof(pa)) == 0;
                ::close(probe);
                if (live) {
                    BOOST_LOG_TRIVIAL(warning) << "MCP: " << sock_path << " is in use by another process; not listening";
                    return;
                }
            }
            ::unlink(sock_path.c_str());
        }
    }
    int sfd = ::socket(AF_UNIX, SOCK_STREAM, 0);
    if (sfd < 0) { BOOST_LOG_TRIVIAL(error) << "MCP: socket() failed"; return; }

    sockaddr_un addr{};
    addr.sun_family = AF_UNIX;
    std::strncpy(addr.sun_path, sock_path.c_str(), sizeof(addr.sun_path) - 1);
    // The socket is the full CAD command surface, including import_step on absolute paths.
    // It lands in a world-writable directory by default (/tmp), so its access control is
    // its file mode and nothing else — leaving that to the ambient umask means any local
    // process may drive the modeller. umask around bind() makes it 0600 with no window in
    // which a wider mode exists; the chmod afterwards covers platforms that do not apply
    // umask to sockets.
    const mode_t old_umask = ::umask(0177);
    const int bind_rc = ::bind(sfd, reinterpret_cast<sockaddr*>(&addr), sizeof(addr));
    ::umask(old_umask);
    if (bind_rc < 0) {
        BOOST_LOG_TRIVIAL(error) << "MCP: bind() failed on " << sock_path;
        ::close(sfd); return;
    }
    if (::chmod(sock_path.c_str(), S_IRUSR | S_IWUSR) < 0) {
        BOOST_LOG_TRIVIAL(error) << "MCP: cannot restrict " << sock_path << " to the owner; refusing to listen";
        ::close(sfd); ::unlink(sock_path.c_str()); return;
    }
    if (::listen(sfd, 8) < 0) { BOOST_LOG_TRIVIAL(error) << "MCP: listen() failed"; ::close(sfd); return; }
    g_sock_path = sock_path;
    std::atexit(remove_socket_at_exit);   // do not leave the socket file behind
    BOOST_LOG_TRIVIAL(info) << "MCP control listening on " << sock_path;

    for (;;) {
        int cfd = ::accept(sfd, nullptr, nullptr);
        if (cfd < 0) continue;
        // The watchdog reports the call a client has in flight: until one connects there is nothing for it to report. It is a wx timer, so it
        // is installed on the UI thread; a call that arrives first is dispatched through wxApp::CallAfter, which is what it falls back to.
        static std::once_flag watchdog_once;
        std::call_once(watchdog_once, [] { wxGetApp().CallAfter([] { install_ui_watchdog(); }); });
#if !defined(MSG_NOSIGNAL) && defined(SO_NOSIGPIPE)
        const int on = 1;                                   // macOS/BSD equivalent of MSG_NOSIGNAL
        ::setsockopt(cfd, SOL_SOCKET, SO_NOSIGPIPE, &on, sizeof(on));
#endif
        static std::atomic<int> clients{0};
        if (clients.load() >= 8) { ::close(cfd); continue; }   // a runaway client must not exhaust threads
        ++clients;
        std::thread([cfd]() { serve_client(cfd); ::close(cfd); --clients; }).detach();
    }
}

// Optional TCP listener on 127.0.0.1 for MCP clients that cannot open a Unix socket (the Assistant pane's Settings, port 0 = off).
// Same line-delimited JSON-RPC and the same ORCA_CAD_MCP_TOKEN check as the socket. Loopback only, by design: any local
// process can reach it, which is the trade a single-user PC accepts; it is never bound to another interface.
void tcp_server_thread(int port)
{
    const int sfd = ::socket(AF_INET, SOCK_STREAM, 0);
    if (sfd < 0) { BOOST_LOG_TRIVIAL(error) << "MCP: tcp socket() failed"; return; }
    const int one = 1;
    // NOLINTNEXTLINE(misc-include-cleaner): POSIX socket constants; <sys/socket.h> is included (the check wants a glibc-internal header)
    ::setsockopt(sfd, SOL_SOCKET, SO_REUSEADDR, &one, sizeof(one));
    sockaddr_in addr{};
    addr.sin_family      = AF_INET;
    addr.sin_addr.s_addr = htonl(INADDR_LOOPBACK);
    addr.sin_port        = htons(static_cast<uint16_t>(port));
    if (::bind(sfd, reinterpret_cast<sockaddr*>(&addr), sizeof(addr)) < 0 || ::listen(sfd, 8) < 0) {
        BOOST_LOG_TRIVIAL(error) << "MCP: cannot listen on 127.0.0.1:" << port;
        ::close(sfd); return;
    }
    BOOST_LOG_TRIVIAL(info) << "MCP control listening on 127.0.0.1:" << port;
    for (;;) {
        const int cfd = ::accept(sfd, nullptr, nullptr);
        if (cfd < 0) continue;
        static std::once_flag watchdog_once;
        std::call_once(watchdog_once, [] { wxGetApp().CallAfter([] { install_ui_watchdog(); }); });
#if !defined(MSG_NOSIGNAL) && defined(SO_NOSIGPIPE)
        ::setsockopt(cfd, SOL_SOCKET, SO_NOSIGPIPE, &one, sizeof(one));
#endif
        static std::atomic<int> clients{0};
        if (clients.load() >= 8) { ::close(cfd); continue; }
        ++clients;
        std::thread([cfd]() { serve_client(cfd); ::close(cfd); --clients; }).detach();
    }
}

} // namespace

// Public entry for the panel's Fix button; the implementation lives with the other verbs in the anonymous namespace.
json run_print_fix(DesignPanel* panel, const json& fix) { return run_print_fix_impl(panel, fix); }

std::string print_check_summary(DesignPanel* panel, int body, bool& clean, bool warnings_only, std::vector<PrintNote>* pins)
{
    const json r = action_analyze_printability(panel, json{{"body", body}});
    if (pins) build_print_pins(r.at("notes"), warnings_only, pins);
    std::vector<std::string> msgs;
    std::set<std::string> kinds;
    for (const json& w : r.at("warnings")) msgs.push_back(w.get<std::string>());
    if (!warnings_only) for (const json& s : r.at("suggestions")) {
        const std::string k = s.value("kind", std::string());
        if (!kinds.insert(k).second) continue;   // one line per kind
        msgs.push_back(k + ": " + s.value("why", std::string()));
    }
    clean = msgs.empty();
    std::string out;
    for (size_t i = 0; i < msgs.size() && i < 2; ++i) out += (i ? " | " : "") + (msgs[i].size() > 100 ? msgs[i].substr(0, 97) + "..." : msgs[i]);   // the status line is two or three lines tall
    if (msgs.size() > 2) out += " (+" + std::to_string(msgs.size() - 2) + " more: analyze_printability lists all)";
    return out;
}

std::string mcp_socket_path()
{
    const char* env = std::getenv("ORCA_CAD_MCP");
    if (env && (std::strcmp(env, "0") == 0 || std::strcmp(env, "off") == 0)) return {};
    return (!env || !*env || std::strcmp(env, "1") == 0) ? "/tmp/orca-cad-mcp.sock" : env;
}

void start_mcp_control_if_enabled()
{
    // On by default (the Design tab must be enabled to get here); ORCA_CAD_MCP=0|off opts out.
    const std::string path = mcp_socket_path();
    if (path.empty()) return;
    static bool started = false;
    if (started) return;
    started = true;
    std::thread(server_thread, path).detach();
    const int port = std::atoi(wxGetApp().app_config->get("llm_mcp_port").c_str());
    if (port > 0 && port < 65536) std::thread(tcp_server_thread, port).detach();
}

}} // namespace Slic3r::GUI

#else  // _WIN32

namespace Slic3r { namespace GUI {
void start_mcp_control_if_enabled() {}   // ponytail: no Windows transport yet
std::string mcp_socket_path() { return {}; }
}}

#endif
