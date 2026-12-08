#include "slic3r/GUI/CAD/DesignQuotes.hpp"

#include "slic3r/GUI/Camera.hpp"
#include "slic3r/GUI/ImGuiWrapper.hpp"
#include "libslic3r/AABBMesh.hpp"

#include <imgui/imgui.h>

#include <algorithm>
#include <array>
#include <cmath>
#include <cstddef>
#include <cstdio>
#include <cstdlib>
#include <limits>
#include <string>
#include <vector>

namespace Slic3r { namespace GUI {

namespace {

constexpr double kPi = 3.14159265358979323846;

// World to canvas pixels, refusing a point behind the eye (it would come back mirrored).
struct Projector {
    Eigen::Matrix4d     to_clip;
    std::array<int, 4>  vp;
    Vec3d               eye;

    explicit Projector(const Camera& cam)
        : to_clip(cam.get_projection_matrix().matrix() * cam.get_view_matrix().matrix()), vp(cam.get_viewport()), eye(cam.get_position()) {}

    // For a body drawn through a rigid display Move: points stay in the body's own frame, and so does the eye (facing, occlusion).
    Projector moved(const Transform3d& xf) const
    {
        Projector p = *this;
        p.to_clip = to_clip * xf.matrix();
        p.eye     = xf.inverse() * eye;
        return p;
    }

    bool operator()(const Vec3d& w, ImVec2& out) const
    {
        const Eigen::Vector4d clip = to_clip * w.homogeneous();
        if (clip.w() <= 1e-9) return false;
        const Vec3d ndc = clip.head<3>() / clip.w();
        out = ImVec2(float(vp[0] + (ndc.x() * 0.5 + 0.5) * vp[2]), float(vp[1] + (1.0 - (ndc.y() * 0.5 + 0.5)) * vp[3]));
        return true;
    }
};

ImVec2 operator+(ImVec2 a, ImVec2 b) { return ImVec2(a.x + b.x, a.y + b.y); }
ImVec2 operator-(ImVec2 a, ImVec2 b) { return ImVec2(a.x - b.x, a.y - b.y); }
ImVec2 operator*(ImVec2 a, float k) { return ImVec2(a.x * k, a.y * k); }
float  len(ImVec2 a) { return std::sqrt(a.x * a.x + a.y * a.y); }
ImVec2 unit(ImVec2 a) { const float l = len(a); return l > 1e-6f ? a * (1.f / l) : ImVec2(1.f, 0.f); }
ImVec2 perp(ImVec2 a) { return ImVec2(-a.y, a.x); }

struct Style {
    ImU32 line, text, chip, chip_hot, edge;
    float em, thin;
};

struct Rect { ImVec2 lo, hi; };
bool overlaps(const Rect& a, const Rect& b) { return a.lo.x < b.hi.x && b.lo.x < a.hi.x && a.lo.y < b.hi.y && b.lo.y < a.hi.y; }

// A filled arrowhead whose tip is at `tip`, the shaft behind it along -dir.
void arrow(ImDrawList* dl, ImVec2 tip, ImVec2 dir, const Style& s)
{
    const float L = 9.f * s.em, W = 3.2f * s.em;
    const ImVec2 back = tip - dir * L, n = perp(dir) * W;
    dl->AddTriangleFilled(tip, back + n, back - n, s.line);
}

// A dimension line from p0 to p1 with the arrows on the inside; too short for both, they point in from outside.
void dim_line(ImDrawList* dl, ImVec2 p0, ImVec2 p1, const Style& s)
{
    const ImVec2 d = unit(p1 - p0);
    dl->AddLine(p0, p1, s.line, s.thin);
    arrow(dl, p0, d * -1.f, s);
    arrow(dl, p1, d, s);
}

// The number, set in a break of the line, nudged down until it clears the numbers already placed. Returns the box it took.
Rect place_text(ImDrawList* dl, const std::string& text, ImVec2 at, std::vector<Rect>& taken, const Style& s, bool hot, bool dim_chip = true)
{
    const ImVec2 ts  = ImGui::CalcTextSize(text.c_str());
    const ImVec2 pad(5.f * s.em, 2.f * s.em);
    Rect r{at - ts * 0.5f - pad, at + ts * 0.5f + pad};
    for (int tries = 0; tries < 8; ++tries) {
        bool clash = false;
        for (const Rect& o : taken) if (overlaps(r, o)) { clash = true; break; }
        if (!clash) break;
        const float dy = (r.hi.y - r.lo.y) + 2.f * s.em;
        r.lo.y += dy;
        r.hi.y += dy;
    }
    taken.push_back(r);
    dl->AddRectFilled(r.lo, r.hi, hot ? s.chip_hot : s.chip, 3.f * s.em);
    if (dim_chip) dl->AddRect(r.lo, r.hi, s.edge, 3.f * s.em, ImDrawCornerFlags_All, s.thin);
    dl->AddText(r.lo + pad, s.text, text.c_str());
    return r;
}

} // namespace

void DesignQuoteOverlay::render(ImGuiWrapper& imgui, const Camera& camera, float scale)
{
    (void) scale;
    m_hovered = false;
    if (!quotes) return;
    const std::vector<Quotes::Quote>& qs = quotes();
    if (qs.empty()) return;

    const Projector base(camera);
    if (std::getenv("ORCA_CAD_UITRACE")) { ImVec2 t; const bool ok = base(Vec3d(0, 0, 0), t); std::fprintf(stderr, "[UI] quotes n=%zu origin ok=%d (%.0f,%.0f) vp=%d,%d,%d,%d\n", qs.size(), int(ok), double(t.x), double(t.y), base.vp[0], base.vp[1], base.vp[2], base.vp[3]); }
    ImDrawList*     dl = ImGui::GetBackgroundDrawList();
    const float     em = imgui.get_style_scaling();

    Style st;
    st.em       = em;
    st.thin     = std::max(1.f, 1.1f * em);
    const ImVec4 accent = ImGuiWrapper::COL_ORCA;
    st.line     = ImGui::ColorConvertFloat4ToU32(accent);
    st.text     = ImGui::GetColorU32(ImGuiCol_Text);
    ImVec4 bg   = ImGui::GetStyleColorVec4(ImGuiCol_WindowBg);
    bg.w        = 0.88f;
    st.chip     = ImGui::ColorConvertFloat4ToU32(bg);
    ImVec4 hot  = accent;
    hot.w       = 0.30f;
    st.chip_hot = ImGui::ColorConvertFloat4ToU32(ImVec4(bg.x * 0.7f + hot.x * 0.3f, bg.y * 0.7f + hot.y * 0.3f, bg.z * 0.7f + hot.z * 0.3f, 0.95f));
    ImVec4 edge = accent;
    edge.w      = 0.55f;
    st.edge     = ImGui::ColorConvertFloat4ToU32(edge);

    std::vector<Rect> taken;
    int               id = 0;

    // The window the number lives in: the only part of a quote that takes the mouse, and only when it can be edited.
    auto number = [&](const Quotes::Quote& q, const std::string& text, ImVec2 at) {
        const bool editable = q.feature >= 0 && bool(edit);
        const ImVec2 ts = ImGui::CalcTextSize(text.c_str());
        const ImVec2 pad(5.f * em, 2.f * em);
        const ImVec2 size = ts + pad * 2.f;
        bool hot_now = false;
        if (editable) {
            ImGui::SetNextWindowPos(ImVec2(at.x - size.x * 0.5f, at.y - size.y * 0.5f), ImGuiCond_Always);
            ImGui::SetNextWindowSize(size, ImGuiCond_Always);
            ImGui::PushStyleVar(ImGuiStyleVar_WindowPadding, ImVec2(0.f, 0.f));
            ImGui::PushStyleVar(ImGuiStyleVar_WindowBorderSize, 0.f);
            if (ImGui::Begin(("##quote" + std::to_string(id)).c_str(), nullptr,
                             ImGuiWindowFlags_NoDecoration | ImGuiWindowFlags_NoBackground | ImGuiWindowFlags_NoSavedSettings |
                             ImGuiWindowFlags_NoFocusOnAppearing | ImGuiWindowFlags_NoNav | ImGuiWindowFlags_NoMove | ImGuiWindowFlags_NoBringToFrontOnFocus)) {
                ImGui::InvisibleButton("##hit", size);
                hot_now = ImGui::IsItemHovered();
                if (ImGui::IsItemClicked(ImGuiMouseButton_Left)) edit(q.feature);
                if (hot_now) ImGui::SetTooltip("%s", "Click to edit");
            }
            ImGui::End();
            ImGui::PopStyleVar(2);
            if (hot_now) m_hovered = true;
        }
        place_text(dl, text, at, taken, st, hot_now);
        ++id;
    };

    // ---- the overall size: three lines on the body's box, on the sides facing the eye ---------------------------------
    for (const Quotes::Quote& q : qs) {
        const Projector proj = base.moved(body_xform ? body_xform(q.body) : Transform3d::Identity());
        if (q.kind != Quotes::Kind::Extent) continue;
        const Vec3d lo = q.a, hi = q.b, c = 0.5 * (lo + hi);
        const double diag   = (hi - lo).norm();
        const double off    = 0.10 * diag + 1.0;
        const double gap    = 0.012 * diag, over = 0.02 * diag;
        const double sx     = proj.eye.x() > c.x() ? 1.0 : -1.0;
        const double sy     = proj.eye.y() > c.y() ? 1.0 : -1.0;
        const double sz     = proj.eye.z() > c.z() ? -1.0 : 1.0;   // the base nearer the eye: the bottom when seen from above
        const double zface  = sz < 0 ? lo.z() : hi.z();
        const double xface  = sx > 0 ? hi.x() : lo.x();
        const double yface  = sy > 0 ? hi.y() : lo.y();
        Vec3d  p0, p1, out;
        if (q.axis == 0)      { p0 = {lo.x(), yface, zface}; p1 = {hi.x(), yface, zface}; out = Vec3d(0, sy, sz).normalized(); }
        else if (q.axis == 1) { p0 = {xface, lo.y(), zface}; p1 = {xface, hi.y(), zface}; out = Vec3d(sx, 0, sz).normalized(); }
        else {
            // the vertical: on the corner that reads leftmost on screen, so the number is not drawn across the body
            double best = 1e300;
            Vec3d  cx(lo.x(), lo.y(), 0);
            for (double X : {lo.x(), hi.x()})
                for (double Y : {lo.y(), hi.y()}) {
                    ImVec2 s;
                    if (proj({X, Y, c.z()}, s) && s.x < best) { best = s.x; cx = {X, Y, 0}; }
                }
            p0  = {cx.x(), cx.y(), lo.z()};
            p1  = {cx.x(), cx.y(), hi.z()};
            out = Vec3d(cx.x() > c.x() ? 1 : -1, cx.y() > c.y() ? 1 : -1, 0).normalized();
        }
        const Vec3d dir = (p1 - p0).normalized();
        ImVec2 s0, s1, e0, e1, x0, x1;
        if (!proj(p0 + out * off, s0) || !proj(p1 + out * off, s1)) continue;   // the dimension line itself
        if (!proj(p0 + out * gap, e0) || !proj(p0 + out * (off + over), x0)) continue;   // its extension lines
        if (!proj(p1 + out * gap, e1) || !proj(p1 + out * (off + over), x1)) continue;
        if (len(s1 - s0) < 14.f * em) continue;
        dl->AddLine(e0, x0, st.line, st.thin);
        dl->AddLine(e1, x1, st.line, st.thin);
        dim_line(dl, s0, s1, st);
        (void) dir;
        number(q, q.text(), (s0 + s1) * 0.5f);
    }

    // ---- a hexagonal pocket's side and depth: along the edge itself, set a little inside the pocket ------------------------
    for (const Quotes::Quote& q : qs) {
        const Projector proj = base.moved(body_xform ? body_xform(q.body) : Transform3d::Identity());
        if (q.kind != Quotes::Kind::Linear) continue;
        const Vec3d o = q.out * q.off, ext = q.out * (q.off * 1.35);
        ImVec2 s0, s1, e0, e1, x0, x1;
        if (!proj(q.a + o, s0) || !proj(q.b + o, s1)) continue;
        if (!proj(q.a + q.out * (0.08 * q.off), e0) || !proj(q.a + ext, x0)) continue;
        if (!proj(q.b + q.out * (0.08 * q.off), e1) || !proj(q.b + ext, x1)) continue;
        const bool depth = q.tag == "depth";
        const bool flat  = len(s1 - s0) < 14.f * em;   // seen end on: no line to draw
        if (flat && !depth) continue;
        if (!flat) {
            dl->AddLine(e0, x0, st.line, st.thin);
            dl->AddLine(e1, x1, st.line, st.thin);
            dim_line(dl, s0, s1, st);
        }
        if (depth && !flat) { number(q, q.text(), (s0 + s1) * 0.5f); continue; }
        // The side's number goes just outside the hexagon, so it does not cover the pocket. A depth seen end on (looking
        // straight down the pocket) has the same anchor, and place_text stacks it under the side.
        const Vec3d edge_mid = depth ? q.a : Vec3d(0.5 * (q.a + q.b));
        ImVec2 m, in;
        if (!proj(edge_mid, m) || !proj(edge_mid + q.out * q.off, in)) continue;
        const ImVec2 d  = m - in;
        const float  dn = len(d);
        const ImVec2 u  = dn > 0.5f ? d * (1.f / dn) : ImVec2(0.f, -1.f);
        const ImVec2 ts = ImGui::CalcTextSize(q.text().c_str());
        number(q, q.text(), m + u * (std::abs(u.x) * ts.x * 0.5f + std::abs(u.y) * ts.y * 0.5f + 10.f * em));
    }

    // ---- holes, shafts and rounds: at the end of the cylinder nearer the eye -------------------------------------------
    for (const Quotes::Quote& q : qs) {
        const Projector proj = base.moved(body_xform ? body_xform(q.body) : Transform3d::Identity());
        if (q.kind == Quotes::Kind::Extent || q.kind == Quotes::Kind::Linear || q.spots.empty()) continue;
        // the instance nearest the eye (a pattern of holes is dimensioned once)
        const Quotes::Spot* spot = &q.spots.front();
        double              dmin = 1e300;
        for (const Quotes::Spot& sp : q.spots) {
            const double d = std::min((sp.c0 - proj.eye).norm(), (sp.c1 - proj.eye).norm());
            if (d < dmin) { dmin = d; spot = &sp; }
        }
        const bool   near0 = (spot->c0 - proj.eye).norm() <= (spot->c1 - proj.eye).norm();
        const Vec3d  c     = near0 ? spot->c0 : spot->c1;
        const Vec3d  m     = near0 ? spot->m0 : spot->m1;
        const double r     = q.value;
        ImVec2 sc;
        if (!proj(c, sc)) continue;

        if (q.kind == Quotes::Kind::Diameter) {
            // the in-plane direction that reads longest on screen (the major axis of the circle's ellipse)
            Vec3d e1 = std::abs(spot->axis.z()) < 0.9 ? spot->axis.cross(Vec3d::UnitZ()).normalized() : spot->axis.cross(Vec3d::UnitX()).normalized();
            Vec3d e2 = spot->axis.cross(e1).normalized();
            ImVec2 a1, a2, b1, b2;
            if (!proj(c + e1 * r, a1) || !proj(c - e1 * r, a2) || !proj(c + e2 * r, b1) || !proj(c - e2 * r, b2)) continue;
            const ImVec2 v1 = (a1 - a2) * 0.5f, v2 = (b1 - b2) * 0.5f;
            const double th = 0.5 * std::atan2(2.0 * (v1.x * v2.x + v1.y * v2.y), double(v1.x * v1.x + v1.y * v1.y - v2.x * v2.x - v2.y * v2.y));
            Vec3d d = std::cos(th) * e1 + std::sin(th) * e2;
            ImVec2 p0, p1;
            if (!proj(c - d * r, p0) || !proj(c + d * r, p1)) continue;
            if (p1.y > p0.y || (p1.y == p0.y && p1.x < p0.x)) { std::swap(p0, p1); d = -d; }   // the leader goes up and out
            if (len(p1 - p0) < 10.f * em) continue;
            // the circle itself, so the eye finds the hole the number belongs to
            ImVec2 prev{};
            bool   have = false;
            for (int i = 0; i <= 48; ++i) {
                const double a = 2.0 * kPi * i / 48.0;
                ImVec2 p;
                if (!proj(c + (std::cos(a) * e1 + std::sin(a) * e2) * r, p)) { have = false; continue; }
                if (have) dl->AddLine(prev, p, st.edge, st.thin);
                prev = p;
                have = true;
            }
            const ImVec2 dir  = unit(p1 - p0);
            const ImVec2 tail = p1 + dir * (26.f * em);
            dl->AddLine(p0, tail, st.line, st.thin);
            arrow(dl, p0, dir * -1.f, st);
            arrow(dl, p1, dir, st);
            const ImVec2 ts = ImGui::CalcTextSize(q.text().c_str());
            number(q, q.text(), tail + ImVec2(ts.x * 0.5f + 8.f * em, 0.f));
        } else {
            ImVec2 sm;
            if (!proj(m, sm) || len(sm - sc) < 6.f * em) continue;
            const ImVec2 dir  = unit(sm - sc);
            const ImVec2 tail = sm + dir * (26.f * em);
            dl->AddLine(sc, tail, st.line, st.thin);
            arrow(dl, sm, dir, st);
            dl->AddCircleFilled(sc, 2.f * em, st.line);   // the centre of the arc
            const ImVec2 ts = ImGui::CalcTextSize(q.text().c_str());
            number(q, q.text(), tail + ImVec2(dir.x >= 0 ? ts.x * 0.5f + 8.f * em : -(ts.x * 0.5f + 8.f * em), 0.f));
        }
    }
}

void DesignPrintNotesOverlay::render(ImGuiWrapper& imgui, const Camera& camera)
{
    m_hovered = false;
    if (!notes) return;
    std::vector<PrintNote>& ns = notes();
    if (ns.empty() && !(its && profile_get && profile_set)) return;   // nothing to pin and no checked body to hang the profile on
    const Projector proj = Projector(camera).moved(xf);
    ImDrawList*     dl = ImGui::GetBackgroundDrawList();
    const float     em = imgui.get_style_scaling();
    Style st;
    st.em = em; st.thin = std::max(1.f, 1.1f * em);
    st.line = IM_COL32(255, 255, 255, 255);
    st.text = ImGui::GetColorU32(ImGuiCol_Text);
    ImVec4 bg = ImGui::GetStyleColorVec4(ImGuiCol_WindowBg); bg.w = 0.92f;
    st.chip = ImGui::ColorConvertFloat4ToU32(bg);
    st.chip_hot = ImGui::ColorConvertFloat4ToU32(ImVec4(bg.x * 0.7f + 0.3f, bg.y * 0.7f + 0.3f, bg.z * 0.7f + 0.3f, 0.97f));
    st.edge = IM_COL32(255, 255, 255, 120);

    int fix_click = -1, fix_alt = 0;   // the fix replaces the note vector: run it after the loops, never inside
    // Right-click on a note, on its pin in the viewport or its row in the list (the last item drawn is the target). Fix only when the
    // note has one; Focus pin only when it has a pin.
    auto note_menu = [&](int i, PrintNote& n) {
        const bool has_fix = !n.fix_json.empty();
        // ImGui keeps a popup inside the canvas but flush against its edge; a wider safe area keeps the last row off the window's bottom edge.
        ImGuiStyle&  sty = ImGui::GetStyle();
        const ImVec2 safe0 = sty.DisplaySafeAreaPadding;
        sty.DisplaySafeAreaPadding = ImVec2(8.f * em, 40.f * em);
        const bool open = ImGui::BeginPopupContextItem("##notemenu");
        sty.DisplaySafeAreaPadding = safe0;
        if (!open) return;
        if (n.has_pin && ImGui::MenuItem("Focus pin")) { if (focus) focus(i); }
        if (has_fix && ImGui::MenuItem(n.fix_label.empty() ? "Fix" : n.fix_label.c_str())) fix_click = i;
        if (ImGui::MenuItem(n.resolved ? "Reopen" : "Resolve")) { if (resolve) resolve(i); }
        if (ImGui::MenuItem("Dismiss")) { if (dismiss) dismiss(i); }
        if (ImGui::MenuItem("Copy text")) ImGui::SetClipboardText(n.text.c_str());
        ImGui::Separator();
        if (ImGui::MenuItem("Dismiss all of this kind")) {
            for (size_t j = 0; j < ns.size(); ++j) if (ns[j].open && ns[j].kind == n.kind && dismiss) dismiss(int(j));
        }
        ImGui::EndPopup();
    };
    std::vector<Rect> taken;
    for (size_t i = 0; i < ns.size(); ++i) {
        PrintNote& n = ns[i];
        if (!n.has_pin || !n.open) continue;
        ImVec2 p;
        if (!proj(n.at, p)) { n.visible = false; n.tinted_tris = 0; continue; }
        // Hidden-pin culling: facing away from the eye, or occluded by the body (a short ray from just off the surface).
        bool facing = true;
        if (n.has_normal) facing = n.normal.dot(proj.eye - n.at) > 0.0;
        bool occluded = false;
        if (aabb && n.has_normal) {
            const Vec3d src = n.at + n.normal * 0.05;
            const Vec3d dir = (proj.eye - src).normalized();
            const auto hit = aabb->query_ray_hit(src, dir);
            const double eye_d = (proj.eye - src).norm();
            if (hit.is_hit() && hit.distance() > 0.01 && hit.distance() < eye_d - 1e-4) occluded = true;
        }
        const bool hidden = !facing || occluded;
        n.visible = !hidden;

        // The red tint: fill the note's triangles red on the background draw list. ponytail: depth-unaware,
        // no GL pass, capped by the 2000-triangle limit per note.
        int tinted = 0;
        if (its && !n.resolved && !n.tris.empty()) {   // not culled with the pin: an overhang's underside faces away from a view from above, and that is exactly where the problem is
            for (int ti : n.tris) {
                if (ti < 0 || ti >= int(its->indices.size())) continue;
                const auto& tri = its->indices[size_t(ti)];
                const Vec3d a = its->vertices[size_t(tri[0])].cast<double>();
                const Vec3d b = its->vertices[size_t(tri[1])].cast<double>();
                const Vec3d c = its->vertices[size_t(tri[2])].cast<double>();
                ImVec2 pa, pb, pc;
                if (!proj(a, pa) || !proj(b, pb) || !proj(c, pc)) continue;   // any vertex behind the eye
                const bool toward = (b - a).cross(c - a).dot(proj.eye - a) > 0.0;   // facing the eye: stronger; facing away: seen through the body, fainter
                dl->AddTriangleFilled(pa, pb, pc, IM_COL32(235, 60, 60, toward ? 77 : 40));
                ++tinted;
            }
        }
        n.tinted_tris = tinted;

        const ImU32 col = n.resolved ? IM_COL32(150, 150, 150, 255)
                         : hidden ? (n.warning ? IM_COL32(245, 166, 35, 90) : IM_COL32(74, 144, 226, 90))
                         : (n.warning ? IM_COL32(245, 166, 35, 255) : IM_COL32(74, 144, 226, 255));
        const std::string num = std::to_string(n.n);

        if (hidden) {
            // dimmed: the dot and the badge only, no label
            dl->AddCircleFilled(p, 4.f * em, IM_COL32(255, 255, 255, 120));
            dl->AddCircle(p, 4.f * em, col, 0, 1.6f * em);
            const ImVec2 badge = p + ImVec2(16.f * em, -16.f * em);
            dl->AddCircleFilled(badge, 10.f * em, col);
            const ImVec2 nts = ImGui::CalcTextSize(num.c_str());
            dl->AddText(badge - nts * 0.5f, IM_COL32(20, 20, 20, 220), num.c_str());
            // a hidden pin still answers a right-click (not a left click: that dismisses only the visible ones)
            const ImVec2 hlo(std::min(p.x, badge.x) - 10.f * em, std::min(p.y, badge.y) - 10.f * em), hhi(std::max(p.x, badge.x) + 10.f * em, std::max(p.y, badge.y) + 10.f * em);
            ImGui::SetNextWindowPos(hlo, ImGuiCond_Always);
            ImGui::SetNextWindowSize(hhi - hlo, ImGuiCond_Always);
            ImGui::PushStyleVar(ImGuiStyleVar_WindowPadding, ImVec2(0.f, 0.f));
            ImGui::PushStyleVar(ImGuiStyleVar_WindowBorderSize, 0.f);
            if (ImGui::Begin(("##printnote" + std::to_string(i)).c_str(), nullptr,
                             ImGuiWindowFlags_NoDecoration | ImGuiWindowFlags_NoBackground | ImGuiWindowFlags_NoSavedSettings |
                             ImGuiWindowFlags_NoFocusOnAppearing | ImGuiWindowFlags_NoNav | ImGuiWindowFlags_NoMove | ImGuiWindowFlags_NoBringToFrontOnFocus)) {
                ImGui::InvisibleButton("##hit", hhi - hlo);
                if (ImGui::IsItemHovered()) m_hovered = true;
                note_menu(int(i), n);
            }
            ImGui::End();
            ImGui::PopStyleVar(2);
        } else {
            // visible (or resolved: grey, still labelled) — the full note
            std::string text = n.text.size() > 64 ? n.text.substr(0, 61) + "..." : n.text;
            const ImVec2 ts = ImGui::CalcTextSize(text.c_str());
            const Rect r = place_text(dl, text, p + ImVec2(34.f * em + ts.x * 0.5f, -30.f * em), taken, st, false);
            const ImVec2 badge((r.lo.x), (r.lo.y + r.hi.y) * 0.5f);
            dl->AddLine(p, badge, col, st.thin * 1.5f);
            dl->AddCircleFilled(p, 4.f * em, IM_COL32(255, 255, 255, 255));
            dl->AddCircle(p, 4.f * em, col, 0, 1.6f * em);
            dl->AddCircleFilled(badge, 10.f * em, col);
            const ImVec2 nts = ImGui::CalcTextSize(num.c_str());
            dl->AddText(badge - nts * 0.5f, IM_COL32(20, 20, 20, 255), num.c_str());

            // the whole pin answers: the label, the badge and the dot it points at (a right-click on the number used to miss)
            const ImVec2 hit_lo(std::min(r.lo.x - 10.f * em, p.x - 6.f * em), std::min(r.lo.y, std::min(badge.y - 10.f * em, p.y - 6.f * em)));
            const ImVec2 hit_hi(r.hi.x, std::max(r.hi.y, std::max(badge.y + 10.f * em, p.y + 6.f * em)));
            ImGui::SetNextWindowPos(hit_lo, ImGuiCond_Always);
            ImGui::SetNextWindowSize(hit_hi - hit_lo, ImGuiCond_Always);
            ImGui::PushStyleVar(ImGuiStyleVar_WindowPadding, ImVec2(0.f, 0.f));
            ImGui::PushStyleVar(ImGuiStyleVar_WindowBorderSize, 0.f);
            if (ImGui::Begin(("##printnote" + std::to_string(i)).c_str(), nullptr,
                             ImGuiWindowFlags_NoDecoration | ImGuiWindowFlags_NoBackground | ImGuiWindowFlags_NoSavedSettings |
                             ImGuiWindowFlags_NoFocusOnAppearing | ImGuiWindowFlags_NoNav | ImGuiWindowFlags_NoMove | ImGuiWindowFlags_NoBringToFrontOnFocus)) {
                ImGui::InvisibleButton("##hit", hit_hi - hit_lo);
                if (ImGui::IsItemHovered()) { m_hovered = true; ImGui::SetTooltip("%s\n(click to dismiss, right-click for more)", n.text.c_str()); }
                if (ImGui::IsItemClicked(ImGuiMouseButton_Left) && dismiss) dismiss(int(i));
                note_menu(int(i), n);
            }
            ImGui::End();
            ImGui::PopStyleVar(2);
        }

        // The focus ring, for ~2 s after a side-list row is clicked (the camera does not move).
        if (focus_active && int(i) == focus_index) {
            dl->AddCircle(p, 12.f * em, IM_COL32(255, 255, 255, 210), 0, 2.f * em);
            dl->AddCircle(p, 15.f * em, col, 0, 1.4f * em);
        }
    }

    // The side list: a collapsible "Print check" panel, top-right of the viewport. The CardModel rows
    // cannot host a resolve + dismiss button pair, so this ImGui panel drives the same note vector.
    int open_n = 0;
    for (const PrintNote& n : ns) if (n.open) ++open_n;
    const bool show_profile = its && profile_get && profile_set;   // a body has been checked: the profile section is offered, even when it is clean
    if (open_n > 0 || show_profile) {
        const auto& vp = proj.vp;
        const float pw = std::min(560.f * em, float(vp[2]) * 0.7f);
        ImGui::SetNextWindowPos(ImVec2(float(vp[0] + vp[2]) - 8.f * em, float(vp[1] + vp[3]) - 8.f * em), ImGuiCond_Always, ImVec2(1.f, 1.f));   // bottom-right: the top is the ribbon, the right edge the view cube and Select popup
        ImGui::SetNextWindowSizeConstraints(ImVec2(pw, 0.f), ImVec2(pw, std::numeric_limits<float>::max()));
        ImGui::PushStyleVar(ImGuiStyleVar_WindowPadding, ImVec2(8.f * em, 6.f * em));
        if (ImGui::Begin("##printcheck_panel", nullptr,
                         ImGuiWindowFlags_NoDecoration | ImGuiWindowFlags_NoSavedSettings | ImGuiWindowFlags_NoMove | ImGuiWindowFlags_NoFocusOnAppearing | ImGuiWindowFlags_AlwaysAutoResize)) {   // auto-resize: the row count changes
            // neutral header: the theme's orange bar does not belong in a Design sub-window
            ImGui::PushStyleColor(ImGuiCol_Header, ImVec4(0.22f, 0.22f, 0.24f, 1.f));
            ImGui::PushStyleColor(ImGuiCol_HeaderHovered, ImVec4(0.28f, 0.28f, 0.30f, 1.f));
            ImGui::PushStyleColor(ImGuiCol_HeaderActive, ImVec4(0.32f, 0.32f, 0.34f, 1.f));
            const bool hdr_open = open_n > 0 && ImGui::CollapsingHeader("Print check", ImGuiTreeNodeFlags_DefaultOpen);
            ImGui::PopStyleColor(3);
            if (hdr_open) {
                ImGui::PushStyleColor(ImGuiCol_Button, ImVec4(0.30f, 0.30f, 0.32f, 1.f));
                ImGui::PushStyleColor(ImGuiCol_ButtonHovered, ImVec4(0.40f, 0.40f, 0.43f, 1.f));
                ImGui::PushStyleColor(ImGuiCol_ButtonActive, ImVec4(0.48f, 0.48f, 0.52f, 1.f));
                const float row_h = ImGui::GetTextLineHeight() + 8.f * em;
                const float badge_w = 24.f * em;
                const float btn_w = 26.f * em;
                ImDrawList* wdl = ImGui::GetWindowDrawList();
                for (int i = 0; i < int(ns.size()); ++i) {
                    PrintNote& n = ns[i];
                    if (!n.open) continue;
                    ImGui::PushID(i);
                    const ImVec2 r0 = ImGui::GetCursorScreenPos();
                    const ImU32 bc = n.warning ? IM_COL32(245, 166, 35, 255) : IM_COL32(74, 144, 226, 255);
                    const std::string num = std::to_string(n.n);
                    const ImVec2 nts = ImGui::CalcTextSize(num.c_str());
                    const ImVec2 cc(r0.x + badge_w * 0.5f, r0.y + row_h * 0.5f);
                    if (n.has_pin) { wdl->AddCircleFilled(cc, 9.f * em, bc); wdl->AddText(cc - nts * 0.5f, IM_COL32(20, 20, 20, 255), num.c_str()); }
                    else              { wdl->AddCircle(cc, 9.f * em, bc, 0, 1.5f * em); wdl->AddText(cc - nts * 0.5f, bc, num.c_str()); }
                    const bool has_fix = !n.fix_json.empty();
                    // equal-width button slots (Fix [Fix 2] | OK | X) so the columns line up whether or not a row has a Fix
                    const float bw = ImGui::CalcTextSize("Fix").x + 2.f * ImGui::GetStyle().FramePadding.x + 4.f * em;
                    const bool any2 = std::any_of(ns.begin(), ns.end(), [](const PrintNote& p) { return p.open && !p.fix2_json.empty(); });
                    float fw = bw;
                    if (any2)
                        for (const PrintNote& p : ns)
                            if (p.open && !p.fix2_json.empty())
                                for (const std::string* l : { &p.fix_short, &p.fix2_short })
                                    fw = std::max(fw, ImGui::CalcTextSize(l->c_str()).x + 2.f * ImGui::GetStyle().FramePadding.x + 4.f * em);
                    const int fixslots = any2 ? 2 : 1;
                    const float text_w = std::max(40.f * em, pw - badge_w - 2.f * (bw + ImGui::GetStyle().ItemSpacing.x) - fixslots * (fw + ImGui::GetStyle().ItemSpacing.x) - 36.f * em);
                    ImGui::Dummy(ImVec2(badge_w, row_h));
                    ImGui::SameLine();
                    ImGui::PushStyleVar(ImGuiStyleVar_FramePadding, ImVec2(ImGui::GetStyle().FramePadding.x, 0.f));
                    if (has_fix) {
                        const std::string b1 = n.fix2_json.empty() || n.fix_short.empty() ? "Fix" : n.fix_short;
                        if (ImGui::Button((b1 + "##f1").c_str(), ImVec2(fw, 0.f))) { fix_click = i; fix_alt = 0; }
                        if (ImGui::IsItemHovered() && !n.fix_label.empty()) ImGui::SetTooltip("%s", n.fix_label.c_str());
                    } else
                        ImGui::Dummy(ImVec2(fw, ImGui::GetFrameHeight()));
                    if (any2) {
                        ImGui::SameLine();
                        if (!n.fix2_json.empty()) {
                            const std::string b2 = (n.fix2_short.empty() ? std::string("Fix 2") : n.fix2_short) + "##f2";
                            if (ImGui::Button(b2.c_str(), ImVec2(fw, 0.f))) { fix_click = i; fix_alt = 1; }
                            if (ImGui::IsItemHovered() && !n.fix2_label.empty()) ImGui::SetTooltip("%s", n.fix2_label.c_str());
                        } else
                            ImGui::Dummy(ImVec2(fw, ImGui::GetFrameHeight()));
                    }
                    ImGui::SameLine();
                    if (ImGui::Button("OK", ImVec2(bw, 0.f))) { if (resolve) resolve(i); }
                    ImGui::SameLine();
                    if (ImGui::Button("X", ImVec2(bw, 0.f))) { if (dismiss) dismiss(i); }
                    ImGui::PopStyleVar();
                    ImGui::SameLine();
                    // wrapped to the panel width: the whole note is readable without a tooltip; click focuses the pin
                    ImGui::PushTextWrapPos(ImGui::GetCursorPosX() + text_w);
                    ImGui::TextUnformatted(n.text.c_str());
                    ImGui::PopTextWrapPos();
                    if (ImGui::IsItemClicked()) { if (focus) focus(i); }
                    note_menu(i, n);
                    ImGui::PopID();
                }
                ImGui::PopStyleColor(3);
            }
            if (show_profile) {
                ImGui::PushStyleColor(ImGuiCol_Header, ImVec4(0.22f, 0.22f, 0.24f, 1.f));
                ImGui::PushStyleColor(ImGuiCol_HeaderHovered, ImVec4(0.28f, 0.28f, 0.30f, 1.f));
                ImGui::PushStyleColor(ImGuiCol_HeaderActive, ImVec4(0.32f, 0.32f, 0.34f, 1.f));
                const bool prof_open = ImGui::CollapsingHeader("Print profile");
                ImGui::PopStyleColor(3);
                if (prof_open) {
                    auto fmt = [](double v) { std::ostringstream os; os.imbue(std::locale::classic()); os << v; return os.str(); };
                    // A value the document does not define yet shows its default, dimmed; typing one defines the variable.
                    auto num = [&](const char* label, const char* var, double def, double lo, double hi, const char* tip) {
                        const bool defined = profile_get(var, -1e9) > -1e8;
                        float v = float(defined ? profile_get(var, def) : def);
                        if (!defined) ImGui::PushStyleColor(ImGuiCol_Text, ImGui::GetStyleColorVec4(ImGuiCol_TextDisabled));
                        ImGui::SetNextItemWidth(90.f * em);
                        const bool entered = ImGui::InputFloat(label, &v, 0.f, 0.f, "%.2f", ImGuiInputTextFlags_EnterReturnsTrue);
                        if (!defined) ImGui::PopStyleColor();
                        if (ImGui::IsItemHovered()) ImGui::SetTooltip("%s", tip);
                        if (entered && v >= lo && v <= hi) profile_set(var, fmt(double(v)));
                    };
                    const double nozzle = profile_get("print_nozzle", -1.0);
                    num("Nozzle (mm)", "print_nozzle", 0.4, 0.1, 2.0, "Nozzle diameter. The default line width follows it (1.05 x nozzle).");
                    num("Line width (mm)", "print_line_w", nozzle > 0 ? 1.05 * nozzle : 0.4, 0.1, 3.0, "Extrusion line width used by the wall checks.");
                    num("Layer height (mm)", "print_layer_h", 0.2, 0.04, 1.5, "Layer height: teardrop flats and bridge strips of the holes follow it.");
                    num("Bed X (mm)", "print_bed_x", 256.0, 10.0, 2000.0, "Bed size for the fits-the-bed check.");
                    num("Bed Y (mm)", "print_bed_y", 256.0, 10.0, 2000.0, "Bed size for the fits-the-bed check.");
                    num("Bed Z (mm)", "print_bed_z", 256.0, 10.0, 2000.0, "Build height for the fits-the-bed check.");
                    auto flag = [&](const char* label, const char* var, const char* tip) {
                        bool on = profile_get(var, 0.0) > 0.5;
                        if (ImGui::Checkbox(label, &on)) profile_set(var, on ? "1" : "");
                        if (ImGui::IsItemHovered()) ImGui::SetTooltip("%s", tip);
                    };
                    flag("Warp-prone material (ABS, ASA, PC)", "print_warp_prone", "Adds stress-relief slot advice on long flat bases.");
                    flag("Check wall and height multiples", "print_multiples", "Suggests walls in whole line widths and a height in whole layers. Off by default.");
                    ImGui::PushStyleColor(ImGuiCol_Button, ImVec4(0.30f, 0.30f, 0.32f, 1.f));
                    ImGui::PushStyleColor(ImGuiCol_ButtonHovered, ImVec4(0.40f, 0.40f, 0.43f, 1.f));
                    ImGui::PushStyleColor(ImGuiCol_ButtonActive, ImVec4(0.48f, 0.48f, 0.52f, 1.f));
                    if (ImGui::Button("Reset profile")) profile_set("", "");   // all of it, one undo step
                    ImGui::PopStyleColor(3);
                }
            }
        }
        ImGui::End();
        ImGui::PopStyleVar();
    }
    if (fix_click >= 0 && apply_fix) apply_fix(fix_click, fix_alt);
}

} } // namespace Slic3r::GUI
