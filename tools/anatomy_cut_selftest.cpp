#include "AnatomyCutCore.h"
#include "AnatomySkinScatter.h"
#include "../Source/AnatomyViewer/Private/AnatomyCutRetraction.h"
#include "../Source/AnatomyViewer/Private/AnatomyGapFill.h"

#include <cstdlib>
#include <iostream>

using namespace anatomy_cut;

static void Check(bool result, const char* label) {
    if (result) return;
    std::cerr << "FAIL: " << label << '\n';
    std::exit(1);
}

static bool Near(double value, double target, double tolerance = 1e-6) {
    return std::abs(value - target) <= tolerance;
}

static Mesh Box(double span, Vec3 position = {}) {
    Mesh box;
    box.vertices.reserve(8);
    for (const auto z : {-span, span}) {
        for (const auto y : {-span, span}) {
            for (const auto x : {-span, span}) {
                const Vec3 point{x + position.x, y + position.y, z + position.z};
                box.vertices.push_back({point, detail::Unit({x, y, z}), {point.x * .25, point.y * .25}});
            }
        }
    }
    box.triangles = {{{0, 2, 1}, 1}, {{2, 3, 1}, 1}, {{4, 5, 6}, 2}, {{5, 7, 6}, 2},
                     {{0, 1, 4}, 3}, {{1, 5, 4}, 3}, {{2, 6, 3}, 4}, {{3, 6, 7}, 4},
                     {{0, 4, 2}, 5}, {{2, 4, 6}, 5}, {{1, 3, 5}, 6}, {{3, 7, 5}, 6}};
    return box;
}

static void Append(Mesh& mesh, Mesh part, bool reverse = false) {
    const auto start = static_cast<std::uint32_t>(mesh.vertices.size());
    mesh.vertices.insert(mesh.vertices.end(), part.vertices.begin(), part.vertices.end());
    for (auto face : part.triangles) {
        if (reverse) std::swap(face.indices[1], face.indices[2]);
        for (auto& vertex : face.indices) vertex += start;
        mesh.triangles.push_back(face);
    }
}

static Mesh ExpandSeams(const Mesh& mesh) {
    Mesh output;
    for (const auto& face : mesh.triangles) {
        Triangle split = face;
        for (auto& index : split.indices) {
            output.vertices.push_back(mesh.vertices[index]);
            index = static_cast<std::uint32_t>(output.vertices.size() - 1);
        }
        output.triangles.push_back(split);
    }
    return output;
}

static double SurfaceArea(const Mesh& mesh) {
    double area = 0;
    for (const auto& triangle : mesh.triangles) {
        const auto ids = triangle.indices;
        const Vec3 a = mesh.vertices.at(ids[0]).position;
        const Vec3 b = mesh.vertices.at(ids[1]).position;
        const Vec3 c = mesh.vertices.at(ids[2]).position;
        const Vec3 cross = detail::Cross(detail::Sub(b, a), detail::Sub(c, a));
        area += std::sqrt(detail::Dot(cross, cross)) / 2;
    }
    return area;
}

static void CheckClosed(const SectionResult& section, std::size_t count, double area, const char* label) {
    Check(section.open_components == 0 && section.invalid_domains == 0 && section.closed_loops == count, label);
    Check(Near(SurfaceArea(section.cap), area), label);
}

int main() {
    auto cube = PrepareMesh(Box(1));
    SectionOptions surface;
    surface.include_surface = true;
    auto z = ComputeSection(cube, {{0, 0, 1}, 0}, surface);
    CheckClosed(z, 1, 4, "cube axial cap");
    Check(Near(SurfaceArea(z.surface), 12), "physically clipped surface area");
    for (const Vertex& vertex : z.surface.vertices) {
        Check(vertex.position.z <= 1e-10, "no retained vertex above cut plane");
        Check(Near(vertex.uv.x, vertex.position.x * .25) && Near(vertex.uv.y, vertex.position.y * .25),
              "UV interpolation on physical cuts");
        Check(Near(detail::Dot(vertex.normal, vertex.normal), 1), "normal interpolation normalization");
    }
    for (const Triangle& face : z.surface.triangles) Check(face.material > 0, "retained surface material IDs");
    CheckClosed(ComputeSection(cube, {{2, 2, 2}, 0}), 1, 3 * std::sqrt(3.0), "oblique cube hexagon");
    CheckClosed(ComputeSection(cube, {{1, 0, 1}, 0}), 1, 4 * std::sqrt(2.0), "cut through original edges");
    CheckClosed(ComputeSection(PrepareMesh(ExpandSeams(cube.mesh)), {{0, 0, 1}, 0}), 1, 4, "split UV seam weld");

    auto far = ComputeSection(cube, {{0, 0, 1}, -3}, surface);
    Check(far.surface.triangles.empty() && far.cap.triangles.empty(), "fully removed component");
    auto tangent = ComputeSection(cube, {{0, 0, 1}, 1}, surface);
    Check(tangent.cap.triangles.empty() && Near(SurfaceArea(tangent.surface), 24), "coplanar outer face kept once");
    surface.flip = true;
    auto flipped = ComputeSection(cube, {{0, 0, 2}, .6}, surface);
    CheckClosed(flipped, 1, 4, "flipped plane cap");
    for (const Vertex& vertex : flipped.cap.vertices)
        Check(Near(vertex.position.z, .3) && Near(vertex.normal.z, -1), "flipped cap plane and outward normal");
    for (const Vertex& vertex : flipped.surface.vertices)
        Check(vertex.position.z >= .3 - 1e-10, "flipped retained side");

    auto shell = Box(2);
    Append(shell, Box(1), true);
    CheckClosed(ComputeSection(PrepareMesh(shell), {{0, 0, 1}, 0}), 2, 12, "nested volume lumen remains open");
    Append(shell, Box(.5));
    CheckClosed(ComputeSection(PrepareMesh(shell), {{0, 0, 1}, 0}), 3, 13, "solid island inside nested lumen");

    auto separated = Box(1, {-3, 0, 0});
    Append(separated, Box(1, {3, 0, 0}));
    CheckClosed(ComputeSection(PrepareMesh(separated), {{0, 0, 1}, .2}), 2, 8, "disconnected caps");

    auto overlapping = Box(1);
    Append(overlapping, Box(1, {.5, .3, 0}));
    CheckClosed(ComputeSection(PrepareMesh(overlapping), {{0, 0, 1}, .2}), 2, 8 - 1.5 * 1.7,
                "intersection between overlapping components is occupied once");

    auto elongated = Box(1);
    for (auto& vertex : elongated.vertices) {
        const auto p = vertex.position;
        vertex.position = {1.2 * p.x - .8 * p.y, 1.6 * p.x + .6 * p.y, p.z};
    }
    auto muscle = PrepareMesh(std::move(elongated));
    Check(Near(detail::Dot(muscle.principal_axis, {.6, .8, 0}), 1), "muscle mesh principal fiber axis");
    SectionOptions directional;
    directional.align_fiber = true;
    auto fiber_cut = ComputeSection(muscle, {{0, 0, 1}, 0}, directional);
    CheckClosed(fiber_cut, 1, 8, "fiber frame cap area");
    for (const auto& vertex : fiber_cut.cap.vertices)
        Check(Near(vertex.uv.x, detail::Dot(vertex.position, {.6, .8, 0})), "cap UV U follows the projected fiber axis");

    SectionOptions skin;
    skin.skin_thickness = .2;
    CheckClosed(ComputeSection(cube, {{0, 0, 1}, 0}, skin), 1, 1.44, "thin skin rim leaves interior visible");

    auto open = Box(2);
    open.triangles.erase(open.triangles.begin() + 4, open.triangles.begin() + 6);
    Append(open, Box(1), true);
    auto opening = ComputeSection(PrepareMesh(open), {{0, 0, 1}, 0});
    Check(opening.open_components == 1 && opening.closed_loops == 1 && opening.cap.triangles.empty(),
          "unresolved outer wall leaves lumen unfilled");

    Append(open, Box(1, {6, 0, 0}));
    Append(open, Box(.5, {6, 0, 0}), true);
    const auto separate_organs = PrepareMesh(open);
    SectionOptions partial;
    partial.capture_open_bounds = true;
    partial.cap_disjoint_from_open = true;
    for (const double side : {-1., 1.}) {
        const auto safe = ComputeSection(separate_organs, {{0, 0, side}, 0}, partial);
        Check(safe.open_components == 1 && safe.closed_loops == 3 && safe.open_bounds.size() == 2 &&
              safe.invalid_domains == 0 && Near(SurfaceArea(safe.cap), 3),
              "disjoint organ wall is capped while resolved and unresolved lumens stay open");
        for (const auto& v : safe.cap.vertices)
            Check(v.position.x >= 5 && v.position.x <= 7, "uncertain region receives no partial cap");
    }
    Check(ComputeSection(separate_organs, {{0, 0, 1}, 0}).cap.triangles.empty(),
          "partial organ caps require opt-in");

    const Plane abdomen{{0, 0, 1}, 1.12};
    const auto envelope = ComputeSection(PrepareMesh(Box(.14, {0, 0, 1.12})), abdomen);
    auto wall = Box(.037, {0, 0, 1.12});
    Append(wall, Box(.025, {0, 0, 1.12}), true);
    SectionOptions protected_organ;
    protected_organ.capture_open_bounds = true;
    protected_organ.capture_contours = true;
    const auto organ = ComputeSection(PrepareMesh(wall), abdomen, protected_organ);
    const auto belly_muscle = ComputeSection(PrepareMesh(Box(.021, {.065, 0, 1.12})), abdomen);
    const auto supported_organ = BuildGapBacking(abdomen, envelope.cap,
        {{organ, true, false, GapTissue::Organ}, {belly_muscle, false}});
    Check(SurfaceArea(supported_organ) > .001 && SurfaceArea(supported_organ) < SurfaceArea(envelope.cap),
          "recessed abdomen backing covers supported gaps outside the organ");
    const auto occupied_only = BuildGapBacking(abdomen, envelope.cap, {{organ, false}});
    const auto protected_lumen = BuildGapBacking(abdomen, envelope.cap, {{organ, true}});
    Check(SurfaceArea(occupied_only) > SurfaceArea(protected_lumen),
          "backing keeps the represented hollow organ lumen transparent");
    for (const auto& vertex : protected_lumen.vertices)
        Check(std::abs(vertex.position.x) > .034 || std::abs(vertex.position.y) > .034,
              "lumen and original walls have no backing overlay");
    const auto shifted_lumen = ComputeSection(PrepareMesh(wall), {{0, 0, 1}, 1.13}, protected_organ);
    const auto backed_lumen = BuildGapBacking(abdomen, envelope.cap, {{shifted_lumen, true, true, GapTissue::Organ}});
    Check(backed_lumen.triangles.empty(), "a projected opening alone cannot authorize artificial backing");

    wall.triangles.erase(wall.triangles.begin() + 4, wall.triangles.begin() + 6);
    const auto uncertain = ComputeSection(PrepareMesh(wall), abdomen, protected_organ);
    Check(uncertain.open_components == 1 && uncertain.open_bounds.size() == 2,
          "backing exclusion retains both unresolved contours and uncapped nested loops");
    const auto adjacent = ComputeSection(PrepareMesh(Box(.013, {.05, 0, 1.12})), abdomen);
    const auto protected_open = BuildGapBacking(abdomen, envelope.cap,
        {{adjacent, false}, {uncertain, true, false, GapTissue::Organ}});
    Check(!protected_open.triangles.empty() &&
        SurfaceArea(BuildGapBacking(abdomen, envelope.cap, {{adjacent, false}})) > SurfaceArea(protected_open),
        "uncertain outline removes only overlapping backing");
    for (const auto& vertex : protected_open.vertices)
        Check(std::abs(vertex.position.x) > .034 || std::abs(vertex.position.y) > .034,
              "open organ topology protects its plausible interior");

    const auto outer_muscle = ComputeSection(PrepareMesh(Box(.012, {.123, 0, 1.12})), abdomen);
    const auto smooth_backing = BuildGapBacking(abdomen, envelope.cap, {{outer_muscle, false}}, false);
    bool has_narrow_fill = false;
    for (const auto& vertex : smooth_backing.vertices) {
        const auto& point = vertex.position;
        Check(std::max(std::abs(point.x), std::abs(point.y)) < .1382, "smooth backing stays inside the skin rim");
        has_narrow_fill |= point.x > .136 && std::abs(point.y) < .008;
    }
    Check(has_narrow_fill, "smooth backing reaches a supported narrow gap inside the skin rim");

    for (const double height : {.49, 1.543}) {
        const Plane local{{0, 0, 1}, height};
        const auto boundary = ComputeSection(PrepareMesh(Box(.055, {0, 0, height})), local);
        const auto bone = ComputeSection(PrepareMesh(Box(.012, {0, 0, height})), local);
        const auto muscle_support = ComputeSection(PrepareMesh(Box(.014, {.031, 0, height})), local);
        const auto connected = BuildGapBacking(local, boundary.cap,
            {{bone, true, false, GapTissue::Bone}, {muscle_support, false}});
        Check(SurfaceArea(connected) > .0005, "local tissue supports backing at either limb or neck height");
        for (const auto& vertex : connected.vertices)
            Check(std::abs(vertex.position.x) > .011 || std::abs(vertex.position.y) > .011,
                  "local backing does not include the bone interior");
    }
    const Plane thorax{{0, 0, 1}, 1.38};
    const auto chest = ComputeSection(PrepareMesh(Box(.14, {0, 0, 1.38})), thorax);
    const auto rib = ComputeSection(PrepareMesh(Box(.005, {.132, 0, 1.38})), thorax);
    const auto lung = ComputeSection(PrepareMesh(Box(.05, {0, 0, 1.38})), thorax);
    const auto wall_only = BuildGapBacking(thorax, chest.cap,
        {{rib, false, false, GapTissue::Bone}, {lung, true, false, GapTissue::Sensitive}});
    Check(!wall_only.triangles.empty(), "thoracic wall supports local backing outside lung tissue");
    for (const auto& vertex : wall_only.vertices)
        Check(std::abs(vertex.position.x) > .048 || std::abs(vertex.position.y) > .048,
              "sensitive lung envelope remains clear of artificial backing");

    const Plane pelvis{{0, 0, 1}, .91};
    const auto pelvic_skin = ComputeSection(PrepareMesh(Box(.18, {0, 0, .91})), pelvis);
    const auto pelvic_core = ComputeSection(PrepareMesh(Box(.03, {0, 0, .91})), pelvis);
    auto angled_box = Box(.025, {.139, -.04, .91});
    for (auto& vertex : angled_box.vertices) {
        const Vec3 p = detail::Sub(vertex.position, {.139, -.04, .91});
        vertex.position = {.139 + .9063 * p.x - .4226 * p.y, -.04 + .4226 * p.x + .9063 * p.y, .91 + p.z};
    }
    const auto lateral = ComputeSection(PrepareMesh(std::move(angled_box)), pelvis);
    const auto local_backing = BuildGapBacking(pelvis, pelvic_skin.cap,
        {{pelvic_core, true, false, GapTissue::Organ}, {lateral, false}});
    Check(SurfaceArea(local_backing) > .003 && SurfaceArea(local_backing) < SurfaceArea(pelvic_skin.cap),
          "supported pelvis has local backing outside central organs");
    const auto on_half_grid = [](double value, double origin) {
        const double grid = (value - origin) / .0006;
        return std::abs(grid - std::round(grid)) < 1.e-6;
    };
    bool interpolated = false;
    for (const auto& vertex : local_backing.vertices) {
        const auto& p = vertex.position;
        Check(std::abs(p.x) > .028 || std::abs(p.y) > .028, "backing does not extend into the protected pelvic organ");
        interpolated |= !on_half_grid(p.x, -.18) && !on_half_grid(p.y, -.18);
    }
    Check(interpolated, "oblique backing edges are interpolated inside raster cells");

    const Plane depth_plane{{0, 0, 2}, 2.24};
    const auto near_plane = RecessedGapPlane(depth_plane);
    const auto far_plane = RecessedGapPlane({detail::Mul(depth_plane.normal, -1.), -depth_plane.offset});
    Check(Near(near_plane.offset, 1.12 - GapBackingDepth) && Near(-far_plane.offset, 1.12 + GapBackingDepth),
          "both halves recede independently along their own normals");
    auto trapezoid = Box(.12, {0, 0, 1.12});
    for (auto& vertex : trapezoid.vertices)
        vertex.position.x *= 1. + 7 * (vertex.position.z - 1.12);
    const auto tapered_skin = PrepareMesh(std::move(trapezoid));
    const auto taper_obstacle = PrepareMesh(Box(.025, {.084, 0, 1.12}));
    double tapered_areas[2]{};
    int half = 0;
    for (const auto sample : {near_plane, far_plane}) {
        const auto outline = ComputeSection(tapered_skin, sample);
        const auto part = ComputeSection(taper_obstacle, sample);
        const auto backing = BuildGapBacking(sample, outline.cap, {{part, true}});
        tapered_areas[half++] = SurfaceArea(backing);
        for (const auto& vertex : backing.vertices) {
            Check(Near(detail::Dot(vertex.position, sample.normal), sample.offset, 1.e-9),
                  "all backing is on the sampled inset plane");
            Check(Near(detail::Dot(vertex.normal, sample.normal), 1, 1.e-9), "backing faces the opening on each half");
        }
    }
    Check(tapered_areas[0] > .003 && tapered_areas[1] - tapered_areas[0] > .0005,
          "split halves use independently sampled silhouettes of the changing skin geometry");

    SectionOptions skin_section;
    skin_section.capture_contours = true;
    skin_section.include_surface = true;
    skin_section.skin_thickness = .0018;
    const auto body = PrepareMesh(Box(.12, {0, 0, .95}));
    const auto roll = RetractionFor("skin");
    for (const Plane plane : {Plane{{0, 0, 1}, .95}, Plane{{.17, -.12, 1}, .95}}) {
        const Plane opposite{detail::Mul(plane.normal, -1.), -plane.offset};
        auto near_skin = ComputeSection(body, plane, skin_section);
        auto far_skin = ComputeSection(body, opposite, skin_section);
        Check(!near_skin.contours.empty() && !near_skin.cap.triangles.empty(), "source skin contours are captured before thickening");
        const auto original_near = near_skin;
        const auto original_far = far_skin;
        RollSkinContour(near_skin, &far_skin, plane, roll);
        const Vec3 normal = detail::Unit(plane.normal);
        double most = 0.;
        for (std::size_t i = 0; i < near_skin.surface.vertices.size(); ++i) {
            const auto point = original_near.surface.vertices[i].position;
            const auto displacement = detail::Sub(near_skin.surface.vertices[i].position, point);
            const auto magnitude = std::sqrt(detail::Dot(displacement, displacement));
            most = std::max(most, magnitude);
            Check(Near(detail::Dot(displacement, normal), 0, 1.e-9), "skin roll is tangential to the actual cut");
            const double depth = plane.offset / std::sqrt(detail::Dot(plane.normal, plane.normal)) - detail::Dot(point, normal);
            if (depth >= roll.contour_falloff) Check(magnitude == 0, "vertices upstream of the skin roll are unchanged");
            if (std::abs(depth) > 1.e-6) continue;
            bool found_far = false;
            for (std::size_t j = 0; j < far_skin.surface.vertices.size(); ++j) {
                const auto error = detail::Sub(original_far.surface.vertices[j].position, point);
                if (detail::Dot(error, error) > 1.e-12) continue;
                found_far = true;
                const auto split_error = detail::Sub(far_skin.surface.vertices[j].position, near_skin.surface.vertices[i].position);
                Check(detail::Dot(split_error, split_error) < 1.e-12, "skin split halves use the same rolled contour");
                break;
            }
            Check(found_far, "opposite skin half has a corresponding seam vertex");
        }
        Check(most > .0025 && most <= .00371, "skin edge moves visibly with a bounded width");
    }
    const Plane thin_cut{{0, 0, 1}, .95};
    auto thin_skin = ComputeSection(PrepareMesh(Box(.006, {0, 0, .95})), thin_cut, skin_section);
    const auto original_thin = thin_skin;
    RollSkinContour(thin_skin, nullptr, thin_cut, roll);
    for (std::size_t i = 0; i < thin_skin.cap.vertices.size(); ++i) {
        const auto change = detail::Sub(thin_skin.cap.vertices[i].position, original_thin.cap.vertices[i].position);
        Check(detail::Dot(change, change) < .0025 * .0025, "narrow skin loops retract less than thick torso loops");
    }

    // Rounding changes only the interior of the generated cap. Compare against both
    // halves of the same unrounded solid, including its hollow inner boundary.
    auto hollow = Box(.032);
    Append(hollow, Box(.011), true);
    const auto hollow_body = PrepareMesh(std::move(hollow));
    SectionOptions flat;
    flat.include_surface = true;
    flat.capture_contours = true;
    auto beveled = flat;
    beveled.cap_edge_width = .0007;
    beveled.cap_edge_degrees = 14.;
    const auto projected_area = [](const Mesh& mesh, Vec3 normal) {
        double area = 0.;
        for (const auto& face : mesh.triangles) {
            const auto& vertices = mesh.vertices;
            const auto a = vertices[face.indices[0]].position;
            const auto b = vertices[face.indices[1]].position;
            const auto c = vertices[face.indices[2]].position;
            area += detail::Dot(detail::Cross(detail::Sub(b, a), detail::Sub(c, a)), normal) * .5;
        }
        return area;
    };
    for (const auto plane : {Plane{{.17, -.12, 1}, 0}, Plane{{-.17, .12, -1}, 0}}) {
        const auto reference = ComputeSection(hollow_body, plane, flat);
        const auto curved = ComputeSection(hollow_body, plane, beveled);
        const auto normal = detail::Unit(plane.normal);
        Check(reference.closed_loops == 2 && curved.invalid_domains == 0 &&
              reference.surface.vertices.size() == curved.surface.vertices.size() &&
              reference.surface.triangles.size() == curved.surface.triangles.size(),
              "rounded oblique cuts keep the exterior and both shell contours");
        for (std::size_t i = 0; i < curved.surface.vertices.size(); ++i) {
            const auto& a = reference.surface.vertices[i];
            const auto& b = curved.surface.vertices[i];
            Check(a.position.x == b.position.x && a.position.y == b.position.y && a.position.z == b.position.z &&
                  a.normal.x == b.normal.x && a.normal.y == b.normal.y && a.normal.z == b.normal.z,
                  "rounding leaves every exterior position and normal untouched");
        }
        Check(Near(projected_area(curved.cap, normal), projected_area(reference.cap, normal), 5.e-8),
              "rounding keeps the cap footprint and does not fill the inner hole");
        double max_slope = 0.;
        double max_height = 0.;
        bool flat_center = false;
        for (const auto& vertex : curved.cap.vertices) {
            const double height = detail::Dot(normal, vertex.position);
            max_height = std::max(max_height, height);
            Check(height >= -1.e-10, "cap rounding raises the exposed face on each retained side");
            flat_center |= height > .00010 && Near(detail::Dot(normal, vertex.normal), 1., 1.e-10);
            if (std::abs(height) < 1.e-10) {
                const double slope = std::acos(std::clamp(detail::Dot(normal, vertex.normal), -1., 1.));
                max_slope = std::max(max_slope, slope * (180. / 3.14159265358979323846));
            }
        }
        Check(flat_center && max_height < .00015 && Near(max_slope, 14., 1.e-7),
              "skin cap reaches a flat raised center and a 14 degree pinned edge");
        for (const auto& rim : reference.contours) {
            for (const auto& point : rim) {
                const bool pinned = std::any_of(curved.cap.vertices.begin(), curved.cap.vertices.end(), [&](const Vertex& v) {
                    const auto delta = detail::Sub(v.position, point);
                    return detail::Dot(delta, delta) < 1.e-14;
                });
                Check(pinned, "the complete outer rim and inner lip remain on the original cut plane");
            }
        }
    }
    const auto rounded_skin = [&] {
        auto skin = beveled;
        skin.skin_thickness = .0018;
        return ComputeSection(body, thin_cut, skin);
    }();
    Check(std::any_of(rounded_skin.cap.vertices.begin(), rounded_skin.cap.vertices.end(),
                      [](const Vertex& v) { return v.position.z > .95 + .00003; }),
          "a thin skin band also has interior samples for the rounded edge");

    const auto scatter_box = [](double half_width, bool open = false) {
        auto mesh = Box(.035);
        for (auto& vertex : mesh.vertices) vertex.position.z *= half_width / .035;
        if (open) mesh.triangles.erase(mesh.triangles.begin(), mesh.triangles.begin() + 2);
        mesh.vertices.push_back({{0, 0, half_width}, {0, 0, 1}, {}});
        return PrepareMesh(std::move(mesh));
    };
    auto thin_scatter = scatter_box(.004);
    auto thick_scatter = scatter_box(.05);
    auto open_scatter = scatter_box(.004, true);
    const auto central_bone = PrepareMesh(Box(.0025));
    BakeSkinScatter(thin_scatter, {});
    BakeSkinScatter(thick_scatter, {&central_bone});
    BakeSkinScatter(open_scatter, {});
    const double thin_weight = thin_scatter.mesh.vertices.back().scatter_weight;
    const double thick_weight = thick_scatter.mesh.vertices.back().scatter_weight;
    Check(thin_weight >= .68 && thick_weight > 0 && thick_weight < .04,
          "skin scattering requires a nearby exit through the exterior");
    Check(Near(open_scatter.mesh.vertices.back().scatter_weight, thick_weight),
          "an open or unconfirmed skin path uses the opaque weight");
    BakeSkinScatter(thin_scatter, {nullptr, &central_bone});
    const double obstructed = thin_scatter.mesh.vertices.back().scatter_weight;
    Check(obstructed > thick_weight && obstructed < .50 * thin_weight,
          "opaque bone attenuates a thin path without blacking out diffuse scattering");
    auto blend = Box(1);
    for (auto& vertex : blend.vertices) vertex.scatter_weight = vertex.position.z > 0 ? .7 : .1;
    SectionOptions blended_surface;
    blended_surface.include_surface = true;
    const auto blend_cut = ComputeSection(PrepareMesh(std::move(blend)), {{0, 0, 1}, 0}, blended_surface);
    for (const auto& vertex : blend_cut.surface.vertices) {
        const double expected = vertex.position.z == 0 ? .4 : .1;
        Check(Near(vertex.scatter_weight, expected), "skin scattering mask follows interpolated exterior cut vertices");
    }

    for (int i = 0; i < 90; ++i) {
        const double angle = (i + .123) * .071;
        auto cut = ComputeSection(cube, {{std::cos(angle), .55, std::sin(angle)}, std::sin(angle * 6) * .65});
        if (cut.open_components != 0 || cut.invalid_domains != 0 || cut.cap.triangles.empty())
            std::cerr << "Sweep " << i << ", closed " << cut.closed_loops << ", open " << cut.open_components
                      << ", invalid " << cut.invalid_domains << '\n';
        Check(cut.open_components == 0 && cut.invalid_domains == 0 && !cut.cap.triangles.empty(), "arbitrary-angle sweep");
    }
    std::cout << "Anatomy cut self-test passed: axial, oblique, source-edge, seam, overlap, fibers, lumen, skin, open, gap backing, skin roll, scatter and 90 sweeps.\n";
}
