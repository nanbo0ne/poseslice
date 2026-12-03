#pragma once

#include "AnatomyCutCore.h"

#include <string_view>

namespace anatomy_cut {

struct RetractionOptions {
    double depth = 0;
    double falloff = .008;
    double variation = .14;
    double epsilon = 1e-5;
    double contour_inset = 0;
    double contour_falloff = .020;
};

// Source geometry uses meters. Values describe the visual response of each tissue.
inline RetractionOptions RetractionFor(std::string_view layer, std::string_view kind = {}) {
    if (kind == "sheet") return {};
    if (layer == "bone" || layer == "approx_marrow") return {.0008, .0055, .08};
    if (layer == "skin" || kind == "skin") return {.00105, .0065, .12, 1e-5, .0037, .021};
    if (layer == "muscle") return {.00245, .010, .17};
    if (layer == "approx_fat" || layer == "breast_fat") return {.0022, .009, .15};
    if (layer == "arteries" || layer == "veins" || layer == "lymph" || layer == "nerves") return {.0013, .006, .11};
    return {.0018, .008, .14};
}

namespace retraction_detail {

struct Edge {
    Vec2 start, direction;
    Vec2 inset_start, inset_end;
};

inline constexpr double roll_reach = .026;
using EdgeGrid = std::unordered_map<detail::GridCell, std::vector<std::size_t>, detail::CellHash>;

inline detail::GridCell RollCell(Vec2 point) {
    return {static_cast<std::int64_t>(std::floor(point.x / roll_reach)),
            static_cast<std::int64_t>(std::floor(point.y / roll_reach))};
}

inline EdgeGrid IndexRollEdges(const std::vector<Edge>& edges, double padding) {
    using namespace detail;
    EdgeGrid grid;
    for (std::size_t i = 0; i < edges.size(); ++i) {
        const auto& edge = edges[i];
        const Vec2 end = Add(edge.start, edge.direction);
        const auto low = RollCell({std::min(edge.start.x, end.x) - padding, std::min(edge.start.y, end.y) - padding});
        const auto high = RollCell({std::max(edge.start.x, end.x) + padding, std::max(edge.start.y, end.y) + padding});
        for (auto y = low.y; y <= high.y; ++y) {
            for (auto x = low.x; x <= high.x; ++x) grid[{x, y}].push_back(i);
        }
    }
    return grid;
}

inline std::vector<Edge> ContourField(const SectionResult& section, const detail::Frame& frame, double maximum_inset) {
    using namespace detail;
    std::vector<std::vector<Vec2>> loops;
    std::vector<Edge> edges;
    for (const auto& contour : section.contours) {
        if (contour.size() < 3) continue;
        auto& loop = loops.emplace_back();
        loop.reserve(contour.size());
        for (const auto& position : contour) loop.push_back(frame.Project(position));
        for (std::size_t i = 0; i < loop.size(); ++i) {
            const Vec2 point = loop[i];
            edges.push_back({point, Sub(loop[(i + 1) % loop.size()], point), {}, {}});
        }
    }
    std::size_t first = 0;
    for (const auto& loop : loops) {
        std::vector<Vec2> insets(loop.size());
        for (std::size_t i = 0; i < loop.size(); ++i) {
            const Vec2 point = loop[i];
            const auto sample = [&](int direction) {
                constexpr double reach = .004;
                double remaining = reach;
                auto previous = point;
                auto index = i;
                for (std::size_t step = 0; step < loop.size() / 2; ++step) {
                    index = direction > 0 ? (index + 1) % loop.size() : (index + loop.size() - 1) % loop.size();
                    const auto delta = Sub(loop[index], previous);
                    const double length = std::sqrt(Dot(delta, delta));
                    if (length >= remaining) return Add(previous, Mul(delta, remaining / length));
                    remaining -= length;
                    previous = loop[index];
                }
                return previous;
            };
            const auto tangent = Sub(sample(1), sample(-1));
            const double length = std::sqrt(Dot(tangent, tangent));
            if (length < 1.e-6) continue;
            const Vec2 inward{-tangent.y / length, tangent.x / length};
            double local_width = maximum_inset / .14;
            for (const auto& edge : edges) {
                const double denom = Cross(inward, edge.direction);
                if (std::abs(denom) < 1.e-13) continue;
                const auto delta = Sub(edge.start, point);
                const double distance = Cross(delta, edge.direction) / denom;
                if (distance <= .00003 || distance >= local_width) continue;
                const double along = Cross(delta, inward) / denom;
                if (along >= 0 && along <= 1) local_width = distance;
            }
            insets[i] = Mul(inward, .14 * local_width);
        }
        for (std::size_t i = 0; i < loop.size(); ++i) {
            edges[first + i].inset_start = insets[i];
            edges[first + i].inset_end = insets[(i + 1) % loop.size()];
        }
        first += loop.size();
    }
    return edges;
}

struct EdgeHit {
    const Edge* edge = nullptr;
    Vec2 delta;
    double squared_distance = 0, fraction = 0, inverse_squared_length = 0;
};

inline EdgeHit NearestRollEdge(const std::vector<Edge>& edges, const EdgeGrid& grid, Vec2 position, double reach) {
    using namespace detail;
    EdgeHit hit;
    hit.squared_distance = reach * reach;
    const auto candidates = grid.find(RollCell(position));
    if (candidates == grid.end()) return hit;
    for (const auto index : candidates->second) {
        const auto& edge = edges[index];
        const double length = Dot(edge.direction, edge.direction);
        if (length <= 1.e-14) continue;
        const double fraction = std::clamp(Dot(Sub(position, edge.start), edge.direction) / length, 0., 1.);
        const Vec2 delta = Sub(position, Add(edge.start, Mul(edge.direction, fraction)));
        const double distance = Dot(delta, delta);
        if (distance >= hit.squared_distance) continue;
        hit = {&edge, delta, distance, fraction, 1 / length};
    }
    return hit;
}

struct InsetSample {
    Vec2 value, derivative_u, derivative_v;
};

inline InsetSample LocalInset(const std::vector<Edge>& edges, const EdgeGrid& grid, Vec2 position) {
    using namespace detail;
    const auto hit = NearestRollEdge(edges, grid, position, roll_reach);
    if (!hit.edge) return {};
    const auto& edge = *hit.edge;
    const Vec2 change = Sub(edge.inset_end, edge.inset_start);
    const Vec2 inset = Add(edge.inset_start, Mul(change, hit.fraction));
    // Suppress the field away from the outer skin contour, including nearby uncut folds.
    constexpr double cross_falloff = .014;
    const double distance = std::sqrt(hit.squared_distance);
    const double across = std::clamp((roll_reach - distance) / cross_falloff, 0., 1.);
    const double weight = across * across * (3 - 2 * across);
    const double across_rate = distance > 0 ? -6 * across * (1 - across) / (cross_falloff * distance) : 0.;
    const double along_rate = hit.fraction > 0 && hit.fraction < 1 ? hit.inverse_squared_length * weight : 0.;
    return {Mul(inset, weight),
            Add(Mul(change, along_rate * edge.direction.x), Mul(inset, across_rate * hit.delta.x)),
            Add(Mul(change, along_rate * edge.direction.y), Mul(inset, across_rate * hit.delta.y))};
}

} // namespace retraction_detail

struct SkinRollField {
    Plane plane;
    detail::Frame frame{Plane{}};
    RetractionOptions options;
    std::vector<retraction_detail::Edge> edges;
    retraction_detail::EdgeGrid grid;
};

inline SkinRollField BuildSkinRollField(const SectionResult& skin, Plane plane,
    RetractionOptions options = RetractionFor("skin")) {
    using namespace detail;
    SkinRollField result;
    const double length = std::sqrt(Dot(plane.normal, plane.normal));
    if (!std::isfinite(length) || length <= 0 || !std::isfinite(plane.offset) || skin.contours.empty() ||
        !std::isfinite(options.contour_inset) || options.contour_inset <= 0 ||
        !std::isfinite(options.contour_falloff) || options.contour_falloff <= 0 ||
        !std::isfinite(options.epsilon) || options.epsilon <= 0) return result;
    result.plane = {Mul(plane.normal, 1 / length), plane.offset / length};
    result.frame = Frame(result.plane);
    result.options = options;
    result.edges = retraction_detail::ContourField(skin, result.frame, options.contour_inset);
    result.grid = retraction_detail::IndexRollEdges(result.edges, retraction_detail::roll_reach);
    return result;
}

inline void ApplySkinRollField(const SkinRollField& field, SectionResult& near, SectionResult* far = nullptr) {
    using namespace detail;
    using namespace retraction_detail;
    if (field.edges.empty()) return;
    const auto& plane = field.plane;
    const auto& frame = field.frame;
    const auto& options = field.options;
    const auto sample = [&](Vec2 point) { return LocalInset(field.edges, field.grid, point); };
    const auto apply = [&](SectionResult& result, double direction) {
        // The cap triangulator can insert extra vertices along a clipped side's rim.
        // Interpolate both meshes along the same displaced contour edges at that seam.
        std::vector<Edge> seam;
        if (!result.cap.vertices.empty() && !result.surface.vertices.empty()) {
            for (const auto& contour : result.contours) {
                if (contour.size() < 3) continue;
                std::vector<Vec2> points, shifts;
                points.reserve(contour.size());
                shifts.reserve(contour.size());
                for (const auto& position : contour) {
                    const Vec2 point = frame.Project(position);
                    points.push_back(point);
                    shifts.push_back(sample(point).value);
                }
                for (std::size_t i = 0; i < points.size(); ++i) {
                    const auto next = (i + 1) % points.size();
                    seam.push_back({points[i], Sub(points[next], points[i]), shifts[i], shifts[next]});
                }
            }
        }
        const double seam_tolerance = 2 * options.epsilon;
        const auto seam_grid = IndexRollEdges(seam, seam_tolerance);
        for (Mesh* mesh : {&result.cap, &result.surface}) {
            for (auto& vertex : mesh->vertices) {
                const double depth = direction * (plane.offset - Dot(vertex.position, plane.normal));
                if (depth < -options.epsilon || depth >= options.contour_falloff) continue;
                const Vec2 point = frame.Project(vertex.position);
                auto inset = sample(point);
                const bool on_cut = std::abs(depth) <= options.epsilon;
                if (on_cut) {
                    const auto hit = NearestRollEdge(seam, seam_grid, point, seam_tolerance);
                    if (hit.edge) {
                        inset.value = Add(Mul(hit.edge->inset_start, 1 - hit.fraction), Mul(hit.edge->inset_end, hit.fraction));
                    }
                }
                const Vec3 lateral = Add(Mul(frame.u, inset.value.x), Mul(frame.v, inset.value.y));
                if (Dot(lateral, lateral) == 0) continue;
                const double t = on_cut ? 0. : depth / options.contour_falloff;
                const double remain = 1 - t;
                const double weight = remain * remain * (1 + 2 * t);
                const double rate = -6 * t * remain / options.contour_falloff;
                vertex.position = Add(vertex.position, Mul(lateral, weight));
                // Inverse transpose of the local shear, including the in-plane field gradient.
                const double a = 1 + weight * inset.derivative_u.x, b = weight * inset.derivative_v.x;
                const double c = weight * inset.derivative_u.y, d = 1 + weight * inset.derivative_v.y;
                const double determinant = a * d - b * c;
                double u = Dot(vertex.normal, frame.u), v = Dot(vertex.normal, frame.v);
                if (determinant > .2) {
                    const double mapped_u = (d * u - c * v) / determinant;
                    v = (a * v - b * u) / determinant;
                    u = mapped_u;
                }
                const double n = Dot(vertex.normal, frame.n) + direction * rate * (u * inset.value.x + v * inset.value.y);
                vertex.normal = Unit(Add(Add(Mul(frame.u, u), Mul(frame.v, v)), Mul(frame.n, n)));
            }
        }
    };
    apply(near, 1.);
    if (far) apply(*far, -1.);
}

inline void RollSkinContour(SectionResult& near, SectionResult* far, Plane plane, RetractionOptions options) {
    ApplySkinRollField(BuildSkinRollField(near, plane, options), near, far);
}

// Pass the actual plane that clipped this half (negate both normal and offset for the opposite half).
// The affine field on the cut preserves shared edges even with unmatched cap/side tessellation.
inline void RetractCut(SectionResult& result, Plane retained_plane, RetractionOptions options) {
    using namespace detail;
    const double length = std::sqrt(Dot(retained_plane.normal, retained_plane.normal));
    if (!std::isfinite(length) || length <= 0 || !std::isfinite(retained_plane.offset) ||
        !std::isfinite(options.depth) || options.depth <= 0 || !std::isfinite(options.falloff) || options.falloff <= 0 ||
        !std::isfinite(options.variation) || !std::isfinite(options.epsilon) || options.epsilon <= 0) return;

    const Vec3 normal = Mul(retained_plane.normal, 1 / length);
    const double offset = retained_plane.offset / length;
    const auto tangent = [&](Vec3 direction) { return Sub(direction, Mul(normal, Dot(direction, normal))); };
    Vec3 incline = tangent({.68, -.38, .62});
    if (Dot(incline, incline) < .04) incline = tangent({-.17, .91, .36});
    incline = Unit(incline);
    const Vec3 wave = tangent({47., -26., 37.});

    const auto signed_depth = [&](Vec3 position) { return offset - Dot(position, normal); };
    const auto in_band = [&](double depth) { return depth >= -options.epsilon && depth < options.falloff; };
    double low = std::numeric_limits<double>::infinity();
    double high = -low;
    for (const Mesh* mesh : {&result.cap, &result.surface}) {
        for (const Vertex& vertex : mesh->vertices) {
            if (!in_band(signed_depth(vertex.position))) continue;
            const double along = Dot(vertex.position, incline);
            low = std::min(low, along);
            high = std::max(high, along);
        }
    }
    if (low > high) return;

    const double center = (low + high) * .5;
    const double half_span = std::max(.032, (high - low) * .5);
    // Bound displacement relative to the interval so the depth map stays monotonic.
    const double base = std::min(options.depth, .35 * options.falloff);
    const double spread = base * std::clamp(options.variation, 0., .20);
    const Vec3 incline_gradient = Mul(incline, spread / half_span);
    for (Mesh* mesh : {&result.cap, &result.surface}) {
        for (Vertex& vertex : mesh->vertices) {
            const double depth = signed_depth(vertex.position);
            if (!in_band(depth)) continue;
            const bool on_cut = std::abs(depth) <= options.epsilon;
            const double t = on_cut ? 0. : depth / options.falloff;
            const double remain = 1 - t;
            const double falloff = remain * remain * (1 + 2 * t);
            const double falloff_rate = -6 * t * remain;
            // The ripple only affects the neighboring tissue. At the shared cap seam it
            // and its derivatives vanish, leaving the same affine displacement on both meshes.
            const double wave_window = 16 * t * t * remain * remain;
            const double wave_rate = 32 * t * remain * (1 - 2 * t);
            const double phase = Dot(vertex.position, wave) + .39;
            const double wave_amount = .45 * spread;
            const double sine = std::sin(phase);
            const double amplitude = base + spread * (Dot(vertex.position, incline) - center) / half_span +
                wave_amount * wave_window * sine;
            const double depth_rate = (falloff_rate * amplitude + falloff * wave_amount * wave_rate * sine) / options.falloff;
            const Vec3 tangent_gradient = Add(incline_gradient, Mul(wave, wave_amount * wave_window * std::cos(phase)));
            const Vec3 gradient = Sub(Mul(tangent_gradient, falloff), Mul(normal, depth_rate));
            const double recession = falloff * amplitude;
            vertex.position = Add(vertex.position, Mul(normal, (on_cut ? depth : 0.) - recession));
            // Inverse transpose of the axial deformation Jacobian; preserve imported shading.
            vertex.normal = Unit(Add(vertex.normal, Mul(gradient, Dot(vertex.normal, normal) / (1 + depth_rate))));
        }
    }
}

} // namespace anatomy_cut
