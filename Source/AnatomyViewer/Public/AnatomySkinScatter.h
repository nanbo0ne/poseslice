#pragma once

#include "AnatomyCutCore.h"

namespace anatomy_cut {
namespace scatter_detail {

constexpr double ray_bias = .00020;
constexpr double minimum_hit = .00016;
constexpr double maximum_thickness = .029;
constexpr double opaque_floor = .025;

struct Ray {
    Vec3 start, direction, reciprocal;
    Ray(Vec3 surface, Vec3 unit_direction)
        : start(detail::Add(surface, detail::Mul(unit_direction, ray_bias))), direction(unit_direction),
          reciprocal{Reciprocal(direction.x), Reciprocal(direction.y), Reciprocal(direction.z)} {}

    bool Intersects(const detail::Bounds& bounds, double limit) const {
        double near = minimum_hit;
        for (int axis = 0; axis < 3; ++axis) {
            const double point = detail::Axis(start, axis), inverse = detail::Axis(reciprocal, axis);
            const double low = detail::Axis(bounds.lo, axis), high = detail::Axis(bounds.hi, axis);
            if (inverse == 0.) {
                if (point < low || point > high) return false;
                continue;
            }
            const double a = (low - point) * inverse, b = (high - point) * inverse;
            near = std::max(near, std::min(a, b));
            limit = std::min(limit, std::max(a, b));
            if (near > limit) return false;
        }
        return true;
    }

private:
    static double Reciprocal(double value) { return std::abs(value) > 1.e-12 ? 1. / value : 0.; }
};

struct Hit {
    double distance;
    double alignment = 0;
    bool found = false;
};

inline Hit FirstIntersection(const PreparedMesh& source, const Ray& ray, double limit, bool any_hit = false) {
    using namespace detail;
    Hit hit{limit};
    if (source.tree.empty()) return hit;
    const auto visit = [&](auto&& self, std::uint32_t index) -> void {
        const auto& node = source.tree[index];
        if (!ray.Intersects(node.bounds, hit.distance) || (any_hit && hit.found)) return;
        if (node.left != missing) {
            self(self, node.left);
            self(self, node.right);
            return;
        }
        for (std::uint32_t i = node.begin; i < node.end; ++i) {
            const auto& ids = source.mesh.triangles[source.order[i]].indices;
            const Vec3 a = source.mesh.vertices[ids[0]].position;
            const Vec3 ab = Sub(source.mesh.vertices[ids[1]].position, a);
            const Vec3 ac = Sub(source.mesh.vertices[ids[2]].position, a);
            const Vec3 p = Cross(ray.direction, ac);
            const double determinant = Dot(ab, p);
            if (std::abs(determinant) <= 1.e-16) continue;
            const Vec3 from_a = Sub(ray.start, a);
            const double inverse = 1. / determinant;
            const double u = Dot(from_a, p) * inverse;
            if (u < -1.e-8 || u > 1.00000001) continue;
            const Vec3 q = Cross(from_a, ab);
            const double v = Dot(ray.direction, q) * inverse;
            if (v < -1.e-8 || u + v > 1.00000001) continue;
            const double distance = Dot(ac, q) * inverse;
            if (distance <= minimum_hit || distance >= hit.distance) continue;
            if (any_hit) { hit = {distance, 0., true}; return; }
            // Positive alignment means the first intersection is an exit through the opposite skin.
            const auto face_normal = Cross(ab, ac);
            hit = {distance, Dot(face_normal, ray.direction) / std::sqrt(Dot(face_normal, face_normal)), true};
        }
    };
    visit(visit, 0);
    return hit;
}

inline double Smooth(double lo, double hi, double value) {
    const double t = std::clamp((value - lo) / (hi - lo), 0., 1.);
    return t * t * (3. - 2. * t);
}

struct LightPath {
    double thin = 0.;
    bool bone_blocked = false;
};

inline LightPath Sample(const PreparedMesh& skin, const std::vector<const PreparedMesh*>& bones, Vec3 point, Vec3 direction) {
    const Ray ray(point, direction);
    const Hit exit = FirstIntersection(skin, ray, maximum_thickness - ray_bias);
    if (!exit.found || exit.alignment < .32 || exit.distance + ray_bias < .0010) return {};
    const double thin = (1. - Smooth(.004, maximum_thickness, exit.distance + ray_bias)) *
        Smooth(.32, .66, exit.alignment);
    if (thin <= .01) return {};
    for (const auto* bone : bones) {
        if (bone && FirstIntersection(*bone, ray, exit.distance, true).found) return {thin, true};
    }
    return {thin, false};
}

} // namespace scatter_detail

// Inputs are prepared in the same body-local meter coordinate system. Only the vertex mask changes.
inline void BakeSkinScatter(PreparedMesh& skin, const std::vector<const PreparedMesh*>& bones) {
    using namespace detail;
    using namespace scatter_detail;
    for (auto& vertex : skin.mesh.vertices) {
        vertex.scatter_weight = opaque_floor;
        if (!Finite(vertex.position) || !Finite(vertex.normal) || Dot(vertex.normal, vertex.normal) < 1.e-10) continue;
        const Vec3 inward = Mul(Unit(vertex.normal), -1.);
        const auto straight = Sample(skin, bones, vertex.position, inward);
        if (straight.thin <= .01) continue;
        const Vec3 seed = std::abs(inward.z) < .8 ? Vec3{0, 0, 1} : Vec3{0, 1, 0};
        const Vec3 tangent = Unit(Cross(seed, inward));
        const auto left = Sample(skin, bones, vertex.position, Unit(Add(inward, Mul(tangent, .20))));
        const auto right = Sample(skin, bones, vertex.position, Unit(Sub(inward, Mul(tangent, .20))));
        // The canted probes reject grazing folds and keep a single hard bone hit from outlining the bone.
        const double thin = std::min(straight.thin, .5 * (left.thin + right.thin));
        const double total = 2 * straight.thin + left.thin + right.thin;
        const double blocked = 2 * straight.thin * double(straight.bone_blocked) +
            left.thin * double(left.bone_blocked) + right.thin * double(right.bone_blocked);
        vertex.scatter_weight += .83 * std::sqrt(thin) * (1. - .64 * blocked / total);
    }
}

} // namespace anatomy_cut
