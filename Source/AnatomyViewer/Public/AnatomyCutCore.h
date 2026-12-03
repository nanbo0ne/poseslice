#pragma once

#include <algorithm>
#include <array>
#include <cmath>
#include <cstdint>
#include <limits>
#include <numeric>
#include <unordered_map>
#include <utility>
#include <vector>

namespace anatomy_cut {

struct Vec2 { double x = 0, y = 0; };
struct Vec3 { double x = 0, y = 0, z = 0; };
struct Vertex { Vec3 position, normal; Vec2 uv; double scatter_weight = 1.; };
struct Triangle {
    std::array<std::uint32_t, 3> indices{};
    std::int32_t material = 0;
};
struct Mesh { std::vector<Vertex> vertices; std::vector<Triangle> triangles; };

// The retained half-space is dot(normal, position) <= offset.
struct Plane { Vec3 normal{0, 0, 1}; double offset = 0; };
struct SectionOptions {
    bool include_surface = false;
    double skin_thickness = 0;
    double epsilon = 1e-5;
    bool flip = false;
    bool align_fiber = false;
    bool capture_open_bounds = false;
    bool capture_contours = false;
    bool cap_disjoint_from_open = false;
    double cap_edge_width = 0;
    double cap_edge_degrees = 0;
};
struct SectionResult {
    Mesh cap, surface;
    std::size_t closed_loops = 0;
    std::size_t open_components = 0;
    std::size_t invalid_domains = 0;
    std::vector<std::array<Vec3, 4>> open_bounds;
    std::vector<std::vector<Vec3>> contours;
};

namespace detail {

inline Vec2 Add(Vec2 a, Vec2 b) { return {a.x + b.x, a.y + b.y}; }
inline Vec2 Sub(Vec2 a, Vec2 b) { return {a.x - b.x, a.y - b.y}; }
inline Vec2 Mul(Vec2 a, double s) { return {a.x * s, a.y * s}; }
inline double Cross(Vec2 a, Vec2 b) { return a.x * b.y - a.y * b.x; }
inline double Dot(Vec2 a, Vec2 b) { return a.x * b.x + a.y * b.y; }
inline Vec3 Add(Vec3 a, Vec3 b) { return {a.x + b.x, a.y + b.y, a.z + b.z}; }
inline Vec3 Sub(Vec3 a, Vec3 b) { return {a.x - b.x, a.y - b.y, a.z - b.z}; }
inline Vec3 Mul(Vec3 a, double s) { return {a.x * s, a.y * s, a.z * s}; }
inline double Dot(Vec3 a, Vec3 b) { return a.x * b.x + a.y * b.y + a.z * b.z; }
inline Vec3 Cross(Vec3 a, Vec3 b) {
    return {a.y * b.z - a.z * b.y, a.z * b.x - a.x * b.z, a.x * b.y - a.y * b.x};
}
inline Vec3 Unit(Vec3 a) {
    const double l = std::sqrt(Dot(a, a));
    return l > 0 ? Mul(a, 1 / l) : Vec3{};
}
inline double Axis(Vec3 a, int axis) { return axis == 0 ? a.x : (axis == 1 ? a.y : a.z); }
inline bool Finite(Vec3 a) { return std::isfinite(a.x) && std::isfinite(a.y) && std::isfinite(a.z); }

struct Bounds {
    Vec3 lo{std::numeric_limits<double>::max(), std::numeric_limits<double>::max(), std::numeric_limits<double>::max()};
    Vec3 hi{-std::numeric_limits<double>::max(), -std::numeric_limits<double>::max(), -std::numeric_limits<double>::max()};
    void AddPoint(Vec3 p) {
        lo = {std::min(lo.x, p.x), std::min(lo.y, p.y), std::min(lo.z, p.z)};
        hi = {std::max(hi.x, p.x), std::max(hi.y, p.y), std::max(hi.z, p.z)};
    }
    std::pair<double, double> Distances(Plane plane) const {
        const Vec3 n = plane.normal;
        const Vec3 nearest{n.x >= 0 ? lo.x : hi.x, n.y >= 0 ? lo.y : hi.y, n.z >= 0 ? lo.z : hi.z};
        const Vec3 furthest{n.x >= 0 ? hi.x : lo.x, n.y >= 0 ? hi.y : lo.y, n.z >= 0 ? hi.z : lo.z};
        return {Dot(nearest, n) - plane.offset, Dot(furthest, n) - plane.offset};
    }
};

inline constexpr std::uint32_t missing = std::numeric_limits<std::uint32_t>::max();
struct Node {
    Bounds bounds;
    std::uint32_t begin = 0, end = 0, left = missing, right = missing;
};

struct Frame {
    Vec3 origin, u, v, n;
    explicit Frame(Plane p, Vec3 fiber = {}) : origin(Mul(p.normal, p.offset)), n(p.normal) {
        const Vec3 seed = std::abs(n.z) < .9 ? Vec3{0, 0, 1} : Vec3{0, 1, 0};
        const Vec3 along_slice = Sub(fiber, Mul(n, Dot(fiber, n)));
        // At near-perpendicular cuts the fiber has no useful in-plane direction.
        u = Dot(along_slice, along_slice) >= .0025 ? Unit(along_slice) : Unit(Cross(seed, n));
        v = Cross(n, u);
    }
    Vec2 Project(Vec3 p) const { const auto q = Sub(p, origin); return {Dot(q, u), Dot(q, v)}; }
    Vec3 Lift(Vec2 p) const { return Add(origin, Add(Mul(u, p.x), Mul(v, p.y))); }
};

inline std::uint64_t EdgeKey(std::uint32_t a, std::uint32_t b) {
    if (b < a) std::swap(a, b);
    return (static_cast<std::uint64_t>(a) << 32) | b;
}

struct GridCell {
    std::int64_t x, y;
    bool operator==(GridCell b) const { return x == b.x && y == b.y; }
};
struct CellHash {
    std::size_t operator()(GridCell g) const {
        const auto x = static_cast<std::uint64_t>(g.x);
        const auto y = static_cast<std::uint64_t>(g.y);
        return static_cast<std::size_t>((x * 0x9e3779b97f4a7c15ULL) ^ (y * 0x517cc1b727220a95ULL));
    }
};

class Weld {
public:
    explicit Weld(double tolerance) : epsilon(tolerance) {}

    std::uint32_t Point(Vec2 p) {
        const GridCell cell{static_cast<std::int64_t>(std::floor(p.x / epsilon)),
                            static_cast<std::int64_t>(std::floor(p.y / epsilon))};
        for (int y = -1; y <= 1; ++y) {
            for (int x = -1; x <= 1; ++x) {
                const auto bucket = cells.find({cell.x + x, cell.y + y});
                if (bucket == cells.end()) continue;
                for (const std::uint32_t id : bucket->second) {
                    const Vec2 d = Sub(points[id], p);
                    if (Dot(d, d) <= epsilon * epsilon) return id;
                }
            }
        }
        const auto id = static_cast<std::uint32_t>(points.size());
        points.push_back(p);
        cells[cell].push_back(id);
        return id;
    }

    std::vector<Vec2> points;

private:
    double epsilon;
    std::unordered_map<GridCell, std::vector<std::uint32_t>, CellHash> cells;
};

struct Segment {
    std::uint32_t a, b;
    bool split = false, inside = false, outside = false;
    int direction = 0;
};

class Intersections {
public:
    explicit Intersections(double epsilon) : weld(epsilon) {}

    void AddEdge(Vec2 a, Vec2 b, int side) {
        const std::uint32_t a_id = weld.Point(a), b_id = weld.Point(b);
        if (a_id == b_id) return;
        const auto [it, created] = index.emplace(EdgeKey(a_id, b_id), edges.size());
        if (created) edges.push_back({a_id, b_id});
        auto& edge = edges[it->second];
        edge.split |= side == 0;
        edge.inside |= side < 0;
        edge.outside |= side > 0;
        edge.direction += edge.a == a_id ? 1 : -1;
    }

    std::vector<std::vector<Vec2>> ClosedContours(std::size_t& open_components,
        std::vector<std::array<Vec2, 4>>* open_bounds = nullptr) const {
        struct Link { std::uint32_t node; int direction; };
        std::vector<std::vector<Link>> adjacent(weld.points.size());
        for (const Segment& edge : edges) {
            // An edge on the plane only cuts the volume when its incident faces straddle it.
            if (!edge.split && !(edge.inside && edge.outside)) continue;
            const int orientation = (edge.direction > 0) - (edge.direction < 0);
            adjacent[edge.a].push_back({edge.b, orientation});
            adjacent[edge.b].push_back({edge.a, -orientation});
        }
        std::vector<std::vector<Vec2>> loops;
        std::vector<unsigned char> visited(adjacent.size(), 0);
        std::vector<std::uint32_t> work;
        for (std::uint32_t point = 0; point < adjacent.size(); ++point) {
            if (adjacent[point].empty() || visited[point]) continue;
            work.clear();
            work.push_back(point);
            visited[point] = 1;
            bool closed = true;
            for (std::size_t i = 0; i < work.size(); ++i) {
                const auto& links = adjacent[work[i]];
                closed &= links.size() == 2;
                for (const Link& link : links) {
                    if (visited[link.node]) continue;
                    visited[link.node] = 1;
                    work.push_back(link.node);
                }
            }
            if (!closed || work.size() < 3) {
                ++open_components;
                if (open_bounds) {
                    Vec2 lo = weld.points[point], hi = lo;
                    for (const auto id : work) {
                        const Vec2 p = weld.points[id];
                        lo = {std::min(lo.x, p.x), std::min(lo.y, p.y)};
                        hi = {std::max(hi.x, p.x), std::max(hi.y, p.y)};
                    }
                    open_bounds->push_back({lo, {hi.x, lo.y}, hi, {lo.x, hi.y}});
                }
                continue;
            }
            std::vector<Vec2> loop;
            loop.reserve(work.size());
            auto previous = missing;
            auto current = point;
            int orientation = 0;
            do {
                loop.push_back(weld.points[current]);
                const auto& links = adjacent[current];
                const auto next = links.front().node == previous ? links.back() : links.front();
                orientation += next.direction;
                previous = current;
                current = next.node;
            } while (current != point);
            if (orientation < 0) std::reverse(loop.begin(), loop.end());
            loops.push_back(std::move(loop));
        }
        return loops;
    }

private:
    Weld weld;
    std::vector<Segment> edges;
    std::unordered_map<std::uint64_t, std::size_t> index;
};

inline double Area(const std::vector<Vec2>& loop) {
    double twice = 0;
    for (std::size_t i = 0; i < loop.size(); ++i) twice += Cross(loop[i], loop[(i + 1) % loop.size()]);
    return twice / 2;
}

inline bool Contains(const std::vector<Vec2>& loop, Vec2 p) {
    bool inside = false;
    for (std::size_t i = 0, j = loop.size() - 1; i < loop.size(); j = i++) {
        const Vec2 a = loop[j], b = loop[i];
        if ((a.y > p.y) != (b.y > p.y) && a.x + (p.y - a.y) * (b.x - a.x) / (b.y - a.y) > p.x)
            inside = !inside;
    }
    return inside;
}

inline std::vector<Vec2> OffsetContour(const std::vector<Vec2>& loop, double inward, double epsilon) {
    if (std::abs(Area(loop)) <= epsilon * epsilon) return {};
    const double orientation = Area(loop) > 0 ? 1.0 : -1.0;
    std::vector<Vec2> offset;
    offset.reserve(loop.size());
    for (std::size_t i = 0; i < loop.size(); ++i) {
        const Vec2 current = loop[i];
        const Vec2 previous = Sub(current, loop[(i + loop.size() - 1) % loop.size()]);
        const Vec2 next = Sub(loop[(i + 1) % loop.size()], current);
        const double prev_length = std::sqrt(Dot(previous, previous));
        const double next_length = std::sqrt(Dot(next, next));
        if (prev_length <= epsilon || next_length <= epsilon) return {};
        const auto prev_normal = Mul(Vec2{-previous.y, previous.x}, orientation / prev_length);
        const auto next_normal = Mul(Vec2{-next.y, next.x}, orientation / next_length);
        const double denominator = 1 + Dot(prev_normal, next_normal);
        if (denominator < .1) return {};
        offset.push_back(Add(current, Mul(Add(prev_normal, next_normal), inward / denominator)));
    }
    if (Area(offset) * orientation <= epsilon * epsilon) return {};
    for (std::size_t i = 0; i < offset.size(); ++i) {
        const Vec2 a = offset[i], b = offset[(i + 1) % offset.size()];
        const bool should_be_inside = inward > 0;
        if (Contains(loop, a) != should_be_inside || Contains(loop, Mul(Add(a, b), .5)) != should_be_inside)
            return {};
    }
    return offset;
}

struct ScanEdge {
    Vec2 a, b;
    int winding;
    double At(double y) const {
        return a.x + (b.x - a.x) * std::clamp((y - a.y) / (b.y - a.y), 0.0, 1.0);
    }
};

using ContourRect = std::array<Vec2, 4>;

inline ContourRect LoopBounds(const std::vector<Vec2>& loop) {
    Vec2 lo = loop.front(), hi = lo;
    for (const Vec2 point : loop) {
        lo = {std::min(lo.x, point.x), std::min(lo.y, point.y)};
        hi = {std::max(hi.x, point.x), std::max(hi.y, point.y)};
    }
    return {lo, {hi.x, lo.y}, hi, {lo.x, hi.y}};
}

inline void SeparateUncertainLoops(std::vector<std::vector<Vec2>>& loops,
                                  std::vector<ContourRect>& openings, double epsilon) {
    const auto overlaps = [epsilon](const ContourRect& a, const ContourRect& b) {
        return a[0].x <= b[2].x + epsilon && b[0].x <= a[2].x + epsilon &&
               a[0].y <= b[2].y + epsilon && b[0].y <= a[2].y + epsilon;
    };
    std::vector<ContourRect> bounds;
    bounds.reserve(loops.size());
    for (const auto& loop : loops) bounds.push_back(LoopBounds(loop));
    std::vector<bool> rejected(loops.size());
    // Keep intersecting or nested contours together so no inner wall becomes a solid cap.
    for (std::size_t blocker = 0; blocker < openings.size(); ++blocker) {
        for (std::size_t i = 0; i < loops.size(); ++i) {
            if (rejected[i] || !overlaps(openings[blocker], bounds[i])) continue;
            rejected[i] = true;
            openings.push_back(bounds[i]);
        }
    }
    std::vector<std::vector<Vec2>> retained;
    retained.reserve(loops.size());
    for (std::size_t i = 0; i < loops.size(); ++i)
        if (!rejected[i]) retained.push_back(std::move(loops[i]));
    loops = std::move(retained);
}

inline void AddCrossingLevels(const std::vector<ScanEdge>& edges, std::vector<double>& levels) {
    // Order along X can also change where overlapping tissue contours cross between vertices.
    std::vector<const ScanEdge*> active;
    for (const auto& current : edges) {
        active.erase(std::remove_if(active.begin(), active.end(), [&](const ScanEdge* edge) { return edge->b.y <= current.a.y; }),
                     active.end());
        const Vec2 delta = Sub(current.b, current.a);
        for (const auto* edge : active) {
            if (std::max(current.a.x, current.b.x) <= std::min(edge->a.x, edge->b.x)
                || std::max(edge->a.x, edge->b.x) <= std::min(current.a.x, current.b.x)) continue;
            const Vec2 other = Sub(edge->b, edge->a);
            const double determinant = Cross(delta, other);
            if (determinant == 0) continue;
            const Vec2 difference = Sub(edge->a, current.a);
            const double at = Cross(difference, other) / determinant;
            const double other_at = Cross(difference, delta) / determinant;
            if (at > 0 && at < 1 && other_at > 0 && other_at < 1)
                levels.push_back(current.a.y + delta.y * at);
        }
        active.push_back(&current);
    }
}

// Each arrangement strip follows oriented winding: overlapping solid components union,
// while an opposed inner shell remains a hole even where several other loops overlap.
inline bool FillContours(const std::vector<std::vector<Vec2>>& loops, const Frame& frame,
                         double epsilon, Mesh& result) {
    std::vector<ScanEdge> edges;
    std::vector<double> levels;
    for (const auto& loop : loops) {
        for (std::size_t i = 0; i < loop.size(); ++i) {
            Vec2 a = loop[i], b = loop[(i + 1) % loop.size()];
            levels.push_back(a.y);
            if (a.y == b.y) continue;
            const int winding = a.y < b.y ? 1 : -1;
            if (winding < 0) std::swap(a, b);
            edges.push_back({a, b, winding});
        }
    }
    if (levels.empty()) return true;
    std::stable_sort(edges.begin(), edges.end(), [](const ScanEdge& a, const ScanEdge& b) { return a.a.y < b.a.y; });
    AddCrossingLevels(edges, levels);
    std::sort(levels.begin(), levels.end());
    levels.erase(std::unique(levels.begin(), levels.end()), levels.end());
    Weld welded(epsilon);
    std::vector<std::size_t> active;
    std::size_t next = 0;
    auto triangle = [&](Vec2 a, Vec2 b, Vec2 c) {
        if (Cross(Sub(b, a), Sub(c, a)) <= epsilon * epsilon * .01) return;
        std::array<std::uint32_t, 3> ids{welded.Point(a), welded.Point(b), welded.Point(c)};
        if (ids[0] == ids[1] || ids[1] == ids[2] || ids[2] == ids[0]) return;
        const auto& points = welded.points;
        if (Cross(Sub(points[ids[1]], points[ids[0]]), Sub(points[ids[2]], points[ids[0]])) <= 0) return;
        result.triangles.push_back({ids, 0});
    };
    for (std::size_t i = 1; i < levels.size(); ++i) {
        const double lo = levels[i - 1], hi = levels[i];
        // Projection roundoff can split a horizontal edge into an infinitesimal strip.
        if (hi - lo <= epsilon * .01) continue;
        const double middle = lo + (hi - lo) * .5;
        while (next < edges.size() && edges[next].a.y <= lo) active.push_back(next++);
        active.erase(std::remove_if(active.begin(), active.end(), [&](std::size_t k) { return edges[k].b.y <= lo; }),
                     active.end());
        if (active.size() % 2 != 0) return false;
        std::sort(active.begin(), active.end(), [&](std::size_t a, std::size_t b) {
            const double x1 = edges[a].At(middle), x2 = edges[b].At(middle);
            return x1 == x2 ? a < b : x1 < x2;
        });
        for (std::size_t j = 1; j < active.size(); ++j) {
            const auto& left = edges[active[j - 1]];
            const auto& right = edges[active[j]];
            if (left.At(lo) > right.At(lo) + epsilon || left.At(hi) > right.At(hi) + epsilon) return false;
        }
        int winding = 0;
        for (std::size_t j = 0; j + 1 < active.size(); ++j) {
            const auto& left = edges[active[j]];
            winding += left.winding;
            if (winding == 0) continue;
            const auto& right = edges[active[j + 1]];
            const Vec2 a{left.At(lo), lo}, b{right.At(lo), lo};
            const Vec2 c{right.At(hi), hi}, d{left.At(hi), hi};
            triangle(a, b, c);
            triangle(a, c, d);
        }
        if (!active.empty() && winding + edges[active.back()].winding != 0) return false;
    }
    result.vertices.reserve(welded.points.size());
    for (Vec2 p : welded.points) result.vertices.push_back({frame.Lift(p), frame.n, p});
    return true;
}

inline bool ContoursTouch(const std::vector<Vec2>& first, const std::vector<Vec2>& second, double epsilon) {
    const auto separates = [epsilon](double a, double b, double c, double d) {
        return std::max(a, b) + epsilon < std::min(c, d) || std::max(c, d) + epsilon < std::min(a, b);
    };
    for (std::size_t i = 0; i < first.size(); ++i) {
        const Vec2 a = first[i], b = first[(i + 1) % first.size()];
        const Vec2 edge = Sub(b, a);
        const double e = epsilon * std::sqrt(Dot(edge, edge));
        for (std::size_t j = 0; j < second.size(); ++j) {
            const Vec2 c = second[j], d = second[(j + 1) % second.size()];
            if (separates(a.x, b.x, c.x, d.x) || separates(a.y, b.y, c.y, d.y)) continue;
            const double c_side = Cross(edge, Sub(c, a)), d_side = Cross(edge, Sub(d, a));
            if ((c_side > e && d_side > e) || (c_side < -e && d_side < -e)) continue;
            const Vec2 other = Sub(d, c);
            const double f = epsilon * std::sqrt(Dot(other, other));
            const double a_side = Cross(other, Sub(a, c)), b_side = Cross(other, Sub(b, c));
            if ((a_side > f && b_side > f) || (a_side < -f && b_side < -f)) continue;
            return true;
        }
    }
    return false;
}

inline void AppendCap(Mesh& destination, Mesh source) {
    const auto start = static_cast<std::uint32_t>(destination.vertices.size());
    destination.vertices.insert(destination.vertices.end(), source.vertices.begin(), source.vertices.end());
    for (auto face : source.triangles) {
        for (auto& id : face.indices) id += start;
        destination.triangles.push_back(face);
    }
}

inline bool RoundContourGroup(const std::vector<std::vector<Vec2>>& boundary, const Frame& frame,
                              double width, double slope, double epsilon, Mesh& cap) {
    std::vector<std::vector<Vec2>> inner;
    inner.reserve(boundary.size());
    for (std::size_t i = 0; i < boundary.size(); ++i) {
        auto inset = OffsetContour(boundary[i], i == 0 ? width : -width, epsilon);
        if (inset.empty() || (i > 0 && !Contains(inner[0], inset.front()))) return false;
        for (const auto& existing : inner)
            if (ContoursTouch(existing, inset, epsilon)) return false;
        inner.push_back(std::move(inset));
    }

    Mesh rounded;
    if (!FillContours(inner, frame, epsilon, rounded) || rounded.triangles.empty()) return false;
    // h(t) = width * slope * (t - t^4/4); the seam has the selected slope,
    // while the inner edge blends into the plateau with zero slope.
    const double height = width * slope * .75;
    for (auto& vertex : rounded.vertices) vertex.position = Add(vertex.position, Mul(frame.n, height));
    static constexpr double rows[]{0., .18, .42, .66, .84, 1.};
    for (std::size_t loop = 0; loop < boundary.size(); ++loop) {
        const auto& rim = boundary[loop];
        const auto& plateau = inner[loop];
        const auto start = static_cast<std::uint32_t>(rounded.vertices.size());
        const auto count = static_cast<std::uint32_t>(rim.size());
        for (double row : rows) {
            const double cubic = row * row * row;
            const double rise = width * slope * row * (1. - cubic / 4.);
            for (std::uint32_t i = 0; i < count; ++i) {
                const Vec2 inward = Sub(plateau[i], rim[i]);
                const Vec2 point = Add(rim[i], Mul(inward, row));
                const Vec3 beside = Add(Mul(frame.u, inward.x), Mul(frame.v, inward.y));
                const Vec3 normal = Unit(Sub(frame.n, Mul(Unit(beside), slope * (1. - cubic))));
                rounded.vertices.push_back({
                    Add(frame.Lift(point), Mul(frame.n, rise)),
                    normal, point});
            }
        }
        const auto add_face = [&](std::uint32_t a, std::uint32_t b, std::uint32_t c) {
            const auto& vertices = rounded.vertices;
            const Vec2 edge = Sub(vertices[b].uv, vertices[a].uv), diagonal = Sub(vertices[c].uv, vertices[a].uv);
            if (Cross(edge, diagonal) <= 0.) return false;
            rounded.triangles.push_back({{a, b, c}, 0});
            return true;
        };
        for (std::uint32_t row = 1; row < std::size(rows); ++row) {
            for (std::uint32_t i = 0; i < count; ++i) {
                const auto next = (i + 1) % count;
                const auto outside = start + (row - 1) * count, inside = start + row * count;
                if (!add_face(outside + i, outside + next, inside + next) ||
                    !add_face(outside + i, inside + next, inside + i)) return false;
            }
        }
    }
    cap = std::move(rounded);
    return true;
}

inline bool FillRoundedContours(const std::vector<std::vector<Vec2>>& loops, const Frame& frame,
                                double width, double degrees, double epsilon, Mesh& cap) {
    if (loops.empty() || !std::isfinite(width) || width <= 3. * epsilon ||
        !std::isfinite(degrees) || degrees <= 0. || degrees >= 35.) return false;
    struct Loop {
        ContourRect bounds;
        double area;
        std::size_t parent;
        int outside = 0, inside = 0;
    };
    const auto no_parent = loops.size();
    std::vector<Loop> info;
    info.reserve(loops.size());
    for (const auto& loop : loops) info.push_back({LoopBounds(loop), Area(loop), no_parent});
    // The existing scan conversion handles true contour intersections. An inset bevel
    // needs distinct boundaries so never replace that scan result for touching domains.
    const auto set_parent = [&](std::size_t child, std::size_t container) {
        auto& parent = info[child].parent;
        if (parent == no_parent || std::abs(info[container].area) < std::abs(info[parent].area)) parent = container;
    };
    for (std::size_t i = 0; i < loops.size(); ++i) {
        for (std::size_t j = i + 1; j < loops.size(); ++j) {
            const auto& a = info[i].bounds;
            const auto& b = info[j].bounds;
            if (a[0].x > b[2].x + epsilon || b[0].x > a[2].x + epsilon ||
                a[0].y > b[2].y + epsilon || b[0].y > a[2].y + epsilon) continue;
            if (ContoursTouch(loops[i], loops[j], epsilon)) return false;
            if (std::abs(info[i].area) > std::abs(info[j].area) && Contains(loops[i], loops[j].front())) set_parent(j, i);
            if (std::abs(info[j].area) > std::abs(info[i].area) && Contains(loops[j], loops[i].front())) set_parent(i, j);
        }
    }
    std::vector<std::vector<std::vector<Vec2>>> groups(loops.size());
    for (std::size_t i = 0; i < loops.size(); ++i) {
        auto& loop = info[i];
        for (auto parent = loop.parent; parent != no_parent; parent = info[parent].parent)
            loop.outside += info[parent].area > 0. ? 1 : -1;
        loop.inside = loop.outside + (loop.area > 0. ? 1 : -1);
        if (loop.outside == 0 && loop.inside != 0) {
            groups[i].push_back(loops[i]);
            if (loop.area < 0.) std::reverse(groups[i].back().begin(), groups[i].back().end());
        }
    }
    for (std::size_t i = 0; i < loops.size(); ++i) {
        if (info[i].outside == 0 || info[i].inside != 0) continue;
        auto parent = info[i].parent;
        while (parent != no_parent && groups[parent].empty()) parent = info[parent].parent;
        if (parent == no_parent) return false;
        auto& hole = groups[parent].emplace_back(loops[i]);
        if (info[i].area > 0.) std::reverse(hole.begin(), hole.end());
    }

    Mesh rounded;
    const double slope = std::tan(degrees * (3.14159265358979323846 / 180.));
    for (const auto& group : groups) {
        if (group.empty()) continue;
        Mesh part;
        bool filled = false;
        for (const double fraction : {1., .8, .6, .4, .25, .125, .0625}) {
            const double span = width * fraction;
            if (span < 3. * epsilon) break;
            if ((filled = RoundContourGroup(group, frame, span, slope, epsilon, part))) break;
        }
        if (!filled && !FillContours(group, frame, epsilon, part)) return false;
        AppendCap(rounded, std::move(part));
    }
    cap = std::move(rounded);
    return true;
}

inline Vertex Mix(const Vertex& a, const Vertex& b, double t) {
    return {Add(a.position, Mul(Sub(b.position, a.position), t)),
            Unit(Add(a.normal, Mul(Sub(b.normal, a.normal), t))),
            Add(a.uv, Mul(Sub(b.uv, a.uv), t)),
            a.scatter_weight + (b.scatter_weight - a.scatter_weight) * t};
}

inline Vec3 EstimateMajorAxis(const std::vector<Vertex>& vertices) {
    Vec3 mean;
    double count = 0;
    for (const Vertex& vertex : vertices) {
        if (!Finite(vertex.position)) continue;
        mean = Add(mean, vertex.position);
        ++count;
    }
    if (count < 2) return {};
    mean = Mul(mean, 1.0 / count);

    Vec3 diagonal, off;
    for (const Vertex& vertex : vertices) {
        if (!Finite(vertex.position)) continue;
        const Vec3 p = Sub(vertex.position, mean);
        diagonal = Add(diagonal, {p.x * p.x, p.y * p.y, p.z * p.z});
        off = Add(off, {p.x * p.y, p.x * p.z, p.y * p.z});
    }
    Vec3 axis;
    if (diagonal.x >= diagonal.y && diagonal.x >= diagonal.z) axis.x = 1;
    else if (diagonal.y >= diagonal.z) axis.y = 1;
    else axis.z = 1;
    for (int iteration = 0; iteration < 16; ++iteration) {
        axis = Unit({Dot(axis, {diagonal.x, off.x, off.y}),
                     Dot(axis, {off.x, diagonal.y, off.z}),
                     Dot(axis, {off.y, off.z, diagonal.z})});
    }
    return axis;
}

} // namespace detail

struct PreparedMesh {
    Mesh mesh;
    std::vector<std::uint32_t> order;
    std::vector<detail::Node> tree;
    Vec3 principal_axis;
};

inline PreparedMesh PrepareMesh(Mesh mesh) {
    PreparedMesh result;
    result.mesh = std::move(mesh);
    const auto& vertices = result.mesh.vertices;
    const auto& triangles = result.mesh.triangles;
    result.order.reserve(triangles.size());
    std::vector<Vec3> centers(triangles.size());
    std::vector<detail::Bounds> bounds(triangles.size());
    for (std::uint32_t i = 0; i < triangles.size(); ++i) {
        const auto& ids = triangles[i].indices;
        if (ids[0] >= vertices.size() || ids[1] >= vertices.size() || ids[2] >= vertices.size()) continue;
        const Vec3 a = vertices[ids[0]].position, b = vertices[ids[1]].position, c = vertices[ids[2]].position;
        if (!detail::Finite(a) || !detail::Finite(b) || !detail::Finite(c)) continue;
        const Vec3 cross = detail::Cross(detail::Sub(b, a), detail::Sub(c, a));
        if (detail::Dot(cross, cross) <= 0) continue;
        centers[i] = detail::Mul(detail::Add(detail::Add(a, b), c), 1.0 / 3.0);
        bounds[i].AddPoint(a);
        bounds[i].AddPoint(b);
        bounds[i].AddPoint(c);
        result.order.push_back(i);
    }
    if (result.order.empty()) return result;
    result.principal_axis = detail::EstimateMajorAxis(vertices);

    auto build = [&](auto&& recurse, std::uint32_t begin, std::uint32_t end) -> std::uint32_t {
        detail::Bounds node_bounds, centroids;
        for (std::uint32_t i = begin; i < end; ++i) {
            const auto id = result.order[i];
            node_bounds.AddPoint(bounds[id].lo);
            node_bounds.AddPoint(bounds[id].hi);
            centroids.AddPoint(centers[id]);
        }
        const auto node = static_cast<std::uint32_t>(result.tree.size());
        result.tree.push_back({node_bounds, begin, end});
        if (end - begin <= 12) return node;

        const auto span = detail::Sub(centroids.hi, centroids.lo);
        const int axis = span.x >= span.y && span.x >= span.z ? 0 : (span.y >= span.z ? 1 : 2);
        const std::uint32_t mid = begin + (end - begin) / 2;
        std::nth_element(result.order.begin() + begin, result.order.begin() + mid, result.order.begin() + end,
                         [&](std::uint32_t a, std::uint32_t b) {
            const double position_a = detail::Axis(centers[a], axis), position_b = detail::Axis(centers[b], axis);
            return position_a == position_b ? a < b : position_a < position_b;
        });
        const auto left = recurse(recurse, begin, mid);
        const auto right = recurse(recurse, mid, end);
        result.tree[node].left = left;
        result.tree[node].right = right;
        return node;
    };
    build(build, 0, static_cast<std::uint32_t>(result.order.size()));
    return result;
}

inline SectionResult ComputeSection(const PreparedMesh& source, Plane plane, SectionOptions options = {}) {
    using namespace detail;
    SectionResult result;
    const double length = std::sqrt(Dot(plane.normal, plane.normal));
    const double epsilon = options.epsilon;
    if (source.tree.empty() || !std::isfinite(length) || length <= 0 || !std::isfinite(plane.offset)
        || !std::isfinite(epsilon) || epsilon <= 0) return result;
    const double scale = (options.flip ? -1.0 : 1.0) / length;
    plane = {Mul(plane.normal, scale), plane.offset * scale};
    const auto& vertices = source.mesh.vertices;
    const auto& triangles = source.mesh.triangles;
    const Frame frame(plane, options.align_fiber ? source.principal_axis : Vec3{});
    Intersections cross_sections(epsilon);
    std::vector<std::uint32_t> original;
    if (options.include_surface) original.assign(vertices.size(), missing);
    std::unordered_map<std::uint64_t, std::uint32_t> generated;

    auto distance = [&](Vec3 point) {
        const double d = Dot(point, plane.normal) - plane.offset;
        return std::abs(d) <= epsilon ? 0.0 : d;
    };
    auto source_vertex = [&](std::uint32_t id) {
        if (original[id] == missing) {
            original[id] = static_cast<std::uint32_t>(result.surface.vertices.size());
            result.surface.vertices.push_back(vertices[id]);
        }
        return original[id];
    };
    auto cross_vertex = [&](std::uint32_t a, std::uint32_t b, double da, double db) {
        Vertex v = Mix(vertices[a], vertices[b], da / (da - db));
        v.position = Sub(v.position, Mul(plane.normal, Dot(v.position, plane.normal) - plane.offset));
        return v;
    };
    auto split_vertex = [&](std::uint32_t a, std::uint32_t b, double da, double db) {
        if (da == 0) return source_vertex(a);
        if (db == 0) return source_vertex(b);
        const auto [it, fresh] = generated.emplace(EdgeKey(a, b), static_cast<std::uint32_t>(result.surface.vertices.size()));
        if (fresh) result.surface.vertices.push_back(cross_vertex(a, b, da, db));
        return it->second;
    };
    auto append_existing = [&](const Triangle& t) {
        const auto& ids = t.indices;
        result.surface.triangles.push_back({{source_vertex(ids[0]), source_vertex(ids[1]), source_vertex(ids[2])}, t.material});
    };
    auto process = [&](const Triangle& t) {
        const auto& ids = t.indices;
        std::array<double, 3> d{};
        int n_inside = 0, n_outside = 0;
        for (int i = 0; i < 3; ++i) {
            d[i] = distance(vertices[ids[i]].position);
            n_inside += d[i] < 0;
            n_outside += d[i] > 0;
        }
        auto add_contour = [&](Vec2 a, Vec2 b, int side) {
            const Vec3 face_normal = Cross(Sub(vertices[ids[1]].position, vertices[ids[0]].position),
                                           Sub(vertices[ids[2]].position, vertices[ids[0]].position));
            const Vec3 tangent = Cross(plane.normal, face_normal);
            if (Dot(Sub(b, a), Vec2{Dot(tangent, frame.u), Dot(tangent, frame.v)}) < 0) std::swap(a, b);
            cross_sections.AddEdge(a, b, side);
        };
        if (n_inside > 0 && n_outside > 0) {
            std::array<Vec2, 3> hit{};
            int count = 0;
            for (int i = 0; i < 3; ++i) {
                const int j = (i + 1) % 3;
                if (d[i] == 0) hit[count++] = frame.Project(vertices[ids[i]].position);
                if ((d[i] < 0 && d[j] > 0) || (d[i] > 0 && d[j] < 0))
                    hit[count++] = frame.Project(cross_vertex(ids[i], ids[j], d[i], d[j]).position);
            }
            if (count == 2) add_contour(hit[0], hit[1], 0);
        } else if (n_inside + n_outside == 1) {
            std::array<int, 2> on{};
            int count = 0;
            for (int i = 0; i < 3; ++i) if (d[i] == 0) on[count++] = i;
            add_contour(frame.Project(vertices[ids[on[0]]].position), frame.Project(vertices[ids[on[1]]].position),
                        n_inside > 0 ? -1 : 1);
        }
        if (!options.include_surface) return;
        if (n_outside == 0) { append_existing(t); return; }
        if (n_inside == 0) return;

        const std::array<std::uint32_t, 3> input{ids[0], ids[1], ids[2]};
        std::array<std::uint32_t, 6> polygon{};
        int count = 0;
        for (int i = 0; i < 3; ++i) {
            const int j = (i + 1) % 3;
            if (d[i] <= 0) polygon[count++] = source_vertex(input[i]);
            if ((d[i] < 0 && d[j] > 0) || (d[i] > 0 && d[j] < 0))
                polygon[count++] = split_vertex(input[i], input[j], d[i], d[j]);
        }
        for (int i = 1; i + 1 < count; ++i)
            result.surface.triangles.push_back({{polygon[0], polygon[i], polygon[i + 1]}, t.material});
    };

    auto traverse = [&](auto&& visit, std::uint32_t id) -> void {
        const auto& node = source.tree[id];
        const auto [low, high] = node.bounds.Distances(plane);
        if (low > epsilon) return;
        if (high < -epsilon) {
            if (options.include_surface)
                for (std::uint32_t i = node.begin; i < node.end; ++i) append_existing(triangles[source.order[i]]);
            return;
        }
        if (node.left != missing) {
            visit(visit, node.left);
            visit(visit, node.right);
            return;
        }
        for (std::uint32_t i = node.begin; i < node.end; ++i) process(triangles[source.order[i]]);
    };
    traverse(traverse, 0);

    std::vector<ContourRect> open_bounds;
    const bool need_open_bounds = options.capture_open_bounds || options.cap_disjoint_from_open;
    auto loops = cross_sections.ClosedContours(result.open_components, need_open_bounds ? &open_bounds : nullptr);
    const auto capture_rect = [&](const ContourRect& rect) {
        if (!options.capture_open_bounds) return;
        result.open_bounds.push_back({frame.Lift(rect[0]), frame.Lift(rect[1]), frame.Lift(rect[2]), frame.Lift(rect[3])});
    };
    const auto protect_uncapped_loops = [&] {
        if (!options.capture_open_bounds) return;
        for (const auto& loop : loops) capture_rect(LoopBounds(loop));
    };
    loops.erase(std::remove_if(loops.begin(), loops.end(), [&](const auto& loop) { return std::abs(Area(loop)) <= epsilon * epsilon; }),
                loops.end());
    result.closed_loops = loops.size();
    if (options.capture_contours) {
        result.contours.reserve(loops.size());
        for (const auto& loop : loops) {
            auto& contour = result.contours.emplace_back();
            contour.reserve(loop.size());
            for (const Vec2 point : loop) contour.push_back(frame.Lift(point));
        }
    }
    if (options.skin_thickness > epsilon) {
        const auto contours = loops.size();
        std::vector<std::vector<Vec2>> rings;
        for (std::size_t i = 0; i < contours; ++i) {
            std::size_t depth = 0;
            for (std::size_t j = 0; j < contours; ++j) {
                if (i != j && Contains(loops[j], loops[i].front())) ++depth;
            }
            const double inward = depth % 2 == 0 ? options.skin_thickness : -options.skin_thickness;
            auto inner = OffsetContour(loops[i], inward, epsilon);
            if (inner.empty()) { ++result.invalid_domains; continue; }
            std::reverse(inner.begin(), inner.end());
            rings.push_back(loops[i]);
            rings.push_back(std::move(inner));
        }
        loops = std::move(rings);
    }
    // Open walls can enclose valid inner loops. Only allow caps from disjoint contours
    // when the caller identifies a part that contains separate closed tissues.
    if (result.open_components != 0 && options.cap_disjoint_from_open)
        SeparateUncertainLoops(loops, open_bounds, epsilon);
    for (const auto& rect : open_bounds) capture_rect(rect);
    if (result.open_components != 0 && !options.cap_disjoint_from_open) {
        protect_uncapped_loops();
        return result;
    }
    if (!FillRoundedContours(loops, frame, options.cap_edge_width, options.cap_edge_degrees, epsilon, result.cap) &&
        !FillContours(loops, frame, epsilon, result.cap)) {
        ++result.invalid_domains;
        result.cap = {};
        protect_uncapped_loops();
    }
    return result;
}

} // namespace anatomy_cut
