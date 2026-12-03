#pragma once

#include "AnatomyCutCore.h"

namespace anatomy_cut {

enum class GapTissue : std::uint8_t { Soft, Bone, Organ, Sensitive, Vessel };

struct GapObstacle {
    const SectionResult& section;
    bool protect_holes = false;
    bool projected_guard = false;
    GapTissue tissue = GapTissue::Soft;
};

inline constexpr double GapBackingDepth = .006;

inline Plane RecessedGapPlane(Plane retained) {
    const double length = std::sqrt(detail::Dot(retained.normal, retained.normal));
    if (length <= 0. || !std::isfinite(length)) return retained;
    return {detail::Mul(retained.normal, 1. / length), retained.offset / length - GapBackingDepth};
}

namespace gap_detail {

struct Raster {
    detail::Frame frame;
    Vec2 origin;
    double step;
    int width, height;

    Vec2 Grid(Vec3 point) const {
        return detail::Mul(detail::Sub(frame.Project(point), origin), 1. / step);
    }
    Vec3 Lift(double x, double y) const {
        return frame.Lift(detail::Add(origin, {x * step, y * step}));
    }
    std::size_t Size() const { return std::size_t(width) * std::size_t(height); }

    void Draw(const Mesh& mesh, std::vector<std::uint8_t>& grid, bool include_crossed_cells = false) const {
        std::vector<Vec2> points;
        points.reserve(mesh.vertices.size());
        for (const auto& vertex : mesh.vertices) points.push_back(Grid(vertex.position));
        for (const auto& face : mesh.triangles) {
            const Vec2 a = points[face.indices[0]], b = points[face.indices[1]], c = points[face.indices[2]];
            const Vec2 ab = detail::Sub(b, a), bc = detail::Sub(c, b), ca = detail::Sub(a, c);
            const double area = detail::Cross(ab, detail::Sub(c, a));
            if (std::abs(area) < 1e-14) continue;
            const double sign = area > 0 ? 1. : -1.;
            const auto reach = [include_crossed_cells](Vec2 edge) {
                return include_crossed_cells ? .5 * (std::abs(edge.x) + std::abs(edge.y)) : 0.;
            };
            const double ab_reach = reach(ab), bc_reach = reach(bc), ca_reach = reach(ca);
            const int left = std::max(0, int(std::floor(std::min({a.x, b.x, c.x}))));
            const int right = std::min(width - 1, int(std::floor(std::max({a.x, b.x, c.x}))));
            const int bottom = std::max(0, int(std::floor(std::min({a.y, b.y, c.y}))));
            const int top = std::min(height - 1, int(std::floor(std::max({a.y, b.y, c.y}))));
            for (int y = bottom; y <= top; ++y) {
                for (int x = left; x <= right; ++x) {
                    const Vec2 p{x + .5, y + .5};
                    if (sign * detail::Cross(ab, detail::Sub(p, a)) >= -ab_reach &&
                        sign * detail::Cross(bc, detail::Sub(p, b)) >= -bc_reach &&
                        sign * detail::Cross(ca, detail::Sub(p, c)) >= -ca_reach)
                        grid[std::size_t(y * width + x)] = 1;
                }
            }
        }
    }

    void ProtectOpenBounds(const std::vector<std::array<Vec3, 4>>& bounds, std::vector<std::uint8_t>& grid) const {
        for (const auto& rect : bounds) {
            auto lo = Grid(rect[0]), hi = lo;
            for (const Vec3 corner : rect) {
                const auto p = Grid(corner);
                lo = {std::min(lo.x, p.x), std::min(lo.y, p.y)};
                hi = {std::max(hi.x, p.x), std::max(hi.y, p.y)};
            }
            const double pad = .002 / step;
            const int left = std::max(0, int(std::floor(lo.x - pad)));
            const int right = std::min(width - 1, int(std::ceil(hi.x + pad)));
            const int bottom = std::max(0, int(std::floor(lo.y - pad)));
            const int top = std::min(height - 1, int(std::ceil(hi.y + pad)));
            if (right < left) continue;
            for (int y = bottom; y <= top; ++y)
                std::fill_n(grid.begin() + y * width + left, right - left + 1, std::uint8_t{1});
        }
    }

    void IncludeEnclosedHoles(std::vector<std::uint8_t>& domain, std::vector<std::uint8_t>& blocked,
        std::vector<int>& queue) const {
        // Flood the outside of this organ alone. Its enclosed holes are blocked from backing,
        // even though the organ's original triangles leave those lumens transparent.
        queue.clear();
        const auto visit = [&](int address) {
            if (domain[std::size_t(address)] != 0) return;
            domain[std::size_t(address)] = 2;
            queue.push_back(address);
        };
        for (int x = 0; x < width; ++x) { visit(x); visit((height - 1) * width + x); }
        for (int y = 0; y < height; ++y) { visit(y * width); visit(y * width + width - 1); }
        for (std::size_t i = 0; i < queue.size(); ++i) {
            const int address = queue[i], x = address % width, y = address / width;
            if (x > 0) visit(address - 1);
            if (x + 1 < width) visit(address + 1);
            if (y > 0) visit(address - width);
            if (y + 1 < height) visit(address + width);
        }
        for (std::size_t i = 0; i < domain.size(); ++i)
            if (domain[i] == 0) blocked[i] = 1;
    }

    void FillOutline(const std::vector<Vec2>& loop, std::vector<std::uint8_t>& grid) const {
        Vec2 low = loop.front(), high = low;
        for (const auto& p : loop) {
            low = {std::min(low.x, p.x), std::min(low.y, p.y)};
            high = {std::max(high.x, p.x), std::max(high.y, p.y)};
        }
        const int bottom = std::max(0, int(std::floor(low.y)));
        const int top = std::min(height - 1, int(std::floor(high.y)));
        std::vector<double> crossings;
        bool painted = false;
        for (int y = bottom; y <= top; ++y) {
            const double sample = y + .5;
            crossings.clear();
            for (std::size_t i = 0, previous = loop.size() - 1; i < loop.size(); previous = i++) {
                const auto a = loop[previous], b = loop[i];
                if ((a.y > sample) != (b.y > sample))
                    crossings.push_back(a.x + (sample - a.y) * (b.x - a.x) / (b.y - a.y));
            }
            std::sort(crossings.begin(), crossings.end());
            for (std::size_t i = 1; i < crossings.size(); i += 2) {
                const int left = std::max(0, int(std::floor(crossings[i - 1])));
                const int right = std::min(width - 1, int(std::floor(crossings[i])));
                if (left <= right) {
                    std::fill_n(grid.begin() + y * width + left, right - left + 1, std::uint8_t{1});
                    painted = true;
                }
            }
        }
        if (!painted) {
            // A verified thin lumen can fall between two sample rows.
            const int left = std::max(0, int(std::floor(low.x)));
            const int right = std::min(width - 1, int(std::floor(high.x)));
            for (int y = bottom; left <= right && y <= top; ++y)
                std::fill_n(grid.begin() + y * width + left, right - left + 1, std::uint8_t{1});
        }
    }

    void ProtectNestedContours(const std::vector<std::vector<Vec3>>& contours, std::vector<std::uint8_t>& grid) const {
        struct Outline { std::vector<Vec2> points; double area; };
        std::vector<Outline> outlines;
        for (const auto& contour : contours) {
            if (contour.size() < 3) continue;
            auto& shape = outlines.emplace_back();
            shape.points.reserve(contour.size());
            for (const auto point : contour) shape.points.push_back(Grid(point));
            shape.area = detail::Area(shape.points);
        }
        for (const auto& child : outlines) {
            const Outline* parent = nullptr;
            for (const auto& candidate : outlines) {
                const double size = std::abs(candidate.area);
                if (size <= std::abs(child.area) || (parent && size >= std::abs(parent->area))) continue;
                if (std::all_of(child.points.begin(), child.points.end(), [&](Vec2 point) {
                    return detail::Contains(candidate.points, point);
                })) parent = &candidate;
            }
            if (parent && child.area * parent->area < 0.) FillOutline(child.points, grid);
        }
    }
};

inline std::vector<float> DistanceTo(const Raster& r, const std::vector<std::uint8_t>& mask, std::uint8_t target) {
    constexpr float diagonal = 1.41421356f;
    std::vector<float> distances(mask.size());
    std::transform(mask.begin(), mask.end(), distances.begin(), [target](auto value) { return value == target ? 0.f : 64.f; });
    for (const int direction : {1, -1}) {
        for (int row = 0; row < r.height; ++row) {
            const int y = direction > 0 ? row : r.height - 1 - row;
            for (int column = 0; column < r.width; ++column) {
                const int x = direction > 0 ? column : r.width - 1 - column;
                const int i = y * r.width + x, prev = i - direction * r.width;
                if (column > 0) distances[i] = std::min(distances[i], distances[i - direction] + 1);
                if (row == 0) continue;
                distances[i] = std::min(distances[i], distances[prev] + 1);
                if (column > 0) distances[i] = std::min(distances[i], distances[prev - direction] + diagonal);
                if (column + 1 < r.width) distances[i] = std::min(distances[i], distances[prev + direction] + diagonal);
            }
        }
    }
    return distances;
}

inline void EmitPolygon(const Raster& raster, const Vec2* polygon, int count, int material, Mesh& output) {
    const auto first = static_cast<std::uint32_t>(output.vertices.size());
    for (int index = 1; index + 1 < count; ++index) {
        if (detail::Cross(detail::Sub(polygon[index], polygon[0]),
            detail::Sub(polygon[index + 1], polygon[0])) <= 1.e-10) continue;
        output.triangles.push_back({{first, first + std::uint32_t(index), first + std::uint32_t(index + 1)}, material});
    }
    for (int index = 0; index < count; ++index) {
        const Vec3 position = raster.Lift(polygon[index].x, polygon[index].y);
        output.vertices.push_back({position, raster.frame.n, raster.frame.Project(position)});
    }
}

struct FieldValue {
    float fill = -4.f;
    float fat = -4.f;
    float fascia = -4.f;

    int Material() const { return fat > 0 ? 0 : (fascia > 0 ? 1 : 2); }
};

struct Polygon {
    struct Sample { Vec2 point; FieldValue field; };
    std::array<Sample, 8> samples{};
    int count = 0;
};

inline Polygon Clip(const Polygon& input, float FieldValue::*member, bool positive) {
    Polygon clipped;
    for (int i = 0; i < input.count; ++i) {
        const auto& a = input.samples[i];
        const auto& b = input.samples[(i + 1) % input.count];
        const float av = a.field.*member, bv = b.field.*member;
        const bool keep_a = (av > 0.f) == positive, keep_b = (bv > 0.f) == positive;
        if (keep_a) clipped.samples[clipped.count++] = a;
        if (keep_a == keep_b) continue;
        const auto& high = av > bv ? a : b;
        const auto& low = av > bv ? b : a;
        const double fraction = double(high.field.*member) / (double(high.field.*member) - double(low.field.*member));
        const auto mix = [fraction](float high_value, float low_value) {
            return static_cast<float>(high_value + (low_value - high_value) * fraction);
        };
        clipped.samples[clipped.count++] = {
            detail::Add(high.point, detail::Mul(detail::Sub(low.point, high.point), fraction)),
            {mix(high.field.fill, low.field.fill), mix(high.field.fat, low.field.fat), mix(high.field.fascia, low.field.fascia)}
        };
    }
    return clipped;
}

inline void EmitCutCell(const Raster& raster, double x, double y, const std::array<FieldValue, 4>& field, Mesh& output) {
    const std::array<Vec2, 4> corners{{{x, y}, {x + 1, y}, {x + 1, y + 1}, {x, y + 1}}};
    FieldValue center{0, 0, 0};
    for (const auto& sample : field) {
        center.fill += .25f * sample.fill;
        center.fat += .25f * sample.fat;
        center.fascia += .25f * sample.fascia;
    }
    const auto emit = [&](const Polygon& polygon, int material) {
        if (polygon.count < 3) return;
        std::array<Vec2, 8> points;
        for (int i = 0; i < polygon.count; ++i) points[i] = polygon.samples[i].point;
        EmitPolygon(raster, points.data(), polygon.count, material, output);
    };
    for (int edge = 0; edge < 4; ++edge) {
        const int next = (edge + 1) % 4;
        Polygon triangle;
        triangle.samples[0] = {corners[edge], field[edge]};
        triangle.samples[1] = {corners[next], field[next]};
        triangle.samples[2] = {{x + .5, y + .5}, center};
        triangle.count = 3;
        const Polygon inside = Clip(triangle, &FieldValue::fill, true);
        if (inside.count < 3) continue;
        emit(Clip(inside, &FieldValue::fat, true), 0);
        const Polygon deeper = Clip(inside, &FieldValue::fat, false);
        if (deeper.count < 3) continue;
        emit(Clip(deeper, &FieldValue::fascia, true), 1);
        emit(Clip(deeper, &FieldValue::fascia, false), 2);
    }
}

inline void ExtractSurface(const Raster& r, const std::vector<FieldValue>& field, Mesh& output) {
    const auto cell = [&](int x, int y) -> std::array<FieldValue, 4> {
        const int i = y * r.width + x;
        return {{field[i], field[i + 1], field[i + 1 + r.width], field[i + r.width]}};
    };
    const auto uniform = [](const auto& values, int material) {
        return std::all_of(values.begin(), values.end(), [material](const FieldValue& value) {
            return value.fill > 0.f && value.Material() == material;
        });
    };
    for (int y = 0; y + 1 < r.height; ++y) {
        for (int x = 0; x + 1 < r.width;) {
            const auto values = cell(x, y);
            const int material = values[0].Material();
            if (uniform(values, material)) {
                const int left = x;
                do { ++x; } while (x + 1 < r.width && uniform(cell(x, y), material));
                const Vec2 quad[]{{left + .5, y + .5}, {x + .5, y + .5}, {x + .5, y + 1.5}, {left + .5, y + 1.5}};
                EmitPolygon(r, quad, 4, material, output);
            } else {
                if (std::any_of(values.begin(), values.end(), [](const FieldValue& value) { return value.fill > 0.f; }))
                    EmitCutCell(r, x + .5, y + .5, values, output);
                ++x;
            }
        }
    }
}

} // namespace gap_detail

inline Mesh BuildGapBacking(Plane plane, const Mesh& outer_skin, const std::vector<GapObstacle>& obstacles,
    bool retracted_skin = true) {
    Mesh output;
    if (outer_skin.triangles.empty() || obstacles.empty()) return output;
    const auto length = std::sqrt(detail::Dot(plane.normal, plane.normal));
    if (length <= 0 || !std::isfinite(length)) return output;
    plane = {detail::Mul(plane.normal, 1. / length), plane.offset / length};
    const detail::Frame frame(plane);
    auto lo = frame.Project(outer_skin.vertices.front().position), hi = lo;
    for (const auto& vertex : outer_skin.vertices) {
        const auto p = frame.Project(vertex.position);
        lo = {std::min(lo.x, p.x), std::min(lo.y, p.y)};
        hi = {std::max(hi.x, p.x), std::max(hi.y, p.y)};
    }
    const double step = std::max(.0010, std::max(hi.x - lo.x, hi.y - lo.y) / 640.);
    const gap_detail::Raster raster{frame, {lo.x - 2 * step, lo.y - 2 * step}, step,
        int(std::ceil((hi.x - lo.x) / step)) + 4, int(std::ceil((hi.y - lo.y) / step)) + 4};
    const auto size = raster.Size();
    std::vector<std::uint8_t> skin(size, 0), occupied(size, 0), guarded(size, 0), domain(size, 0);
    std::array<std::vector<std::uint8_t>, 4> tissues;
    for (auto& tissue : tissues) tissue.resize(size);
    std::array<bool, 4> has_tissue{};
    std::vector<int> queue;
    raster.Draw(outer_skin, skin);
    for (const auto& obstacle : obstacles) {
        const auto& section = obstacle.section;
        raster.ProtectOpenBounds(section.open_bounds, guarded);
        if (obstacle.protect_holes) {
            if (!section.contours.empty()) raster.ProtectNestedContours(section.contours, guarded);
            else if (!section.cap.triangles.empty()) {
                std::fill(domain.begin(), domain.end(), std::uint8_t{0});
                raster.Draw(section.cap, domain, true);
                raster.IncludeEnclosedHoles(domain, guarded, queue);
            }
        }
        if (obstacle.projected_guard || section.cap.triangles.empty()) continue;
        raster.Draw(section.cap, occupied, true);
        const auto role = static_cast<std::size_t>(obstacle.tissue);
        if (role < tissues.size()) {
            has_tissue[role] = true;
            raster.Draw(section.cap, tissues[role], true);
        }
    }
    if (!has_tissue[0] && !has_tissue[1] && !has_tissue[2]) return output;
    const auto skin_distance = gap_detail::DistanceTo(raster, skin, 0);
    const auto occupied_distance = gap_detail::DistanceTo(raster, occupied, 1);
    const auto guarded_distance = std::any_of(guarded.begin(), guarded.end(), [](auto value) { return value != 0; }) ?
        gap_detail::DistanceTo(raster, guarded, 1) : std::vector<float>(size, 64.f);
    std::array<std::vector<float>, 4> distances;
    for (std::size_t role = 0; role < tissues.size(); ++role)
        distances[role] = has_tissue[role] ? gap_detail::DistanceTo(raster, tissues[role], 1) : std::vector<float>(size, 64.f);
    // The detailed skin can still roll in almost 3 mm at the backing depth.
    const float skin_clearance = std::max(1.65f, static_cast<float>((retracted_skin ? .0048 : .0024) / step));
    const float skin_limit = std::max(1.05f, static_cast<float>((retracted_skin ? .0041 : .0019) / step));
    const float occupied_clearance = std::max(.90f, static_cast<float>(.00092 / step));
    const float occupied_limit = std::max(.76f, static_cast<float>(.00072 / step));
    const float guarded_clearance = std::max(1.45f, static_cast<float>(.00165 / step));
    const float guarded_limit = std::max(1.15f, static_cast<float>(.00145 / step));
    const float metres = static_cast<float>(step);
    std::vector<gap_detail::FieldValue> field(size);
    std::vector<float> hard_limit(size, -4.f);
    for (int y = 1; y + 1 < raster.height; ++y) {
        for (int x = 1; x + 1 < raster.width; ++x) {
            const int i = y * raster.width + x;
            if (!skin[i]) continue;
            const float depth = metres * skin_distance[i];
            const float muscle = metres * distances[0][i], bone = metres * distances[1][i];
            const float organ = metres * distances[2][i], sensitive = metres * distances[3][i];
            const float outer = std::min(.015f - depth, .023f - std::min(muscle, bone));
            const float viscera = std::max(std::min(.020f - organ, .027f - muscle),
                std::min(.010f - organ, .024f - depth));
            const float supported = std::max({.018f - muscle, outer, viscera});
            // Cavities near sensitive tissue and bare bone are not guessed from distance alone.
            const float cavity = std::max({sensitive - .013f, .009f - depth, .0035f - muscle});
            const float joint = std::max({bone - .010f, .013f - depth, .006f - muscle});
            const float region = std::min({supported, cavity, joint}) / metres;
            hard_limit[i] = std::min({skin_distance[i] - skin_limit, occupied_distance[i] - occupied_limit,
                guarded_distance[i] - guarded_limit, region + .28f});
            field[i] = {std::clamp(std::min({skin_distance[i] - skin_clearance, occupied_distance[i] - occupied_clearance,
                guarded_distance[i] - guarded_clearance, region}), -4.f, 4.f), (.0125f - depth) / metres,
                std::max({.0085f - muscle, .0065f - bone, .0055f - organ}) / metres};
        }
    }
    // Blur the signed field before interpolating the zero boundary. The original tissue
    // and regional limits remain hard constraints even where the field is smoothed.
    auto smooth = field;
    for (int y = 1; y + 1 < raster.height; ++y) {
        for (int x = 1; x + 1 < raster.width; ++x) {
            const int i = y * raster.width + x, w = raster.width;
            if (hard_limit[i] <= -4.f) { smooth[i].fill = -4.f; continue; }
            const float axial = field[i - 1].fill + field[i + 1].fill + field[i - w].fill + field[i + w].fill;
            const float diagonal = field[i - w - 1].fill + field[i - w + 1].fill +
                field[i + w - 1].fill + field[i + w + 1].fill;
            const float rounded = (4 * field[i].fill + 2 * axial + diagonal) * .0625f;
            const float narrow = field[i].fill > 0.f ? std::max(rounded, .45f * field[i].fill) : rounded;
            smooth[i].fill = std::min(hard_limit[i], narrow);
        }
    }
    gap_detail::ExtractSurface(raster, smooth, output);
    return output;
}

} // namespace anatomy_cut
