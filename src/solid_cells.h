// Partition a closed, consistently wound surface with its face planes.
// A BSP leaf on the inward side of its last boundary is a convex solid cell.
#pragma once

#include <algorithm>
#include <array>
#include <cmath>
#include <limits>
#include <utility>
#include <vector>

namespace solid_cells {

struct Point {
    double x, y, z;
    Point operator+(Point b) const { return {x + b.x, y + b.y, z + b.z}; }
    Point operator-(Point b) const { return {x - b.x, y - b.y, z - b.z}; }
    Point operator*(double s) const { return {x * s, y * s, z * s}; }
};

inline double Dot(Point a, Point b) { return a.x * b.x + a.y * b.y + a.z * b.z; }
inline Point Cross(Point a, Point b) {
    return {a.y * b.z - a.z * b.y, a.z * b.x - a.x * b.z, a.x * b.y - a.y * b.x};
}
inline Point Unit(Point p) { return p * (1.0 / std::sqrt(Dot(p, p))); }

struct Plane {
    Point n;
    double d;
    double Distance(Point p) const { return Dot(n, p) - d; }
};

using Polygon = std::vector<Point>;
using Cell = std::vector<Polygon>;

enum Side { On = 0, Inside = 1, Outside = 2, Split = 3 };

inline int Classify(const Polygon &poly, const Plane &plane, double epsilon) {
    int sides = On;
    for (Point p : poly) {
        const double d = plane.Distance(p);
        if (d < -epsilon) sides |= Inside;
        if (d > epsilon) sides |= Outside;
    }
    return sides;
}

inline std::array<Polygon, 2> SplitPolygon(const Polygon &poly, const Plane &plane, double epsilon) {
    std::array<Polygon, 2> pair;
    Point a = poly.back();
    double da = plane.Distance(a);
    for (Point b : poly) {
        const double db = plane.Distance(b);
        if ((da < -epsilon && db > epsilon) || (da > epsilon && db < -epsilon)) {
            const Point edge = a + (b - a) * (da / (da - db));
            pair[0].push_back(edge);
            pair[1].push_back(edge);
        }
        if (db <= epsilon) pair[0].push_back(b);
        if (db >= -epsilon) pair[1].push_back(b);
        a = b;
        da = db;
    }
    return pair;
}

inline void AddUnique(Polygon &points, Point p, double epsilon) {
    if (std::ranges::none_of(points, [&](Point q) { return Dot(p - q, p - q) <= epsilon * epsilon; }))
        points.push_back(p);
}

inline std::array<Cell, 2> SplitCell(Cell cell, const Plane &plane, double epsilon) {
    std::array<Cell, 2> result;
    int sides = On;
    for (const auto &poly : cell) sides |= Classify(poly, plane, epsilon);
    if (sides != Split) {
        if (sides != On) result[sides == Outside] = std::move(cell);
        return result;
    }

    Polygon cap;
    for (auto &poly : cell) {
        const int side = Classify(poly, plane, epsilon);
        if (side == Split) {
            auto pair = SplitPolygon(poly, plane, epsilon);
            for (Point p : pair[0])
                if (std::abs(plane.Distance(p)) <= epsilon) AddUnique(cap, p, epsilon);
            for (size_t i = 0; i < pair.size(); ++i)
                if (pair[i].size() >= 3) result[i].push_back(std::move(pair[i]));
        } else {
            for (Point p : poly)
                if (std::abs(plane.Distance(p)) <= epsilon) AddUnique(cap, p, epsilon);
            result[side == Outside].push_back(std::move(poly));
        }
    }

    if (cap.size() < 3) return {};
    Point centre{};
    for (Point p : cap) centre = centre + p;
    centre = centre * (1.0 / cap.size());
    const Point tangent = Unit(Cross(plane.n, std::abs(plane.n.x) < 0.8 ? Point{1, 0, 0} : Point{0, 1, 0}));
    const Point bitangent = Cross(plane.n, tangent);
    const auto angle = [&](Point p) { return std::atan2(Dot(p - centre, bitangent), Dot(p - centre, tangent)); };
    std::ranges::sort(cap, {}, angle);
    result[0].push_back(cap);
    result[1].push_back(std::move(cap));
    return result;
}

struct Facet {
    Polygon poly;
    Plane plane;
};

inline Plane ChoosePlane(const std::vector<Facet> &faces, double epsilon) {
    size_t bestScore = std::numeric_limits<size_t>::max();
    Plane best = faces.front().plane;
    const size_t stride = std::max<size_t>(1, (faces.size() + 23) / 24);
    for (size_t i = 0; i < faces.size(); i += stride) {
        const Plane &plane = faces[i].plane;
        size_t in = 0, out = 0, splits = 0;
        for (const auto &face : faces) {
            const int side = Classify(face.poly, plane, epsilon);
            in += side == Inside;
            out += side == Outside;
            splits += side == Split;
        }
        // Cut as few triangles as possible and prefer a reasonably balanced tree.
        const size_t score = 8 * splits + std::max(in, out) - std::min(in, out);
        if (score < bestScore) {
            bestScore = score;
            best = plane;
        }
    }
    return best;
}

struct Result {
    std::vector<Polygon> hulls;
    double volume = 0;
    double partitionVolume = 0;
};

inline Result Decompose(const std::vector<std::array<Point, 3>> &triangles) {
    if (triangles.empty()) return {};
    Point lo = triangles.front().front(), hi = lo;
    for (const auto &triangle : triangles) for (Point p : triangle) {
        lo = {std::min(lo.x, p.x), std::min(lo.y, p.y), std::min(lo.z, p.z)};
        hi = {std::max(hi.x, p.x), std::max(hi.y, p.y), std::max(hi.z, p.z)};
    }
    const Point centre = (lo + hi) * 0.5;
    const Point span = hi - lo;
    const double epsilon = std::max(1e-8, std::sqrt(Dot(span, span)) * 1e-7);
    double signedVolume = 0;
    for (const auto &[a, b, c] : triangles)
        signedVolume += Dot(a - centre, Cross(b - centre, c - centre)) / 6.0;
    if (std::abs(signedVolume) <= epsilon * epsilon * epsilon) return {};

    struct Task { Cell cell; std::vector<Facet> faces; bool solid; };
    Task initial;
    initial.solid = false;
    const Point a{lo.x,lo.y,lo.z}, b{hi.x,lo.y,lo.z}, c{hi.x,hi.y,lo.z}, d{lo.x,hi.y,lo.z};
    const Point e{lo.x,lo.y,hi.z}, f{hi.x,lo.y,hi.z}, g{hi.x,hi.y,hi.z}, h{lo.x,hi.y,hi.z};
    initial.cell = {{a,b,c,d},{e,f,g,h},{a,b,f,e},{d,c,g,h},{a,d,h,e},{b,c,g,f}};
    initial.faces.reserve(triangles.size());
    for (const auto &[x, y, z] : triangles) {
        const Point n = Unit(Cross(y - x, z - x)) * (signedVolume > 0 ? 1.0 : -1.0);
        initial.faces.push_back({{x,y,z}, {n, Dot(n, x)}});
    }

    Result result;
    result.volume = std::abs(signedVolume);
    std::vector<Task> tasks;
    tasks.push_back(std::move(initial));
    while (!tasks.empty()) {
        auto [cell, faces, solid] = std::move(tasks.back());
        tasks.pop_back();
        if (faces.empty()) {
            if (!solid) continue;
            Polygon vertices;
            for (const auto &poly : cell)
                for (Point p : poly) AddUnique(vertices, p, epsilon);
            if (vertices.size() < 4) continue;
            // A convex leaf is a disjoint fan of pyramids from an interior point.
            // Caps are shared by both halves, so their winding is arbitrary.
            Point inside{};
            for (Point p : vertices) inside = inside + p;
            inside = inside * (1.0 / vertices.size());
            for (const auto &poly : cell)
                for (size_t i = 2; i < poly.size(); ++i)
                    result.partitionVolume += std::abs(Dot(poly[0] - inside,
                        Cross(poly[i-1] - inside, poly[i] - inside))) / 6.0;
            result.hulls.push_back(std::move(vertices));
            continue;
        }

        const Plane plane = ChoosePlane(faces, epsilon);
        auto cells = SplitCell(std::move(cell), plane, epsilon);
        std::array<std::vector<Facet>, 2> partitions;
        for (auto &face : faces) {
            const int side = Classify(face.poly, plane, epsilon);
            if (side == Split) {
                auto split = SplitPolygon(face.poly, plane, epsilon);
                for (size_t i = 0; i < split.size(); ++i)
                    if (split[i].size() >= 3) partitions[i].push_back({std::move(split[i]), face.plane});
            } else if (side != On) {
                partitions[side == Outside].push_back(std::move(face));
            }
        }
        if (!cells[1].empty()) tasks.push_back({std::move(cells[1]), std::move(partitions[1]), false});
        if (!cells[0].empty()) tasks.push_back({std::move(cells[0]), std::move(partitions[0]), true});
    }
    return result;
}

} // namespace solid_cells
