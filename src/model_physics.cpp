#include "model_physics.h"
#include "fmt.h"
#include "ground_trace.h"
#include "jolt_world.h"
#include "mod.h"
#include "solid_cells.h"
#include "model_skeleton.h"
#include <Jolt/Geometry/RayTriangle.h>
#include <Jolt/Geometry/Triangle.h>
#include <Jolt/Physics/Body/BodyInterface.h>
#include <Jolt/Physics/Body/BodyCreationSettings.h>
#include <Jolt/Physics/Body/BodyFilter.h>
#include <Jolt/Physics/Collision/CastResult.h>
#include <Jolt/Physics/Collision/CollisionCollectorImpl.h>
#include <Jolt/Physics/Collision/NarrowPhaseQuery.h>
#include <Jolt/Physics/Collision/RayCast.h>
#include <Jolt/Physics/Collision/ShapeCast.h>
#include <Jolt/Physics/Collision/Shape/SphereShape.h>
#include <Jolt/Physics/Collision/Shape/ConvexHullShape.h>
#include <Jolt/Physics/Collision/Shape/CylinderShape.h>
#include <Jolt/Physics/Collision/Shape/MeshShape.h>
#include <Jolt/Physics/Collision/Shape/ScaledShape.h>
#include <Jolt/Physics/Collision/Shape/ScaleHelpers.h>
#include <Jolt/Physics/Collision/Shape/RotatedTranslatedShape.h>
#include <Jolt/Physics/Collision/Shape/StaticCompoundShape.h>
#include <Jolt/Physics/PhysicsSystem.h>
#include <algorithm>
#include <array>
#include <chrono>
#include <cmath>
#include <cstddef>
#include <cstring>
#include <map>
#include <limits>
#include <numeric>
#include <unordered_map>
#include <unordered_set>

namespace model_physics {
namespace {
JPH::Vec3 J(V3 v) { return {v.x, v.y, v.z}; }
V3 V(JPH::Vec3Arg v) { return {v.GetX(), v.GetY(), v.GetZ()}; }
bool Finite(V3 v) { return std::isfinite(v.x) && std::isfinite(v.y) && std::isfinite(v.z); }
constexpr size_t kMaxFaces = 4096;
std::string g_lastSolidFailure = "null";

struct Body {
    ModelPtr model;
    Response response;
    std::chrono::steady_clock::time_point created;
    unsigned shots = 0;
    V3 previous{}, drawn{};
    bool reportedGround = false;
    float lastShotImpulse = 0.f;
    void *impactFrame = nullptr;
    V3 impactPoint{}, impactNormal{};
    float impactSpeed = 0.f;
    std::chrono::steady_clock::time_point lastImpact{};
    unsigned impactSounds = 0;
};
std::unordered_map<uint32_t, Body> g_bodies;
std::vector<uint32_t> g_pendingImpacts;
struct Push { V3 impulse, point; };
struct Prop {
    ModelPtr model;
    MmlPropPhysics initial;
    JPH::BodyID body;
    std::vector<Push> pushes;
    std::vector<void *> visuals;
    bool active = false;
    void *nativeActor = nullptr;
    V3 spin{};
    uint32_t flags = 0;
    V3 previousLow{};
    bool groundCrossingReported = false;
    unsigned walkContacts = 0;
};
std::unordered_map<void *, Prop> g_props;
std::unordered_map<uint32_t, void *> g_walkProps;
bool (*g_walkFilter)(void *);
std::unordered_set<const void *> g_propVisuals;
struct PropContact {
    void *frame;
    V3 support{};
    unsigned casingContacts = 0, rollingSteps = 0;
    V3 previous{}, vehicleNormal{};
    const void *vehicle = nullptr;
    uint64_t vehicleStep = 0;
    unsigned wheel = 0;
    float vehicleDepth = 0.f;
    bool seen = false, crossingReported = false;
};
std::unordered_map<uint32_t, PropContact> g_propContacts;
unsigned g_casingCrossingsLogged;
struct RaySample { unsigned count; V3 start, direction; float limit; bool found; };
RaySample g_lastRay{};

JPH::RefConst<JPH::Shape> Hull(std::span<const V3> points, float radius) {
    JPH::Array<JPH::Vec3> vertices;
    vertices.reserve(points.size());
    for (V3 p : points) vertices.push_back(J(p));
    auto shape = JPH::ConvexHullShapeSettings(vertices, radius).Create();
    return shape.IsValid() ? shape.Get() : JPH::RefConst<JPH::Shape>{};
}

using Face = std::array<V3, 3>;

void AddShellPoints(std::vector<V3> &points, const Face &face, float thickness) {
    const auto offset = Norm(Cross(face[1] - face[0], face[2] - face[0])) * (.5f * thickness);
    for (V3 vertex : face) {
        points.push_back(vertex + offset);
        points.push_back(vertex - offset);
    }
}

using PlanePoint = std::array<double, 2>;

double ProjectedHullArea(std::vector<PlanePoint> points) {
    std::sort(points.begin(), points.end());
    points.erase(std::unique(points.begin(), points.end()), points.end());
    if (points.size() < 3) return 0;
    std::vector<PlanePoint> hull;
    auto turn = [](PlanePoint a, PlanePoint b, PlanePoint c) {
        return (b[0] - a[0]) * (c[1] - a[1]) - (b[1] - a[1]) * (c[0] - a[0]);
    };
    auto append = [&](PlanePoint p, size_t minimum) {
        while (hull.size() >= minimum && turn(hull[hull.size() - 2], hull.back(), p) <= 0.) hull.pop_back();
        hull.push_back(p);
    };
    for (const auto point : points) append(point, 2);
    const size_t upper = hull.size() + 1;
    for (size_t i = points.size() - 1; i > 0; --i) append(points[i - 1], upper);
    double area = 0.;
    for (size_t i = 1; i < hull.size(); ++i)
        area += turn({}, hull[i - 1], hull[i]);
    return area * .5;
}

void CookShellParts(std::span<const Face> faces, float thickness, JPH::StaticCompoundShapeSettings &parts) {
    // Merge adjacent, near-planar triangles only when their projected union fills
    // its convex outline. This keeps holes, the open underside and concave edges.
    // A shell needs CCD even at modest speeds. Every prism removed saves that
    // narrow-phase work as well as a separate contact manifold.
    using VertexKey = std::array<float, 3>;
    using Edge = std::array<VertexKey, 2>;
    std::map<Edge, std::vector<size_t>> edges;
    for (size_t index = 0; index < faces.size(); ++index) {
        const auto &face = faces[index];
        for (size_t j = 0; j < face.size(); ++j) {
            const auto a = face[j], b = face[(j + 1) % face.size()];
            Edge edge{{{a.x, a.y, a.z}, {b.x, b.y, b.z}}};
            if (edge[1] < edge[0]) std::swap(edge[0], edge[1]);
            edges[edge].push_back(index);
        }
    }
    std::vector<std::vector<size_t>> adjacent(faces.size());
    for (const auto &[_, members] : edges) {
        if (members.size() != 2) continue;
        adjacent[members[0]].push_back(members[1]);
        adjacent[members[1]].push_back(members[0]);
    }
    std::vector<bool> used(faces.size());
    for (size_t seed = 0; seed < faces.size(); ++seed) {
        if (used[seed]) continue;
        const auto &first = faces[seed];
        const auto tangent = Norm(first[1] - first[0]);
        const auto cross = Cross(first[1] - first[0], first[2] - first[0]);
        const auto normal = Norm(cross);
        const auto bitangent = Cross(normal, tangent);
        auto project = [&](const Face &face, std::vector<PlanePoint> &points) {
            for (const auto p : face) points.push_back({Dot(p - first[0], tangent), Dot(p - first[0], bitangent)});
        };
        std::vector<PlanePoint> projection;
        project(first, projection);
        double area = Len(cross) * .5;
        std::vector<V3> shell;
        AddShellPoints(shell, first, thickness);
        std::vector<size_t> patch{seed};
        used[seed] = true;
        for (size_t member = 0; member < patch.size(); ++member) {
            for (const auto index : adjacent[patch[member]]) {
                if (used[index] || patch.size() >= 32) continue;
                const auto &face = faces[index];
                const auto faceCross = Cross(face[1] - face[0], face[2] - face[0]);
                if (Dot(Norm(faceCross), normal) < .98f ||
                    std::ranges::any_of(face, [&](V3 p) { return std::abs(Dot(p - first[0], normal)) > thickness * .25f; }))
                    continue;
                const double combined = area + Dot(faceCross, normal) * .5;
                project(face, projection);
                if (std::abs(ProjectedHullArea(projection) - combined) > combined * .0005) {
                    projection.resize(projection.size() - face.size());
                    continue;
                }
                area = combined;
                used[index] = true;
                patch.push_back(index);
                AddShellPoints(shell, face, thickness);
            }
        }
        if (const auto shape = Hull(shell, 0.f)) {
            parts.AddShape(JPH::Vec3::sZero(), JPH::Quat::sIdentity(), shape);
        } else {
            for (const auto index : patch) {
                shell.clear();
                AddShellPoints(shell, faces[index], thickness);
                if (const auto prism = Hull(shell, 0.f))
                    parts.AddShape(JPH::Vec3::sZero(), JPH::Quat::sIdentity(), prism);
            }
        }
    }
}

// Two sides of a flat panel can use different diagonals. Every edge then
// has a mate even though the component encloses no solid volume.
bool Coplanar(std::span<const Face> faces) {
    const V3 origin = faces.front()[0];
    V3 axis{}, normal{};
    for (const auto &face : faces) for (V3 p : face) {
        const auto d = p - origin;
        if (Dot(d, d) > Dot(axis, axis)) axis = d;
    }
    for (const auto &face : faces) for (V3 p : face) {
        const auto n = Cross(axis, p - origin);
        if (Dot(n, n) > Dot(normal, normal)) normal = n;
    }
    const float tolerance = 8.f * std::numeric_limits<float>::epsilon() * Len(axis) * Len(normal);
    for (const auto &face : faces) for (V3 p : face)
        if (std::abs(Dot(normal, p - origin)) > tolerance) return false;
    return true;
}

bool IsClosed(std::span<const Face> faces) {
    if (faces.size() < 4) return false;
    using VertexKey = std::array<float, 3>;
    using Edge = std::array<VertexKey, 2>;
    std::map<Edge, std::array<unsigned, 2>> edges;
    for (const auto &face : faces) {
        for (size_t i = 0; i < face.size(); ++i) {
            const auto a = face[i], b = face[(i + 1) % face.size()];
            Edge edge{{{a.x, a.y, a.z}, {b.x, b.y, b.z}}};
            const bool reversed = edge[1] < edge[0];
            if (reversed) std::swap(edge[0], edge[1]);
            if (++edges[edge][reversed] > 1) return false;
        }
    }
    return std::ranges::all_of(edges, [](const auto &entry) {
        return entry.second[0] == 1 && entry.second[1] == 1;
    });
}

JPH::RefConst<JPH::Shape> ClosedConvexPart(std::span<const Face> faces) {
    std::vector<V3> points;
    points.reserve(faces.size() * 3);
    for (const auto &face : faces) points.insert(points.end(), face.begin(), face.end());
    auto shape = Hull(points, 0.f);
    if (!shape || shape->GetVolume() < 1e-10f) return {};
    const auto *hull = static_cast<const JPH::ConvexHullShape *>(shape.GetPtr());
    constexpr float planeTolerance = .00025f;
    for (const auto &face : faces) {
        if (!std::ranges::any_of(hull->GetPlanes(), [&](const JPH::Plane &plane) {
            return std::ranges::all_of(face, [&](V3 vertex) {
                return std::abs(plane.SignedDistance(J(vertex) - hull->GetCenterOfMass())) <= planeTolerance;
            });
        })) return {};
    }
    return shape;
}

bool CookSolidCells(std::span<const Face> faces, JPH::StaticCompoundShapeSettings &parts) {
    std::vector<std::array<solid_cells::Point, 3>> triangles;
    triangles.reserve(faces.size());
    for (const auto &[a, b, c] : faces)
        triangles.push_back({{{a.x,a.y,a.z}, {b.x,b.y,b.z}, {c.x,c.y,c.z}}});
    const auto solid = solid_cells::Decompose(triangles);
    double volume = 0;
    unsigned invalid = 0;
    for (const auto &cell : solid.hulls) {
        // Jolt rejects tiny triangles using an absolute area threshold.
        // Build in a local frame with unit extent along each principal
        // span. A long thin wedge also needs resolution across its thickness.
        solid_cells::Point origin{};
        for (auto p : cell) origin = origin + p;
        origin = origin * (1.0 / cell.size());
        using namespace solid_cells;
        Point longest{}, perpendicular{};
        for (auto p : cell) {
            const auto v = p - origin;
            if (Dot(v, v) > Dot(longest, longest)) longest = v;
        }
        for (auto p : cell) {
            const auto v = Cross(longest, p - origin);
            if (Dot(v, v) > Dot(perpendicular, perpendicular)) perpendicular = v;
        }
        if (!(Dot(perpendicular, perpendicular) > 0)) { ++invalid; continue; }
        const auto x = Unit(longest), z = Unit(perpendicular), y = Cross(z, x);
        const auto vector = [](Point p) { return JPH::Vec3(float(p.x), float(p.y), float(p.z)); };
        const JPH::Mat44 basis(JPH::Vec4(vector(x), 0.f), JPH::Vec4(vector(y), 0.f),
                               JPH::Vec4(vector(z), 0.f), JPH::Vec3::sZero());
        const auto orientation = basis.GetQuaternion().Normalized();
        const auto extent = [&](Point axis) {
            double span = JPH::ScaleHelpers::cMinScale;
            for (auto p : cell) span = std::max(span, std::abs(Dot(p - origin, axis)));
            return span;
        };
        const auto sx = extent(x), sy = extent(y), sz = extent(z);
        JPH::Array<JPH::Vec3> points;
        points.reserve(cell.size());
        for (auto p : cell) {
            const auto v = p - origin;
            points.emplace_back(float(Dot(v,x) / sx), float(Dot(v,y) / sy), float(Dot(v,z) / sz));
        }
        JPH::ConvexHullShapeSettings settings(points, 0.f);
        settings.mHullTolerance = 1e-5f;
        const auto shape = settings.Create();
        if (!shape.IsValid()) { ++invalid; continue; }
        JPH::RefConst<JPH::Shape> scaled = new JPH::ScaledShape(shape.Get(), vector({sx,sy,sz}));
        volume += scaled->GetVolume();
        parts.AddShape(vector(origin), orientation, scaled);
    }
    // Verify that the cooked cells fill the authored closed volume.
    if (volume > 0 && std::abs(volume - solid.volume) <= solid.volume * 0.001) return true;
    g_lastSolidFailure = Fmt("{\"faces\":%u,\"cells\":%u,\"mesh_volume\":%.12g,\"cooked_volume\":%.12g,"
                             "\"partition_volume\":%.12g,\"invalid\":%u}",
        unsigned(faces.size()), unsigned(solid.hulls.size()), solid.volume, volume, solid.partitionVolume, invalid);
    return false;
}

bool CookRigidParts(std::span<const Face> faces, float thickness, RigidContact contact,
                    JPH::StaticCompoundShapeSettings &parts) {
    if (contact == RigidContact::Shell) {
        CookShellParts(faces, thickness, parts);
        return true;
    }
    // Weld across material seams. Disconnected panels keep their openings
    // instead of being wrapped by a single hull for the whole model.
    std::vector<size_t> parent(faces.size());
    std::iota(parent.begin(), parent.end(), 0);
    auto root = [&](size_t item) {
        while (item != parent[item]) {
            parent[item] = parent[parent[item]];
            item = parent[item];
        }
        return item;
    };
    std::map<std::array<float, 3>, size_t> byPosition;
    for (size_t i = 0; i < faces.size(); ++i) {
        for (const auto &vertex : faces[i]) {
            const auto [it, fresh] = byPosition.try_emplace({vertex.x, vertex.y, vertex.z}, i);
            if (!fresh) parent[root(i)] = root(it->second);
        }
    }
    std::map<size_t, std::vector<Face>> components;
    for (size_t i = 0; i < faces.size(); ++i) components[root(i)].push_back(faces[i]);
    for (const auto &[_, component] : components) {
        if (!IsClosed(component))
            CookShellParts(component, thickness, parts);
        else if (Coplanar(component)) {
            // Give the sheet thickness once, regardless of which diagonal
            // triangulates its reverse side.
            const auto normal = [](const Face &f) { return Cross(f[1] - f[0], f[2] - f[0]); };
            const auto side = normal(component.front());
            std::vector<Face> sheet;
            for (const auto &face : component) if (Dot(side, normal(face)) > 0) sheet.push_back(face);
            CookShellParts(sheet, thickness, parts);
        } else if (const auto shape = ClosedConvexPart(component))
            parts.AddShape(JPH::Vec3::sZero(), JPH::Quat::sIdentity(), shape);
        else if (!CookSolidCells(component, parts))
            return false;
    }
    return true;
}

bool RayBody(JPH::BodyID id, const Body &body, V3 from, V3 delta, float *fraction) {
    auto &bodies = jolt_world::Bodies();
    if (body.model->casing.radius > 0.f) {
        JPH::RayCastResult hit;
        hit.mFraction = *fraction;
        const JPH::RRayCast ray{J(jolt_world::ToJolt(from)), J(delta)};
        if (!bodies.GetTransformedShape(id).CastRay(ray, hit)) return false;
        *fraction = hit.mFraction;
        return true;
    }
    JPH::RVec3 pos;
    JPH::Quat rotation;
    bodies.GetPositionAndRotation(id, pos, rotation);
    if (body.response.nativeGroundSupport) pos = J(jolt_world::ToJolt(body.drawn));
    const auto inverse = rotation.Conjugated();
    const auto start = inverse * (J(jolt_world::ToJolt(from)) - pos);
    const JPH::RayCast ray{start, inverse * J(delta)};
    JPH::RayCastSettings settings;
    settings.SetBackFaceMode(JPH::EBackFaceMode::CollideWithBackFaces);
    JPH::ClosestHitCollisionCollector<JPH::CastRayCollector> collector;
    collector.UpdateEarlyOutFraction(*fraction);
    body.model->triangles->CastRay(ray, settings, {}, collector);
    if (!collector.HadHit() || collector.mHit.mFraction >= *fraction) return false;
    *fraction = collector.mHit.mFraction;
    return true;
}

// A flexible accessory can store energy under compression and rebound.
// Rigid items transfer the incident impulse through the solver contacts.
float Support(const Model &model,JPH::QuatArg rotation,V3 normal) {
    const V3 local=V(rotation.Conjugated()*J(normal));
    float reach=0.f;
    for (const auto &vertex:model.supportVertices) reach=std::max(reach,-Dot(local,vertex));
    return reach*model.supportScale;
}

bool StaticFloor(V3 from,V3 to,MmlHit &hit) {
    return mod::H->world_ray(mod::M,&from.x,&to.x,MML_WORLD_STATIC,nullptr,&hit) &&
           hit.normal[1]>.5f && (hit.flags>>24)!=31 && (hit.flags>>24)!=44;
}

float DrawClearance(const Model &model,V3 pos,JPH::QuatArg q) {
    const float low=pos.y-Support(model,q,{0,1,0});
    MmlHit ground{};
    if (!StaticFloor(pos+V3{0,.025f,0},{pos.x,low-.045f,pos.z},ground)) return 0;
    constexpr float gap=.004f;
    const V3 normal{ground.normal[0],ground.normal[1],ground.normal[2]};
    const V3 surface{ground.pos[0],ground.pos[1],ground.pos[2]};
    float lift=(Support(model,q,normal)+gap-Dot(pos-surface,normal))/normal.y;

    // At a slope change the central ray's plane can miss a low edge.
    // Probe the lowest rendered point in each quadrant of the footprint.
    std::array<V3,4> lowest{};
    std::array<bool,4> found{};
    for (const auto &v:model.supportVertices) {
        const V3 offset=V(q*J(v))*model.supportScale;
        const unsigned quadrant=(offset.x>=0 ? 1u : 0u)+(offset.z>=0 ? 2u : 0u);
        if (!found[quadrant] || offset.y<lowest[quadrant].y) {
            found[quadrant]=true;
            lowest[quadrant]=offset;
        }
    }
    for (size_t i=0;i<lowest.size();++i) {
        if (!found[i]) continue;
        const V3 point=pos+lowest[i];
        if (StaticFloor(point+V3{0,.042f,0},point-V3{0,.012f,0},ground))
            lift=std::max(lift,ground.pos[1]+gap/ground.normal[1]-point.y);
    }
    return std::clamp(lift,0.f,.05f);
}

V3 SupportNormal(JPH::BodyID id, const Model &model) {
    auto &bodies = jolt_world::Bodies();
    JPH::RVec3 origin;
    JPH::Quat rotation;
    bodies.GetPositionAndRotation(id, origin, rotation);
    const V3 from = jolt_world::ToWorld(V(origin));
    const V3 down{0, -Support(model, rotation, {0, 1, 0}) - .035f, 0};
    MmlHit native{};
    if (StaticFloor(from, from + down, native))
        return {native.normal[0], native.normal[1], native.normal[2]};

    const JPH::RRayCast ray{origin, J(down)};
    JPH::RayCastResult hit;
    const JPH::IgnoreSingleBodyFilter self(id);
    if (!jolt_world::System()->GetNarrowPhaseQueryNoLock().CastRay(ray, hit, {}, {}, self) ||
        hit.mFraction <= .001f) return {};
    return V(bodies.GetTransformedShape(hit.mBodyID).GetWorldSpaceSurfaceNormal(
        hit.mSubShapeID2, ray.GetPointOnRay(hit.mFraction)));
}
}

ModelPtr Cook(const Surface &surface, float thickness, RigidContact rigidContact) {
    if (surface.indices.size() % 3 || surface.indices.size() / 3 > kMaxFaces ||
        !std::isfinite(thickness) || thickness <= 0) return {};
    auto model = std::make_shared<Model>();
    model->supportVertices = surface.vertices;
    JPH::TriangleList triangles;
    std::vector<Face> faces;
    for (size_t i = 0; i < surface.indices.size(); i += 3) {
        const auto ia = surface.indices[i], ib = surface.indices[i + 1], ic = surface.indices[i + 2];
        if (std::max({ia, ib, ic}) >= surface.vertices.size()) return {};
        const V3 a = surface.vertices[ia], b = surface.vertices[ib], c = surface.vertices[ic];
        const V3 normal = Cross(b - a, c - a);
        const float area2 = Len(normal);
        if (!Finite(a) || !Finite(b) || !Finite(c) || area2 < 1e-8f || !std::isfinite(area2)) continue;
        faces.push_back({a, b, c});
        triangles.emplace_back(J(a), J(b), J(c));
        model->vertices.insert(model->vertices.end(), {a, b, c});
    }
    if (triangles.empty()) return {};
    model->faces = static_cast<unsigned>(triangles.size());
    if (rigidContact == RigidContact::Convex) {
        model->collider = Hull(surface.vertices, thickness);
    } else {
        JPH::StaticCompoundShapeSettings parts;
        if (!CookRigidParts(faces, thickness, rigidContact, parts)) return {};
        const auto compound = parts.Create();
        if (compound.IsValid()) model->collider = compound.Get();
    }
    auto mesh = JPH::MeshShapeSettings(triangles).Create();
    if (!model->collider || !mesh.IsValid()) return {};
    model->triangles = mesh.Get();
    return model;
}

ModelPtr Scale(ModelPtr model, float scale) {
    if (!model || !std::isfinite(scale) || scale <= 0.f) return {};
    if (scale == 1.f) return model;
    auto scaled = std::make_shared<Model>(*model);
    const auto dimensions = JPH::Vec3::sReplicate(scale);
    const auto collider = model->collider->ScaleShape(dimensions);
    if (!collider.IsValid()) return {};
    scaled->collider = collider.Get();
    scaled->triangles = new JPH::ScaledShape(model->triangles, dimensions);
    scaled->supportScale *= scale;
    for (auto &point : scaled->vertices) point = point * scale;
    return scaled;
}

namespace {
ModelPtr CookCasing(const Surface &surface) {
    if (surface.vertices.size() < 3 || surface.indices.empty()) return {};
    JPH::Vec3 lo = J(surface.vertices.front()), hi = lo;
    for (V3 vertex : surface.vertices) {
        if (!Finite(vertex)) return {};
        lo = JPH::Vec3::sMin(lo, J(vertex));
        hi = JPH::Vec3::sMax(hi, J(vertex));
    }
    const JPH::Vec3 size = hi - lo;
    JPH::Vec3 axis = JPH::Vec3::sZero();
    axis.SetComponent(size.GetHighestComponentIndex(), 1.f);
    const float halfLength = .5f * size.Dot(axis);
    if (halfLength <= 0.f) return {};

    // Both stock cases have a triangular cross section. Fit its circumcircle
    // in the plane normal to the model's long axis.
    const auto radial = [&](V3 vertex) {
        const auto v = J(vertex);
        return v - axis * v.Dot(axis);
    };
    const auto a = radial(surface.vertices.front());
    JPH::Vec3 ab = JPH::Vec3::sZero();
    for (V3 vertex : surface.vertices) {
        const auto offset = radial(vertex) - a;
        if (offset.LengthSq() > ab.LengthSq()) ab = offset;
    }
    JPH::Vec3 ac = JPH::Vec3::sZero();
    float area = 0.f;
    for (V3 vertex : surface.vertices) {
        const auto offset = radial(vertex) - a;
        const float candidate = axis.Dot(ab.Cross(offset));
        if (std::abs(candidate) > std::abs(area)) {
            area = candidate;
            ac = offset;
        }
    }
    if (std::abs(area) < 1e-10f) return {};
    const auto radialCentre = a + (ac * ab.LengthSq() - ab * ac.LengthSq()).Cross(axis) / (2.f * area);
    float radiusSq = 0.f;
    for (V3 vertex : surface.vertices)
        radiusSq = std::max(radiusSq, (radial(vertex) - radialCentre).LengthSq());
    const float radius = std::sqrt(radiusSq);
    const auto centre = radialCentre + axis * (.5f * (lo + hi).Dot(axis));
    const auto cylinder = JPH::CylinderShapeSettings(halfLength, radius, .08f * std::min(radius, halfLength)).Create();
    if (!cylinder.IsValid()) return {};
    const auto shape = JPH::RotatedTranslatedShapeSettings(
        centre, JPH::Quat::sFromTo(JPH::Vec3::sAxisY(), axis), cylinder.Get()).Create();
    if (!shape.IsValid()) return {};
    auto model = std::make_shared<Model>();
    model->collider = shape.Get();
    model->triangles = shape.Get();
    model->faces = static_cast<unsigned>(surface.indices.size() / 3);
    model->casing = {V(centre), V(axis), radius, halfLength};
    return model;
}
}

ModelPtr RigidFrame(void *frame, bool casing) {
    const auto *h = mod::H;
    if (!MML_HAS(h, frame_meshes)) return {};
    const auto root = mod::WorldFrame(frame);
    if (!root) return {};
    const auto inverse = M3::FromWorld(root.data()).T();
    const V3 origin{root[12], root[13], root[14]};
    const int count = h->frame_meshes(mod::M, frame, nullptr, 0, 0);
    if (count <= 0 || count > 512) return {};
    std::vector<MmlMeshPiece> pieces(count);
    if (h->frame_meshes(mod::M, frame, pieces.data(), count, 0) != count) return {};
    Surface surface;
    for (const auto &piece : pieces) {
        const M3 matrix = M3::Raw(piece.world);
        const V3 translation = V3{piece.world[12], piece.world[13], piece.world[14]} - origin;
        if (piece.vertices < 0 || piece.triangles < 0 || surface.indices.size() / 3 + piece.triangles > kMaxFaces) return {};
        const auto base = static_cast<uint32_t>(surface.vertices.size());
        for (int i = 0; i < piece.vertices; ++i) {
            const float *p = piece.pos + i * 3;
            surface.vertices.push_back(inverse.Apply(matrix.Apply({p[0], p[1], p[2]}) + translation));
        }
        for (int i = 0; i < piece.triangles * 3; ++i) {
            if (piece.index[i] >= static_cast<uint32_t>(piece.vertices)) return {};
            surface.indices.push_back(base + piece.index[i]);
        }
    }
    return casing ? CookCasing(surface) : Cook(surface);
}

// Keep the drawn triangles separate from the solver's anatomical shapes.
std::vector<SkinSurface> ReadSkin(const char *file, std::span<const BonePart> binding) {
    std::vector<SkinSurface> skin;
    std::vector<MmlModelNode> nodes;
    std::vector<SkeletonTransform> rest;
    std::string why;
    if (!ReadSkeleton(file, nodes, rest, &why)) return {};
    std::vector<int> nodePart(nodes.size(), -1);
    std::vector<int> hitPart(nodes.size(), -1);
    for (size_t i = 0; i < nodes.size(); ++i) {
        const auto found = std::ranges::find_if(binding, [&](const BonePart &bone) {
            return bone.prefix ? _strnicmp(bone.name, nodes[i].name, std::strlen(bone.name)) == 0
                               : _stricmp(bone.name, nodes[i].name) == 0;
        });
        if (found != binding.end()) {
            nodePart[i] = found->part;
            hitPart[i] = found->hitPart >= 0 ? found->hitPart : found->part;
        } else if (nodes[i].parent >= 0) {
            nodePart[i] = nodePart[nodes[i].parent];
            hitPart[i] = hitPart[nodes[i].parent];
        }
    }
    for (size_t meshIndex = 0; meshIndex < nodes.size(); ++meshIndex) {
        const auto &node = nodes[meshIndex];
        if (node.frame_type != 1 || (node.visual_type != 2 && node.visual_type != 3)) continue;
        MmlSkinMesh mesh{};
        if (!mod::H->skin_get(mod::M, file, node.name, 0, &mesh)) continue;
        SkinSurface painted;
        painted.name = node.name;
        painted.bones.resize(mesh.skin.bones);
        painted.vertices.resize(mesh.skin.vertices);
        painted.triangles.reserve(mesh.triangles);
        std::vector<int> labels(mesh.skin.bones, hitPart[meshIndex]);
        for (size_t i = 0; i < labels.size(); ++i) {
            const auto &bone = mesh.skin.bone[i];
            if (!bone.joint || !*bone.joint) continue;
            const auto found = std::ranges::find_if(nodes, [&](const MmlModelNode &n) {
                return _stricmp(n.name, bone.joint) == 0;
            });
            if (found == nodes.end()) continue;
            const size_t j = found - nodes.begin();
            labels[i] = hitPart[j];
            painted.bones[i] = {bone.joint, M3::Raw(bone.bind), {bone.bind[12], bone.bind[13], bone.bind[14]},
                                nodePart[j] == SeparateSurface};
        }
        std::vector<int> owners(mesh.skin.vertices, hitPart[meshIndex]);
        for (uint32_t i = 0; i < mesh.skin.vertices; ++i) {
            auto &vertex = painted.vertices[i];
            vertex.position = {mesh.pos[3*i], mesh.pos[3*i+1], mesh.pos[3*i+2]};
            float best = 0.f;
            for (unsigned j = 0; j < std::min<unsigned>(mesh.skin.count[i], MML_SKIN_INFLUENCES); ++j) {
                const auto k = i * MML_SKIN_INFLUENCES + j;
                const auto joint = mesh.skin.index[k];
                if (joint >= labels.size()) continue;
                const float weight = mesh.skin.weight[k];
                if (labels[joint] >= 0 && weight > best) {
                    owners[i] = labels[joint];
                    best = weight;
                }
                vertex.joints[vertex.count] = joint;
                vertex.weights[vertex.count++] = weight;
            }
        }
        for (int i = 0; i < mesh.triangles * 3; i += 3) {
            const auto a = mesh.index[i], b = mesh.index[i+1], c = mesh.index[i+2];
            if (std::max({a,b,c}) >= owners.size()) continue;
            const int part = owners[b] == owners[c] ? owners[b] : owners[a] >= 0 ? owners[a] : owners[b];
            if (part >= 0) painted.triangles.push_back({a, b, c, part});
        }
        if (!painted.triangles.empty()) skin.push_back(std::move(painted));
    }
    return skin;
}

bool CaptureSkin(void *frame, std::span<const SkinSurface> skin, std::vector<SkinPose> &poses) {
    poses.resize(skin.size());
    bool captured = false;
    std::string prefix;
    const auto find = [&](const std::string &name) {
        void *node = mod::H->frame_find_child(mod::M, frame, name.c_str());
        if (!node) {
            if (prefix.empty()) {
                if (const char *name = mod::FrameInfo(frame).name) prefix = std::string(name) + '.';
            }
            if (!prefix.empty()) node = mod::H->frame_find_child(mod::M, frame, (prefix + name).c_str());
        }
        return mod::WorldFrame(node);
    };
    for (size_t meshIndex = 0; meshIndex < skin.size(); ++meshIndex) {
        const auto &mesh = skin[meshIndex];
        auto &surface = poses[meshIndex];
        const auto root = find(mesh.name);
        surface.present = static_cast<bool>(root);
        if (!root) continue;
        captured = true;
        surface.base = {{root[12], root[13], root[14]}, M3::Raw(root.data())};
        surface.palette.assign(mesh.bones.size(), surface.base);
        surface.hidden.assign(mesh.bones.size(), false);
        for (size_t i = 0; i < mesh.bones.size(); ++i) {
            const auto &bone = mesh.bones[i];
            if (bone.name.empty()) continue;
            const auto pose = find(bone.name);
            if (!pose) {
                surface.hidden[i] = bone.needsVisibleFrame;
                continue;
            }
            const auto basis = M3::Raw(pose.data());
            surface.hidden[i] = bone.needsVisibleFrame && Len(basis.r[0]) < .001f;
            surface.palette[i] = {V3{pose[12], pose[13], pose[14]} + basis.Apply(bone.offset), bone.bind * basis};
        }
    }
    return captured;
}

int TraceSkin(std::span<const SkinSurface> skin, std::span<const SkinPose> poses, V3 start, V3 delta, V3 *point) {
    float fraction = 1.f;
    int part = -1;
    const auto ray = J(delta);
    for (size_t meshIndex = 0; meshIndex < skin.size(); ++meshIndex) {
        const auto &mesh = skin[meshIndex];
        const auto &surface = poses[meshIndex];
        if (!surface.present) continue;
        const auto &base = surface.base;
        std::vector<JPH::Vec3> posed;
        posed.reserve(mesh.vertices.size());
        std::vector<bool> visible;
        visible.reserve(mesh.vertices.size());
        for (const auto &vertex : mesh.vertices) {
            V3 position{};
            float total = 0.f;
            bool shown = true;
            for (unsigned i = 0; i < vertex.count; ++i) {
                shown &= !surface.hidden[vertex.joints[i]] || vertex.weights[i] <= 0.f;
                const auto &bone = surface.palette[vertex.joints[i]];
                position += ((bone.origin - start) + bone.basis.Apply(vertex.position)) * vertex.weights[i];
                total += vertex.weights[i];
            }
            posed.push_back(J(total > .001f ? position * (1.f / total) : (base.origin - start) + base.basis.Apply(vertex.position)));
            visible.push_back(shown);
        }
        for (const auto &triangle : mesh.triangles) {
            if (!visible[triangle.a] || !visible[triangle.b] || !visible[triangle.c]) continue;
            const float distance = JPH::RayTriangle(JPH::Vec3::sZero(), ray, posed[triangle.a], posed[triangle.b], posed[triangle.c]);
            if (distance < fraction) {
                fraction = distance;
                part = triangle.part;
            }
        }
    }
    if (part >= 0) *point = start + delta * fraction;
    return part;
}

JPH::BodyID CreateRigid(ModelPtr model, const RigidBody &body) {
    if (!model || !jolt_world::Running()) return {};
    JPH::BodyCreationSettings settings(model->collider, J(jolt_world::ToJolt(body.position)), body.rotation,
                                       JPH::EMotionType::Dynamic, body.layer);
    settings.mMotionQuality = JPH::EMotionQuality::LinearCast;
    // Keep support points on the individual convex components and ignore
    // the internal edges between adjacent triangles of the street.
    if (body.preciseSupport) {
        settings.mUseManifoldReduction = false;
        settings.mEnhancedInternalEdgeRemoval = true;
        settings.mNumPositionStepsOverride = 8;
    }
    settings.mOverrideMassProperties = JPH::EOverrideMassProperties::CalculateInertia;
    settings.mMassPropertiesOverride.mMass = body.mass;
    settings.mAngularVelocity = J(body.spin);
    settings.mLinearVelocity = J(body.velocity) + settings.mAngularVelocity.Cross(body.rotation * model->collider->GetCenterOfMass());
    settings.mFriction = body.friction;
    settings.mRestitution = body.restitution;
    settings.mLinearDamping = body.linearDamping;
    settings.mAngularDamping = body.angularDamping;
    const auto id = jolt_world::Bodies().CreateAndAddBody(settings, JPH::EActivation::Activate);
    if (!id.IsInvalid()) {
        Body entry{std::move(model), body.response, std::chrono::steady_clock::now(), 0, body.position, body.position};
        entry.impactFrame = body.impactFrame;
        g_bodies.insert_or_assign(id.GetIndexAndSequenceNumber(), std::move(entry));
    }
    return id;
}

void DestroyRigid(JPH::BodyID body) {
    if (body.IsInvalid()) return;
    g_bodies.erase(body.GetIndexAndSequenceNumber());
    if (!jolt_world::Running()) return;
    auto &b = jolt_world::Bodies();
    b.RemoveBody(body);
    b.DestroyBody(body);
}

void ApplyAirDrag(float dt) {
    if (!jolt_world::Running() || !(dt > 0.f)) return;
    auto &bodies = jolt_world::Bodies();
    for (const auto &[key, body] : g_bodies) {
        const JPH::BodyID id(key);
        const float drag = body.response.quadraticDrag;
        if (!(drag > 0.f) || !bodies.IsActive(id) || bodies.GetMotionType(id) != JPH::EMotionType::Dynamic) continue;
        const auto velocity = bodies.GetLinearVelocity(id);
        const V3 p = jolt_world::ToWorld(V(bodies.GetPosition(id)));
        jolt_world::AddFocus(p - V3{3, 3, 3}, p + V3{3, 2, 3});
        bodies.SetLinearVelocity(id, velocity / (1.f + drag * velocity.Length() * dt));
    }
}

V3 DrawPosition(JPH::BodyID id, V3 position, JPH::QuatArg rotation) {
    const auto it = g_bodies.find(id.GetIndexAndSequenceNumber());
    if (it == g_bodies.end() || !it->second.response.nativeGroundSupport) return position;
    Body &body = it->second;
    const auto &model = *body.model;
    if (position.y < body.previous.y) {
        const float reach = Support(model, rotation, {0, 1, 0});
        const V3 from = body.previous + V3{0, .025f, 0};
        const V3 to = position - V3{0, reach, 0};
        MmlHit ground{};
        if (StaticFloor(from, to, ground)) {
            const V3 n{ground.normal[0], ground.normal[1], ground.normal[2]};
            const V3 surface{ground.pos[0], ground.pos[1], ground.pos[2]};
            const float penetration = Support(model, rotation, n) - Dot(position - surface, n);
            if (penetration > .008f) {
                position += n * penetration;
                auto &bodies = jolt_world::Bodies();
                auto velocity = bodies.GetLinearVelocity(id);
                const auto normal = J(n);
                velocity -= normal * std::min(0.f, velocity.Dot(normal));
                bodies.SetPosition(id, J(jolt_world::ToJolt(position)), JPH::EActivation::DontActivate);
                bodies.SetLinearVelocity(id, velocity);
                if (!body.reportedGround && body.response.diagnostic) {
                    body.reportedGround = true;
                    mod::Log("%s native ground support at %.3f %.3f %.3f, correction %.3f m",
                             body.response.diagnostic, surface.x, surface.y, surface.z, penetration);
                }
            }
        }
    }
    body.previous = position;
    body.drawn = position + V3{0, DrawClearance(model, position, rotation), 0};
    return body.drawn;
}

bool Trace(V3 start, V3 direction, float distance, Hit *hit) {
    if (!jolt_world::Running() || distance <= 0) return false;
    g_lastRay = {g_lastRay.count + 1, start, direction, distance, false};
    float fraction = 1.f;
    for (const auto &[value, body] : g_bodies) {
        if (!(body.response.reactions & Projectiles)) continue;
        const JPH::BodyID id(value);
        if (RayBody(id, body, start, direction * distance, &fraction)) {
            hit->body = id;
            hit->distance = distance * fraction;
        }
    }
    g_lastRay.found = fraction < 1.f;
    return g_lastRay.found;
}

bool Shot(JPH::BodyID id, V3 direction, V3 point, float damage) {
    const auto it = g_bodies.find(id.GetIndexAndSequenceNumber());
    if (it == g_bodies.end()) return false;
    auto &bodies = jolt_world::Bodies();
    if (bodies.GetMotionType(id) != JPH::EMotionType::Dynamic) return false;
    auto &body = it->second;
    const auto &r = body.response;
    ++body.shots;
    float strength = std::clamp(damage * r.impulsePerDamage, 0.f, r.maxImpulse);
    V3 impulse = direction * strength;
    float rebound = 0;
    const V3 normal = r.maxSupportRebound > 0 ? SupportNormal(id, *body.model) : V3{};
    const bool supported = normal.y > .5f;
    if (supported) {
        const float compression = std::max(0.f, -Dot(direction, normal));
        const V3 offset = point - jolt_world::ToWorld(V(bodies.GetPosition(id)));
        const V3 radial = offset - normal * Dot(offset, normal);
        const V3 slide = direction - normal * Dot(direction, normal) + Norm(-radial, {}) * (.85f * compression);
        impulse = slide * (strength / std::max(1.f, Len(slide)));
        bodies.AddImpulse(id, J(impulse), J(jolt_world::ToJolt(point)));
        const auto speed = bodies.GetLinearVelocity(id);
        rebound = std::min(r.maxSupportRebound, damage * r.supportReboundPerDamage) * compression;
        const V3 side = Norm(slide, {});
        const float sideSpeed = std::min(r.maxSupportSlide, damage * r.supportSlidePerDamage) * std::min(1.f, Len(slide));
        bodies.SetLinearVelocity(id, speed + J(normal) * std::max(0.f, rebound - speed.Dot(J(normal))) +
                                   J(side) * std::max(0.f, sideSpeed - speed.Dot(J(side))));
    } else {
        bodies.AddImpulse(id, J(impulse), J(jolt_world::ToJolt(point)));
    }
    body.lastShotImpulse = Len(impulse);
    if (r.diagnostic) mod::Log("%s bullet impulse %.3f Ns at %.3f %.3f %.3f support %d rebound %.3f m/s",
                                r.diagnostic, body.lastShotImpulse, point.x, point.y, point.z, supported, rebound);
    return true;
}

unsigned Shots(JPH::BodyID body) {
    const auto it = g_bodies.find(body.GetIndexAndSequenceNumber());
    return it == g_bodies.end() ? 0u : it->second.shots;
}

LivingContact ContactWithLiving(JPH::BodyID body) {
    const auto it = g_bodies.find(body.GetIndexAndSequenceNumber());
    if (it == g_bodies.end()) return LivingContact::Bounded;
    const auto &entry = it->second;
    if (entry.response.contactGraceSeconds > 0.f &&
        std::chrono::duration<float>(std::chrono::steady_clock::now() - entry.created).count() < entry.response.contactGraceSeconds)
        return LivingContact::Ignore;
    return entry.response.reactions & SolidLivingContact ? LivingContact::Solid : LivingContact::Bounded;
}

unsigned Blast(V3 centre, float reach, float speed, float lift) {
    if (!jolt_world::Running() || !(reach > 0)) return 0;
    auto &b = jolt_world::Bodies();
    unsigned count = 0;
    for (const auto &[key, body] : g_bodies) {
        if (!(body.response.reactions & Blasts)) continue;
        const JPH::BodyID id(key);
        if (b.GetMotionType(id) != JPH::EMotionType::Dynamic) continue;
        const V3 d = jolt_world::ToWorld(V(b.GetCenterOfMassPosition(id))) - centre;
        const float distance = Len(d);
        if (distance >= reach) continue;
        const float attenuation = std::pow(1.f - distance / reach, 1.5f);
        b.AddLinearVelocity(id, J((Norm(d, {}) + V3{0,lift,0}) * (speed * attenuation)));
        ++count;
    }
    return count;
}

namespace {
void RemoveProp(Prop &prop) {
    g_propContacts.erase(prop.body.GetIndexAndSequenceNumber());
    g_walkProps.erase(prop.body.GetIndexAndSequenceNumber());
    DestroyRigid(prop.body);
    for (void *visual : prop.visuals) g_propVisuals.erase(visual);
}

int SweepWalk(MmlPropWalkContact &walk) {
    if (g_walkProps.empty() || !g_walkFilter || !g_walkFilter(walk.player) || !jolt_world::Running()) return 0;
    struct WalkProps final : JPH::BodyFilter {
        bool ShouldCollide(const JPH::BodyID &id) const override {
            return g_walkProps.contains(id.GetIndexAndSequenceNumber());
        }
    } filter;
    const auto delta = J(mod::FromApi(walk.delta));
    struct NearestApproach final : JPH::CastShapeCollector {
        explicit NearestApproach(JPH::Vec3Arg delta, float limit) : direction(delta) { UpdateEarlyOutFraction(limit); }
        void AddHit(const JPH::ShapeCastResult &hit) override {
            const auto normal = (-hit.mPenetrationAxis).NormalizedOr(JPH::Vec3::sZero());
            if (hit.mFraction >= GetEarlyOutFraction() || normal.Dot(direction) >= 0.f) return;
            result = hit;
            outward = normal;
            UpdateEarlyOutFraction(hit.mFraction);
        }
        JPH::Vec3 direction, outward;
        JPH::ShapeCastResult result;
    } nearest(delta, walk.fraction);
    const auto start = J(jolt_world::ToJolt(mod::FromApi(walk.from)));
    JPH::SphereShape sphere(walk.radius);
    const JPH::RShapeCast cast(&sphere, JPH::Vec3::sOne(), JPH::RMat44::sTranslation(start), delta);
    JPH::ShapeCastSettings settings;
    settings.mUseShrunkenShapeAndConvexRadius = true;
    settings.mReturnDeepestPoint = true;
    jolt_world::System()->GetNarrowPhaseQueryNoLock().CastShape(cast, settings, start, nearest, {}, {}, filter);
    if (!(nearest.GetEarlyOutFraction() < walk.fraction)) return 0;
    walk.fraction = nearest.result.mFraction;
    walk.frame = g_walkProps.at(nearest.result.mBodyID2.GetIndexAndSequenceNumber());
    walk.normal = mod::ToApi(V(nearest.outward));
    walk.point = mod::ToApi(jolt_world::ToWorld(V(start + nearest.result.mContactPointOn2)));
    return 1;
}

int PropRequest(const MmlPropPhysicsRequest *request, void *) {
    using mod::FromApi;
    const auto &r = *request;
    if (r.op == MML_PROP_PHYSICS_WALK_SWEEP)
        return r.size >= sizeof r && r.walk ? SweepWalk(*r.walk) : 0;
    auto it = g_props.find(r.frame);
    if (r.op == MML_PROP_PHYSICS_WALK_TOUCH) {
        if (r.size < sizeof r || !r.walk || it == g_props.end() || it->second.body.IsInvalid()) return 0;
        const auto &hit = *r.walk;
        ++it->second.walkContacts;
        const auto motion = mod::HumanMotionOf(hit.player, MML_HUMAN_MOTION_TRACK | MML_HUMAN_MOTION_VELOCITY);
        if (!motion.vehicle && motion.state != MML_HUMAN_STATE_AIR)
            jolt_world::QueueWalkPush(it->second.body, hit.player, FromApi(hit.point), FromApi(hit.normal),
                                      FromApi(motion.world_velocity));
        return 1;
    }
    if (r.op == MML_PROP_PHYSICS_CREATE) {
        const bool extended = r.size >= offsetof(MmlPropPhysicsRequest, flags);
        void *native = extended ? r.native_actor : nullptr;
        const V3 spin = extended ? FromApi(r.angular_velocity) : V3{};
        const uint32_t flags = r.size >= offsetof(MmlPropPhysicsRequest, walk) ? r.flags : 0u;
        if (native || (flags & MML_PROP_PHYSICS_DEBRIS)) {
            const auto pose = mod::WorldFrame(r.frame);
            if (!pose || !jolt_world::Running()) return 0;
            const V3 position{pose[12],pose[13],pose[14]};
            if (!jolt_world::StaticReady(position-V3{2,2,2},position+V3{2,2,2})) return 0;
        }
        const bool casing = (flags & (MML_PROP_PHYSICS_DEBRIS | MML_PROP_PHYSICS_CONTACTS)) ==
            (MML_PROP_PHYSICS_DEBRIS | MML_PROP_PHYSICS_CONTACTS);
        auto model = RigidFrame(r.frame, casing);
        if (!model || !std::isfinite(r.initial.mass) || !Finite(spin) ||
            !Finite({r.initial.velocity[0],r.initial.velocity[1],r.initial.velocity[2]})) return 0;
        auto visual = mod::FrameChildren(r.frame, true);
        visual.push_back(r.frame);
        if (it != g_props.end()) RemoveProp(it->second);
        g_propVisuals.insert(visual.begin(), visual.end());
        // The current scenery scan may still include the pre-fracture visual
        // at its old pose. Retire that solver body before enabling the moving one.
        jolt_world::RemoveStaticVisuals(visual);
        g_props.insert_or_assign(r.frame, Prop{std::move(model),r.initial,{}, {},std::move(visual),false,native,spin,flags});
        return 1;
    }
    if (it == g_props.end()) return 0;
    if (r.op == MML_PROP_PHYSICS_REMOVE) {
        RemoveProp(it->second);
        g_props.erase(it);
        return 1;
    }
    if (r.op != MML_PROP_PHYSICS_IMPULSE || !Finite(FromApi(r.impulse)) || !Finite(FromApi(r.point))) return 0;
    auto &prop = it->second;
    if (!prop.body.IsInvalid()) {
        jolt_world::Bodies().AddImpulse(prop.body, J(FromApi(r.impulse)), J(jolt_world::ToJolt(FromApi(r.point))));
    } else {
        if (prop.pushes.size() >= 32) return 0;
        prop.pushes.push_back({FromApi(r.impulse), FromApi(r.point)});
    }
    return 1;
}
}

void SetWalkFilter(bool (*filter)(void *)) { g_walkFilter = filter; }

bool InstallProps() {
    if (g_walkFilter && MML_HAS(mod::H, prop_physics_contact) &&
        MML_HAS(mod::H, prop_physics_provider_ex) &&
        mod::H->prop_physics_provider_ex(mod::M, PropRequest, nullptr,
            MML_PROP_PHYSICS_NATIVE | MML_PROP_PHYSICS_DEBRIS | MML_PROP_PHYSICS_WALK)) return true;
    if (MML_HAS(mod::H, prop_physics_contact) &&
        MML_HAS(mod::H, prop_physics_provider_ex) &&
        mod::H->prop_physics_provider_ex(mod::M, PropRequest, nullptr,
            MML_PROP_PHYSICS_NATIVE | MML_PROP_PHYSICS_DEBRIS)) return true;
    if (MML_HAS(mod::H, prop_physics_provider_ex) &&
        mod::H->prop_physics_provider_ex(mod::M, PropRequest, nullptr, MML_PROP_PHYSICS_NATIVE)) return true;
    return MML_HAS(mod::H, prop_physics_pose) && mod::H->prop_physics_provider(mod::M, PropRequest, nullptr);
}
void ResetProps(bool reinstall) {
    g_lastSolidFailure = "null";
    if (MML_HAS(mod::H, prop_physics_provider)) mod::H->prop_physics_provider(mod::M, nullptr, nullptr);
    for (auto &[_, prop] : g_props) RemoveProp(prop);
    g_props.clear();
    g_propVisuals.clear();
    g_propContacts.clear();
    g_casingCrossingsLogged = 0;
    if (reinstall) InstallProps();
}
bool OwnsPropVisual(const void *visual) { return g_propVisuals.contains(visual); }

static void TracePropGround(void *frame, Prop &prop, V3 pos, JPH::QuatArg rotation, bool handoff) {
    if (!ground_trace::enabled || !prop.nativeActor || (prop.flags & MML_PROP_PHYSICS_DEBRIS) ||
        prop.groundCrossingReported || prop.model->vertices.empty()) return;
    V3 low = pos + V(rotation * J(prop.model->vertices.front()));
    for (V3 vertex : prop.model->vertices) {
        const auto world = pos + V(rotation * J(vertex));
        if (world.y < low.y) low = world;
    }
    const V3 from = low + V3{0,.55f,0}, to = low - V3{0,.04f,0};
    const auto native = ground_trace::NativeFloor(from, to);
    const bool crossing = native.found && native.point.y - low.y > .025f;
    if (handoff || crossing) {
        const auto solver = ground_trace::SolverFloor(from, to);
        const auto &bodies = jolt_world::Bodies();
        const auto show = ground_trace::Show;
        mod::Log("rigid prop %s: actor=%p frame=%p body=%08X step=%llu low=%s previous=%s position=%s "
                 "velocity=%s spin=%s native=%s solver=%s source=%s",
                 handoff ? "handoff" : "ground crossing", prop.nativeActor, frame,
                 prop.body.GetIndexAndSequenceNumber(), static_cast<unsigned long long>(ground_trace::step),
                 show(low).c_str(), show(handoff ? low : prop.previousLow).c_str(), show(pos).c_str(),
                 show(V(bodies.GetLinearVelocity(prop.body))).c_str(),
                 show(V(bodies.GetAngularVelocity(prop.body))).c_str(),
                 native.Describe().c_str(), solver.Describe().c_str(),
                 jolt_world::DescribeStaticBody(JPH::BodyID(solver.bodyOrFlags)).c_str());
    }
    prop.previousLow = low;
    prop.groundCrossingReported = crossing && !handoff;
}

void PrepareProps() {
    for (auto &[frame, prop] : g_props) {
        if (!prop.body.IsInvalid()) continue;
        const auto matrix = mod::WorldFrame(frame);
        if (!matrix) continue;
        const V3 pos{matrix[12],matrix[13],matrix[14]};
        if (!jolt_world::StaticReady(pos - V3{2, 2, 2}, pos + V3{2, 2, 2})) continue;
        const Q q = QuatOf(M3::FromWorld(matrix.data()));
        const auto *v = prop.initial.velocity;
        const float mass = std::max(prop.initial.mass, .001f);
        const bool cartridge = prop.model->casing.radius > 0.f;
        const bool magazine = (prop.flags & MML_PROP_PHYSICS_DEBRIS) != 0 && !cartridge;
        Response response;
        if (cartridge || magazine) {
            response.impulsePerDamage = mass * (cartridge ? .11f : .06f);
            response.maxImpulse = mass * (cartridge ? 8.f : 6.f);
        } else if (!(prop.flags & MML_PROP_PHYSICS_DEBRIS)) {
            // C_PhThing::Hit applies half the bullet damage as impulse on both builds.
            response.impulsePerDamage = .5f;
            response.maxImpulse = std::numeric_limits<float>::max();
        }
        prop.body = CreateRigid(prop.model, {.position=pos, .rotation=JPH::Quat(-q.x,-q.y,-q.z,q.w),
            .velocity={v[0],v[1],v[2]}, .spin=prop.spin,
            .mass=mass, .friction=cartridge ? .60f : magazine ? .72f : .65f,
            .restitution=cartridge ? .10f : magazine ? .07f : .08f,
            .angularDamping=magazine ? .20f : .05f,
            .layer=jolt_world::kLooseItem, .response=response, .impactFrame=frame});
        if (prop.body.IsInvalid()) continue;
        if (!(prop.flags & MML_PROP_PHYSICS_DEBRIS))
            g_walkProps.emplace(prop.body.GetIndexAndSequenceNumber(), frame);
        TracePropGround(frame, prop, pos, JPH::Quat(-q.x,-q.y,-q.z,q.w), true);
        if (MML_HAS(mod::H, prop_disable_shadow_receivers))
            mod::H->prop_disable_shadow_receivers(mod::M, frame);
        if (cartridge)
            g_propContacts.emplace(prop.body.GetIndexAndSequenceNumber(), PropContact{frame});
        auto &b = jolt_world::Bodies();
        for (const Push &push : prop.pushes)
            b.AddImpulse(prop.body, J(push.impulse), J(jolt_world::ToJolt(push.point)));
        prop.pushes.clear();
    }
}

void PropImpact(JPH::BodyID body, float speed, V3 point, V3 normal) {
    if (speed < .25f) return;
    const auto key = body.GetIndexAndSequenceNumber();
    const auto it = g_bodies.find(key);
    if (it == g_bodies.end() || !it->second.impactFrame) return;
    auto &source = it->second;
    const bool cartridge = source.model->casing.radius > 0.f;
    if ((!cartridge && speed < .65f) || speed <= source.impactSpeed) return;
    if (source.impactSpeed == 0.f) g_pendingImpacts.push_back(key);
    source.impactPoint = point;
    source.impactNormal = normal;
    source.impactSpeed = speed;
}

unsigned ImpactSounds(JPH::BodyID body) {
    const auto it = g_bodies.find(body.GetIndexAndSequenceNumber());
    return it == g_bodies.end() ? 0u : it->second.impactSounds;
}

static void SyncImpactSounds() {
    const auto now = std::chrono::steady_clock::now();
    for (const auto key : g_pendingImpacts) {
        const auto it = g_bodies.find(key);
        if (it == g_bodies.end() || it->second.impactSpeed == 0.f) continue;
        auto &source = it->second;
        source.impactSpeed = 0.f;
        if (!MML_HAS(mod::H, prop_physics_contact)) continue;
        const bool cartridge = source.model->casing.radius > 0.f;
        if (!cartridge && now - source.lastImpact < std::chrono::milliseconds(150)) continue;
        source.lastImpact = now;
        const auto point = mod::ToApi(source.impactPoint), normal = mod::ToApi(source.impactNormal);
        if (mod::H->prop_physics_contact(mod::M, source.impactFrame, &point, &normal)) ++source.impactSounds;
    }
    g_pendingImpacts.clear();
}

void CasingContact(JPH::BodyID body, JPH::BodyID other, bool staticSupport, V3 normal) {
    auto it = g_propContacts.find(body.GetIndexAndSequenceNumber());
    if (it == g_propContacts.end()) return;
    auto &contact = it->second;
    if (g_propContacts.contains(other.GetIndexAndSequenceNumber())) ++contact.casingContacts;
    if (staticSupport && normal.y > contact.support.y) contact.support = normal;
}

void TraceCasingVehicle(JPH::BodyID body, const void *vehicle, unsigned wheel, float depth, V3 normal) {
    if (!ground_trace::enabled) return;
    const auto it = g_propContacts.find(body.GetIndexAndSequenceNumber());
    if (it == g_propContacts.end()) return;
    auto &contact = it->second;
    if (contact.vehicleStep == ground_trace::step && depth <= contact.vehicleDepth) return;
    contact.vehicleStep = ground_trace::step;
    contact.vehicle = vehicle;
    contact.wheel = wheel;
    contact.vehicleDepth = depth;
    contact.vehicleNormal = normal;
}

static void TraceCasingFloor(JPH::BodyID id, PropContact &contact, float dt) {
    constexpr unsigned maxCrossingSamples = 32;
    if (contact.crossingReported || g_casingCrossingsLogged >= maxCrossingSamples) return;
    auto &bodies = jolt_world::Bodies();
    const auto at = jolt_world::ToWorld(V(bodies.GetCenterOfMassPosition(id)));
    if (contact.seen && contact.vehicle && ground_trace::step - contact.vehicleStep <= 12 &&
        contact.previous.y > at.y) {
        const auto radius = g_props.at(contact.frame).model->casing.radius;
        const auto from = V3{at.x, contact.previous.y + radius, at.z};
        const auto to = at - V3{0, radius, 0};
        const auto floor = ground_trace::SolverFloor(from, to);
        if (floor.found && floor.normal.y > .5f && contact.previous.y >= floor.point.y - radius &&
            at.y < floor.point.y - radius) {
            const auto native = ground_trace::NativeFloor(from, to);
            const auto show = ground_trace::Show;
            mod::Log("casing floor crossing: body=%08X frame=%p step=%llu dt=%.5f substeps=%d update_error=%u "
                     "before=%s after=%s velocity=%s support=%s car=%p wheel=%u car_step=%llu car_depth=%.5f "
                     "car_normal=%s solver=%s native=%s", id.GetIndexAndSequenceNumber(), contact.frame,
                     static_cast<unsigned long long>(ground_trace::step), dt, ground_trace::substeps,
                     ground_trace::updateError, show(contact.previous).c_str(), show(at).c_str(),
                     show(V(bodies.GetLinearVelocity(id))).c_str(), show(contact.support).c_str(),
                     contact.vehicle, contact.wheel, static_cast<unsigned long long>(contact.vehicleStep),
                     contact.vehicleDepth, show(contact.vehicleNormal).c_str(),
                     floor.Describe().c_str(), native.Describe().c_str());
            contact.crossingReported = true;
            ++g_casingCrossingsLogged;
        }
    }
    contact.seen = true;
    contact.previous = at;
}

void ResistCasingRoll(float dt) {
    if (g_propContacts.empty()) return;
    auto &bodies = jolt_world::Bodies();
    const auto gravity = jolt_world::System()->GetGravity();
    constexpr float rollingResistance = .075f;
    for (auto &[key, contact] : g_propContacts) {
        const JPH::BodyID id(key);
        if (ground_trace::enabled && bodies.IsActive(id)) TraceCasingFloor(id, contact, dt);
        const auto support = J(contact.support);
        contact.support = {};
        if (support.GetY() <= .5f || !bodies.IsActive(id)) continue;
        const auto &prop = g_props.at(contact.frame);
        const auto &casing = prop.model->casing;
        const auto axis = bodies.GetRotation(id) * J(casing.axis);
        // The circular wall rolls. A case resting on an end is not rolling around its axle.
        if (std::abs(axis.Dot(support)) > .5f) continue;
        const float spin = bodies.GetAngularVelocity(id).Dot(axis);
        if (spin == 0.f) continue;
        const float inverseInertia = axis.Dot(bodies.GetInverseInertia(id).Multiply3x3(axis));
        if (!(inverseInertia > 0.f)) continue;
        // Estimate the weight normal to the supporting surface. Limit the
        // opposing angular impulse to stopping the current axial rotation.
        const float normalLoad = prop.initial.mass * std::max(0.f, -gravity.Dot(support));
        const float limit = rollingResistance * normalLoad * casing.radius * dt;
        const float impulse = std::clamp(spin / inverseInertia, -limit, limit);
        bodies.AddAngularImpulse(id, axis * -impulse);
        ++contact.rollingSteps;
    }
}

void SyncProps() {
    for (auto &[frame, prop] : g_props) {
        if (prop.body.IsInvalid()) continue;
        auto &b = jolt_world::Bodies();
        const bool active = b.IsActive(prop.body);
        if (!active && !prop.active) continue;
        prop.active = active;
        JPH::RVec3 origin;
        JPH::Quat rotation;
        b.GetPositionAndRotation(prop.body, origin, rotation);
        TracePropGround(frame, prop, jolt_world::ToWorld(V(origin)), rotation, false);
        const auto position = mod::ToApi(DrawPosition(prop.body, jolt_world::ToWorld(V(origin)), rotation));
        const float q[] = {rotation.GetW(),-rotation.GetX(),-rotation.GetY(),-rotation.GetZ()};
        mod::H->prop_physics_pose(mod::M, frame, &position, q);
        if (prop.nativeActor && MML_HAS(mod::H, prop_physics_motion)) {
            const auto linear = mod::ToApi(V(b.GetPointVelocity(prop.body, origin)));
            const auto angular = mod::ToApi(V(b.GetAngularVelocity(prop.body)));
            mod::H->prop_physics_motion(mod::M, frame, &linear, &angular);
        }
    }
    SyncImpactSounds();
}
std::string DescribeRigid(JPH::BodyID id) {
    const auto body = g_bodies.find(id.GetIndexAndSequenceNumber());
    if (body == g_bodies.end()) return {};
    for (const auto &[frame, prop] : g_props) {
        if (prop.body != id) continue;
        return Fmt("frame=%p actor=%p faces=%u", frame, prop.nativeActor, prop.model->faces);
    }
    const auto frame = body->second.impactFrame;
    return Fmt("frame=%p faces=%u", frame, body->second.model->faces);
}

std::string State() {
    std::string props;
    for (const auto &[frame, prop] : g_props) {
        const auto speed = prop.body.IsInvalid() ? 0.f : jolt_world::Bodies().GetLinearVelocity(prop.body).Length();
        const auto body = g_bodies.find(prop.body.GetIndexAndSequenceNumber());
        const float impulse = body == g_bodies.end() ? 0.f : body->second.lastShotImpulse;
        props += Fmt("%s{\"prop\":\"0x%08X\",\"native_actor\":\"0x%08X\",\"ready\":%s,\"faces\":%u,\"speed\":%.4f,"
                     "\"shots\":%u,\"shot_impulse\":%.4f,\"debris\":%s",
            props.empty() ? "" : ",", static_cast<unsigned>(reinterpret_cast<uintptr_t>(frame)),
            static_cast<unsigned>(reinterpret_cast<uintptr_t>(prop.nativeActor)),
            prop.body.IsInvalid() ? "false" : "true", prop.model->faces, speed, Shots(prop.body), impulse,
            prop.flags & MML_PROP_PHYSICS_DEBRIS ? "true" : "false");
        props += Fmt(",\"walk_contacts\":%u,\"impact_sounds\":%u", prop.walkContacts, ImpactSounds(prop.body));
        if (prop.body.IsInvalid()) {
            if (const auto matrix = mod::WorldFrame(frame)) {
                const V3 pos{matrix[12],matrix[13],matrix[14]}, margin{2,2,2};
                props += Fmt(",\"waiting\":\"%s\"", jolt_world::ReadyReport(pos-margin, pos+margin).c_str());
            }
        }
        if (const auto it = g_propContacts.find(prop.body.GetIndexAndSequenceNumber()); it != g_propContacts.end()) {
            auto &bodies = jolt_world::Bodies();
            const auto &casing = prop.model->casing;
            const V3 centre = jolt_world::ToWorld(V(bodies.GetCenterOfMassPosition(prop.body)));
            const auto axis = bodies.GetRotation(prop.body) * J(casing.axis);
            props += Fmt(",\"casing\":{\"centre\":[%.6f,%.6f,%.6f],\"axis\":[%.6f,%.6f,%.6f],"
                         "\"radius\":%.6f,\"length\":%.6f,\"axial_spin\":%.5f,\"asleep\":%s,\"shots\":%u,"
                         "\"case_contacts\":%u,\"rolling_steps\":%u}",
                         centre.x, centre.y, centre.z, axis.GetX(), axis.GetY(), axis.GetZ(),
                         casing.radius, 2.f*casing.halfLength, bodies.GetAngularVelocity(prop.body).Dot(axis),
                         bodies.IsActive(prop.body) ? "false" : "true", Shots(prop.body),
                         it->second.casingContacts, it->second.rollingSteps);
        }
        props += '}';
    }
    const auto &ray = g_lastRay;
    return Fmt("{\"props\":[%s],\"rays\":%u,\"found\":%s,\"from\":[%.4f,%.4f,%.4f],"
               "\"direction\":[%.4f,%.4f,%.4f],\"limit\":%.4f,\"last_solid_failure\":%s}", props.c_str(), ray.count,
               ray.found ? "true" : "false", ray.start.x, ray.start.y, ray.start.z,
               ray.direction.x, ray.direction.y, ray.direction.z, ray.limit, g_lastSolidFailure.c_str());
}
}
