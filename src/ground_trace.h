#pragma once

#include "fmt.h"
#include "jolt_world.h"
#include "mod.h"
#include "ragdoll.h"

#include <Jolt/Jolt.h>
#include <Jolt/Physics/PhysicsSystem.h>
#include <Jolt/Physics/Collision/CastResult.h>
#include <Jolt/Physics/Collision/RayCast.h>
#include <Jolt/Physics/Ragdoll/Ragdoll.h>

#include <array>
#include <cstdint>

namespace ground_trace {

// Written from the world's single-threaded Jolt job system. Records belong
// to one Update and include the sequence bits of the body ID.
struct Contacts {
    uint64_t step = 0;
    JPH::BodyID body;
    unsigned ground = 0;
    unsigned upward = 0;
    unsigned vehicle = 0;
    float groundDepth = 0;
};
inline std::array<Contacts, 16384> contacts;
inline bool enabled = false;
inline uint64_t step = 0;
inline int substeps = 0;
inline unsigned updateError = 0;

inline void BeginStep(int count) {
    ++step;
    substeps = count;
    updateError = 0;
}

inline void RecordContact(const JPH::Body &a, const JPH::Body &b, const JPH::ContactManifold &m,
                          const JPH::ContactSettings &settings) {
    if (!enabled || settings.mIsSensor) return;
    const bool bodyFirst = a.GetObjectLayer() == jolt_world::kDynamic;
    const auto &body = bodyFirst ? a : b;
    const auto layer = (bodyFirst ? b : a).GetObjectLayer();
    if (body.GetObjectLayer() != jolt_world::kDynamic || !body.GetUserData() ||
        (layer != jolt_world::kStatic && layer != jolt_world::kCarBody)) return;
    const auto id = body.GetID();
    if (id.GetIndex() >= contacts.size()) return;
    auto &record = contacts[id.GetIndex()];
    if (record.step != step || record.body != id) record = Contacts{step, id};
    if (layer == jolt_world::kCarBody) {
        ++record.vehicle;
        return;
    }
    ++record.ground;
    const auto normal = bodyFirst ? -m.mWorldSpaceNormal : m.mWorldSpaceNormal;
    if (normal.GetY() > .5f) ++record.upward;
    record.groundDepth = std::max(record.groundDepth, m.mPenetrationDepth);
}

inline Contacts LastContacts(JPH::BodyID id) {
    if (id.GetIndex() >= contacts.size()) return {};
    const auto &record = contacts[id.GetIndex()];
    return record.step == step && record.body == id ? record : Contacts{};
}

struct Part {
    Ragdoll::B body;
    Ragdoll::P joint;
    const char *name;
};

inline constexpr Part parts[] = {
    {Ragdoll::B_HEAD, Ragdoll::HEAD, "head"},
    {Ragdoll::B_CHEST, Ragdoll::BACK3, "chest"},
    {Ragdoll::B_PELVIS, Ragdoll::PELVIS, "pelvis"},
};
inline constexpr size_t partCount = std::size(parts);

inline V3 Point(JPH::Vec3Arg p) { return {p.GetX(), p.GetY(), p.GetZ()}; }
inline std::string Show(const V3 &p) { return Fmt("(%.4f,%.4f,%.4f)", p.x, p.y, p.z); }

struct Floor {
    bool found = false;
    V3 point{};
    V3 normal{};
    unsigned bodyOrFlags = 0;
    std::string Describe() const {
        return found ? Fmt("%s normal=%s id=%08x", Show(point).c_str(), Show(normal).c_str(), bodyOrFlags) : "none";
    }
};

inline Floor NativeFloor(const V3 &from, const V3 &to) {
    MmlHit hit{};
    if (!mod::H->world_ray(mod::M, &from.x, &to.x, MML_WORLD_STATIC, nullptr, &hit)) return {};
    return {true, {hit.pos[0], hit.pos[1], hit.pos[2]}, {hit.normal[0], hit.normal[1], hit.normal[2]}, hit.flags};
}

inline Floor SolverFloor(const V3 &from, const V3 &to) {
    const auto start = jolt_world::ToJolt(from);
    const auto delta = to - from;
    const JPH::RRayCast ray{{start.x, start.y, start.z}, {delta.x, delta.y, delta.z}};
    JPH::RayCastResult hit;
    const auto &query = jolt_world::System()->GetNarrowPhaseQueryNoLock();
    if (!query.CastRay(ray, hit, {}, JPH::SpecifiedObjectLayerFilter(jolt_world::kStatic))) return {};
    const auto point = ray.GetPointOnRay(hit.mFraction);
    const auto shape = jolt_world::Bodies().GetTransformedShape(hit.mBodyID);
    return {true, jolt_world::ToWorld(Point(point)), Point(shape.GetWorldSpaceSurfaceNormal(hit.mSubShapeID2, point)),
            hit.mBodyID.GetIndexAndSequenceNumber()};
}

struct PartSample {
    V3 before{}, after{}, velocity{};
    unsigned ground = 0, upward = 0, vehicle = 0;
    float groundDepth = 0;
};

struct Sample {
    std::array<PartSample, partCount> parts{};
    float age = 0, dt = 0;
    int substeps = 0;
    unsigned error = 0;
};

struct Trace {
    std::array<Sample, 16> recent{};
    std::array<bool, partCount> reported{};
    std::array<V3, partCount> lastProbe{};
    size_t next = 0, count = 0;
    float probeIn = 0;
    bool pending = false;
    unsigned probes = 0;

    void Before(const JPH::Ragdoll &rag, float dt, float age, bool active) {
        pending = enabled && dt > 0 && active;
        if (!pending) return;
        auto &sample = recent[next];
        sample = {};
        sample.age = age;
        sample.dt = dt;
        auto &bodies = jolt_world::Bodies();
        for (size_t i = 0; i < partCount; ++i) {
            const auto body = rag.GetBodyID(parts[i].body);
            sample.parts[i].before = jolt_world::ToWorld(Point(bodies.GetCenterOfMassPosition(body)));
            sample.parts[i].velocity = Point(bodies.GetLinearVelocity(body));
        }
    }

    void After(const Ragdoll &actor, const JPH::Ragdoll &rag, float held, const void *passCar) {
        if (!pending) return;
        pending = false;
        auto &sample = recent[next];
        sample.substeps = substeps;
        sample.error = updateError;
        auto &bodies = jolt_world::Bodies();
        for (size_t i = 0; i < partCount; ++i) {
            const auto body = rag.GetBodyID(parts[i].body);
            auto &segment = sample.parts[i];
            segment.after = jolt_world::ToWorld(Point(bodies.GetCenterOfMassPosition(body)));
            const auto contact = LastContacts(body);
            segment.ground = contact.ground;
            segment.upward = contact.upward;
            segment.vehicle = contact.vehicle;
            segment.groundDepth = contact.groundDepth;
        }
        next = (next + 1) % recent.size();
        count = std::min(count + 1, recent.size());

        probeIn -= sample.dt;
        if (probeIn > 0 && rag.IsActive(false)) return;
        probeIn = .05f;
        const bool first = probes++ == 0;
        for (size_t i = 0; i < partCount; ++i) {
            if (reported[i]) continue;
            const auto &p = sample.parts[i].after;
            const auto change = p - lastProbe[i];
            if (!first && Dot(change, change) < .000001f) continue;
            lastProbe[i] = p;
            const V3 from = p + V3{0, .45f, 0}, to = p - V3{0, .35f, 0};
            const auto native = NativeFloor(from, to);
            const auto solver = SolverFloor(from, to);
            const auto below = [&](const Floor &f) {
                return f.found && f.normal.y > .5f && Dot(f.point - p, f.normal) > .035f;
            };
            if (!below(native) && !below(solver)) continue;
            reported[i] = true;
            const auto body = rag.GetBodyID(parts[i].body);
            const auto bounds = bodies.GetTransformedShape(body).GetWorldSpaceBounds();
            const auto origin = jolt_world::Origin();
            const auto rotation = bodies.GetRotation(body);
            const V3 boundsLo = Point(bounds.mMin) + origin, boundsHi = Point(bounds.mMax) + origin;
            mod::Log("ground trace incident: serial=%u actor=%p model=%p part=%s mission=%s impact=%p passing=%p held_s=%.3f",
                     actor.serial, actor.actor, actor.model, parts[i].name, mod::H->mission_name(),
                     actor.impactVehicle, passCar, held);
            mod::Log("ground trace support: serial=%u part=%s native=%s jolt=%s lo=%s hi=%s ccd=%u",
                     actor.serial, parts[i].name, native.Describe().c_str(), solver.Describe().c_str(),
                     Show(boundsLo).c_str(), Show(boundsHi).c_str(), unsigned(bodies.GetMotionQuality(body)));
            mod::Log("ground trace body: serial=%u part=%s rotation_xyzw=(%.5f,%.5f,%.5f,%.5f) velocity=%s angular=%s",
                     actor.serial, parts[i].name, rotation.GetX(), rotation.GetY(), rotation.GetZ(), rotation.GetW(),
                     Show(Point(bodies.GetLinearVelocity(body))).c_str(), Show(Point(bodies.GetAngularVelocity(body))).c_str());
            const auto initial = actor.InitialPoints()[parts[i].joint];
            Ragdoll::PoseSnap drawn;
            const auto modelJoint = actor.SnapshotNow(&drawn) ? Show(drawn.pts[parts[i].joint]) : "unavailable";
            mod::Log("ground trace binding: serial=%u part=%s initial_joint=%s current_model_joint=%s %s",
                     actor.serial, parts[i].name, Show(initial).c_str(), modelJoint.c_str(),
                     jolt_world::ReadyReport(boundsLo, boundsHi).c_str());
            for (size_t n = 0; n < count; ++n) {
                const auto &frame = recent[(next + recent.size() - count + n) % recent.size()];
                const auto &segment = frame.parts[i];
                mod::Log("ground trace step: serial=%u part=%s age_s=%.4f dt_s=%.5f solves=%d error=%u before=%s after=%s velocity=%s static=%u up=%u car=%u overlap=%.4f",
                         actor.serial, parts[i].name, frame.age, frame.dt, frame.substeps, frame.error,
                         Show(segment.before).c_str(), Show(segment.after).c_str(), Show(segment.velocity).c_str(),
                         segment.ground, segment.upward, segment.vehicle, segment.groundDepth);
            }
        }
    }
};

} // namespace ground_trace
