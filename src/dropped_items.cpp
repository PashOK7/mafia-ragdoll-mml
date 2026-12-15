#include "dropped_items.h"
#include "fmt.h"
#include "jolt_world.h"
#include "mod.h"
#include "model_physics.h"
#include <Jolt/Jolt.h>
#include <Jolt/Physics/Body/BodyInterface.h>
#include <Jolt/Physics/Collision/CastResult.h>
#include <Jolt/Physics/Collision/NarrowPhaseQuery.h>
#include <Jolt/Physics/Collision/RayCast.h>
#include <Jolt/Physics/PhysicsSystem.h>
#include <algorithm>
#include <limits>
#include <unordered_map>
#include <unordered_set>
#include <vector>

namespace dropped_items {
namespace {

constexpr size_t kMaxBodies = 96;
constexpr float kRange = 35.f;

struct LooseItem {
    MmlDroppedItem handoff;
    model_physics::ModelPtr model;
    JPH::BodyID body;
    bool wasActive = false;
    bool held = false;
    uint32_t releaseSequence = 0;
    unsigned ragdollContacts = 0;
    ContactSample firstContact, deepestContact;
};
std::vector<LooseItem> g_bodies;
std::vector<MmlDroppedItem> g_drops;
std::unordered_map<uint32_t, std::vector<void *>> g_subtrees;
std::unordered_set<void *> g_visuals;
std::unordered_set<uint32_t> g_unreadable;

V3 Vec(MmlVec3 v) { return {v.x, v.y, v.z}; }
JPH::Vec3 Jolt(V3 v) { return {v.x, v.y, v.z}; }
bool Available() { return MML_HAS(mod::H, frame_meshes); }
JPH::Quat Rotation(const MmlDroppedItem &item) {
    const float *q = item.rotation;
    return {-q[1], -q[2], -q[3], q[0]};
}

bool ValidBounds(const MmlDroppedItem &item) {
    const V3 extent = Vec(item.bounds_max) - Vec(item.bounds_min);
    return extent.x >= 0 && extent.y >= 0 && extent.z >= 0 && Len(extent) > .015f && Len(extent) < 3.f;
}

JPH::BodyID CreateBody(const MmlDroppedItem &item, const LooseItem &loose) {
    // Settling replaces the native flying actor with a pickup record. The
    // pickup callback can change the pose, so take pose and motion from the
    // same sample of the original flight.
    const auto &initial = loose.handoff.phase == MML_DROP_FLYING ? loose.handoff : item;
    const V3 half = (Vec(item.bounds_max) - Vec(item.bounds_min)) * .5f;
    return model_physics::CreateRigid(loose.model, {.position=Vec(initial.position), .rotation=Rotation(initial),
        .velocity=Vec(initial.linear), .spin=Vec(initial.angular), .mass=std::clamp(.65f + Len(half) * 4.f, .7f, 4.f),
        .friction=.72f, .angularDamping=.28f, .layer=jolt_world::kLooseItem,
        .response={.impulsePerDamage=.065f, .maxImpulse=4.5f, .contactGraceSeconds=.15f},
        .impactFrame=item.frame});
}

void Release(const LooseItem &item) {
    model_physics::DestroyRigid(item.body);
    mod::H->dropped_item_control(mod::M, item.handoff.id, 0);
}

void FollowHand(LooseItem &loose, const MmlDroppedItem &item, float dt) {
    auto &bodies = jolt_world::Bodies();
    const auto id = loose.body;
    const auto position = Jolt(jolt_world::ToJolt(Vec(item.position)));
    const auto rotation = Rotation(item);
    if (item.held) {
        if (!loose.held) bodies.SetMotionType(id, JPH::EMotionType::Kinematic, JPH::EActivation::Activate);
        const auto delta = bodies.GetPosition(id) - position;
        if (dt > 0 && delta.LengthSq() <= .25f) bodies.MoveKinematic(id, position, rotation, dt);
        else {
            bodies.SetPositionAndRotation(id, position, rotation, JPH::EActivation::DontActivate);
            bodies.SetLinearAndAngularVelocity(id, JPH::Vec3::sZero(), JPH::Vec3::sZero());
        }
    } else if (loose.releaseSequence != item.release_sequence || loose.held) {
        bodies.SetMotionType(id, JPH::EMotionType::Dynamic, JPH::EActivation::Activate);
        bodies.SetPositionAndRotation(id, position, rotation, JPH::EActivation::Activate);
        bodies.SetLinearAndAngularVelocity(id, Jolt(Vec(item.release_velocity)), JPH::Vec3::sZero());
    }
    loose.releaseSequence = item.release_sequence;
    loose.held = item.held != 0;
}

} // namespace

void Read() {
    if (!Available()) return;
    const int count = mod::H->dropped_items(mod::M, nullptr, 0);
    g_drops.resize(static_cast<size_t>(std::max(0, count)));
    if (count > 0) g_drops.resize(static_cast<size_t>(std::max(0, mod::H->dropped_items(mod::M, g_drops.data(), count))));
    std::erase_if(g_subtrees, [](const auto &entry) {
        return std::ranges::none_of(g_drops, [&](const MmlDroppedItem &item) { return item.id == entry.first; });
    });
    std::erase_if(g_unreadable, [](uint32_t id) { return !g_subtrees.contains(id); });
    g_visuals.clear();
    for (const MmlDroppedItem &item : g_drops) {
        auto [it, added] = g_subtrees.try_emplace(item.id);
        if (added) {
            it->second = mod::FrameChildren(item.frame, true);
            it->second.push_back(item.frame);
        }
        g_visuals.insert(it->second.begin(), it->second.end());
    }
}

bool OwnsVisual(void *visual) { return g_visuals.contains(visual); }

void Prepare(const V3 &player, float dt) {
    if (!Available()) return;
    std::erase_if(g_bodies, [&](LooseItem &loose) {
        MmlDroppedItem item{sizeof item};
        const bool valid = mod::H->dropped_item_state(mod::M, loose.handoff.id, &item);
        if (valid && Len(Vec(item.position) - player) <= kRange + 10.f) {
            if (item.phase == MML_DROP_FLYING) return false;
            if (loose.body.IsInvalid()) {
                loose.body = CreateBody(item, loose);
                loose.wasActive = true;
            }
            if (!loose.body.IsInvalid()) {
                FollowHand(loose, item, dt);
                return false;
            }
        }
        Release(loose);
        return true;
    });
    for (const auto &item : g_drops) {
        if (g_bodies.size() >= kMaxBodies) break;
        if (item.controlled || g_unreadable.contains(item.id) || !ValidBounds(item)) continue;
        const V3 pos = Vec(item.position);
        if (Len(pos - player) > kRange) continue;
        constexpr V3 margin{1.f, 1.8f, 1.f};
        if (!jolt_world::StaticReady(pos - margin, pos + margin)) continue;
        auto model = model_physics::RigidFrame(item.frame);
        if (!model) {
            g_unreadable.insert(item.id);
            mod::Warn("dropped item %u: the model has no cookable visual collision", item.id);
            continue;
        }
        if (mod::H->dropped_item_control(mod::M, item.id, 1))
            g_bodies.push_back({item, std::move(model)});
    }
}

void Sync() {
    if (g_bodies.empty()) return;
    auto &bodies = jolt_world::Bodies();
    std::erase_if(g_bodies, [&](LooseItem &item) {
        if (item.body.IsInvalid() || item.held) return false;
        const bool active = bodies.IsActive(item.body);
        if (!active && !item.wasActive) return false;
        item.wasActive = active;
        JPH::RVec3 point;
        JPH::Quat rotation;
        bodies.GetPositionAndRotation(item.body, point, rotation);
        const V3 pos = model_physics::DrawPosition(item.body,
            jolt_world::ToWorld({point.GetX(), point.GetY(), point.GetZ()}), rotation);
        const MmlVec3 position{pos.x, pos.y, pos.z};
        const float q[] = {rotation.GetW(), -rotation.GetX(), -rotation.GetY(), -rotation.GetZ()};
        if (mod::H->dropped_item_pose(mod::M, item.handoff.id, &position, q)) return false;
        Release(item);
        return true;
    });
}

void Reset() {
    for (const LooseItem &item : g_bodies) Release(item);
    g_bodies.clear();
    g_drops.clear();
    g_subtrees.clear();
    g_visuals.clear();
    g_unreadable.clear();
}

void Contact(uint32_t body) {
    const auto it = std::ranges::find_if(g_bodies, [body](const LooseItem &item) {
        return item.body.GetIndexAndSequenceNumber() == body;
    });
    if (it != g_bodies.end()) ++it->ragdollContacts;
}

void TraceContact(uint32_t body, const ContactSample &sample) {
    const auto it = std::ranges::find_if(g_bodies, [body](const LooseItem &item) {
        return item.body.GetIndexAndSequenceNumber() == body;
    });
    if (it == g_bodies.end()) return;
    if (!it->firstContact.step) it->firstContact = sample;
    if (!it->deepestContact.step || sample.depth > it->deepestContact.depth)
        it->deepestContact = sample;
}

static std::string DescribeContact(const ContactSample &sample) {
    if (!sample.step) return "null";
    return Fmt("{\"step\":%llu,\"actor\":\"0x%08X\",\"limb\":%u,\"limb_shape\":%u,\"weapon_shape\":%u,"
               "\"depth\":%.6f,\"closing_speed\":%.6f,\"weapon\":[%.6f,%.6f,%.6f],"
               "\"limb_centre\":[%.6f,%.6f,%.6f],\"point\":[%.6f,%.6f,%.6f],\"normal\":[%.6f,%.6f,%.6f]}",
               static_cast<unsigned long long>(sample.step), static_cast<unsigned>(sample.actor),
               sample.limb, sample.limbShape, sample.weaponShape, sample.depth, sample.closingSpeed,
               sample.weapon.x, sample.weapon.y, sample.weapon.z, sample.limbCentre.x, sample.limbCentre.y,
               sample.limbCentre.z, sample.point.x, sample.point.y, sample.point.z,
               sample.normal.x, sample.normal.y, sample.normal.z);
}

std::string State() {
    std::string out = "[";
    for (const LooseItem &item : g_bodies) {
        const bool valid = !item.body.IsInvalid();
        const bool sleeping = valid && !jolt_world::Bodies().IsActive(item.body);
        std::string floor;
        if (valid) {
            auto &bodies = jolt_world::Bodies();
            JPH::RVec3 origin;
            JPH::Quat rotation;
            bodies.GetPositionAndRotation(item.body, origin, rotation);
            JPH::Vec3 lowest(0, std::numeric_limits<float>::max(), 0);
            for (V3 vertex : item.model->vertices) {
                const JPH::Vec3 at = rotation * Jolt(vertex);
                if (at.GetY() < lowest.GetY()) lowest = at;
            }
            const auto local = origin + lowest;
            const auto point = jolt_world::ToWorld({local.GetX(), local.GetY(), local.GetZ()});
            const auto from = point + V3{0,.4f,0}, to = point - V3{0,.4f,0};
            MmlHit native{};
            const bool hitNative = mod::H->world_ray(mod::M, &from.x, &to.x, MML_WORLD_STATIC, nullptr, &native);
            const JPH::RRayCast ray{local + JPH::Vec3(0,.4f,0), JPH::Vec3(0,-.8f,0)};
            JPH::RayCastResult hit;
            const JPH::SpecifiedObjectLayerFilter statics(jolt_world::kStatic);
            const bool hitJolt = jolt_world::System()->GetNarrowPhaseQueryNoLock().CastRay(ray, hit, {}, statics);
            const float up = hitJolt ? bodies.GetTransformedShape(hit.mBodyID).GetWorldSpaceSurfaceNormal(
                hit.mSubShapeID2, ray.GetPointOnRay(hit.mFraction)).GetY() : 0.f;
            floor = Fmt(",\"low\":[%.6f,%.6f,%.6f],\"native_gap\":%s,\"solver_gap\":%s,"
                        "\"solver_normal_y\":%.6f,\"handoff_phase\":%u",
                point.x, point.y, point.z, hitNative ? Fmt("%.6f", point.y-native.pos[1]).c_str() : "null",
                hitJolt ? Fmt("%.6f", -.4f+.8f*hit.mFraction).c_str() : "null", up, item.handoff.phase);
        }
        out += Fmt("%s{\"id\":%u,\"held\":%s,\"body\":%s,\"sleeping\":%s,\"ragdoll_contacts\":%u,\"faces\":%u,\"shots\":%u%s",
                   out.size() == 1 ? "" : ",", item.handoff.id, item.held ? "true" : "false",
                   valid ? "true" : "false", sleeping ? "true" : "false", item.ragdollContacts,
                   item.model->faces, model_physics::Shots(item.body), floor.c_str());
        out += Fmt(",\"impact_sounds\":%u", model_physics::ImpactSounds(item.body));
        if (item.firstContact.step) out += Fmt(",\"first_contact\":%s,\"deepest_contact\":%s",
            DescribeContact(item.firstContact).c_str(), DescribeContact(item.deepestContact).c_str());
        out += "}";
    }
    for (uint32_t id : g_unreadable)
        out += Fmt("%s{\"id\":%u,\"body\":false,\"reason\":\"uncookable_model\"}", out.size() == 1 ? "" : ",", id);
    return out + "]";
}

} // namespace dropped_items
