#include "dropped_items.h"
#include "fmt.h"
#include "jolt_world.h"
#include "mod.h"
#include <Jolt/Jolt.h>
#include <Jolt/Physics/Body/BodyCreationSettings.h>
#include <Jolt/Physics/Body/BodyInterface.h>
#include <Jolt/Physics/Collision/Shape/BoxShape.h>
#include <Jolt/Physics/Collision/Shape/RotatedTranslatedShape.h>
#include <algorithm>
#include <unordered_map>
#include <unordered_set>
#include <vector>

namespace dropped_items {
namespace {

constexpr size_t kMaxBodies = 96;
constexpr float kRange = 35.f;

struct LooseItem {
    uint32_t id;
    MmlVec3 velocity, spin;
    JPH::BodyID body;
    bool wasActive = false;
    bool held = false;
    uint32_t releaseSequence = 0;
    unsigned ragdollContacts = 0;
};
std::vector<LooseItem> g_bodies;
std::vector<MmlDroppedItem> g_drops;
std::unordered_map<uint32_t, std::vector<void *>> g_subtrees;
std::unordered_set<void *> g_visuals;
std::unordered_map<uint32_t, uint32_t> g_lastRelease;

V3 Vec(MmlVec3 v) { return {v.x, v.y, v.z}; }
JPH::Vec3 Jolt(V3 v) { return {v.x, v.y, v.z}; }
bool Available() { return MML_HAS(mod::H, dropped_item_grab); }
JPH::Quat Rotation(const MmlDroppedItem &item) {
    const float *q = item.rotation;
    return {-q[1], -q[2], -q[3], q[0]};
}

bool ValidBounds(const MmlDroppedItem &item) {
    const V3 extent = Vec(item.bounds_max) - Vec(item.bounds_min);
    return extent.x >= 0 && extent.y >= 0 && extent.z >= 0 && Len(extent) > .015f && Len(extent) < 3.f;
}

JPH::BodyID CreateBody(const MmlDroppedItem &item, const LooseItem &loose) {
    const V3 lo = Vec(item.bounds_min), hi = Vec(item.bounds_max);
    const V3 half = (hi - lo) * .5f;
    const V3 center = (hi + lo) * .5f;
    const JPH::Vec3 halfExtent(std::max(.009f, half.x), std::max(.009f, half.y), std::max(.009f, half.z));
    const float radius = std::min(.012f, halfExtent.ReduceMin() * .55f);
    const JPH::RefConst<JPH::Shape> shape = new JPH::RotatedTranslatedShape(
        Jolt(center), JPH::Quat::sIdentity(), new JPH::BoxShape(halfExtent, radius));
    const JPH::Quat rotation = Rotation(item);
    JPH::BodyCreationSettings settings(shape, Jolt(jolt_world::ToJolt(Vec(item.position))), rotation,
                                       JPH::EMotionType::Dynamic, jolt_world::kLooseItem);
    settings.mOverrideMassProperties = JPH::EOverrideMassProperties::CalculateInertia;
    settings.mMassPropertiesOverride.mMass = std::clamp(.65f + Len(half) * 4.f, .7f, 4.f);
    settings.mAngularVelocity = Jolt(Vec(loose.spin));
    settings.mLinearVelocity = Jolt(Vec(loose.velocity)) + settings.mAngularVelocity.Cross(rotation * shape->GetCenterOfMass());
    settings.mMotionQuality = JPH::EMotionQuality::LinearCast;
    settings.mFriction = .72f;
    settings.mRestitution = .08f;
    settings.mAngularDamping = .28f;
    return jolt_world::Bodies().CreateAndAddBody(settings, JPH::EActivation::Activate);
}

void Release(const LooseItem &item) {
    if (!item.body.IsInvalid() && jolt_world::Running()) {
        auto &bodies = jolt_world::Bodies();
        bodies.RemoveBody(item.body);
        bodies.DestroyBody(item.body);
    }
    mod::H->dropped_item_control(mod::M, item.id, 0);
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
    std::erase_if(g_lastRelease, [](const auto &entry) { return !g_subtrees.contains(entry.first); });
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
        const bool valid = mod::H->dropped_item_state(mod::M, loose.id, &item);
        if (valid && Len(Vec(item.position) - player) <= kRange + 10.f) {
            if (item.phase == MML_DROP_FLYING) return false;
            if (loose.body.IsInvalid()) loose.body = CreateBody(item, loose);
            if (!loose.body.IsInvalid()) {
                FollowHand(loose, item, dt);
                if (loose.releaseSequence != 0) g_lastRelease[loose.id] = loose.releaseSequence;
                return false;
            }
        }
        Release(loose);
        return true;
    });
    for (const auto &item : g_drops) {
        if (g_bodies.size() >= kMaxBodies) break;
        const auto seen = g_lastRelease.find(item.id);
        const bool released = item.release_sequence != 0 &&
            (seen == g_lastRelease.end() || item.release_sequence != seen->second);
        if ((item.phase != MML_DROP_FLYING && !item.held && !released) ||
            item.controlled || !ValidBounds(item)) continue;
        const V3 pos = Vec(item.position);
        if (Len(pos - player) > kRange) continue;
        constexpr V3 margin{1.f, 1.8f, 1.f};
        if (!jolt_world::StaticReady(pos - margin, pos + margin)) continue;
        if (mod::H->dropped_item_control(mod::M, item.id, 1))
            g_bodies.push_back({item.id, item.linear, item.angular});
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
        const V3 pos = jolt_world::ToWorld({point.GetX(), point.GetY(), point.GetZ()});
        const MmlVec3 position{pos.x, pos.y, pos.z};
        const float q[] = {rotation.GetW(), -rotation.GetX(), -rotation.GetY(), -rotation.GetZ()};
        if (mod::H->dropped_item_pose(mod::M, item.id, &position, q)) return false;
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
    g_lastRelease.clear();
}

void Contact(uint32_t body) {
    const auto it = std::ranges::find_if(g_bodies, [body](const LooseItem &item) {
        return item.body.GetIndexAndSequenceNumber() == body;
    });
    if (it != g_bodies.end()) ++it->ragdollContacts;
}

std::string State() {
    std::string out = "[";
    for (const LooseItem &item : g_bodies) {
        out += Fmt("%s{\"id\":%u,\"held\":%s,\"body\":%s,\"ragdoll_contacts\":%u}", out.size() == 1 ? "" : ",",
                   item.id, item.held ? "true" : "false", item.body.IsInvalid() ? "false" : "true", item.ragdollContacts);
    }
    return out + "]";
}

} // namespace dropped_items
