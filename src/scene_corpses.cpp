#include "scene_corpses.h"
#include "mod.h"

#include <windows.h>
#include <algorithm>
#include <array>
#include <cmath>
#include <unordered_map>

namespace scene_corpses {
namespace {
using namespace mod;

// A generic scene2 actor can carry an authored human rig without a C_human.
constexpr int kPlacedModelActor = 1;
constexpr unsigned kModelFrame = 9;
constexpr size_t kFrameCount = std::size(Ragdoll::PoseSnap{}.frames);
using LocalPose = std::array<MmlFrameLocalPose, kFrameCount>;

enum class State { Candidate, Owned, Yielded };
struct Binding {
    void *model{};
    uint32_t classToken{};
    State state = State::Candidate;
    uint64_t seen = 0;
    Ragdoll::PoseSnap pose{};
    std::array<void *, kFrameCount> parents{};
    LocalPose authored{}, lastWritten{};
    bool written = false;
};
std::unordered_map<void *, Binding> bindings;
std::vector<void *> nearby;
ULONGLONG nextScan = 0;
uint64_t scan = 0;

bool Visible(void *frame) {
    for (unsigned depth = 0; frame && depth < 64; ++depth) {
        if (H->frame_is_on(M, frame) != 1) return false;
        frame = H->frame_parent(M, frame);
    }
    return !frame;
}

bool SameActor(const MmlActorState &actor, const Binding &binding) {
    return actor.kind == kPlacedModelActor && actor.frame == binding.model &&
           actor.class_token == binding.classToken;
}

bool ReadLocals(const Binding &binding, LocalPose &locals) {
    for (size_t i = 0; i < locals.size(); ++i) {
        void *frame = binding.pose.frames[i];
        if (H->frame_parent(M, frame) != binding.parents[i]) return false;
        locals[i].size = sizeof(MmlFrameLocalPose);
        if (!H->frame_local_pose(M, frame, &locals[i])) return false;
    }
    return true;
}

bool SameLocals(const LocalPose &a, const LocalPose &b) {
    for (size_t i = 0; i < a.size(); ++i) {
        const auto &x = a[i], &y = b[i];
        if (Len(FromApi(x.pos) - FromApi(y.pos)) > .001f ||
            Len(FromApi(x.scale) - FromApi(y.scale)) > .001f) return false;
        float alignment = 0;
        for (int j = 0; j < 4; ++j) alignment += x.rotation[j] * y.rotation[j];
        if (std::abs(alignment) < .99999f) return false;
    }
    return true;
}

bool PoseOwned(const Binding &binding) {
    LocalPose live;
    return ReadLocals(binding, live) && SameLocals(live, binding.written ? binding.lastWritten : binding.authored);
}

bool Stable(const Ragdoll::PoseSnap &a, const Ragdoll::PoseSnap &b) {
    if (!a.SameBinding(b)) return false;
    for (size_t i = 0; i < kFrameCount; ++i) {
        if (Len(a.org[i] - b.org[i]) > .004f ||
            Dot(a.rot[i].r[1], b.rot[i].r[1]) < .9999f ||
            Dot(a.rot[i].r[2], b.rot[i].r[2]) < .9999f) return false;
    }
    return true;
}

bool Supported(void *actor, const V3 &joint) {
    const auto from = joint + V3{0, .14f, 0}, to = joint - V3{0, .45f, 0};
    MmlHit hit{};
    return H->world_ray(M, &from.x, &to.x, MML_WORLD_STATIC, actor, &hit) && hit.normal[1] > .45f;
}
} // namespace

void Scan(const V3 &position, float radius, Adopt adopt) {
    const auto now = GetTickCount64();
    if (now < nextScan) return;
    nextScan = now + 250;
    ++scan;
    // Maintain the script's ownership until the same model goes hidden or is replaced.
    std::erase_if(bindings, [](const auto &item) {
        const auto &binding = item.second;
        return binding.state == State::Yielded &&
               (!SameActor(ActorInfo(item.first), binding) || !Visible(binding.model));
    });

    nearby.resize(std::max<size_t>(64, nearby.size()));
    int count = H->world_near(M, &position.x, radius, kPlacedModelActor,
                              nearby.data(), static_cast<int>(nearby.size()));
    if (count > static_cast<int>(nearby.size())) {
        nearby.resize(count);
        count = H->world_near(M, &position.x, radius, kPlacedModelActor, nearby.data(), count);
    }
    for (int i = 0; i < std::min(count, static_cast<int>(nearby.size())); ++i) {
        void *actor = nearby[i];
        const auto native = ActorInfo(actor);
        if (native.kind != kPlacedModelActor || !native.frame || FrameInfo(native.frame).type != kModelFrame ||
            !Visible(native.frame)) continue;
        auto found = bindings.find(actor);
        if (found != bindings.end() && found->second.state != State::Candidate) continue;
        Ragdoll::PoseSnap pose{};
        std::string error;
        if (!Ragdoll::Snapshot(native.frame, nullptr, &pose, &error, true)) continue;
        const V3 pelvis = pose.pts[Ragdoll::PELVIS], chest = pose.pts[Ragdoll::BACK3];
        const V3 spine = pose.pts[Ragdoll::NECK] - pelvis;
        if (Len(spine) < .25f || std::abs(Norm(spine).y) > .60f) continue;
        auto &binding = bindings[actor];
        const bool stationary = binding.seen + 1 == scan && SameActor(native, binding) &&
                                Stable(binding.pose, pose);
        binding.seen = scan;
        binding.model = native.frame;
        binding.classToken = native.class_token;
        binding.pose = pose;
        if (!stationary || !Supported(actor, pelvis) || !Supported(actor, chest)) continue;
        for (size_t j = 0; j < kFrameCount; ++j)
            binding.parents[j] = H->frame_parent(M, pose.frames[j]);
        if (!ReadLocals(binding, binding.authored) || !adopt(actor, native, pose)) continue;
        binding.state = State::Owned;
    }
    std::erase_if(bindings, [](const auto &item) {
        return item.second.state == State::Candidate && item.second.seen != scan;
    });
}

bool Owns(const Ragdoll &body) {
    const auto binding = bindings.find(body.actor);
    return binding != bindings.end() && binding->second.state == State::Owned &&
           SameActor(ActorInfo(body.actor), binding->second) && Visible(binding->second.model) &&
           PoseOwned(binding->second);
}

bool Apply(Ragdoll &body) {
    auto entry = bindings.find(body.actor);
    if (entry == bindings.end()) return false;
    auto &binding = entry->second;
    if (!body.ApplyScenePose() || !ReadLocals(binding, binding.lastWritten)) return false;
    binding.written = true;
    return true;
}

void Release(const Ragdoll &body, bool restore) {
    auto entry = bindings.find(body.actor);
    if (entry == bindings.end()) return;
    auto &binding = entry->second;
    if (restore && SameActor(ActorInfo(body.actor), binding)) {
        const bool owned = PoseOwned(binding);
        if (!owned && Visible(binding.model)) {
            binding.state = State::Yielded;
            return;
        }
        // A hide changes visibility without changing the pose. Restore the authored
        // transforms only while our last write is still the scene's current pose.
        if (owned && binding.written) {
            MmlFramePoseWrite writes[kFrameCount];
            for (size_t i = 0; i < kFrameCount; ++i)
                writes[i] = {binding.pose.frames[i], &binding.authored[i].pos, binding.authored[i].rotation};
            H->frame_pose_batch(M, binding.model, writes, static_cast<int>(kFrameCount));
        }
    }
    bindings.erase(entry);
}

void Forget(void *actor) { bindings.erase(actor); }

void Reset() {
    bindings.clear();
    nextScan = 0;
    scan = 0;
}
} // namespace scene_corpses
