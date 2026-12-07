#pragma once

#include <Jolt/Jolt.h>
#include <Jolt/Physics/PhysicsStepListener.h>
#include <Jolt/Physics/PhysicsSystem.h>
#include <Jolt/Physics/Collision/CollisionCollectorImpl.h>
#include <Jolt/Physics/Collision/ContactListener.h>

#include "fmt.h"
#include "jolt_world.h"
#include "mod.h"

#include <algorithm>
#include <array>
#include <bit>
#include <cmath>
#include <unordered_map>
#include <vector>

namespace rigid_diagnostics {

inline unsigned drawPasses{}, drawBodies{}, drawEdges{};

inline bool Finite(float value) {
    return (std::bit_cast<uint32_t>(value) & 0x7f800000u) != 0x7f800000u;
}

inline bool Finite(JPH::Vec3Arg v) {
    return Finite(v.GetX()) && Finite(v.GetY()) && Finite(v.GetZ());
}

inline bool Finite(JPH::QuatArg q) {
    return Finite(q.GetX()) && Finite(q.GetY()) && Finite(q.GetZ()) && Finite(q.GetW());
}

inline V3 Point(JPH::Vec3Arg v) { return {v.GetX(), v.GetY(), v.GetZ()}; }

inline bool SolidLayer(JPH::ObjectLayer layer) {
    return layer == jolt_world::kLooseItem || layer == jolt_world::kCarBody ||
           layer == jolt_world::kKinematic || layer == jolt_world::kCabin;
}

struct Pose {
    JPH::Vec3 pos, linear, angular, low, high;
    JPH::Quat rotation;
    bool active;
    unsigned Invalid() const {
        return (!Finite(pos) ? 1u : 0u) | (!Finite(linear) ? 2u : 0u) |
               (!Finite(angular) ? 4u : 0u) | (!Finite(rotation) ? 8u : 0u) |
               (!Finite(low) || !Finite(high) ? 16u : 0u);
    }
};

inline Pose ReadPose(const JPH::Body &body) {
    const auto &bounds = body.GetWorldSpaceBounds();
    return {body.GetCenterOfMassPosition(), body.GetLinearVelocity(), body.GetAngularVelocity(),
            bounds.mMin, bounds.mMax, body.GetRotation(), body.IsActive()};
}

inline std::string DescribePose(const Pose &p) {
    return Fmt("com=(%.5g,%.5g,%.5g) rot=(%.5g,%.5g,%.5g,%.5g) "
               "v=(%.5g,%.5g,%.5g) w=(%.5g,%.5g,%.5g) "
               "bounds=(%.5g,%.5g,%.5g)-(%.5g,%.5g,%.5g) active=%u",
               p.pos.GetX(), p.pos.GetY(), p.pos.GetZ(),
               p.rotation.GetX(), p.rotation.GetY(), p.rotation.GetZ(), p.rotation.GetW(),
               p.linear.GetX(), p.linear.GetY(), p.linear.GetZ(),
               p.angular.GetX(), p.angular.GetY(), p.angular.GetZ(),
               p.low.GetX(), p.low.GetY(), p.low.GetZ(), p.high.GetX(), p.high.GetY(), p.high.GetZ(),
               unsigned(p.active));
}

class Trace final : public JPH::PhysicsStepListener {
public:
    void Begin(JPH::PhysicsSystem &system, float dt) {
        ++tick_;
        dt_ = dt;
        substep_ = 0;
        system.GetBodies(ids_);
        std::erase_if(records_, [&](const auto &record) {
            return system.GetBodyLockInterfaceNoLock().TryGetBody(JPH::BodyID(record.first)) == nullptr;
        });
        Scan(system, "before external forces");
    }

    void BeforeUpdate(JPH::PhysicsSystem &system, int substeps) {
        totalSubsteps_ = substeps;
        Scan(system, "before Jolt update");
    }

    void OnStep(const JPH::PhysicsStepListenerContext &context) override {
        ++substep_;
        Scan(*context.mPhysicsSystem, "start Jolt substep");
    }

    void Scan(JPH::PhysicsSystem &system, const char *phase) {
        const auto &bodies = system.GetBodyLockInterfaceNoLock();
        for (auto id : ids_) {
            const auto *body = bodies.TryGetBody(id);
            if (!body || !SolidLayer(body->GetObjectLayer())) continue;
            const auto pose = ReadPose(*body);
            auto &record = records_[id.GetIndexAndSequenceNumber()];
            Sample sample{pose, tick_, substep_, phase};
            const unsigned invalid = pose.Invalid();
            if (invalid && !record.bad.phase) {
                record.bad = sample;
                record.mask = invalid;
            } else if (!invalid && !record.bad.phase) {
                record.good = sample;
            }
        }
    }

    // The world's contact mutex serializes these callbacks. The step listener
    // runs before collision jobs, and the game thread reports after they finish.
    void Contact(const JPH::Body &a, const JPH::Body &b, const JPH::ContactManifold &m) {
        if (SolidLayer(a.GetObjectLayer())) Record(a, b, m, true);
        if (SolidLayer(b.GetObjectLayer())) Record(b, a, m, false);
    }

    void SweptManifold(unsigned points) {
        if (points == 1) ++singlePointSweeps_;
        if (points > 4) ++reducedSweeps_;
    }

    template<class Describe> void Report(V3 origin, unsigned error, Describe &&describe) {
        for (auto &[id, r] : records_) {
            if (!r.bad.phase || r.logged) continue;
            r.logged = true;
            lastBody_ = id;
            lastSubstep_ = r.bad.substep;
            lastMask_ = r.mask;
            if (reports_++ >= 32) continue;
            const auto label = describe(JPH::BodyID(id));
            mod::Log("rigid non-finite: body=%08X %s tick=%llu substep=%u/%d phase=%s dt=%.6f error=%u invalid_mask=%02X origin=(%.3f,%.3f,%.3f)",
                     id, label.c_str(), static_cast<unsigned long long>(r.bad.tick), r.bad.substep,
                     totalSubsteps_, r.bad.phase, dt_, error, r.mask, origin.x, origin.y, origin.z);
            if (r.good.phase) {
                mod::Log("rigid non-finite last finite: body=%08X tick=%llu substep=%u phase=%s %s",
                         id, static_cast<unsigned long long>(r.good.tick), r.good.substep,
                         r.good.phase, DescribePose(r.good.pose).c_str());
            }
            mod::Log("rigid non-finite first bad: body=%08X %s", id, DescribePose(r.bad.pose).c_str());
            for (size_t i = 0; i < std::min(r.count, r.contacts.size()); ++i) {
                const auto &c = r.contacts[(r.count - 1 - i) % r.contacts.size()];
                const auto other = describe(JPH::BodyID(c.other));
                mod::Log("rigid non-finite contact: body=%08X tick=%llu substep=%u other=%08X layer=%u %s "
                         "subshapes=%08X/%08X depth=%.6g normal=(%.6g,%.6g,%.6g) point=(%.6g,%.6g,%.6g) "
                         "relative_v=(%.6g,%.6g,%.6g)",
                         id, static_cast<unsigned long long>(c.tick), c.substep, c.other, c.layer, other.c_str(),
                         c.shape, c.otherShape, c.depth, c.normal.GetX(), c.normal.GetY(), c.normal.GetZ(),
                         c.point.GetX() + origin.x, c.point.GetY() + origin.y, c.point.GetZ() + origin.z,
                         c.velocity.GetX(), c.velocity.GetY(), c.velocity.GetZ());
            }
        }
    }

    std::string Status() const {
        return Fmt("{\"enabled\":true,\"updates\":%llu,\"tracked\":%u,\"incidents\":%u,"
                   "\"last_body\":\"%08X\",\"last_substep\":%u,\"last_invalid_mask\":%u,"
                   "\"single_point_sweeps\":%u,\"reduced_sweeps\":%u,"
                   "\"draw_passes\":%u,\"draw_bodies\":%u,\"draw_edges\":%u}",
                   static_cast<unsigned long long>(tick_), static_cast<unsigned>(records_.size()),
                   reports_, lastBody_, lastSubstep_, lastMask_, singlePointSweeps_, reducedSweeps_,
                   drawPasses, drawBodies, drawEdges);
    }

private:
    struct Sample {
        Pose pose;
        uint64_t tick{};
        unsigned substep{};
        const char *phase{};
    };
    struct Impact {
        uint64_t tick;
        unsigned substep, other, layer, shape, otherShape;
        float depth;
        JPH::Vec3 normal, point, velocity;
    };
    struct RecordData {
        Sample good{}, bad{};
        std::array<Impact, 4> contacts;
        size_t count{};
        unsigned mask{};
        bool logged{};
    };

    void Record(const JPH::Body &body, const JPH::Body &other, const JPH::ContactManifold &m, bool first) {
        auto it = records_.find(body.GetID().GetIndexAndSequenceNumber());
        if (it == records_.end() || it->second.bad.phase || m.mRelativeContactPointsOn1.empty()) return;
        auto &r = it->second;
        const JPH::Vec3 point = first ? m.GetWorldSpaceContactPointOn1(0) : m.GetWorldSpaceContactPointOn2(0);
        r.contacts[r.count++ % r.contacts.size()] = {
            tick_, substep_, other.GetID().GetIndexAndSequenceNumber(), other.GetObjectLayer(),
            (first ? m.mSubShapeID1 : m.mSubShapeID2).GetValue(),
            (first ? m.mSubShapeID2 : m.mSubShapeID1).GetValue(), m.mPenetrationDepth,
            first ? -m.mWorldSpaceNormal : m.mWorldSpaceNormal, point,
            body.GetPointVelocity(point) - other.GetPointVelocity(point)};
    }

    JPH::BodyIDVector ids_;
    std::unordered_map<uint32_t, RecordData> records_;
    uint64_t tick_{};
    unsigned substep_{}, reports_{};
    unsigned lastBody_{}, lastSubstep_{}, lastMask_{};
    unsigned singlePointSweeps_{}, reducedSweeps_{};
    float dt_{};
    int totalSubsteps_{};
};

inline bool DrawLeaf(const JPH::TransformedShape &leaf, const JPH::AABox &bounds, V3 origin, MmlDrawShape &line) {
    constexpr int kTriangleBatch = 64;
    constexpr unsigned kEdgeBudget = 3000;
    JPH::Shape::GetTrianglesContext context;
    leaf.GetTrianglesStart(context, bounds, JPH::Vec3::sZero());
    JPH::Float3 vertices[kTriangleBatch * 3];
    while (const int count = leaf.GetTrianglesNext(context, kTriangleBatch, vertices)) {
        for (int i = 0; i < count; ++i) {
            if (drawEdges + 3 > kEdgeBudget) return false;
            for (int edge = 0; edge < 3; ++edge) {
                const auto &a = vertices[3 * i + edge];
                const auto &b = vertices[3 * i + (edge + 1) % 3];
                line.a[0] = a.x + origin.x; line.a[1] = a.y + origin.y; line.a[2] = a.z + origin.z;
                line.b[0] = b.x + origin.x; line.b[1] = b.y + origin.y; line.b[2] = b.z + origin.z;
                if (!mod::H->draw_world(mod::M, &line)) return false;
                ++drawEdges;
            }
        }
    }
    return true;
}

inline void DrawColliders(const JPH::PhysicsSystem &system, V3 origin) {
    ++drawPasses;
    drawBodies = drawEdges = 0;
    if (!MML_HAS(mod::H, draw_world)) return;
    void *player = mod::PlayerActor();
    if (!player) return;
    const V3 around = mod::WorldPosition(player);
    JPH::BodyIDVector ids;
    system.GetBodies(ids);
    const auto &bodies = system.GetBodyLockInterfaceNoLock();
    struct Nearby { const JPH::Body *body; float distance; };
    std::vector<Nearby> nearby;
    for (auto id : ids) {
        const auto *body = bodies.TryGetBody(id);
        if (!body) continue;
        if (!SolidLayer(body->GetObjectLayer())) continue;
        const auto pos = body->GetCenterOfMassPosition();
        if (!Finite(pos) || !Finite(body->GetRotation())) continue;
        const auto delta = Point(pos) + origin - around;
        const float distance = Dot(delta, delta);
        if (distance <= 30.f * 30.f) nearby.push_back({body, distance});
    }
    std::ranges::sort(nearby, [](const Nearby &a, const Nearby &b) {
        const bool aLoose = a.body->GetObjectLayer() == jolt_world::kLooseItem;
        const bool bLoose = b.body->GetObjectLayer() == jolt_world::kLooseItem;
        return aLoose != bLoose ? aLoose : a.distance < b.distance;
    });
    drawBodies = static_cast<unsigned>(nearby.size());

    MmlDrawShape line{};
    line.size = sizeof line;
    line.kind = MML_DRAW_LINE;
    line.flags = MML_DRAW_ON_TOP;
    JPH::AllHitCollisionCollector<JPH::TransformedShapeCollector> leaves;
    for (const auto &entry : nearby) {
        const auto &body = *entry.body;
        const auto &bounds = body.GetWorldSpaceBounds();
        if (!Finite(bounds.mMin) || !Finite(bounds.mMax)) continue;
        leaves.Reset();
        body.GetTransformedShape().CollectTransformedShapes(bounds, leaves);
        line.color = body.GetObjectLayer() != jolt_world::kLooseItem ? 0xD0FFB040u :
                     body.IsActive() ? 0xFF50FF70u : 0xFF50C0FFu;
        for (const auto &leaf : leaves.mHits)
            if (!DrawLeaf(leaf, bounds, origin, line)) return;
    }
}

} // namespace rigid_diagnostics
