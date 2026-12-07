#pragma once
#include "mathx.h"
#include "mml/mml.h"
#include <Jolt/Jolt.h>
#include <Jolt/Physics/Body/BodyID.h>
#include <Jolt/Physics/Collision/Shape/Shape.h>
#include <array>
#include <memory>
#include <span>
#include <string>
#include <vector>

namespace model_physics {
enum class Kind { Rigid, Skeletal };
enum class RigidContact { Solid, Shell };

struct Surface {
    std::vector<V3> vertices;
    std::vector<uint32_t> indices;
};
struct CasingCylinder {
    V3 centre{}, axis{};
    float radius = 0.f, halfLength = 0.f;
};
struct Model {
    JPH::RefConst<JPH::Shape> collider;
    JPH::RefConst<JPH::Shape> triangles;
    std::vector<V3> vertices;
    unsigned faces = 0;
    CasingCylinder casing;
    Kind kind = Kind::Rigid;
};
using ModelPtr = std::shared_ptr<const Model>;

// Collision geometry and exact projectile surface in the body frame.
ModelPtr Cook(const Surface &surface, Kind kind, float thickness = .004f,
              RigidContact rigidContact = RigidContact::Solid);
JPH::RefConst<JPH::Shape> CookMesh(std::span<const V3> triangles, bool twoSided);
JPH::RefConst<JPH::Shape> SkeletalContact(std::span<const V3> vertices, float radius, float padding = 0.f);
JPH::RefConst<JPH::Shape> AnatomicalContact(const JPH::Shape &surface, const JPH::Shape &anatomy);
ModelPtr Scale(ModelPtr model, float scale);
float NativeFloorLift(const Model &model, JPH::QuatArg rotation, V3 position, float maxDepth);
ModelPtr RigidFrame(void *frame, bool casing = false);
// The attachment has its own collider. An optional hit label allows the
// projectile to reach it through the articulation while it is visibly mounted.
constexpr int SeparateSurface = -2;
struct BonePart { const char *name; int part; bool prefix = false; int hitPart = -1; };
struct PartRest { V3 origin; M3 basis; };
struct SkinSurface {
    struct Bone { std::string name; M3 bind; V3 offset; bool needsVisibleFrame = false; };
    struct Vertex {
        V3 position;
        std::array<uint32_t, MML_SKIN_INFLUENCES> joints{};
        std::array<float, MML_SKIN_INFLUENCES> weights{};
        unsigned count = 0;
    };
    struct Triangle { uint32_t a, b, c; int part; };
    std::string name;
    std::vector<Bone> bones;
    std::vector<Vertex> vertices;
    std::vector<Triangle> triangles;
};
struct SkinPose {
    bool present = false;
    PartRest base{};
    std::vector<PartRest> palette;
    std::vector<bool> hidden;
};
std::vector<ModelPtr> SkeletalFrame(void *frame, std::span<const BonePart> binding,
                                   std::span<const PartRest> parts, std::vector<SkinSurface> *skin = nullptr);
bool CaptureSkin(void *frame, std::span<const SkinSurface> skin, std::vector<SkinPose> &pose);
int TraceSkin(std::span<const SkinSurface> skin, std::span<const SkinPose> pose, V3 start, V3 delta, V3 *point);

enum Reaction : uint32_t { Projectiles = 1u, Blasts = 2u, SolidLivingContact = 4u };
struct Response {
    float impulsePerDamage = .018f;
    float maxImpulse = 2.2f;
    // Optional compliance for soft accessories resting on a surface.
    float supportReboundPerDamage = 0.f;
    float maxSupportRebound = 0.f;
    float supportSlidePerDamage = 0.f;
    float maxSupportSlide = 0.f;
    const char *diagnostic = nullptr;
    uint32_t reactions = Projectiles | Blasts;
    float contactGraceSeconds = 0.f;
};
enum class LivingContact { Bounded, Solid, Ignore };
struct RigidBody {
    V3 position;
    JPH::Quat rotation;
    V3 velocity{}, spin{};
    float mass = 1.f;
    float friction = .65f, restitution = .08f;
    float linearDamping = .05f, angularDamping = .05f;
    unsigned short layer = 0;
    Response response;
    void *impactFrame = nullptr;
};
struct Hit {
    JPH::BodyID body;
    float distance = 0;
};

void Register(JPH::BodyID body, ModelPtr model, const Response &response = {});
void Remove(JPH::BodyID body);
JPH::BodyID CreateRigid(ModelPtr model, const RigidBody &body);
void DestroyRigid(JPH::BodyID body);
bool Trace(V3 start, V3 direction, float distance, Hit *hit);
bool TracePart(JPH::BodyID body, V3 start, V3 delta, float *fraction);
bool HasSurface(JPH::BodyID body);
bool Shot(JPH::BodyID body, V3 direction, V3 point, float damage);
unsigned Shots(JPH::BodyID body);
unsigned ImpactSounds(JPH::BodyID body);
unsigned Blast(V3 centre, float reach, float speed, float lift);
LivingContact ContactWithLiving(JPH::BodyID body);
bool InstallProps();
void SetWalkFilter(bool (*filter)(void *));
void ResetProps(bool reinstall);
void PrepareProps();
void PropImpact(JPH::BodyID body, float speed, V3 point, V3 normal);
void CasingContact(JPH::BodyID body, JPH::BodyID other, bool staticSupport, V3 normal);
void TraceCasingVehicle(JPH::BodyID body, const void *vehicle, unsigned wheel, float depth, V3 normal);
void ResistCasingRoll(float dt);
void SyncProps();
bool OwnsPropVisual(const void *visual);
std::string State();
std::string DescribeRigid(JPH::BodyID id);
} // namespace model_physics
