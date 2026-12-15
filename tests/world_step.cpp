// Production scenery and Jolt step, with two instances of one mesh supplied by the SDK.
#include "mod.h"
#include "scenery.h"
#include "headwear.h"
#include "dropped_items.h"
#include "jolt_ragdoll.h"
#include "jolt_world.h"
#include "joint_resistance.h"
#include "model_physics.h"
#include <Jolt/Physics/Body/BodyCreationSettings.h>
#include <Jolt/Physics/Collision/CastResult.h>
#include <Jolt/Physics/Collision/CollidePointResult.h>
#include <Jolt/Physics/Collision/CollisionCollectorImpl.h>
#include <Jolt/Physics/Collision/RayCast.h>
#include <Jolt/Physics/Collision/Shape/BoxShape.h>
#include <Jolt/Physics/Collision/Shape/CapsuleShape.h>
#include <Jolt/Physics/Collision/Shape/CylinderShape.h>
#include <Jolt/Physics/Collision/Shape/SphereShape.h>
#include <Jolt/Physics/Collision/Shape/StaticCompoundShape.h>
#include <Jolt/Jolt.h>
#include <Jolt/Physics/PhysicsSystem.h>
#include <algorithm>
#include <cmath>
#include <cstdio>

namespace mod {
const MmlHost *H;
MmlMod *M;
void Log(const char *, ...) {}
}

// The standalone world fixture has no character models or headwear.
namespace headwear {
bool OwnsBody(uint32_t) { return false; }
bool OwnsVisual(void *) { return false; }
bool ReleasingFrom(uint32_t,uint32_t) { return false; }
void BodyContact(uint32_t) {}
void FlightContact(uint32_t,const JPH::BodyID &,unsigned,V3,V3,float) {}
}
namespace dropped_items {
bool OwnsVisual(void *) { return false; }
void Contact(uint32_t) {}
void TraceContact(uint32_t, const ContactSample &) {}
}
namespace jolt_ragdoll {
bool OwnsBody(uint32_t) { return false; }
}

static bool ModelSurfaceTest(model_physics::RigidContact contactType) {
    using namespace JPH;
    using namespace model_physics;
    const Surface rails{{{-1,0,-.5f},{-.4f,0,-.5f},{-.4f,0,.5f},{-1,0,.5f},
                         {.4f,0,-.5f},{1,0,-.5f},{1,0,.5f},{.4f,0,.5f}},
                        {0,2,1,0,3,2,4,6,5,4,7,6}};
    const auto model = Cook(rails, .004f, contactType);
    if (!model || model->collider->GetSubType() != EShapeSubType::StaticCompound) return false;
    if (static_cast<const StaticCompoundShape *>(model->collider.GetPtr())->GetNumSubShapes() != 2) return false;
    const auto body = CreateRigid(model, {.position={14,10,14}, .rotation=Quat::sIdentity(),
                                          .layer=jolt_world::kDynamic});
    if (body.IsInvalid()) return false;
    Hit hit;
    const bool clear = !model_physics::Trace({14,11,14}, {0,-1,0}, 2, &hit);
    const bool strike = model_physics::Trace({13.3f,11,14}, {0,-1,0}, 2, &hit) && hit.body == body &&
                        std::abs(hit.distance-1.f)<.001f && Shot(body,{0,-1,0},{13.3f,10,14},25.f);
    auto &physics = jolt_world::Bodies();
    const bool reacted = Shots(body) == 1 && physics.GetLinearVelocity(body).GetY() < -.1f &&
                         std::abs(physics.GetAngularVelocity(body).GetZ()) > .1f;
    physics.SetMotionType(body, EMotionType::Static, EActivation::DontActivate);
    auto sphere = [&](float x) {
        BodyCreationSettings projectile(new SphereShape(.1f), RVec3(x,11,14), Quat::sIdentity(),
                                       EMotionType::Dynamic, jolt_world::kDynamic);
        return physics.CreateAndAddBody(projectile,EActivation::Activate);
    };
    const auto gap = sphere(14.f), supported = sphere(13.3f);
    for (int i=0;i<80;++i) jolt_world::Step(1.f/120.f,{},nullptr);
    const bool contact = physics.GetPosition(gap).GetY() < 9.5f &&
                         std::abs(physics.GetPosition(supported).GetY()-10.1f) < .03f;
    for (auto id : {gap,supported}) {
        physics.RemoveBody(id);
        physics.DestroyBody(id);
    }
    DestroyRigid(body);
    return clear && strike && reacted && contact;
}

static bool ClosedConcaveContactTest() {
    using namespace JPH;
    using namespace model_physics;
    Surface bin;
    // The top recess is open to the air, with a bottom and solid walls.
    for (const auto [radius, height] : std::array<std::pair<float, float>, 4>{{{1.f,0.f},{1.f,1.f},{.6f,1.f},{.6f,.35f}}}) {
        bin.vertices.insert(bin.vertices.end(), {{-radius,height,-radius},{radius,height,-radius},
                                                 {radius,height,radius},{-radius,height,radius}});
    }
    for (uint32_t ring = 0; ring < 3; ++ring) for (uint32_t i = 0; i < 4; ++i) {
        const uint32_t a = ring * 4 + i, b = ring * 4 + (i + 1) % 4;
        bin.indices.insert(bin.indices.end(), {a,a+4,b+4,a,b+4,b});
    }
    bin.indices.insert(bin.indices.end(), {0,1,2,0,2,3,12,14,13,12,15,14});
    const auto model = Cook(bin);
    if (!model) {
        std::puts("FAIL: watertight concave bin did not cook");
        return false;
    }
    const auto &shape = *model->collider;
    const auto contains = [&](Vec3Arg p) {
        AnyHitCollisionCollector<CollidePointCollector> hit;
        shape.CollidePoint(p - shape.GetCenterOfMass(), SubShapeIDCreator{}, hit);
        return hit.HadHit();
    };
    const float volume = shape.GetVolume();
    const bool floor = contains(Vec3(0,.15f,0)), wall = contains(Vec3(.8f,.8f,0));
    const bool recess = contains(Vec3(0,.8f,0)), outside = contains(Vec3(1.05f,.8f,0));
    std::printf("Closed concave bin: volume %.5f, floor %d, wall %d, recess %d, outside %d\n",
                volume, floor, wall, recess, outside);
    if (std::abs(volume - 3.064f) >= .001f || !floor || !wall || recess || outside) return false;

    // The small cells fall below Jolt's fixed minimum triangle area in metres.
    // Offsetting the mesh also checks that the cooked cell origins are restored.
    constexpr float scale = .0008f;
    const V3 offset{.0625f, -.125f, .25f};
    for (auto &p : bin.vertices) p = offset + p * scale;
    const auto tiny = Cook(bin);
    if (!tiny) { std::puts("FAIL: small concave component did not cook"); return false; }
    const auto &small = *tiny->collider;
    const auto centre = small.GetCenterOfMass();
    const float relativeVolume = small.GetVolume() / (scale * scale * scale);
    std::printf("Small bin: normalized volume %.6f\n", relativeVolume);
    return std::abs(relativeVolume - volume) < .003f &&
           std::abs(centre.GetX() - offset.x) < 1e-6f && std::abs(centre.GetZ() - offset.z) < 1e-6f &&
           std::abs(centre.GetY() - offset.y - shape.GetCenterOfMass().GetY() * scale) < 1e-6f;
}

static bool TwoSidedPanelTest() {
    // Different diagonals on each side yield a closed edge graph with zero volume.
    const model_physics::Surface panel{{{0,0,0},{.4f,0,0},{.4f,0,.2f},{0,0,.2f}},
                                      {0,1,2,0,2,3, 0,3,1,1,3,2}};
    const auto model = model_physics::Cook(panel);
    const float volume = model ? model->collider->GetVolume() : 0;
    std::printf("Two-sided sheet: volume %.7f\n", volume);
    return std::abs(volume - .4f * .2f * .004f) < 1e-6f;
}

static bool OpenRoofContactTest() {
    using namespace JPH;
    using namespace model_physics;
    Surface roof{{{-1,0,-1},{1,0,-1},{1,0,1},{-1,0,1},
                  {-1,.4f,-1},{1,.4f,-1},{1,.4f,1},{-1,.4f,1}},
                 {0,4,5,0,5,1,1,5,6,1,6,2,2,6,7,2,7,3,3,7,4,3,4,0,4,7,6,4,6,5}};
    const auto open = Cook(roof);
    roof.indices.insert(roof.indices.end(), {0,1,2,0,2,3});
    const auto closed = Cook(roof);
    if (!open || !closed) return false;
    auto distanceFromBelow = [](const Shape &shape) {
        RayCastResult hit;
        const RayCast ray{Vec3(0,-.25f,0) - shape.GetCenterOfMass(), Vec3::sAxisY()};
        if (!shape.CastRay(ray, SubShapeIDCreator{}, hit)) return -1.f;
        return hit.mFraction;
    };
    const auto intoOpening = distanceFromBelow(*open->collider);
    const auto intoClosedFace = distanceFromBelow(*closed->collider);
    std::printf("Roof contact from below: open %.4f m, closed %.4f m\n", intoOpening, intoClosedFace);
    return std::abs(intoOpening - .65f) < .003f && std::abs(intoClosedFace - .25f) < .001f;
}

// A supported torso with a freely hanging 6 kg head. Give the head one
// transverse impulse. Measure its angle from vertical with sleeping disabled.
static bool SwingTest(bool hinge, float scale, float dt) {
    using namespace JPH;
    const RVec3 pivot(8, 12, 0);
    BodyCreationSettings settings(new SphereShape(.10f), pivot + Vec3(0, -.10f, 0),
                                  Quat::sIdentity(), EMotionType::Dynamic, jolt_world::kDynamic);
    settings.mAllowSleeping = false;
    settings.mAngularDamping = .5f;
    settings.mOverrideMassProperties = EOverrideMassProperties::CalculateInertia;
    settings.mMassPropertiesOverride.mMass = 6.f;
    auto &bodies = jolt_world::Bodies();
    auto *head = bodies.CreateBody(settings);
    bodies.AddBody(head->GetID(), EActivation::Activate);
    HingeConstraintSettings elbow;
    elbow.mPoint1 = elbow.mPoint2 = pivot;
    elbow.mHingeAxis1 = elbow.mHingeAxis2 = Vec3::sAxisX();
    elbow.mNormalAxis1 = elbow.mNormalAxis2 = Vec3::sAxisY();
    SwingTwistConstraintSettings neck;
    neck.mPosition1 = neck.mPosition2 = pivot;
    neck.mTwistAxis1 = neck.mTwistAxis2 = Vec3::sAxisY();
    neck.mPlaneAxis1 = neck.mPlaneAxis2 = Vec3::sAxisX();
    neck.mNormalHalfConeAngle = DegreesToRadians(50.f);
    neck.mPlaneHalfConeAngle = DegreesToRadians(40.f);
    Ref<TwoBodyConstraint> joint = hinge ? elbow.Create(Body::sFixedToWorld, *head)
                                         : neck.Create(Body::sFixedToWorld, *head);
    jolt_world::System()->AddConstraint(joint);
    bodies.AddImpulse(head->GetID(), Vec3(0, 0, 2.f));
    float first = 0, late = 0;
    for (int i = 0; i < std::lround(4.f / dt); ++i) {
        jolt_ragdoll::SetPassiveResistance(*joint, jolt_ragdoll::neckResistance, scale);
        jolt_world::Step(dt, {}, nullptr);
        const auto offset = head->GetCenterOfMassPosition() - pivot;
        const float angle = std::abs(RadiansToDegrees(std::atan2(offset.GetZ(), -offset.GetY())));
        if (i * dt < .8f) first = std::max(first, angle);
        if (i * dt >= 3.f) late = std::max(late, angle);
    }
    jolt_world::System()->RemoveConstraint(joint);
    bodies.RemoveBody(head->GetID());
    bodies.DestroyBody(head->GetID());
    std::printf("%s %.0f Hz, scale %.0f: peak %.3f deg, after 3 s %.3f deg\n",
                hinge ? "hinge" : "neck", 1.f / dt, scale, first, late);
    return first > 2.f && (scale == 0 ? late > 3.f : late < .5f);
}

static bool CabinPanelTest(bool solid, bool wreck = false) {
    using namespace JPH;
    std::vector<V3> surfaces{{-1,0,-6},{1,0,0},{1,0,-6}};
    std::vector<V3> wall{
        {-1,0,-5},{.25f,2,-5},{.25f,0,-5},
        {-1,0,-5},{-1,2,-5},{.25f,2,-5},
    };
    smoke::Mover cabin;
    cabin.kind = smoke::Mover::HULL;
    cabin.key = &cabin;
    cabin.c = {0,10,0};
    cabin.ax[0] = {1,0,0};
    cabin.ax[1] = {0,1,0};
    cabin.ax[2] = {0,0,1};
    cabin.hull = &surfaces;
    cabin.hullIsTriangles = cabin.cabinOnly = true;
    auto turn = [wreck](V3 v) { return wreck ? V3{-v.z, v.y, v.x} : v; };
    for (V3 &v : surfaces) v = turn(v);
    for (V3 &v : wall) v = turn(v);
    const smoke::CabinInterior interior{turn({0, 1, -4.4f}), turn({0, .8f, -4.4f}),
                                        turn({0, .6f, -4.4f}), turn({0, .4f, -4.4f})};
    if (solid && wreck) cabin.wreckInterior = &interior;
    if (solid && !wreck) cabin.cabinPanels = &wall;
    else surfaces.insert(surfaces.end(),wall.begin(),wall.end());
    auto &bodies = jolt_world::Bodies();
    auto point = [&](V3 v) { v = turn(v); return RVec3(v.x, v.y + 10, v.z); };
    BodyCreationSettings limb(new SphereShape(.12f), point({-.55f,1,-5.035f}),
        Quat::sIdentity(), EMotionType::Dynamic, jolt_world::kOccupant);
    limb.mGravityFactor = 0;
    limb.mMotionQuality = EMotionQuality::LinearCast;
    limb.mAllowSleeping = false;
    limb.mUserData = reinterpret_cast<uintptr_t>(&limb);
    const auto caught = bodies.CreateAndAddBody(limb, EActivation::Activate);
    limb.mPosition = point({.65f,1,-4.75f});
    limb.mLinearVelocity = wreck ? Vec3(4,0,0) : Vec3(0,0,-4);
    const auto free = bodies.CreateAndAddBody(limb, EActivation::Activate);
    for (int i=0;i<40;++i) {
        jolt_world::RequestCabin(&cabin,&limb,!wreck);
        jolt_world::Step(1.f/120.f,{cabin},nullptr);
    }
    auto depth = [&](BodyID id) {
        const auto p = bodies.GetPosition(id);
        return wreck ? -p.GetX() : p.GetZ();
    };
    const float recovered = depth(caught), exited = depth(free);
    for (auto id : {caught,free}) {
        bodies.RemoveBody(id);
        bodies.DestroyBody(id);
    }
    jolt_world::Step(1.f/120.f,{},nullptr);
    std::printf("%s %s settled at %.3f m; opening crossed to %.3f m\n",
                wreck ? "Wreck" : "Rail", solid ? "solid panel" : "two-sided mesh", recovered, exited);
    return (solid ? recovered > -4.93f : recovered < -5.f) && exited < -5.5f;
}

static bool SharedBarrierTest() {
    using namespace JPH;
    const RefConst<Shape> shapes[] = {
        new BoxShape(Vec3(.16f,.035f,.17f),.015f),
        new CapsuleShape(.12f,.085f),
        new CapsuleShape(.10f,.11f),
    };
    const ObjectLayer layers[]{jolt_world::kDynamic,jolt_world::kDynamic,jolt_world::kOccupant};
    BodyID bodiesUnderTest[3];
    auto &bodies = jolt_world::Bodies();
    for (int i=0;i<3;++i) {
        BodyCreationSettings s(shapes[i], RVec3(2,10,.8f+1.2f*i), Quat::sIdentity(),
                               EMotionType::Dynamic,layers[i]);
        s.mGravityFactor = 0;
        s.mLinearVelocity = Vec3(5,0,0);
        s.mMotionQuality = EMotionQuality::LinearCast;
        bodiesUnderTest[i] = bodies.CreateAndAddBody(s,EActivation::Activate);
    }
    for (int i=0;i<120;++i) jolt_world::Step(1.f/120.f,{},nullptr);
    bool valid = true;
    for (auto id : bodiesUnderTest) {
        const float x = bodies.GetPosition(id).GetX();
        std::printf("Shared barrier test: body stopped at x=%.3f m\n",x);
        valid &= x>4.6f && x<5.f;
        bodies.RemoveBody(id);
        bodies.DestroyBody(id);
    }
    return valid;
}

// An ordinary off-centre bumper contact against a body resting on the ground.
static bool GroundedBodyCarTest() {
    using namespace JPH;
    auto &bodies = jolt_world::Bodies();
    BodyCreationSettings floor(new BoxShape(Vec3(2.f,.1f,3.f)), RVec3(12,9.13f,1.7f),
        Quat::sIdentity(), EMotionType::Static, jolt_world::kStatic);
    floor.mFriction = .9f;
    const auto ground = bodies.CreateAndAddBody(floor, EActivation::DontActivate);
    BodyCreationSettings segment(new SphereShape(.24f), RVec3(12.65f,9.47f,1.78f),
        Quat::sIdentity(), EMotionType::Dynamic, jolt_world::kDynamic);
    segment.mOverrideMassProperties = EOverrideMassProperties::CalculateInertia;
    segment.mMassPropertiesOverride.mMass = 28.f;
    segment.mFriction = .9f;
    const auto body = bodies.CreateAndAddBody(segment, EActivation::Activate);
    smoke::Mover car;
    car.kind = smoke::Mover::BOX; car.key = &car; car.mass = 950;
    car.h = {.8f,.48f,1.35f}; car.c = {12,10,0};
    car.ax[0] = {1,0,0}; car.ax[1] = {0,1,0}; car.ax[2] = {0,0,1};
    constexpr float dt = 1.f / 120;
    jolt_world::Step(dt, {car}, nullptr);
    float lift = 0, turn = 0;
    for (int i = 0; i < 12; ++i) {
        car.c.z += 8.f * dt;
        jolt_world::Step(dt, {car}, nullptr);
        for (const auto &kick : jolt_world::CarKicks()) {
            if (kick.car != &car) continue;
            lift = std::max(lift, kick.dv.y);
            turn = std::max(turn, Len(kick.dw));
        }
    }
    const float travel = bodies.GetPosition(body).GetZ() - 1.78f;
    std::printf("Grounded body contact: car lift %.3f m/s, turn %.3f rad/s, body travel %.3f m\n", lift, turn, travel);
    bodies.RemoveBody(body);
    bodies.DestroyBody(body);
    bodies.RemoveBody(ground);
    bodies.DestroyBody(ground);
    return lift > 0 && lift < .18f && turn > 0 && turn < .32f && travel > .4f;
}

static bool SweptBumperTest(float speed, float dt) {
    using namespace JPH;
    // Closed, thin front panel. The stationary shin is outside contact range
    // at the start but within the swept volume of the native car's motion.
    const V3 v[] = {{-1,-.15f,-.03f},{1,-.15f,-.03f},{1,.15f,-.03f},{-1,.15f,-.03f},
                    {-1,-.15f,0},{1,-.15f,0},{1,.15f,0},{-1,.15f,0}};
    const unsigned faces[][4] = {{0,3,2,1},{4,5,6,7},{0,1,5,4},
                                 {3,7,6,2},{0,4,7,3},{1,2,6,5}};
    std::vector<std::vector<V3>> model(1);
    for (const auto &f : faces)
        for (auto index : {f[0], f[1], f[2], f[0], f[2], f[3]})
            model[0].push_back(v[index]);
    const std::vector<uint8_t> flags{smoke::Mover::MassVolume};
    smoke::Mover car;
    car.kind = smoke::Mover::HULL;
    car.key = &car;
    car.mass = 1500;
    car.c = {16,10,0};
    car.ax[0] = {1,0,0}; car.ax[1] = {0,1,0}; car.ax[2] = {0,0,1};
    car.hullParts = &model;
    car.partFlags = &flags;
    car.shapeVersion = 1;

    BodyCreationSettings shin(new CapsuleShape(.08f,.055f), RVec3(16,10,.085f),
        Quat::sIdentity(), EMotionType::Dynamic, jolt_world::kDynamic);
    shin.mGravityFactor = 0;
    shin.mMotionQuality = EMotionQuality::LinearCast;
    auto &bodies = jolt_world::Bodies();
    const auto id = bodies.CreateAndAddBody(shin, EActivation::Activate);
    jolt_world::Step(dt,{car},nullptr);
    car.c.z += speed * dt;
    jolt_world::Step(dt,{car},nullptr);
    const auto pos = bodies.GetPosition(id);
    const auto vel = bodies.GetLinearVelocity(id);
    bodies.RemoveBody(id);
    bodies.DestroyBody(id);
    jolt_world::Step(dt,{},nullptr);
    std::printf("Swept bumper %.0f m/s @ %.0f Hz: shin z %.3f, vz %.3f m/s; panel target %.3f\n",
                speed,1.f/dt,pos.GetZ(),vel.GetZ(),car.c.z);
    return vel.GetZ() > .5f * speed && pos.GetZ() + .015f > car.c.z;
}

static bool VehicleSurfaceTest() {
    using namespace JPH;
    std::vector<std::vector<V3>> surfaces(1);
    auto panel = [&](V3 a, V3 b, V3 c, V3 d) {
        const V3 triangles[]{a, b, c, a, c, d};
        surfaces[0].insert(surfaces[0].end(), std::begin(triangles), std::end(triangles));
    };
    // Roof, upright firewall and low hood form one connected visual.
    panel({-.8f,1.4f,-1.2f}, {-.8f,1.4f,0}, {.8f,1.4f,0}, {.8f,1.4f,-1.2f});
    panel({-.8f,1.4f,0}, {-.8f,.45f,0}, {.8f,.45f,0}, {.8f,1.4f,0});
    panel({-.8f,.45f,0}, {-.8f,.45f,1.5f}, {.8f,.45f,1.5f}, {.8f,.45f,0});
    smoke::Mover car;
    car.kind = smoke::Mover::HULL;
    car.key = &car;
    car.mass = 1500.f;
    car.c = {16, 10, 0};
    car.ax[0] = {1,0,0}; car.ax[1] = {0,1,0}; car.ax[2] = {0,0,1};
    car.hullParts = &surfaces;
    const std::vector<uint8_t> flags{smoke::Mover::MassVolume};
    car.partFlags = &flags;
    car.hull = &surfaces[0];
    car.hullIsTriangles = true;
    auto &physics = jolt_world::Bodies();
    BodyCreationSettings limb(new SphereShape(.1f), RVec3(16, 12, .5f), Quat::sIdentity(),
                              EMotionType::Dynamic, jolt_world::kDynamic);
    const auto body = physics.CreateAndAddBody(limb, EActivation::Activate);
    const std::vector<smoke::Mover> movers{car};
    for (int i = 0; i < 160; ++i) jolt_world::Step(1.f / 120.f, movers, nullptr);
    const float height = physics.GetPosition(body).GetY() - car.c.y;
    physics.RemoveBody(body);
    physics.DestroyBody(body);
    jolt_world::Step(1.f / 120.f, {}, nullptr);
    std::printf("Hood contact: sphere centre %.3f m above car origin\n", height);
    return std::abs(height - .55f) < .02f;
}

static bool SweptLooseItemsTest(float speed, float dt, bool railway, float yaw = 0.f) {
    using namespace JPH;
    const V3 v[] = {{-1,-.4f,-.03f},{1,-.4f,-.03f},{1,.4f,-.03f},{-1,.4f,-.03f},
                    {-1,-.4f,0},{1,-.4f,0},{1,.4f,0},{-1,.4f,0}};
    const unsigned faces[][4] = {{0,3,2,1},{4,5,6,7},{0,1,5,4},
                                 {3,7,6,2},{0,4,7,3},{1,2,6,5}};
    std::vector<std::vector<V3>> model(1);
    for (const auto &f : faces)
        for (auto index : {f[0], f[1], f[2], f[0], f[2], f[3]})
            model[0].push_back(v[index]);
    smoke::Mover car;
    car.kind = smoke::Mover::HULL;
    car.key = &car;
    car.mass = railway ? 0.f : 1500.f;
    car.c = {16,10,0};
    car.ax[0] = {1,0,0}; car.ax[1] = {0,1,0}; car.ax[2] = {0,0,1};
    car.hullParts = &model;
    car.hullAsMesh = railway;
    car.hull = &model[0];
    const std::vector<uint8_t> flags{smoke::Mover::MassVolume};
    car.partFlags = &flags;
    car.hullIsTriangles = true;
    car.shapeVersion = 1;

    const model_physics::Surface face{
        {{-.16f,-.08f,0},{.16f,-.08f,0},{.16f,.08f,0},{-.16f,.08f,0}},
        {0,1,2,0,2,3}};
    const auto panel = model_physics::Cook(face, .004f, model_physics::RigidContact::Shell);
    if (!panel) return false;
    const RefConst<Shape> cylinder = new CylinderShape(.026f, .009f, 0.f);
    auto &bodies = jolt_world::Bodies();
    const auto add = [&](const Shape *shape, float x, float y, float z) {
        BodyCreationSettings body(shape, RVec3(x,y,z), Quat::sIdentity(), EMotionType::Dynamic, jolt_world::kLooseItem);
        body.mGravityFactor = 0.f;
        body.mMotionQuality = EMotionQuality::LinearCast;
        return bodies.CreateAndAddBody(body, EActivation::DontActivate);
    };
    const auto plank = add(panel->collider, 15.5f, 10, .1f);
    const auto casing = add(cylinder, 16.5f, 10, yaw == 0.f ? .1f : -.1f);
    const auto clear = add(panel->collider, 16, 10.6f, .1f);
    jolt_world::Step(dt, {car}, nullptr);
    car.c.z += speed * dt;
    car.ax[0] = {std::cos(yaw), 0, -std::sin(yaw)};
    car.ax[2] = {std::sin(yaw), 0, std::cos(yaw)};
    jolt_world::Step(dt, {car}, nullptr);

    bool ok = true;
    for (const auto id : {plank, casing, clear}) {
        const auto z = bodies.GetPosition(id).GetZ();
        const auto vz = bodies.GetLinearVelocity(id).GetZ();
        std::printf("Swept %s %.0f m/s, yaw %.2f rad @ %.0f Hz: %s z %.3f, vz %.3f m/s; target %.3f\n",
                    railway ? "tram" : "car", speed, yaw, 1.f / dt,
                    id == plank ? "panel" : id == casing ? "cylinder" : "clear", z, vz, car.c.z);
        if (id == clear) ok &= std::abs(z - .1f) < .001f;
        else if (yaw == 0.f) ok &= vz > .5f * speed && z + .015f > car.c.z;
        else {
            const float direction = id == plank ? 1.f : -1.f;
            ok &= z * direction > .15f && vz * direction > 1.f;
        }
        bodies.RemoveBody(id);
        bodies.DestroyBody(id);
    }
    jolt_world::Step(dt, {}, nullptr);
    return ok;
}

int main(int, char **) {
    static MmlMeshPiece input[2]{};
    static MmlShape slabs[3]{};
    const float pos[] = {0,0,0, 0,0,1, 1,0,0};
    const uint32_t index[] = {0,1,2};
    for (auto &p : input) {
        p.visual = &p;
        p.pos = pos; p.index = index; p.vertices = 3; p.triangles = 1;
        p.world[0] = p.world[5] = p.world[10] = p.world[15] = 1;
    }
    MmlHost host{};
    host.scene_focus = [](MmlMod *, const float *, const float *) { return 1; };
    host.scene_ready = host.scene_focus;
    host.world_shapes = [](MmlMod *, const float *, const float *, uint32_t, MmlShape *out, int cap) {
        if (!slabs[0].kind) return 0;
        if (out) std::copy_n(slabs,std::min(cap,3),out);
        return 3;
    };
    host.scene_pieces = [](MmlMod *, MmlMeshPiece *out, int cap) {
        if (out) std::copy_n(input, std::min(cap, 2), out);
        return 2;
    };
    host.frame_parent = [](MmlMod *, void *) -> void * { return nullptr; };
    host.frame_info = [](MmlMod *, void *frame, MmlFrameInfo *out) {
        if (!frame || !out || out->size < sizeof *out) return 0;
        *out = {sizeof *out, 1, "fixture", {1, 0, 0, 0}};
        return 1;
    };
    host.world_water = [](MmlMod *, const float *, MmlWater *w) { w->height = 0; return 1; };
    mod::H = &host;
    scenery::SetFocus(scenery::kRagdoll, {-5,-5,-5}, {5,5,5});
    for (int dry : {0,1,0}) {
        for (auto &p : input) { p.world[13] = &p == &input[dry] ? 2.f : 0.f; ++p.version; }
        scenery::Tick();
        const auto &pieces = scenery::Pieces();
        if (pieces.size() != 1 || pieces.front().key != &input[dry]) {
            std::puts("FAIL: waterline instances aliased");
            return 1;
        }
    }
    std::string error;
    if (!jolt_world::Start(nullptr, {}, &error)) { std::puts(error.c_str()); return 1; }
    if (!OpenRoofContactTest() || !ClosedConcaveContactTest() || !TwoSidedPanelTest()) return 1;
    if (!ModelSurfaceTest(model_physics::RigidContact::Solid) || !ModelSurfaceTest(model_physics::RigidContact::Shell)) {
        std::puts("FAIL: both contact policies must merge coplanar faces, preserve openings and receive off-centre shots");
        return 1;
    }
    if (!VehicleSurfaceTest()) return 1;
    bool swept = SweptBumperTest(23, 1.f / 60.f);
    swept &= SweptBumperTest(35, 1.f / 30.f);
    swept &= SweptLooseItemsTest(23, 1.f / 60.f, false);
    swept &= SweptLooseItemsTest(35, 1.f / 30.f, false);
    swept &= SweptLooseItemsTest(23, 1.f / 60.f, true);
    swept &= SweptLooseItemsTest(0, 1.f / 30.f, false, .6f);
    if (!swept) return 1;
    if (!CabinPanelTest(false) || !CabinPanelTest(true) ||
        !CabinPanelTest(false, true) || !CabinPanelTest(true, true)) {
        std::puts("FAIL: cabin panel must return an overlapping limb inward and keep the gap open");
        return 1;
    }
    for (int i=0;i<3;++i) {
        auto &s = slabs[i];
        s.prim = &s;
        s.kind = MML_SHAPE_BOX;
        s.flags = i==1 ? 0x0D000083 : 0x21000083;
        s.center[0] = i==0 ? 3.f : i==1 ? 5.f : 4.f;
        s.center[1] = i==2 ? 8.f : 10.f;
        s.center[2] = 2.f;
        s.half[0] = 2.f;
        s.half[1] = .1f;
        s.half[2] = i==2 ? 2.f : 1.f;
        if (i==2) s.axes[0] = s.axes[4] = s.axes[8] = 1.f;
        else s.axes[2] = s.axes[3] = s.axes[7] = 1.f;
    }
    scenery::SetFocus(scenery::kRagdoll,{-5,-5,-5},{8,11,5});
    scenery::Tick();
    const auto &pieces = scenery::Pieces();
    const auto contains = [&](int i) {
        return std::any_of(pieces.begin(),pieces.end(),[i](const auto &piece) { return piece.key==&slabs[i]; });
    };
    if (contains(0) || !contains(1) || !contains(2) || !SharedBarrierTest()) {
        std::puts("FAIL: shared physics must pass pedestrian barriers and keep walls and floors");
        return 1;
    }
    if (!GroundedBodyCarTest()) return 1;
    smoke::Mover car;
    car.kind = smoke::Mover::BOX; car.key = &car; car.mass = 1200;
    car.h = {1,.5f,2}; car.c = {0,10,0};
    car.ax[0] = {1,0,0}; car.ax[1] = {0,1,0}; car.ax[2] = {0,0,1};
    jolt_world::Step(.016f, {car}, nullptr);
    // A limb can reach the street before the rest of the passenger clears the door.
    // Keep it on the occupant layer throughout the fall onto the static scene triangle.
    JPH::BodyCreationSettings limb(new JPH::SphereShape(.1f), JPH::RVec3(.22f, 3.f, .22f),
        JPH::Quat::sIdentity(), JPH::EMotionType::Dynamic, jolt_world::kOccupant);
    const auto limbID = jolt_world::Bodies().CreateAndAddBody(limb, JPH::EActivation::Activate);
    for (int i = 0; i < 120; ++i) jolt_world::Step(1.f / 120.f, {car}, nullptr);
    const float restingHeight = jolt_world::Bodies().GetPosition(limbID).GetY();
    jolt_world::Bodies().RemoveBody(limbID);
    jolt_world::Bodies().DestroyBody(limbID);
    if (std::abs(restingHeight - 2.1f) > .025f) {
        std::printf("FAIL: occupant missed the static floor (centre %.3f)\n", restingHeight);
        return 1;
    }
    JPH::BodyIDVector ids;
    jolt_world::System()->GetBodies(ids);
    auto id = std::find_if(ids.begin(), ids.end(), [&](const auto &v) { return jolt_world::KinematicOwner(v) == &car; });
    if (id == ids.end()) { std::puts("FAIL: missing driven car"); return 1; }
    JPH::BodyCreationSettings freeBody(new JPH::SphereShape(.1f), JPH::RVec3(20.f, 10.f, 0.f),
        JPH::Quat::sIdentity(), JPH::EMotionType::Dynamic, jolt_world::kDynamic);
    freeBody.mGravityFactor = 0.f;
    freeBody.mLinearDamping = 0.f;
    freeBody.mLinearVelocity = JPH::Vec3(3.f, 0.f, 0.f);
    const auto drivenID = jolt_world::Bodies().CreateAndAddBody(freeBody, JPH::EActivation::Activate);
    for (int step = 1; step <= 6; ++step) {
        car.c.x = static_cast<float>(step);
        jolt_world::Step(.100f, {car}, nullptr);
        const float actual = jolt_world::Bodies().GetPosition(*id).GetX();
        if (std::abs(actual - car.c.x) > .001f) {
            std::printf("FAIL: 100 ms step reached %.4f, expected %.4f\n", actual, car.c.x);
            return 1;
        }
    }
    const float travelled = jolt_world::Bodies().GetPosition(drivenID).GetX() - 20.f;
    jolt_world::Bodies().RemoveBody(drivenID);
    jolt_world::Bodies().DestroyBody(drivenID);
    if (std::abs(travelled - 1.8f) > .001f) {
        std::printf("FAIL: free body travelled %.4f m over six 100 ms ticks, expected 1.8 m\n", travelled);
        return 1;
    }
    for (float dt : {1.f / 30, 1.f / 120})
        for (bool hinge : {false, true})
            for (float scale : {0.f, 1.f})
                if (!SwingTest(hinge, scale, dt)) return 1;
    jolt_world::Stop();
    std::puts("PASS: waterline is per placement and the car and free body use all six 100 ms intervals");
    return 0;
}
