#include <windows.h>
#include <filesystem>
#include <fstream>
#include <sstream>
#include <unordered_map>
#include <unordered_set>
#include "headwear.h"
#include "hat_model.h"
#include "mod.h"
#include "model_physics.h"
#include "ragdoll.h"
#include "jolt_world.h"
#include "jolt_ragdoll.h"
#include <Jolt/Jolt.h>
#include <Jolt/Physics/Body/BodyInterface.h>
#include <Jolt/Physics/Collision/CollideShape.h>
#include <Jolt/Physics/Collision/CollisionCollectorImpl.h>
#include <Jolt/Physics/Collision/NarrowPhaseQuery.h>
#include <Jolt/Physics/Collision/RayCast.h>
#include <Jolt/Physics/Collision/CastResult.h>
#include <Jolt/Physics/Body/BodyFilter.h>
#include <Jolt/Physics/PhysicsSystem.h>

namespace headwear {
namespace {
using namespace mod;
namespace fs = std::filesystem;
// Archive character names with a separate hat or cap material. Each installed
// model must also pass the face and skin checks before its virtual override exists.
const char *candidates =
    "alice1;asispz1;bguard03;bguard03m;biff;bigdig;bobaut01;bookmaker01;bookmaker02;china1;"
    "civil02;civil03;civil04;civil05;civil06;civil11;civil11m;civil12;civil13;civil14;civil15;civil16;civil16m;"
    "civil17;civil18;civil19;civil19m;civil31;civil35;civil36;civil36m;civil37;civil38;civil39;civil40;civil41;"
    "civil43;civil44;civil51;civil51m;civil52;civil53;civil54;civil54m;civil60;civil61;civil62;civil63;civil71;"
    "civil72;czena08;delnik01;delnik02;delnik03;detektiv01;detektiv02;detektiv03;enemy01+;enemy02+;enemy03+;"
    "enemy04k;enemy06+;enemy07+;enemy08+;enemy08k;enemy09+;enemy09;enemy09k;enemy10+;enemy10;enemy10k;enemy11k;"
    "enemy12k;enemy13c;enemy91;enemy92;fmvenemy11k;freegang01;freegang02;friend1;gangster02;gangster04;gangster05;"
    "homeless01;hoolig04;hoolig06;kasar;lucas;march1;milenka1;morellohigh;morellolow;muz zam;organizator01;"
    "pauliecoathat;pauliecthigh;portguard01;portguard02;prokur;pumpar01;radni01;ridicnakladaku;salman01k;"
    "salman02k;salman03k;salman05k;samcoathat;synrad1;synrad1blood;synrad1dead;tommycoat;tommycoathat;"
    "tommydelnik;tommydelnikhigh;tommyhat;tommyhict bezt;tommyhighcoathat;tommyhighhat;tommytaxidriver;"
    "tommytaxidriverhigh;tony;vrabec;vratny1;vypravci2;willg2;willman01;willman02;zenarad01";
struct HatModel {
    V3 dimensions{};
    hats::PropMesh mesh;
};
std::unordered_map<std::string,HatModel> ready;
bool prepared = false;
struct MountedHat {
    unsigned serial;
    void *neck;
    const std::string *name;
    HatModel *model;
    V3 restLocal, previousPosition;
    JPH::Quat previousRotation;
    float scale, visibleLift=0;
    float floorLift=0;
    float maxSlideStep=0;
    unsigned slideFrames=0;
    bool seen=true;
    model_physics::ModelPtr collision;
};
std::unordered_map<void *,MountedHat> mounted;
struct FallenHat {
    void *prop, *pedestrian, *model;
    bool wasDead;
    JPH::BodyID body;
    V3 previous, drawn;
    const hats::PropMesh *mesh;
    float scale;
    V3 restLocal;
    bool touchedRagdoll=false;
    bool reportedGround=false;
    bool sleeping=false;
    uint32_t releaseGroup=JPH::CollisionGroup::cInvalidGroup;
    unsigned releaseContacts=0;
    V3 flightStart{}, flightAxis{};
    unsigned flightSamples=0;
    float flightTime=0.f;
    unsigned flightContacts=0;
    std::vector<void *> visuals;
};
std::unordered_map<void *, FallenHat> fallen;
std::vector<FallenHat> retired;
std::unordered_set<void *> physicsVisuals;
constexpr float hatMass=.22f;
JPH::Vec3 J(V3 v) { return {v.x,v.y,v.z}; }
V3 F(JPH::RVec3Arg v) { return {float(v.GetX()),float(v.GetY()),float(v.GetZ())}; }

class WearerFilter final:public JPH::BodyFilter {
public:
    explicit WearerFilter(uint32_t group,bool onlyWearer=true):group_(group),onlyWearer_(onlyWearer) {}
    bool ShouldCollideLocked(const JPH::Body &body) const override {
        const bool wearer=body.GetUserData() && body.GetCollisionGroup().GetGroupID()==group_;
        return wearer==onlyWearer_;
    }
private:
    uint32_t group_;
    bool onlyWearer_;
};

void UpdateRelease(FallenHat &hat,bool asleep) {
    if (hat.releaseGroup==JPH::CollisionGroup::cInvalidGroup) return;
    auto &bi=jolt_world::Bodies();
    auto shape=bi.GetShape(hat.body);
    JPH::CollideShapeSettings settings;
    settings.mMaxSeparationDistance=jolt_world::System()->GetPhysicsSettings().mSpeculativeContactDistance;
    JPH::AnyHitCollisionCollector<JPH::CollideShapeCollector> hits;
    WearerFilter wearer(hat.releaseGroup);
    jolt_world::System()->GetNarrowPhaseQueryNoLock().CollideShape(shape,JPH::Vec3::sOne(),
        bi.GetCenterOfMassTransform(hat.body),settings,JPH::RVec3::sZero(),hits,{},{},wearer);
    if (hits.HadHit() && !asleep) return;
    hat.releaseGroup=JPH::CollisionGroup::cInvalidGroup;
    Log("headwear separation: %u wearer contacts skipped, speed %.3f m/s",
        hat.releaseContacts,bi.GetLinearVelocity(hat.body).Length());
}

float Support(const FallenHat &hat,JPH::QuatArg rotation,V3 normal) {
    const V3 local=F(rotation.Conjugated()*J(normal));
    float reach=0.f;
    for (const auto &vertex:hat.mesh->vertices) reach=std::max(reach,-Dot(local,vertex));
    return reach*hat.scale;
}

bool StaticFloor(V3 from,V3 to,MmlHit &hit) {
    return H->world_ray(M,&from.x,&to.x,MML_WORLD_STATIC,nullptr,&hit) &&
           hit.normal[1]>.5f && (hit.flags>>24)!=31 && (hit.flags>>24)!=44;
}

float DrawClearance(const FallenHat &hat,V3 pos,JPH::QuatArg q) {
    const float low=pos.y-Support(hat,q,{0,1,0});
    MmlHit ground{};
    if (!StaticFloor(pos+V3{0,.025f,0},{pos.x,low-.045f,pos.z},ground)) return 0;
    constexpr float gap=.004f;
    const V3 normal{ground.normal[0],ground.normal[1],ground.normal[2]};
    const V3 surface{ground.pos[0],ground.pos[1],ground.pos[2]};
    float lift=(Support(hat,q,normal)+gap-Dot(pos-surface,normal))/normal.y;

    // At a slope change the central ray's plane can miss a low edge.
    // Probe the lowest rendered point in each quadrant of the footprint.
    std::array<V3,4> lowest{};
    std::array<bool,4> found{};
    for (const auto &v:hat.mesh->vertices) {
        const V3 offset=F(q*J(v))*hat.scale;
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

bool ShapeClear(const JPH::Shape *shape,JPH::QuatArg rotation,V3 position,
                const JPH::BodyFilter &filter={}) {
    const auto transform=JPH::RMat44::sRotationTranslation(rotation,J(jolt_world::ToJolt(position)))
                             .PreTranslated(shape->GetCenterOfMass());
    JPH::CollideShapeSettings settings;
    settings.mMaxSeparationDistance=0.f;
    JPH::ClosestHitCollisionCollector<JPH::CollideShapeCollector> hits;
    jolt_world::System()->GetNarrowPhaseQueryNoLock().CollideShape(
        shape,JPH::Vec3::sOne(),transform,settings,JPH::RVec3::sZero(),hits,{},{},filter);
    // The thin prisms extend by 2 mm. Surface contact and that skin may be
    // resolved by the solver at handoff without blocking the mounted slide.
    return !hits.HadHit() || hits.mHit.mPenetrationDepth<=.002f;
}

model_physics::ModelPtr Cook(const HatModel &model,float scale) {
    model_physics::Surface surface;
    for (V3 v : model.mesh.vertices) surface.vertices.push_back(v * scale);
    surface.indices.assign(model.mesh.indices.begin(), model.mesh.indices.end());
    return model_physics::Cook(surface, model_physics::Kind::Rigid, .002f);
}

void Remove(const FallenHat &hat) {
    model_physics::DestroyRigid(hat.body);
    for (void *frame:hat.visuals) physicsVisuals.erase(frame);
    H->prop_remove(M,hat.prop);
}

fs::path utf8path(const std::string &s) {
    return fs::path(std::u8string(s.begin(),s.end()));
}
bool otherProvider(const std::string &name, const std::string &ours) {
    char path[2048]{};
    return H->file_source(name.c_str(),path,sizeof path) && utf8path(path)!=utf8path(ours);
}
bool save(const std::string &name, const hats::Bytes &bytes) {
    const fs::path path = utf8path(name);
    std::ifstream old(path, std::ios::binary | std::ios::ate);
    if (old && old.tellg() == std::streamoff(bytes.size())) {
        hats::Bytes previous(bytes.size());
        old.seekg(0);
        if (old.read(reinterpret_cast<char *>(previous.data()), bytes.size()) && previous == bytes) return true;
    }
    old.close();
    fs::path tmp = path;
    tmp += L".tmp";
    std::ofstream out(tmp, std::ios::binary | std::ios::trunc);
    out.write(reinterpret_cast<const char *>(bytes.data()), bytes.size());
    out.close();
    if (out && MoveFileExW(tmp.c_str(), path.c_str(), MOVEFILE_REPLACE_EXISTING)) return true;
    DeleteFileW(tmp.c_str());
    return false;
}
void show(void *frame, bool on) {
    H->frame_set_on(M, frame, on);
}

bool IsMountJoint(void *frame) {
    return mod::FrameInfo(frame).type == 10;
}

void SetMountScale(void *frame,float scale,V3 position) {
    const MmlVec3 scaling{scale,scale,scale};
    if (H->frame_local_scale(M, frame, &scaling)) H->bone_set(M,frame,nullptr,&position.x);
}

void RestoreReleasedMount(void *frame,const FallenHat &hat) {
    if (IsMountJoint(frame)) SetMountScale(frame,1.f,hat.restLocal);
    else show(frame,true); // character models already loaded before the mod was reloaded
}

void gone(void *frame, void *) {
    mounted.erase(frame);
    auto it = fallen.find(frame);
    if (it == fallen.end()) return;
    retired.push_back(it->second);
    fallen.erase(it);
}
}

void Prepare() {
    if (prepared || H->file_read(M,"models\\civil15.4ds",nullptr,0,0)<=0) return;
    prepared = true;
    const char *base = H->mod_data_dir(M);
    if (!base) return;
    const std::string dir = std::string(base)+"headwear\\";
    std::error_code error;
    fs::create_directories(utf8path(dir),error);
    if (error) { Warn("cannot create headwear cache"); return; }
    const std::string lining=dir+"rd_lining.bmp";
    if (otherProvider("maps\\rd_lining.bmp",lining) || !save(lining,hats::liningBitmap()) ||
        !H->file_add(M,"maps\\rd_lining.bmp",lining.c_str())) {
        Warn("cannot register hat lining texture");
        return;
    }
    std::istringstream names(candidates);
    std::string name;
    while (std::getline(names,name,';')) {
        const auto gameName = "models\\"+name+".4ds";
        const std::string personPath = dir+name+".4ds";
        if (otherProvider(gameName,personPath)) continue;
        auto size = H->file_read(M,gameName.c_str(),nullptr,0,MML_FILE_GAME);
        if (size <= 0 || size > 16*1024*1024) continue;
        hats::Bytes source(static_cast<size_t>(size)), person, prop;
        if (H->file_read(M,gameName.c_str(),source.data(),source.size(),MML_FILE_GAME)!=size) continue;
        std::string marker = "rdhat_"+name;
        HatModel model;
        if (!hats::split(source,marker+"_scalp",person,prop,model.dimensions,model.mesh)) continue;
        const std::string propPath = dir+marker+"_lined.4ds";
        const std::string propName = "models\\"+marker+"_lined.4ds";
        if (otherProvider(propName,propPath) || !save(propPath,prop) || !save(personPath,person)) continue;
        if (!H->file_add(M,propName.c_str(),propPath.c_str())) continue;
        if (!H->file_add(M,gameName.c_str(),personPath.c_str())) {
            H->file_add(M,propName.c_str(),nullptr);
            continue;
        }
        ready.emplace(marker,std::move(model));
    }
    Log("detachable headwear prepared for %u installed character models",unsigned(ready.size()));
}

void Tick(std::span<const MmlPedestrian> pedestrians) {
    if (!prepared) Prepare();
    for (auto it=fallen.begin();it!=fallen.end();) {
        auto &[frame,hat]=*it;
        if (!hat.pedestrian) { ++it; continue; }
        auto p=std::find_if(pedestrians.begin(),pedestrians.end(),[&](const auto &person){
            return person.element==hat.pedestrian && person.model==hat.model && person.spawned;
        });
        if (p!=pedestrians.end() && !(hat.wasDead && p->alive)) {
            hat.wasDead=!p->alive;
            ++it;
            continue;
        }
        // The traffic manager can return a still-live frame to the model pool.
        // Restore only the visual we hid before another pedestrian inherits it.
        H->frame_watch(M,frame,nullptr,nullptr);
        RestoreReleasedMount(frame,hat);
        retired.push_back(hat);
        it=fallen.erase(it);
    }
    for (const auto &hat:retired) Remove(hat);
    retired.clear();
}

void Sync(float dt) {
    if (fallen.empty() || !jolt_world::Running()) return;
    auto &bi=jolt_world::Bodies();
    for (auto &[_,hat]:fallen) {
        const bool asleep=!bi.IsActive(hat.body);
        UpdateRelease(hat,asleep);
        if (asleep && hat.sleeping) continue;
        hat.sleeping=asleep;
        JPH::RVec3 p;
        JPH::Quat q;
        bi.GetPositionAndRotation(hat.body,p,q);
        V3 pos=jolt_world::ToWorld(F(p));
        if (hat.flightSamples) {
            // The first Sync publishes the release pose before the next step.
            if (hat.flightSamples<32) hat.flightTime+=dt;
            if (--hat.flightSamples%4==0) {
                const V3 travelled=pos-hat.flightStart;
                const float speed=Dot(F(bi.GetLinearVelocity(hat.body)),hat.flightAxis);
                Log("headwear flight remaining %u forward %.3f m vertical %.3f m speed %.3f m/s time %.3f s",
                    hat.flightSamples,Dot(travelled,hat.flightAxis),travelled.y,speed,hat.flightTime);
            }
        }
        if (pos.y<hat.previous.y) {
            // The nearby visual-mesh cache does not contain every native floor.
            // Check the path before the render transform is committed.
            const float reach=Support(hat,q,{0,1,0});
            const V3 from=hat.previous+V3{0,.025f,0};
            const V3 to=pos-V3{0,reach,0};
            MmlHit ground{};
            if (StaticFloor(from,to,ground)) {
                V3 n{ground.normal[0],ground.normal[1],ground.normal[2]};
                const float support=Support(hat,q,n);
                const V3 surface{ground.pos[0],ground.pos[1],ground.pos[2]};
                const float penetration=support-Dot(pos-surface,n);
                if (penetration>.008f) {
                    pos+=n*penetration;
                    auto velocity=bi.GetLinearVelocity(hat.body);
                    const auto normal=J(n);
                    velocity-=normal*std::min(0.f,velocity.Dot(normal));
                    bi.SetPosition(hat.body,J(jolt_world::ToJolt(pos)),JPH::EActivation::DontActivate);
                    bi.SetLinearVelocity(hat.body,velocity);
                    if (!hat.reportedGround) {
                        hat.reportedGround=true;
                        Log("headwear native ground support at %.3f %.3f %.3f, correction %.3f m",
                            surface.x,surface.y,surface.z,penetration);
                    }
                }
            }
        }
        hat.previous=pos;
        // Leave the sleeping body and its contact manifold in Jolt. Move
        // only the rendered surface clear of the asphalt's depth plane.
        hat.drawn=pos+V3{0,DrawClearance(hat,pos,q),0};
        const Q rotation{q.GetW(),-q.GetX(),-q.GetY(),-q.GetZ()};
        if (H->prop_place(M,hat.prop,&hat.drawn.x,&rotation.w,0))
            model_physics::SetVisualOffset(hat.body,hat.drawn-pos);
    }
}

bool Near(V3 point) {
    if (fallen.empty() || !jolt_world::Running()) return false;
    auto &bi=jolt_world::Bodies();
    for (const auto &[_,hat]:fallen) {
        const V3 delta=jolt_world::ToWorld(F(bi.GetPosition(hat.body)))-point;
        if (Dot(delta,delta)<9.f) return true;
    }
    return false;
}

bool OwnsBody(uint32_t body) {
    return std::any_of(fallen.begin(),fallen.end(),[body](const auto &entry){
        return entry.second.body.GetIndexAndSequenceNumber()==body;
    });
}

bool ReleasingFrom(uint32_t body,uint32_t wearerGroup) {
    if (wearerGroup==JPH::CollisionGroup::cInvalidGroup) return false;
    for (auto &[_,hat]:fallen) {
        if (hat.releaseGroup==wearerGroup && hat.body.GetIndexAndSequenceNumber()==body) {
            ++hat.releaseContacts;
            return true;
        }
    }
    return false;
}

void ApplyAirDrag(float dt) {
    if (fallen.empty() || !jolt_world::Running() || !(dt>0)) return;
    auto &bi=jolt_world::Bodies();
    for (const auto &[_,hat]:fallen) {
        if (!bi.IsActive(hat.body)) continue;
        const auto velocity=bi.GetLinearVelocity(hat.body);
        const V3 p=jolt_world::ToWorld(F(bi.GetPosition(hat.body)));
        jolt_world::AddFocus(p-V3{3,3,3},p+V3{3,2,3});
        // Integrate quadratic drag analytically so a fast hat sheds speed
        // rapidly while a foot can still slide it along the ground.
        constexpr float dragPerMetre=.32f;
        bi.SetLinearVelocity(hat.body,velocity/(1.f+dragPerMetre*velocity.Length()*dt));
    }
}

void BodyContact(uint32_t propBody) {
    for (auto &[_,hat]:fallen) {
        if (hat.body.GetIndexAndSequenceNumber()!=propBody || hat.touchedRagdoll) continue;
        hat.touchedRagdoll=true;
        Log("headwear collided with ragdoll");
        break;
    }
}

bool OwnsVisual(void *visual) {
    return physicsVisuals.contains(visual);
}

void FlightContact(uint32_t id,const JPH::BodyID &other,unsigned layer,V3 point,V3 normal,float approach) {
    for (auto &[_,hat]:fallen) {
        if (!hat.flightSamples || hat.flightContacts>=4 || hat.body.GetIndexAndSequenceNumber()!=id) continue;
        ++hat.flightContacts;
        const char *name=layer==jolt_world::kStatic ? jolt_world::StaticName(other) : "<moving>";
        Log("headwear contact layer %u %s at %.3f %.3f %.3f normal %.3f %.3f %.3f approach %.3f m/s",
            layer,name,point.x,point.y,point.z,normal.x,normal.y,normal.z,approach);
        break;
    }
}

namespace {

void RestoreMount(void *frame,const MountedHat &hat) {
    if (hat.visibleLift>0) H->bone_set(M,frame,nullptr,&hat.restLocal.x);
}

V3 Translation(const float *matrix) {
    return {matrix[12],matrix[13],matrix[14]};
}

JPH::Quat JoltRotation(Q rotation) {
    return {-rotation.x,-rotation.y,-rotation.z,rotation.w};
}

void FindMount(Ragdoll &body,V3 torso,float dt) {
    body.headwearChecked=true;
    void *neck=H->frame_find_child(M,body.model,"neck");
    if (!neck) return;
    const auto children = mod::FrameChildren(neck);
    for (void *frame:children) {
        if (H->frame_parent(M, frame)!=neck || fallen.contains(frame)) continue;
        const char *full=mod::FrameInfo(frame).name;
        if (!full) continue;
        const char *dot=strrchr(full,'.');
        std::string name=hats::lower(dot ? dot+1 : full);
        // An older cached wearer can have an open crown under the hat.
        if (!name.ends_with("_scalp")) continue;
        name.resize(name.size()-6);
        auto model=ready.find(name);
        if (model==ready.end()) continue;
        for (void *f=frame; f; f=H->frame_parent(M, f)) {
            if (H->frame_is_on(M, f) != 1) return;
            if (f==body.model) break;
        }
        if (const auto old=mounted.find(frame); old!=mounted.end()) {
            RestoreMount(frame,old->second);
            mounted.erase(old);
        }
        float world[16];
        MmlFrameLocalPose pose{};
        pose.size = sizeof pose;
        if (!H->frame_local_pose(M,frame,&pose) || !H->frame_world(M,frame,world) ||
            !H->frame_watch(M,frame,gone,nullptr)) return;
        const V3 pos=Translation(world);
        const V3 local{pose.pos.x, pose.pos.y, pose.pos.z};
        const float scale=Len(M3::Raw(world).r[0]);
        const auto orientation=JoltRotation(QuatOf(M3::FromWorld(world)));
        mounted.emplace(frame,MountedHat{body.serial,neck,&model->first,&model->second,local,pos,orientation,scale});
        body.headwearFrame=frame;
        auto &fit=body.hatFit;
        const V3 size=model->second.dimensions;
        fit.depth=.60f*size.y*scale;
        fit.travel=model->second.mesh.radius*scale;
        fit.leverage=size.y/std::max(.001f,std::min(size.x,size.z));
        fit.mount=body.HeadLocalPoint(pos);
        fit.track(pos,torso,dt);
        fit.slips({0,1,0},{},dt);
        return;
    }
}

bool Release(Ragdoll &body,void *frame,const MountedHat &mount,V3 position,Q rotation,
             JPH::QuatArg q,V3 velocity,V3 spin,V3 up,uint32_t ownerGroup) {
    const std::string &name=*mount.name;
    void *prop=H->prop_create(M,(name+"_lined").c_str(),nullptr,&position.x,&rotation.w,mount.scale);
    if (!prop) return false;
    H->prop_disable_shadow_receivers(M, prop);
    auto &bi=jolt_world::Bodies();
    auto id=model_physics::CreateRigid(mount.collision, {.position=position, .rotation=q, .velocity=velocity, .spin=spin,
        .mass=hatMass, .friction=.78f, .restitution=.05f, .linearDamping=.55f, .angularDamping=1.5f,
        .layer=jolt_world::kDynamic, .response={.004f,.24f,.09f,3.f,.052f,1.8f,"headwear",
            model_physics::Projectiles | model_physics::Blasts | model_physics::SolidLivingContact}});
    if (id.IsInvalid()) {
        H->prop_remove(M,prop);
        return false;
    }
    FallenHat hat{prop,body.pedestrian ? body.actor : nullptr,body.model,
                  body.pedestrian && !body.puppet,id,position,position,&mount.model->mesh,mount.scale,mount.restLocal};
    hat.releaseGroup=ownerGroup;
    hat.flightStart=position;
    const auto &fit=body.hatFit;
    hat.flightAxis=Norm({velocity.x,0,velocity.z},fit.carryAxis());
    hat.flightSamples=32;
    hat.visuals.push_back(prop);
    hat.visuals=mod::FrameChildren(prop,true);
    physicsVisuals.insert(hat.visuals.begin(),hat.visuals.end());
    float visual[16];
    const bool hasPose=H->frame_world(M,prop,visual);
    const float poseGap=hasPose ? Len(Translation(visual)-position) : -1.f;
    float angleGap=-1.f;
    if (hasPose) {
        const auto drawnRotation=JoltRotation(QuatOf(M3::FromWorld(visual)));
        JPH::Vec3 axis;
        (drawnRotation*q.Conjugated()).Normalized().GetAxisAngle(axis,angleGap);
    }
    const float velocityGap=Len(F(bi.GetPointVelocity(id,J(jolt_world::ToJolt(position))))-velocity);
    const auto neckWorld=mod::WorldFrame(mount.neck);
    const V3 seated=Translation(neckWorld.data())+M3::Raw(neckWorld.data()).Apply(mount.restLocal);
    const float actualLift=Len(position-seated-V3{0,mount.floorLift,0});
    if (IsMountJoint(frame)) {
        // Skinning normalizes the joint matrix's rotation and requires nonzero
        // scale. Park the collapsed faces inside the closed scalp.
        SetMountScale(frame,.0001f,{0,.075f,0});
    } else {
        show(frame,false);
        RestoreMount(frame,mount);
    }
    Log("headwear handover: %u slide frames, pose gap %.4f m, speed gap %.4f m/s, angle gap %.4f rad",
        mount.slideFrames,poseGap,velocityGap,angleGap);
    Log("headwear visible slide %.4f m, largest step %.4f m",actualLift,mount.maxSlideStep);
    Log("headwear release lift %.3f m radius %.3f m spin %.3f rad/s",mount.visibleLift,fit.travel,Len(spin));
    Log("headwear worn travel %.3f m",Dot(fit.lastTorso-fit.firstTorso,hat.flightAxis));
    Log("headwear detached: %s ragdoll %u age %.3f up_y %.3f lift %.3f m at %.3f %.3f %.3f velocity %.3f %.3f %.3f torso %.3f %.3f %.3f",
        name.c_str(),body.serial,body.age,up.y,mount.visibleLift,position.x,position.y,position.z,
        velocity.x,velocity.y,velocity.z,fit.torsoMotion.x,fit.torsoMotion.y,fit.torsoMotion.z);
    fallen.emplace(frame,std::move(hat));
    return true;
}

} // namespace

void Advance(Ragdoll &body,float dt) {
    if (!body.model || ready.empty() || jolt_ragdoll::WaitingForGround(&body)) return;
    if (body.headwearChecked && !body.headwearFrame) return;
    const V3 torso=(body.BodyPos(Ragdoll::B_CHEST)+body.BodyPos(Ragdoll::B_PELVIS))*.5f;
    if (!body.headwearChecked) {
        FindMount(body,torso,dt);
        return;
    }
    void *frame=body.headwearFrame;
    auto it=mounted.find(frame);
    if (it==mounted.end() || it->second.serial!=body.serial) {
        body.headwearFrame=nullptr;
        return;
    }
    auto &hat=it->second;
    hat.seen=true;
    if (!(dt>0)) return;
    V3 base,tip;
    float radius;
    body.BodyCapsule(Ragdoll::B_HEAD,&base,&tip,&radius);
    const V3 up=Norm(tip-base);
    auto &fit=body.hatFit;
    fit.track(body.HeadWorldPoint(fit.mount),torso,dt);
    fit.slips(up,fit.hatMotion,dt);

    float world[16];
    if (!H->frame_world(M,frame,world)) return;
    V3 position=Translation(world);
    const Q rotation=QuatOf(M3::FromWorld(world));
    const auto q=JoltRotation(rotation);
    if (hat.visibleLift==0 && fit.lift==0 && hat.floorLift==0) {
        hat.previousPosition=position;
        hat.previousRotation=q;
        return;
    }
    if (!hat.collision) {
        hat.collision=Cook(*hat.model,hat.scale);
        if (!hat.collision) return;
    }
    const uint32_t ownerGroup=jolt_ragdoll::CollisionGroupOf(&body);
    WearerFilter others(ownerGroup,false);
    const auto neckWorld=mod::WorldFrame(hat.neck);
    if (!neckWorld) return;
    const auto neckBasis=M3::Raw(neckWorld.data());
    const V3 sliding=up*fit.lift;
    const V3 seated=Translation(neckWorld.data())+neckBasis.Apply(hat.restLocal);
    const float floor=model_physics::NativeFloorLift(*hat.collision,q,seated+sliding,.35f);
    const float floorStep=std::min(2.5f*dt,.035f);
    const float baseFloor=hat.floorLift;
    const float nextFloor=std::clamp(floor,baseFloor-floorStep,baseFloor+floorStep);
    const V3 offset=up*(fit.lift-hat.visibleLift)+V3{0,nextFloor-baseFloor,0};
    if (Len(offset)>.00001f) {
        const V3 local=hat.restLocal+neckBasis.Inverse().Apply(sliding+V3{0,nextFloor,0});
        const V3 goal=seated+sliding+V3{0,std::max(floor,nextFloor),0};
        // Move the mounted mesh first. An obstacle clamps opening at the last
        // accepted displacement. The released body uses this same surface and pose.
        if (fit.lift>hat.visibleLift && !ShapeClear(hat.collision->collider,q,goal,others)) {
            fit.lift=hat.visibleLift;
            fit.liftRate=0;
        } else if (H->bone_set(M,frame,nullptr,&local.x)) {
            hat.visibleLift=fit.lift;
            hat.floorLift=nextFloor;
            if (!H->frame_world(M,frame,world)) return;
            const V3 updatedPosition=Translation(world);
            if (hat.visibleLift>0) {
                ++hat.slideFrames;
                hat.maxSlideStep=std::max(hat.maxSlideStep,Len(updatedPosition-position));
            } else {
                hat.slideFrames=0;
                hat.maxSlideStep=0;
            }
            position=updatedPosition;
        }
    }
    V3 velocity=(position-hat.previousPosition-V3{0,hat.floorLift-baseFloor,0})*(1.f/dt);
    if (hat.floorLift>0) velocity.y=std::max(0.f,velocity.y);
    const auto rotationDelta=(q*hat.previousRotation.Conjugated()).Normalized();
    hat.previousPosition=position;
    hat.previousRotation=q;
    // A pose reset must not become a launch impulse.
    if (dt>.15f || Len(velocity)>80.f || hat.slideFrames<2 || !fit.cleared(hat.visibleLift) ||
        floor>hat.floorLift+.004f) return;
    // The pair is suppressed until the released surface clears the wearer.
    // Other geometry must already be clear at the handoff.
    if (!ShapeClear(hat.collision->collider,q,position,others)) return;
    const V3 spin=F(rotationDelta.GetAngularVelocity(dt));
    if (Release(body,frame,hat,position,rotation,q,velocity,spin,up,ownerGroup)) {
        mounted.erase(it);
        body.headwearFrame=nullptr;
    }
}

void FinishStep() {
    for (auto it=mounted.begin();it!=mounted.end();) {
        auto &[frame,hat]=*it;
        if (hat.seen) {
            hat.seen=false;
            ++it;
            continue;
        }
        RestoreMount(frame,hat);
        H->frame_watch(M,frame,nullptr,nullptr);
        it=mounted.erase(it);
    }
}

void Reset() {
    for (const auto &[frame,hat]:mounted) {
        RestoreMount(frame,hat);
        H->frame_watch(M,frame,nullptr,nullptr);
    }
    mounted.clear();
    auto entries = std::move(fallen);
    fallen.clear();
    for (auto [frame,hat] : entries) {
        H->frame_watch(M,frame,nullptr,nullptr);
        RestoreReleasedMount(frame,hat);
        Remove(hat);
    }
    for (const auto &hat:retired) Remove(hat);
    retired.clear();
}
} // namespace headwear
