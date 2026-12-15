#include "ragdoll.h"
#include "anatomy.h"
#include "collision.h"
#include "impact.h"
#include "mod.h"
#include "model_skeleton.h"
#include <cstdio>
#include <algorithm>
#include <cstring>
#include <unordered_map>

// The ragdoll's binding to the game: the skeleton read from the model's frames, the 15 body parts made from it
// (their masses, inertia and capsules), the blows that change their velocities, and the bones written back from the
// parts' poses. The parts move in Jolt (jolt_ragdoll). Math convention inside this file: column vectors,
// world = R(q) * local. The engine uses row vectors (rows = local axes in world); conversions are explicit.

namespace {

constexpr float kDeg = 0.0174533f;

bool ReadPose(Ragdoll::PoseSnap *pose) {
    pose->parent = mod::H->frame_parent(mod::M, pose->frames[19]);
    for (int i = 0; i < 20; ++i) {
        const auto m = mod::WorldFrame(pose->frames[i]);
        if (!m) return false;
        pose->rot[i] = M3::FromWorld(m.data());
        pose->org[i] = {m[12], m[13], m[14]};
    }
    Ragdoll::PointsFromPose(pose->rot, pose->org, pose->pts);
    return true;
}

// Keep only the small rest skeleton; the SDK releases all parsed meshes immediately after calibration.
bool ReferencePose(void *model, Ragdoll::PoseSnap *out, std::string *err) {
    static std::unordered_map<std::string, Ragdoll::PoseSnap> cache;
    char file[512]{};
    if (!mod::H->model_file(mod::M, model, file, sizeof file)) { *err = "no model file for skeleton calibration"; return false; }
    auto found = cache.find(file);
    if (found != cache.end()) { *out = found->second; return true; }
    std::vector<MmlModelNode> nodes;
    std::vector<SkeletonTransform> world;
    if (!ReadSkeleton(file,nodes,world,err)) return false;
    const char *names[] = {"r_thigh","r_shin","r_foot","l_thigh","l_shin","l_foot","back1","back2","back3",
                          "neck","r_shoulder","r_arm","r_elbow","r_hand","l_shoulder","l_arm","l_elbow","l_hand"};
    Ragdoll::PoseSnap pose{};
    int pelvis = -1;
    for (int b=0;b<18;b++) {
        int index=-1;
        for (int i=0;i<int(nodes.size());i++) if (!std::strcmp(nodes[i].name,names[b])) { index=i; break; }
        if (index<0) { *err=std::string("rest skeleton lacks ")+names[b]; return false; }
        pose.rot[b]=world[index].basis; pose.rot[b].Orthonormalize(); pose.org[b]=world[index].pos;
        if (b==0) pelvis=nodes[index].parent;
    }
    if (pelvis<0) { *err="rest skeleton lacks pelvis"; return false; }
    pose.rot[18]=world[pelvis].basis; pose.rot[18].Orthonormalize(); pose.org[18]=world[pelvis].pos;
    pose.rot[19]=M3::Identity(); pose.fwd={0,0,1};
    Ragdoll::PointsFromPose(pose.rot,pose.org,pose.pts);
    cache.emplace(file,pose); *out=pose;
    return true;
}

float Clamp(float v, float lo, float hi) { return v < lo ? lo : (v > hi ? hi : v); }

} // namespace


// ------------------------------------------------------------------ quaternion helpers

V3 Ragdoll::Rotate(const Quat &q, const V3 &v) {
    V3 u{q.x, q.y, q.z};
    V3 t = Cross(u, v) * 2.0f;
    return v + t * q.w + Cross(u, t);
}

V3 Ragdoll::InvRotate(const Quat &q, const V3 &v) {
    Quat c{q.w, -q.x, -q.y, -q.z};
    return Rotate(c, v);
}

Ragdoll::Quat Ragdoll::Mul(const Quat &a, const Quat &b) {
    return {a.w * b.w - a.x * b.x - a.y * b.y - a.z * b.z,
            a.w * b.x + a.x * b.w + a.y * b.z - a.z * b.y,
            a.w * b.y - a.x * b.z + a.y * b.w + a.z * b.x,
            a.w * b.z + a.x * b.y - a.y * b.x + a.z * b.w};
}

void Ragdoll::Normalize(Quat &q) {
    float l = std::sqrt(q.w * q.w + q.x * q.x + q.y * q.y + q.z * q.z);
    if (l < 1e-9f) { q = Quat{}; return; }
    q.w /= l; q.x /= l; q.y /= l; q.z /= l;
}

void Ragdoll::AddRotation(Quat &q, const V3 &w) {
    Quat d = Mul(Quat{0, w.x, w.y, w.z}, q);
    q.w += 0.5f * d.w; q.x += 0.5f * d.x; q.y += 0.5f * d.y; q.z += 0.5f * d.z;
    Normalize(q);
}

Ragdoll::Quat Ragdoll::FromAxes(const V3 &c0, const V3 &c1, const V3 &c2) {
    float m00 = c0.x, m01 = c1.x, m02 = c2.x;
    float m10 = c0.y, m11 = c1.y, m12 = c2.y;
    float m20 = c0.z, m21 = c1.z, m22 = c2.z;
    Quat q;
    float tr = m00 + m11 + m22;
    if (tr > 0) {
        float s = 0.5f / std::sqrt(tr + 1.0f);
        q = {0.25f / s, (m21 - m12) * s, (m02 - m20) * s, (m10 - m01) * s};
    } else if (m00 > m11 && m00 > m22) {
        float s = 2.0f * std::sqrt(1.0f + m00 - m11 - m22);
        q = {(m21 - m12) / s, 0.25f * s, (m01 + m10) / s, (m02 + m20) / s};
    } else if (m11 > m22) {
        float s = 2.0f * std::sqrt(1.0f + m11 - m00 - m22);
        q = {(m02 - m20) / s, (m01 + m10) / s, 0.25f * s, (m12 + m21) / s};
    } else {
        float s = 2.0f * std::sqrt(1.0f + m22 - m00 - m11);
        q = {(m10 - m01) / s, (m02 + m20) / s, (m12 + m21) / s, 0.25f * s};
    }
    Normalize(q);
    return q;
}

// ------------------------------------------------------------------ inertia (the blows' spin)

V3 Ragdoll::InvInertiaWorld(const Body &bd, const V3 &v) const {
    V3 l = InvRotate(bd.q, v);
    l = {l.x * bd.invInertia.x, l.y * bd.invInertia.y, l.z * bd.invInertia.z};
    return Rotate(bd.q, l);
}

// ------------------------------------------------------------------ construction

void Ragdoll::MakeBody(int id, const V3 &a, const V3 &b, const V3 &side, float radius, float mass) {
    Body &bd = body[id];
    V3 x = Norm(b - a, {1, 0, 0});
    V3 z = side - x * Dot(side, x);
    if (Len(z) < 1e-3f) z = Cross(x, std::fabs(x.y) < 0.9f ? V3{0, 1, 0} : V3{1, 0, 0});
    z = Norm(z);
    V3 y = Cross(z, x);
    bd.q = FromAxes(x, y, z);
    bd.qPrev = bd.q;
    bd.x = (a + b) * 0.5f;
    bd.xPrev = bd.x;
    bd.v = bd.w = {0, 0, 0};
    bd.a = InvRotate(bd.q, a - bd.x);
    bd.b = InvRotate(bd.q, b - bd.x);
    bd.radius = radius;
    bd.invMass = 1.0f / mass;
    float L = Len(b - a);
    float ip = mass * (3 * radius * radius + L * L) / 12.0f;
    // Thin limbs have almost no inertia about their own axis; any small torque would spin them up
    // to absurd rates. Keep the axial inertia within 2.5x of the transverse one (common ragdoll practice).
    float ia = std::max(0.5f * mass * radius * radius, 0.4f * ip);
    bd.invInertia = {1.0f / std::max(ia, 1e-4f), 1.0f / std::max(ip, 1e-4f), 1.0f / std::max(ip, 1e-4f)};
}

void Ragdoll::SetCapsule(int id, const V3 &a, const V3 &b, float radius) {
    Body &bd = body[id];
    bd.a = InvRotate(bd.q, a - bd.x);
    bd.b = InvRotate(bd.q, b - bd.x);
    bd.radius = radius;
    // Inertia of the new capsule about the body axes (its direction in the body frame weights the terms).
    float m = 1.0f / bd.invMass, L = Len(b - a);
    float ip = m * (3 * radius * radius + L * L) / 12.0f, ia = std::max(0.5f * m * radius * radius, 0.4f * ip);
    V3 d = Norm(bd.b - bd.a, {1, 0, 0});
    V3 I{ip + (ia - ip) * d.x * d.x, ip + (ia - ip) * d.y * d.y, ip + (ia - ip) * d.z * d.z};
    bd.invInertia = {1.0f / I.x, 1.0f / I.y, 1.0f / I.z};
}

void Ragdoll::Setup(const V3 *worldPts, const V3 &fwd, const M3 *rot20) {
    // Simulate around a local origin: world coordinates in Lost Heaven reach ~2000 m, where a float
    // step is ~0.1 mm and velocities derived as dx/h at 600 Hz would carry ~0.1 m/s of rounding noise.
    origin = worldPts[PELVIS];
    V3 lp[COUNT];
    for (int i = 0; i < COUNT; i++) { initPos[i] = worldPts[i]; lp[i] = worldPts[i] - origin; }
    const V3 *pts = lp;
    initFwd = fwd;
    for (int i=0;i<20;i++) initRot[i]=rot20 ? rot20[i] : M3::Identity();

    // Anatomical frames (x right, y up, z forward).
    TrunkAxes axes = TrunkAxes::From(pts, fwd);
    V3 pr = axes.pelvisRight, pf = axes.pelvisFront;
    V3 cr = axes.chestRight, cf = axes.chestFront;
    if (rot20) { pr=rot20[18].r[0]; pf=rot20[18].r[2]; cr=rot20[8].r[0]; cf=rot20[8].r[2]; }
    auto front = [&](int frame,const V3 &fallback) { return rot20 ? rot20[frame].r[2] : fallback; };

    MakeBody(B_PELVIS, pts[LHIP], pts[RHIP], pf, 0.12f, 11.0f);
    MakeBody(B_ABDOMEN, pts[BACK1], pts[BACK2], front(6,pf), 0.12f, 7.0f);
    MakeBody(B_CHESTLOW, pts[BACK2], pts[BACK3], front(7,cf), 0.13f, 7.0f);
    MakeBody(B_CHEST, pts[BACK3], pts[NECK], cf, 0.15f, 14.0f);
    {   // the ribcage is wide: collide with a capsule from shoulder to shoulder at chest height
        V3 mid = pts[BACK3] * 0.4f + pts[NECK] * 0.6f;
        SetCapsule(B_CHEST, mid - cr * 0.10f, mid + cr * 0.10f, 0.14f);
    }
    MakeBody(B_HEAD, pts[NECK], pts[HEAD], Norm(pts[NOSE] - pts[NECK]), 0.10f, 5.0f);
    MakeBody(B_RUARM, pts[RARM], pts[RELB], front(11,cf), 0.055f, 2.2f);
    MakeBody(B_RFARM, pts[RELB], pts[RTIP], pts[RTHUMB] - pts[RHAND], 0.045f, 1.8f);
    MakeBody(B_LUARM, pts[LARM], pts[LELB], front(15,cf), 0.055f, 2.2f);
    MakeBody(B_LFARM, pts[LELB], pts[LTIP], pts[LTHUMB] - pts[LHAND], 0.045f, 1.8f);
    MakeBody(B_RTHIGH, pts[RHIP], pts[RKNEE], front(0,pf), 0.075f, 8.0f);
    MakeBody(B_RSHIN, pts[RKNEE], pts[RANKLE], front(1,pf), 0.06f, 3.5f);
    MakeBody(B_RFOOT, pts[RANKLE], pts[RTOE], rot20 ? rot20[2].r[1] : pts[RKNEE] - pts[RANKLE], 0.045f, 1.2f);
    MakeBody(B_LTHIGH, pts[LHIP], pts[LKNEE], front(3,pf), 0.075f, 8.0f);
    MakeBody(B_LSHIN, pts[LKNEE], pts[LANKLE], front(4,pf), 0.06f, 3.5f);
    MakeBody(B_LFOOT, pts[LANKLE], pts[LTOE], rot20 ? rot20[5].r[1] : pts[LKNEE] - pts[LANKLE], 0.045f, 1.2f);
}

bool Ragdoll::PoseSnap::SameBinding(const PoseSnap &other) const {
    return parent == other.parent && std::equal(std::begin(frames), std::end(frames), std::begin(other.frames));
}

bool Ragdoll::Snapshot(void *model, const V3 *dirIn, PoseSnap *out, std::string *err, bool placed) {
    if (!model) { *err = "no model frame"; return false; }
    static const char *names[] = {"r_thigh", "r_shin", "r_foot", "l_thigh", "l_shin", "l_foot", "back1", "back2", "back3",
                                  "neck", "r_shoulder", "r_arm", "r_elbow", "r_hand", "l_shoulder", "l_arm", "l_elbow", "l_hand"};
    void **f = out->frames;
    std::string prefix;
    bool checkedPrefix = false;
    for (int i = 0; i < 18; i++) {
        f[i] = mod::H->frame_find_child(mod::M, model, names[i]);
        if (!f[i] && !checkedPrefix) {
            checkedPrefix = true;
            if (const char *name = mod::FrameInfo(model).name; name && *name) prefix = std::string(name) + '.';
        }
        if (!f[i] && !prefix.empty()) f[i] = mod::H->frame_find_child(mod::M, model, (prefix + names[i]).c_str());
        if (!f[i]) { *err = std::string("joint not found: ") + names[i]; return false; }
    }
    enum { RTH, RSH, RFT, LTH, LSH, LFT, B1, B2, B3, NK, RCL, RAR, REL, RHA, LCL, LAR, LEL, LHA };
    void *pelvis = mod::H->frame_parent(mod::M, f[RTH]);
    if (!pelvis) { *err = "pelvis frame missing"; return false; }
    void *root = mod::H->frame_parent(mod::M, pelvis);
    if (!root) { *err = "root frame missing"; return false; }
    if (placed && root != model) { *err = "placed skeleton belongs to another model"; return false; }
    f[18] = pelvis;
    f[19] = root;

    V3 dir;
    if (dirIn) dir = *dirIn;
    else { const auto m = mod::WorldFrame(model); dir = {m[8], m[9], m[10]}; }
    dir.y = 0;
    V3 fwd = Norm(dir, {0, 0, 1});
    out->fwd = fwd;
    if (ReadPose(out)) return true;
    *err = "world pose unavailable";
    return false;
}

void Ragdoll::PointsFromPose(const M3 *rot, const V3 *org, V3 *pts) {
    enum { RTH, RSH, RFT, LTH, LSH, LFT, B1, B2, B3, NK, RCL, RAR, REL, RHA, LCL, LAR, LEL, LHA };
    pts[PELVIS] = org[18];
    pts[BACK1] = org[B1]; pts[BACK2] = org[B2]; pts[BACK3] = org[B3]; pts[NECK] = org[NK];
    V3 headDir = rot[NK].r[1];
    pts[HEAD] = pts[NECK] + headDir * 0.20f;
    pts[NOSE] = pts[NECK] + headDir * 0.10f + rot[NK].r[2] * 0.10f;
    auto arm = [&](int clav, int armP, int elb, int hand, int tip, int thumb, int fc, int fa, int fe, int fh) {
        pts[clav] = org[fc]; pts[armP] = org[fa]; pts[elb] = org[fe]; pts[hand] = org[fh];
        V3 fore = Norm(pts[hand] - pts[elb]);
        pts[tip] = pts[hand] + fore * 0.10f;
        pts[thumb] = pts[hand] + rot[fe].r[2] * 0.05f;
    };
    arm(RCLAV, RARM, RELB, RHAND, RTIP, RTHUMB, RCL, RAR, REL, RHA);
    arm(LCLAV, LARM, LELB, LHAND, LTIP, LTHUMB, LCL, LAR, LEL, LHA);
    auto leg = [&](int hip, int knee, int ankle, int toe, int ft, int fs, int ff) {
        pts[hip] = org[ft]; pts[knee] = org[fs]; pts[ankle] = org[ff];
        pts[toe] = pts[ankle] + rot[ff].r[2] * 0.14f - rot[ff].r[1] * 0.04f;
    };
    leg(RHIP, RKNEE, RANKLE, RTOE, RTH, RSH, RFT);
    leg(LHIP, LKNEE, LANKLE, LTOE, LTH, LSH, LFT);
}

bool Ragdoll::RebindModel(void *newModel, const PoseSnap &next, bool writePositions) {
    for (const auto &link : bones)
        if (std::find(std::begin(frames), std::end(frames), link.frame) == std::end(frames)) return false;
    for (auto &link : bones) {
        const auto index = std::find(std::begin(frames), std::end(frames), link.frame) - std::begin(frames);
        link.frame = next.frames[index];
        link.wrote = false;
    }
    std::copy(std::begin(next.frames), std::end(next.frames), frames);
    rootFrame = frames[19];
    pelvisFrame = frames[18];
    model = newModel;
    driveJointPositions = writePositions;
    headwearChecked = false;
    headwearFrame = nullptr;
    hatFit = {};
    ++poseRevision;
    restWrites = 0;
    shapeAtRest = false;
    return true;
}

bool Ragdoll::SnapshotNow(PoseSnap *out) const {
    if (!frames[18] || !frames[19]) return false;
    // The facing: the physical pelvis's forward, level (the helper points and the body frames' signs need it).
    V3 fwd = Rotate(body[B_PELVIS].q, {0, 0, 1});
    fwd.y = 0;
    fwd = Norm(fwd, initFwd);
    for (int i = 0; i < 20; i++) out->frames[i] = frames[i];
    out->fwd = fwd;
    return ReadPose(out);
}

// Which skeleton points span each body's capsule (same as in Setup).
static const int kBodyPoints[Ragdoll::BCOUNT][2] = {
    {Ragdoll::LHIP, Ragdoll::RHIP}, {Ragdoll::BACK1, Ragdoll::BACK2}, {Ragdoll::BACK2, Ragdoll::BACK3}, {Ragdoll::BACK3, Ragdoll::NECK},
    {Ragdoll::NECK, Ragdoll::HEAD}, {Ragdoll::RARM, Ragdoll::RELB}, {Ragdoll::RELB, Ragdoll::RTIP}, {Ragdoll::LARM, Ragdoll::LELB},
    {Ragdoll::LELB, Ragdoll::LTIP}, {Ragdoll::RHIP, Ragdoll::RKNEE}, {Ragdoll::RKNEE, Ragdoll::RANKLE}, {Ragdoll::RANKLE, Ragdoll::RTOE},
    {Ragdoll::LHIP, Ragdoll::LKNEE}, {Ragdoll::LKNEE, Ragdoll::LANKLE}, {Ragdoll::LANKLE, Ragdoll::LTOE}};

// Carry native translation and add relative limb motion from a valid animation interval.
// The geometry at the hit can be newer than the last complete interval.
void Ragdoll::SetMotionFrom(const V3 &rootVelocity, const V3 *prevWorld, float dt, const V3 *motionEnd) {
    if (!prevWorld || dt <= 1e-4f) {
        for (Body &b : body) b.v = rootVelocity;
        return;
    }
    V3 momentum{};
    float mass = 0;
    const V3 *end = motionEnd ? motionEnd : initPos;
    for (int b = 0; b < BCOUNT; b++) {
        int i = kBodyPoints[b][0], j = kBodyPoints[b][1];
        V3 c0 = (prevWorld[i] + prevWorld[j]) * 0.5f, c1 = (end[i] + end[j]) * 0.5f;
        V3 v = (c1 - c0) * (1.0f / dt);
        V3 a0 = Norm(prevWorld[j] - prevWorld[i]), a1 = Norm(end[j] - end[i]);
        V3 axis = Cross(a0, a1);
        float s = Len(axis), c = Dot(a0, a1);
        V3 w = s > 1e-6f ? axis * (std::atan2(s, c) / s / dt) : V3{0, 0, 0};
        const float wl = Len(w);
        if (wl > 20.0f) w = w * (20.0f / wl);
        body[b].v = v;
        body[b].w = w;
        momentum += v * SegmentMass[b];
        mass += SegmentMass[b];
    }
    // Animation can swing the limbs without giving the whole body a push. Only native locomotion supplies
    // centre-of-mass velocity. Scale relative speeds together to keep their net momentum at zero.
    const V3 mean = momentum * (1.0f / mass);
    float fastest = 12.0f;
    for (Body &b : body) {
        b.v -= mean;
        fastest = std::max(fastest, Len(b.v));
    }
    for (Body &b : body) b.v = rootVelocity + b.v * (12.0f / fastest);
}

V3 Ragdoll::ClosestToLine(const V3 &a, const V3 &b) const {
    float best = 1e30f; V3 at = origin + body[B_CHEST].x;
    for (int i = 0; i < BCOUNT; i++) {
        float s, t; V3 c1, c2;
        float d = ClosestSegSeg(AxisPoint(i, 0) + origin, AxisPoint(i, 1) + origin, a, b, &s, &t, &c1, &c2);
        if (d < best) { best = d; at = c1; }
    }
    return at;
}

bool Ragdoll::Init(void *key, void *mdl, const PoseSnap &live, std::string *err, const PoseSnap *start) {
    actor = key;
    model = mdl;
    const PoseSnap &ps = start && live.SameBinding(*start) ? *start : live;
    void *const *f = live.frames;
    enum { RTH, RSH, RFT, LTH, LSH, LFT, B1, B2, B3, NK, RCL, RAR, REL, RHA, LCL, LAR, LEL, LHA, PEL, ROOT };
    pelvisFrame = f[PEL];
    rootFrame = f[ROOT];
    for (int i = 0; i < 20; i++) frames[i] = f[i];
    if (!ReferencePose(model, &reference, err)) return false;
    Setup(ps.pts, ps.fwd, ps.rot);

    // Bone links, parent-first. Clavicles ride on the chest, hands on the forearms. The binding of each bone
    // to its body uses the initial transforms and the live skeleton.
    struct { int fi; int b; const char *name; } links[] = {
        {PEL, B_PELVIS, "pelvis"}, {B1, B_ABDOMEN, "back1"}, {B2, B_CHESTLOW, "back2"}, {B3, B_CHEST, "back3"},
        {NK, B_HEAD, "neck"}, {RCL, B_CHEST, "r_shoulder"}, {RAR, B_RUARM, "r_arm"}, {REL, B_RFARM, "r_elbow"},
        {RHA, B_RFARM, "r_hand"}, {LCL, B_CHEST, "l_shoulder"}, {LAR, B_LUARM, "l_arm"}, {LEL, B_LFARM, "l_elbow"},
        {LHA, B_LFARM, "l_hand"}, {RTH, B_RTHIGH, "r_thigh"}, {RSH, B_RSHIN, "r_shin"}, {RFT, B_RFOOT, "r_foot"},
        {LTH, B_LTHIGH, "l_thigh"}, {LSH, B_LSHIN, "l_shin"}, {LFT, B_LFOOT, "l_foot"}};
    bones.clear();
    for (auto &l : links) {
        const Body &bd = body[l.b];
        M3 rows{{Rotate(bd.q, {1, 0, 0}), Rotate(bd.q, {0, 1, 0}), Rotate(bd.q, {0, 0, 1})}};
        V3 originLocal = InvRotate(bd.q, (ps.org[l.fi] - origin) - bd.x);
        bones.push_back({f[l.fi], l.b, ps.rot[l.fi] * rows.T(), originLocal, l.name});
    }
    pelvisOffset = InvRotate(body[B_PELVIS].q, (ps.pts[PELVIS] - origin) - body[B_PELVIS].x);
    return true;
}

// ------------------------------------------------------------------ simulation

V3 Ragdoll::AxisPoint(int b, float t) const {
    const Body &bd = body[b];
    return bd.x + Rotate(bd.q, bd.a + (bd.b - bd.a) * t);
}

V3 Ragdoll::Center() const { return body[B_CHEST].x + origin; }

int Ragdoll::BulletBody(int shape) {
    if (shape >= 0 && shape < BCOUNT) return shape;
    if (shape == BCOUNT) return B_RFARM;
    if (shape == BCOUNT + 1) return B_LFARM;
    return -1;
}

bool Ragdoll::HandShape(int forearm, V3 *elbow, V3 *wrist, V3 *tip) const {
    int hand = forearm == B_LFARM ? 17 : 13;
    V3 axis = reference.rot[hand].T().Apply(Norm(reference.org[hand] - reference.org[hand - 1]));
    for (const BoneLink &link : bones) {
        if (link.frame != frames[hand]) continue;
        *elbow = body[forearm].a;
        *wrist = link.originLocal;
        *tip = *wrist + link.offset.Apply(axis) * 0.10f;
        return true;
    }
    return false;
}

void Ragdoll::BulletCapsules(MmlCapsule *caps) const {
    auto capsule = [&](int i, const V3 &a, const V3 &b, float r) {
        caps[i] = {{a.x, a.y, a.z}, {b.x, b.y, b.z}, r};
    };
    for (int b = 0; b < BCOUNT; b++) {
        V3 a, e;
        float r;
        BodyCapsule(b, &a, &e, &r);
        capsule(b, a, e, r);
    }
    // The skinned wrist can bend away from the forearm. Use its actual bound frame for the palm rather than
    // extending the sleeve in a straight line. The palm and forearm share the same rigid body.
    for (int side = 0; side < 2; side++) {
        int fore = side ? B_LFARM : B_RFARM;
        const Body &bd = body[fore];
        V3 elbow, wrist, tip;
        if (!HandShape(fore, &elbow, &wrist, &tip)) continue;
        auto world = [&](const V3 &p) { return origin + bd.x + Rotate(bd.q, p); };
        capsule(fore, world(elbow), world(wrist), bd.radius);
        capsule(BCOUNT + side, world(wrist), world(tip), PalmRadius);
    }
}

bool Ragdoll::Blast(const V3 &centre, float radius, float speed, float lift) {
    bool any = false;
    for (auto &bd : body) {
        const V3 delta=BlastVelocity(bd.x+origin,centre,radius,speed,lift);
        if (!(Dot(delta,delta)>0.f)) continue;
        bd.v += delta;
        any = true;
    }
    if (!any) return false;
    sleeping = false; sleepTimer = 0;
    velocityEdited = true;
    return true;
}

float Ragdoll::Kick(const V3 &J, const V3 &at, float whole, float radius, float maxPart, int part) {
    float M = 0;
    for (const Body &bd : body) if (bd.invMass > 0) M += 1.0f / bd.invMass;
    if (M <= 0) return 0;
    float w[BCOUNT] = {}, wsum = 0, nearestD = 1e30f;
    int nearest = 0;
    if (part >= 0 && part < BCOUNT) { w[part] = 1; wsum = 1; }
    for (int b = 0; part < 0 && b < BCOUNT; b++) {
        if (body[b].invMass <= 0) continue;
        V3 a, e;
        float r;
        BodyCapsule(b, &a, &e, &r);
        V3 ae = e - a;
        float l2 = Dot(ae, ae);
        float t = l2 > 1e-8f ? std::min(1.0f, std::max(0.0f, Dot(at - a, ae) / l2)) : 0.0f;
        float d = std::max(0.0f, Len(a + ae * t - at) - r);
        if (d < nearestD) { nearestD = d; nearest = b; }
        if (radius > 0 && d < radius) { w[b] = (1.0f - d / radius) / body[b].invMass; wsum += w[b]; }
    }
    if (wsum <= 0) { w[nearest] = 1; wsum = 1; }
    if (kickAge != age) {   // the first blow of this tick
        for (int b = 0; b < BCOUNT; b++) kickV[b] = kickW[b] = V3{0, 0, 0};
        kickAge = age;
    }
    V3 local = J * (1.0f - whole), spill{0, 0, 0};
    const float maxSpin = 2.0f * maxPart;
    float partDv = 0;
    for (int b = 0; b < BCOUNT; b++) {
        if (w[b] <= 0) continue;
        Body &bd = body[b];
        V3 Jb = local * (w[b] / wsum);
        // held to what is left of this tick's allowance for the part
        V3 total = kickV[b] + Jb * bd.invMass;
        float s = Len(total);
        if (s > maxPart) {
            V3 allowed = total * (maxPart / s);
            V3 dvKept = allowed - kickV[b];
            spill = spill + (Jb - dvKept * (1.0f / bd.invMass));
            Jb = dvKept * (1.0f / bd.invMass);
        }
        V3 dv = Jb * bd.invMass;
        if (b == part) partDv = Len(dv);
        kickV[b] = kickV[b] + dv;
        bd.v = bd.v + dv;
        // the spin of an off-centre blow, held the same way (a film's blow on a 2 kg forearm would spin it at
        // hundreds of rad/s); what is cut is spin the joints could not have passed on
        V3 spin = kickW[b] + InvInertiaWorld(bd, Cross(at - (origin + bd.x), Jb));
        float sw = Len(spin);
        if (sw > maxSpin) spin = spin * (maxSpin / sw);
        bd.w = bd.w + (spin - kickW[b]);
        kickW[b] = spin;
    }
    V3 dvAll = (J * whole + spill) * (1.0f / M);
    for (Body &bd : body) bd.v = bd.v + dvAll;
    sleeping = false; sleepTimer = 0;
    velocityEdited = true;
    return partDv;
}


// ------------------------------------------------------------------ output

void Ragdoll::Apply() {
    // The model root follows the body (under the pelvis, on the lowest point of the body): the game hangs the
    // shadow, visibility culling and its own idea of where the body is on the root, not on the bones.
    {
        V3 pel = body[B_PELVIS].x;
        float low = pel.y;
        for (int b = 0; b < BCOUNT; b++) low = std::min(low, body[b].x.y - body[b].radius);
        V3 want = origin + V3{pel.x, low, pel.z};
        void *parent = mod::H->frame_parent(mod::M, rootFrame);
        V3 local = want;
        if (parent) {
            const auto pw = mod::WorldFrame(parent);
            if (!pw) return;
            local = M3::Raw(pw.data()).Inverse().Apply(want - V3{pw[12], pw[13], pw[14]});
        }
        const float lp[3] = {local.x, local.y, local.z};
        mod::H->bone_set(mod::M, rootFrame, nullptr, lp);
        rootPos = want;
    }
    const auto rootW = mod::WorldFrame(rootFrame);
    if (!rootW) return;
    ++poseRevision;
    M3 rootRot = M3::FromWorld(rootW.data());
    const V3 rootOrigin{rootW[12], rootW[13], rootW[14]};
    struct AppliedFrame { void *frame; M3 rotation; V3 position; };
    AppliedFrame applied[19];
    size_t appliedCount = 0;
    for (auto &l : bones) {
        const Body &bd = body[l.bodyIdx];
        M3 rows{{Rotate(bd.q, {1, 0, 0}), Rotate(bd.q, {0, 1, 0}), Rotate(bd.q, {0, 0, 1})}};
        M3 w = l.offset * rows;
        w.Orthonormalize();
        void *parent = mod::H->frame_parent(mod::M, l.frame);
        M3 parentW = rootRot;
        V3 parentOrigin = rootOrigin;
        const auto known = std::find_if(applied, applied + appliedCount, [parent](auto &f) { return f.frame == parent; });
        if (known != applied + appliedCount) {
            parentW = known->rotation;
            parentOrigin = known->position;
        } else if (driveJointPositions && parent && parent != rootFrame) {
            const auto pw = mod::WorldFrame(parent);
            if (!pw) continue;
            parentW = M3::FromWorld(pw.data());
            parentOrigin = {pw[12], pw[13], pw[14]};
        }
        M3 local = w * parentW.T();
        float m[16] = {local.r[0].x, local.r[0].y, local.r[0].z, 0, local.r[1].x, local.r[1].y, local.r[1].z, 0,
                       local.r[2].x, local.r[2].y, local.r[2].z, 0, 0, 0, 0, 1};
        float lq[4];
        if (!mod::H->frame_quat_from_matrix(mod::M, m, lq)) continue;
        const V3 bodyOffset = bd.x + Rotate(bd.q, l.originLocal);
        V3 localPosition;
        const bool writePosition = driveJointPositions || l.frame == pelvisFrame;
        // Replacement skins can have a different set of local bone offsets. Map
        // both orientation and position to the same world joint on the existing rig.
        if (driveJointPositions) {
            localPosition = parentW.T().Apply((origin - parentOrigin) + bodyOffset);
        } else if (writePosition) {
            const V3 rel = (origin - rootOrigin) + (bd.x + Rotate(bd.q, pelvisOffset));
            localPosition = M3::Raw(rootW.data()).Inverse().Apply(rel);
        }
        mod::H->bone_set(mod::M, l.frame, lq, writePosition ? &localPosition.x : nullptr);
        const auto info = mod::FrameInfo(l.frame);
        for (int k = 0; k < 4; k++) l.written[k] = info.rotation[k];
        l.wrote = true;
        applied[appliedCount++] = {l.frame, w, origin + bodyOffset};
    }
    // (the bones are written through the loader's bone_set: it updates the model once after RENDER_BEGIN's mods, as
    // LS3D's Update re-skins the mesh from its joints, and keeps the pose drawn for human_get_up)
}

void Ragdoll::PhysicalPose(M3 *rot, V3 *org) const {
    for (int i = 0; i < 19; i++) { rot[i] = M3::Identity(); org[i] = origin; }
    for (const BoneLink &l : bones) {
        int fi = -1;
        for (int i = 0; i < 19; i++) if (frames[i] == l.frame) { fi = i; break; }
        if (fi < 0) continue;
        const Body &bd = body[l.bodyIdx];
        M3 rows{{Rotate(bd.q, {1, 0, 0}), Rotate(bd.q, {0, 1, 0}), Rotate(bd.q, {0, 0, 1})}};
        rot[fi] = l.offset * rows;
        rot[fi].Orthonormalize();
        org[fi] = origin + (bd.x + Rotate(bd.q, l.originLocal));
    }
}

bool Ragdoll::WritePose(void *model, void *const *f, const M3 *rot, const V3 &pelvis,
                        const V3 *rootWorldPosition) {
    void *root = f[19];
    const auto rootW = mod::WorldFrame(root);
    if (!rootW) return false;
    M3 rootRot = M3::FromWorld(rootW.data());
    MmlFramePoseWrite writes[20];
    float rotations[19][4];
    for (int i = 0; i < 19; i++) {
        void *parent = mod::H->frame_parent(mod::M, f[i]);
        M3 parentW = rootRot;
        bool known = parent == root;
        for (int j = 0; j < 19 && !known; j++) if (f[j] == parent) { parentW = rot[j]; known = true; }
        if (!known && parent) {
            const auto pw = mod::WorldFrame(parent);
            if (!pw) return false;
            parentW = M3::FromWorld(pw.data());
        }
        M3 local = rot[i] * parentW.T();
        float m[16] = {local.r[0].x, local.r[0].y, local.r[0].z, 0, local.r[1].x, local.r[1].y, local.r[1].z, 0,
                       local.r[2].x, local.r[2].y, local.r[2].z, 0, 0, 0, 0, 1};
        if (!mod::H->frame_quat_from_matrix(mod::M, m, rotations[i])) return false;
        writes[i] = {f[i], nullptr, rotations[i]};
    }
    const V3 rootOrigin = rootWorldPosition ? *rootWorldPosition : V3{rootW[12], rootW[13], rootW[14]};
    const V3 local = M3::Raw(rootW.data()).Inverse().Apply(pelvis - rootOrigin);
    const MmlVec3 position{local.x, local.y, local.z};
    writes[18].position = &position;
    if (!rootWorldPosition) return mod::H->frame_pose_batch(mod::M, model, writes, 19) != 0;
    V3 rootLocal = *rootWorldPosition;
    if (void *parent = mod::H->frame_parent(mod::M, root)) {
        const auto parentWorld = mod::WorldFrame(parent);
        if (!parentWorld) return false;
        rootLocal = M3::Raw(parentWorld.data()).Inverse().Apply(rootLocal - V3{parentWorld[12], parentWorld[13], parentWorld[14]});
    }
    const MmlVec3 rootPosition = mod::ToApi(rootLocal);
    writes[19] = {root, &rootPosition, nullptr};
    return mod::H->frame_pose_batch(mod::M, model, writes, 20) != 0;
}

bool Ragdoll::ApplyScenePose() {
    M3 rotations[19];
    V3 positions[19];
    PhysicalPose(rotations, positions);
    const V3 pelvis = body[B_PELVIS].x;
    float low = pelvis.y;
    for (const auto &part : body) low = std::min(low, part.x.y - part.radius);
    const V3 wantedRoot = origin + V3{pelvis.x, low, pelvis.z};
    if (!WritePose(model, frames, rotations, positions[18], &wantedRoot)) return false;
    rootPos = wantedRoot;
    return true;
}

void Ragdoll::PlaceFrame(void *frame, const M3 &rot, const V3 &pos) {
    M3 local = rot;
    V3 p = pos;
    if (void *parent = mod::H->frame_parent(mod::M, frame)) {
        const auto pw = mod::WorldFrame(parent);
        if (!pw) return;
        local = rot * M3::FromWorld(pw.data()).T();
        p = M3::Raw(pw.data()).Inverse().Apply(pos - V3{pw[12], pw[13], pw[14]});
    }
    float m[16] = {local.r[0].x, local.r[0].y, local.r[0].z, 0, local.r[1].x, local.r[1].y, local.r[1].z, 0,
                   local.r[2].x, local.r[2].y, local.r[2].z, 0, 0, 0, 0, 1};
    float rotation[4];
    if (!mod::H->frame_quat_from_matrix(mod::M, m, rotation)) return;
    const MmlVec3 position{p.x, p.y, p.z};
    mod::H->frame_local_write(mod::M, frame, &position, rotation);
}

std::string Ragdoll::Describe() const {
    char buf[256];
    std::string s;
    snprintf(buf, sizeof buf, "{\"sleeping\":%s,\"age\":%.2f,\"puppet\":%s,\"bodies\":[", sleeping ? "true" : "false", age,
             puppet ? "true" : "false");
    s += buf;
    for (int i = 0; i < BCOUNT; i++) {
        snprintf(buf, sizeof buf, "%s[%.3f,%.3f,%.3f]", i ? "," : "", body[i].x.x + origin.x, body[i].x.y + origin.y, body[i].x.z + origin.z);
        s += buf;
    }
    s += "]}";
    return s;
}

std::string Ragdoll::Diagnose() const {
    char buf[256];
    snprintf(buf, sizeof buf, "{\"fwd\":[%.3f,%.3f,%.3f],\"init\":[", initFwd.x, initFwd.y, initFwd.z);
    std::string s = buf;
    for (int i = 0; i < COUNT; i++) {
        snprintf(buf, sizeof buf, "%s[%.4f,%.4f,%.4f]", i ? "," : "", initPos[i].x, initPos[i].y, initPos[i].z);
        s += buf;
    }
    return s + "]}";
}

// Compares every driven frame as the engine sees it with the pose the physics asked for.
std::string Ragdoll::BoneCheck() const {
    std::string s = "{";
    char buf[256];
    for (size_t i = 0; i < bones.size(); i++) {
        const BoneLink &l = bones[i];
        const Body &bd = body[l.bodyIdx];
        const auto m = mod::WorldFrame(l.frame);
        V3 actual{m[12], m[13], m[14]};
        V3 expect = bd.x + Rotate(bd.q, l.originLocal) + origin;
        M3 rows{{Rotate(bd.q, {1, 0, 0}), Rotate(bd.q, {0, 1, 0}), Rotate(bd.q, {0, 0, 1})}};
        M3 want = l.offset * rows;
        M3 got = M3::FromWorld(m.data());
        float worst = 0;
        for (int k = 0; k < 3; k++) worst = std::max(worst, std::acos(Clamp(Dot(Norm(want.r[k]), got.r[k]), -1, 1)) / kDeg);
        snprintf(buf, sizeof buf, "%s\"%s\":[%.1f,%.1f]", i ? "," : "", l.name, Len(actual - expect) * 100.0f, worst);
        s += buf;
    }
    return s + "}";  // name: [position error cm, rotation error deg]
}


bool Ragdoll::PosePositionCurrent() const {
    // Sleeping only stops the solver. The engine can still change a model's
    // root or pelvis translation without changing any local bone rotation.
    const auto model = mod::WorldFrame(rootFrame);
    if (!model || Len(V3{model[12],model[13],model[14]}-rootPos)>.005f) return false;
    const auto pelvis = mod::WorldFrame(pelvisFrame);
    V3 offset = pelvisOffset;
    if (driveJointPositions)
        for (const auto &link : bones) if (link.frame == pelvisFrame) { offset = link.originLocal; break; }
    const V3 expected = origin + body[B_PELVIS].x + Rotate(body[B_PELVIS].q,offset);
    return pelvis && Len(V3{pelvis[12],pelvis[13],pelvis[14]}-expected)<=.008f;
}

float Ragdoll::Overwritten(const char **bone) const {
    float worst = 0;
    *bone = "";
    for (auto &l : bones) {
        if (!l.wrote) continue;
        const auto info = mod::FrameInfo(l.frame);
        const auto &q = info.rotation;
        float d = std::fabs(q[0] * l.written[0] + q[1] * l.written[1] + q[2] * l.written[2] + q[3] * l.written[3]);
        float deg = 2.0f * std::acos(Clamp(d, 0, 1)) / kDeg;
        if (deg > worst) { worst = deg; *bone = l.name; }
    }
    return worst;
}

void Ragdoll::Probe(V3 *phys, V3 *drawn, V3 *root) const {
    *phys = origin + body[B_PELVIS].x;
    const auto m = mod::WorldFrame(pelvisFrame);
    *drawn = {m[12], m[13], m[14]};
    const auto r = mod::WorldFrame(rootFrame);
    *root = {r[12], r[13], r[14]};
}
