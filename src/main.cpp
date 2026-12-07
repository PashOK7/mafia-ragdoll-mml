// The mod's entry: the loader's host table kept, the ragdolls started and stopped, the events and commands wired.
//
// Events: EXPLOSION (a blast throws the bodies near it), MISSION_TICK (the ragdolls' tick, after the game's world moved), RENDER_BEGIN (the bones written over the
// game's animation), HUMAN_HIT and PEDESTRIAN_HIT (a death, a knock-down, a bullet's push), ACTOR_DESTROYED,
// MISSION_CLOSE, GAME_LOADED, CONFIG_CHANGED (the settings, from config.json or the game's Options > Mods).
// Commands (the bridge's `ragdoll.<name>`): state, start {actor | pedestrian}, drop {actor | pedestrian}, jolt, knock,
// camera.
#include <windows.h>
#include <array>
#include <cstdarg>
#include <cstdio>
#include <string>
#include <string_view>
#include "core.h"
#include "dropped_items.h"
#include "ground_trace.h"
#include "model_physics.h"
#include "headwear.h"
#include "dogs.h"
#include "ragcam.h"
#include "mml/mml.h"
#include "mod.h"

namespace mod {
const MmlHost *H;
MmlMod *M;

void Log(const char *fmt, ...) {
    char line[1024];
    va_list ap;
    va_start(ap, fmt);
    vsnprintf(line, sizeof line, fmt, ap);
    va_end(ap);
    H->log(M, MML_LOG_INFO, "%s", line);
}
void Warn(const char *fmt, ...) {
    char line[1024];
    va_list ap;
    va_start(ap, fmt);
    vsnprintf(line, sizeof line, fmt, ap);
    va_end(ap);
    H->log(M, MML_LOG_WARN, "%s", line);
}
void Reply(MmlReply *r, const std::string &text) { H->reply_append(r, text.c_str(), text.size()); }
} // namespace mod

using namespace mod;

namespace {

constexpr const char *kCasingCubeKey = "Ctrl+Shift+F9";

void SpawnCasingCube(void *) {
    if (H->mission_state() != MML_MISSION_RUNNING) return;
    float eye[3], look[3], side[3];
    if (!H->camera_ray(M, 400.f, 300.f, eye, look) || !H->camera_ray(M, 600.f, 300.f, eye, side)) {
        Warn("casing cube: no world camera");
        return;
    }

    const V3 forward{look[0], look[1], look[2]};
    const V3 sideRay{side[0], side[1], side[2]};
    const V3 right = Norm(sideRay - forward * Dot(sideRay, forward), {});
    if (Len(right) == 0.f) return;
    const V3 up = Cross(forward, right);
    const V3 centre = V3{eye[0], eye[1], eye[2]} + forward * 3.f;

    constexpr int sideCells = 4;
    constexpr int halfCells = sideCells * sideCells * sideCells / 2;
    // Leave room for the original brass casing at the edges of the 20 cm cube.
    constexpr float coordinates[sideCells] = {-.082f, -.082f / 3.f, .082f / 3.f, .082f};
    std::array<MmlVec3, 50> positions;
    for (int i = 0; i < static_cast<int>(positions.size()) / 2; ++i) {
        // A stride coprime to halfCells spreads the occupied pairs through all four layers.
        const int cell = (i * 13) % halfCells;
        const V3 offset = right * coordinates[cell % sideCells]
                        + up * coordinates[(cell / sideCells) % sideCells]
                        + forward * coordinates[cell / (sideCells * sideCells)];
        positions[2*i] = ToApi(centre + offset);
        positions[2*i + 1] = ToApi(centre - offset);
    }
    if (!H->prop_spawn_casings(M, positions.data(), static_cast<int>(positions.size()))) {
        Warn("casing cube: the debris provider could not create the batch here");
        return;
    }
    Log("casing cube: 50 brass casings at %.4f, %.4f, %.4f", centre.x, centre.y, centre.z);
}

void OnEvent(const MmlEvent *ev, void *) {
    const bool loading = H->mission_state() == MML_MISSION_LOADING;
    switch (ev->type) {
    case MML_EVENT_MISSION_OPEN: headwear::Prepare(); break;
    case MML_EVENT_MISSION_TICK: if (!loading) core::Tick(ev->dt); break;
    case MML_EVENT_RENDER_BEGIN:
        if (ev->world && !loading) {
            core::Render();
            dogs::DrawPose();
        }
        break;
    case MML_EVENT_RENDER_END: dogs::RestorePose(); core::RenderEnd(); break;
    case MML_EVENT_RENDER_WORLD: if (ev->world && !loading) core::Rendered(); break;
    case MML_EVENT_HUMAN_HIT:
    case MML_EVENT_PEDESTRIAN_HIT: if (!loading) core::OnHit(*ev); break;
    case MML_EVENT_BULLET_HIT: if (!loading && ev->bullet) dogs::Bullet(*ev->bullet); break;
    case MML_EVENT_DOG_HIT: if (!loading && ev->dog_hit) dogs::OnHit(ev->actor, *ev->dog_hit); break;
    case MML_EVENT_TRANSPORT_OCCUPANT_KILL:
    case MML_EVENT_TRANSPORT_SHOT:
    case MML_EVENT_TRAFFIC_DRIVER_CLONE: core::OnTransportModel(*ev); break;
    case MML_EVENT_ACTOR_DESTROYED: core::OnActorDestroyed(ev->actor); break;
    case MML_EVENT_EXPLOSION: if (ev->explosion && !loading) core::OnExplosion(*ev->explosion); break;
    case MML_EVENT_CAR_EXPLODED: if (!loading) core::OnCarExploded(ev->actor); break;
    case MML_EVENT_MISSION_CLOSE: core::OnWorldReset("mission close"); break;
    case MML_EVENT_GAME_SAVING: dogs::Save(); break;
    case MML_EVENT_GAME_LOADED:
        core::OnWorldReset("game loaded");
        dogs::Load();
        break;
    case MML_EVENT_CONFIG_CHANGED: core::Settings(); break;
    default: break;
    }
}

// the first "0x..." of a command's json: the actor or pedestrian it names
std::string Address(const char *args) {
    const char *p = args ? strstr(args, "0x") : nullptr;
    if (!p) return "";
    const char *e = p + 2;
    while ((*e >= '0' && *e <= '9') || (*e >= 'a' && *e <= 'f') || (*e >= 'A' && *e <= 'F')) e++;
    return std::string(p, e);
}

int Command(const char *args, MmlReply *r, void *user) {
    const char *name = static_cast<const char *>(user);
    if (!strcmp(name, "state")) { Reply(r, core::State()); return 0; }
    if (!strcmp(name, "dogs")) { Reply(r, dogs::State()); return 0; }
    if (!strcmp(name, "dropped_items")) { Reply(r, dropped_items::State()); return 0; }
    if (!strcmp(name, "model_physics")) { Reply(r, model_physics::State()); return 0; }
    if (!strcmp(name, "rigid_diagnostics")) { Reply(r, jolt_world::RigidTraceState()); return 0; }
    if (!strcmp(name, "static_floor")) {
        V3 at{};
        const char *point = args ? strchr(args, '[') : nullptr;
        if (!point || sscanf(point, "[ %f , %f , %f ]", &at.x, &at.y, &at.z) != 3 ||
            !std::isfinite(at.x) || !std::isfinite(at.y) || !std::isfinite(at.z) || !jolt_world::Running()) {
            H->reply_error(r, "expected a world point in a running solver");
            return 1;
        }
        const auto native = ground_trace::NativeFloor(at, at - V3{0, 20, 0});
        const auto solver = ground_trace::SolverFloor(at, at - V3{0, 20, 0});
        const auto height = [](const auto &hit) { return hit.found ? Fmt("%.6f", hit.point.y) : std::string("null"); };
        Reply(r, Fmt("{\"native\":%s,\"solver\":%s,\"solver_body\":%u,\"solver_normal_y\":%.6f}",
                     height(native).c_str(), height(solver).c_str(), solver.bodyOrFlags, solver.normal.y));
        return 0;
    }
    if (!strcmp(name, "camera")) { Reply(r, ragcam::State()); return 0; }
    bool ok = false;
    const bool address = !strcmp(name, "start") || !strcmp(name, "drop") || !strcmp(name, "inspect") ||
                         !strcmp(name, "handover") || !strcmp(name, "trajectory") || !strcmp(name, "vehicle") ||
                         !strcmp(name, "railtrace");
    std::string out = core::Exec(name, address ? Address(args) : std::string(args ? args : ""), &ok);
    if (!ok) { H->reply_error(r, out.c_str()); return 1; }
    Reply(r, out);
    return 0;
}

} // namespace

MML_EXPORT uint32_t mml_mod_api(void) { return MML_API_VERSION; }

MML_EXPORT int mml_mod_load(const MmlHost *host, MmlMod *m) {
    H = host;
    M = m;
    if (!MML_HAS(H, scene_ready)) {
        H->log(M, MML_LOG_ERROR, "this loader is too old for the ragdolls (no scene_ready: MafiaModLoader of 2026-10-22 or newer)");
        return 1;
    }
    if (!MML_HAS(H, car_entry_cancel) || !H->car_interaction_hook || !H->car_entry_can ||
        !H->car_entry_resume || !H->car_pull_occupant || !H->car_entry_reserved || !H->car_entry_cancel) {
        H->log(M, MML_LOG_ERROR, "ragdoll requires a MafiaModLoader build with the car interaction SDK");
        return 1;
    }
    if (!MML_HAS(H, blood_impact) || !H->dog_state || !H->dog_ai_filter || !H->dog_place || !H->dog_resume ||
        !H->dog_bullet_hit || !H->blood_impact || !H->projectile_trace || !H->transport_occupant_flags || !H->railway_carriage_at ||
        !H->railway_carriage_frame || !H->railway_cabin_ray || !H->railway_passenger || !H->railway_set_passenger) {
        H->log(M, MML_LOG_ERROR, "ragdoll requires a MafiaModLoader build with the transport and railway SDK");
        return 1;
    }
    if (!MML_HAS(H, railway_motion_state) || !H->actor_state || !H->actor_world_position || !H->human_motion_state ||
        !H->human_clear_fall_speed || !H->pedestrian_state || !H->pedestrian_sync_frame_position || !H->car_dynamics ||
        !H->car_add_velocity || !H->car_wheel_index || !H->actors_list || !H->frame_world_to_parent ||
        !H->prop_disable_shadow_receivers || !H->railway_motion_state) {
        H->log(M, MML_LOG_ERROR, "ragdoll requires a MafiaModLoader build with the native motion SDK");
        return 1;
    }
    if (!MML_HAS(H, frame_pose_batch) || !H->frame_info || !H->frame_find_child || !H->frame_children ||
        !H->frame_local_scale || !H->frame_quat_from_matrix || !H->frame_pose_batch) {
        H->log(M, MML_LOG_ERROR, "ragdoll requires a MafiaModLoader build with the frame tree and pose batch SDK");
        return 1;
    }
    if (!MML_HAS(H, actor_sync_frame_position) || !H->road_car_flags || !H->road_seats || !H->road_seat_of ||
        !H->road_seat_attach || !H->road_seat_move || !H->road_seat_detach || !H->actor_sync_frame_position) {
        H->log(M, MML_LOG_ERROR, "ragdoll requires a MafiaModLoader build with the road seat SDK");
        return 1;
    }
    if (!MML_HAS(H, ped_motion_provider) || !H->ped_motion_provider) {
        H->log(M, MML_LOG_ERROR, "ragdoll requires a MafiaModLoader build with the pedestrian motion SDK");
        return 1;
    }
    if (!MML_HAS(H, frame_view_on) || !H->frame_parent || !H->frame_local_pose || !H->frame_local_write ||
        !H->frame_refresh || !H->frame_is_on || !H->frame_set_on) {
        H->log(M, MML_LOG_ERROR, "ragdoll requires a MafiaModLoader build with the frame SDK");
        return 1;
    }
    const std::string_view build = H->game_build();
    if (build != "1.0" && build != "1.2") {
        H->log(M, MML_LOG_ERROR, "ragdoll requires Mafia 1.0 or 1.2");
        return 1;
    }
    if (!H->subscribe(M, MML_EVENT_TRANSPORT_OCCUPANT_KILL, OnEvent, nullptr) ||
        !H->subscribe(M, MML_EVENT_TRANSPORT_SHOT, OnEvent, nullptr) ||
        !H->subscribe(M, MML_EVENT_TRAFFIC_DRIVER_CLONE, OnEvent, nullptr) ||
        !H->subscribe(M, MML_EVENT_DOG_HIT, OnEvent, nullptr)) {
        H->log(M, MML_LOG_ERROR, "the loader could not install native transport or dog events");
        return 1;
    }
    for (MmlEventType t : {MML_EVENT_MISSION_TICK, MML_EVENT_RENDER_BEGIN, MML_EVENT_RENDER_WORLD, MML_EVENT_RENDER_END,
                           MML_EVENT_HUMAN_HIT, MML_EVENT_PEDESTRIAN_HIT, MML_EVENT_BULLET_HIT,
                           MML_EVENT_ACTOR_DESTROYED, MML_EVENT_MISSION_OPEN, MML_EVENT_MISSION_CLOSE,
                           MML_EVENT_GAME_SAVING, MML_EVENT_GAME_LOADED,
                           MML_EVENT_CONFIG_CHANGED, MML_EVENT_EXPLOSION, MML_EVENT_CAR_EXPLODED})
        H->subscribe(M, t, OnEvent, nullptr);
    static const char *const kCommands[][2] = {
        {"state", "the ragdolls: each one's actor, kind, age, pelvis; the people tracked, the world, the counts"},
        {"dogs", "tracked dogs and the current centre and age of each simulated quadruped"},
        {"dropped_items", "native dropped items simulated by Jolt and their ragdoll contacts"},
        {"model_physics", "model prop readiness and the latest projectile trace"},
        {"static_floor", "read-only native and solver floor below {at: [x,y,z]}"},
        {"start", "a ragdoll on someone alive (a puppet), by his address: {\"actor\": \"0x...\"} or {\"pedestrian\": \"0x...\"}"},
        {"drop", "the ragdoll taken off someone (a living one gets up): {\"actor\": \"0x...\"}"},
        {"jolt", "the rigid-body world and the ragdolls' bodies, described"},
        {"rigid_diagnostics", "bounded numerical diagnostics for loose Jolt bodies"},
        {"inspect", "read-only physics joints, initial pose and render errors: {actor | pedestrian: 0x...}"},
        {"handover", "retained car-contact poses for 3.5 s; stages 1/2 tick apply, 3/4 render apply, 5 world drawn: {actor | pedestrian}"},
        {"trajectory", "last car contact or {pedestrian: 0x...}; native, physics and drawn pose samples including failed ragdolls"},
        {"railtrace", "recent railway passenger physics steps in carriage coordinates, optionally {model: 0x...}"},
        {"vehicle", "read-only physical car shape: current car or {car: 0x...}"},
        {"knock", "the knock-downs by bodies: the last decisions"},
        {"dodge", "diagnostic A/B for this load only: {mode: native | fixed}; retains ragdoll physics"},
        {"camera", "the ragdoll camera: following the player's body or not, its orbit, the frames drawn from it"},
    };
    for (auto &c : kCommands) H->command(M, c[0], c[1], Command, const_cast<char *>(c[0]));
    if (!core::Start()) return 1;
    if (MML_HAS(H, ragdoll_grip_provider) && !H->ragdoll_grip_provider(M, core::Grip, nullptr))
        Warn("ragdoll grip service already has a provider");
    if (MML_HAS(H, prop_spawn_casings) && H->prop_spawn_casings && H->camera_ray &&
        !H->hotkey(M, kCasingCubeKey, SpawnCasingCube, nullptr))
        Warn("could not register the casing cube hotkey %s", kCasingCubeKey);
    Log("ragdoll: loaded (game %s)", H->game_build());
    return 0;
}

MML_EXPORT void mml_mod_unload(MmlMod *) { core::Stop(); }
