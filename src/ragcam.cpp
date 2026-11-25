// The ragdoll camera (ragcam.h).
#include "ragcam.h"
#include <windows.h>
#include <algorithm>
#include <cmath>
#include "fmt.h"
#include "mod.h"

using namespace mod;

namespace ragcam {
namespace {

constexpr float kRad = 0.01745329f;
constexpr float kNotch = 0.87f;          // the distance times this per wheel notch forward (nearer)
constexpr float kCountsPerAim = 400.0f;  // an "Aim X" of 1.0 for a frame is 400 of the mouse's counts
constexpr float kCountsPerNotch = 120;   // a wheel notch: 120 counts on the mouse's z axis (read 0.3 of Cycle Up a notch)
constexpr int kDesktopCameraPriority = 0;

struct Config {
    bool on = true;
    float look = 0.12f;    // degrees the camera turns per count of the mouse
    float nearest = 1.2f;  // m: the nearest the wheel brings it
    float furthest = 12;   // m: the furthest
    float follow = 0.06f;  // s: how softly it follows the body (0: rigidly)
    float blend = 0.6f;    // s: back into the game's camera once he is up (0: at once)
    float start = 3;       // wheel notches further than the game's camera it starts at (negative: nearer)
} g_cfg;

int g_slotX = -1, g_slotY = -1, g_slotUp = -1, g_slotDown = -1;
bool g_want;               // a target was given this tick
V3 g_target;               // the point circled (world)
enum class CameraApi { None, Legacy, Provider };
CameraApi g_cameraApi;
bool g_have;               // the orbit is set up (from the game's camera's place)
bool g_captured;           // the mouse's actions kept from the game
V3 g_smooth;               // the point followed, softened
float g_yaw, g_pitch, g_dist;
V3 g_lastEye, g_lastFwd;
double g_blendUntil, g_last;
float g_blendDuration;
LARGE_INTEGER g_freq;
unsigned g_frames, g_walls;
float g_wheelSeen;         // the last wheel's value read (the state shows it)

double Now() {
    LARGE_INTEGER ticks;
    QueryPerformanceCounter(&ticks);
    return static_cast<double>(ticks.QuadPart) / g_freq.QuadPart;
}

void Capture(bool on) {
    if (on == g_captured || g_cameraApi == CameraApi::None) return;
    const auto capture = g_cameraApi == CameraApi::Provider ? H->camera_action_capture : H->action_capture;
    for (int s : {g_slotX, g_slotY, g_slotUp, g_slotDown})
        if (s >= 0) capture(M, s, on ? 1 : 0);
    g_captured = on;
}

V3 Forward() {
    float cp = std::cos(g_pitch);
    return {std::sin(g_yaw) * cp, std::sin(g_pitch), std::cos(g_yaw) * cp};
}

void Begin(const MmlViewCamera *c) {
    V3 eye{c->world[12], c->world[13], c->world[14]}, d = g_target - eye;
    float l = Len(d);
    if (l < 1e-3f) { d = {c->world[8], c->world[9], c->world[10]}; l = 1; }
    g_dist = std::clamp(l * std::pow(kNotch, -g_cfg.start), g_cfg.nearest, g_cfg.furthest);
    g_yaw = std::atan2(d.x, d.z);
    g_pitch = std::clamp(std::asin(std::clamp(d.y / l, -1.0f, 1.0f)), -80.0f * kRad, 60.0f * kRad);
    g_smooth = g_target;
    g_have = true;
}

// The orbit's pose this frame: turned by the mouse, the wheel's distance, kept out of walls.
void Orbit(float dt, V3 *eye, V3 *fwd) {
    float mx = g_slotX >= 0 ? H->action_held(g_slotX) * kCountsPerAim : 0;
    float my = g_slotY >= 0 ? H->action_held(g_slotY) * kCountsPerAim : 0;
    float up = g_slotUp >= 0 ? H->action_held(g_slotUp) : 0, down = g_slotDown >= 0 ? H->action_held(g_slotDown) : 0;
    float wheel = (up - down) * kCountsPerAim / kCountsPerNotch;   // notches, up (away) positive
    if (wheel != 0) g_wheelSeen = up - down;
    g_yaw += mx * g_cfg.look * kRad;
    g_pitch = std::clamp(g_pitch - my * g_cfg.look * kRad, -80.0f * kRad, 60.0f * kRad);
    if (wheel != 0) g_dist = std::clamp(g_dist * std::pow(kNotch, wheel), g_cfg.nearest, g_cfg.furthest);
    float k = g_cfg.follow > 1e-3f ? 1.0f - std::exp(-dt / g_cfg.follow) : 1.0f;
    g_smooth = g_smooth + (g_target - g_smooth) * k;
    V3 f = Forward();
    V3 e = g_smooth - f * g_dist;
    // out of walls and cars: the game's collision (the static world and the moving objects but people) from just off
    // the body towards the camera; stopped short of what it meets (a body behind a car was looked at through it)
    V3 from = g_smooth - f * 0.4f;
    MmlHit hit{};
    hit.size = sizeof hit;
    const float a[3] = {from.x, from.y, from.z}, b[3] = {e.x, e.y, e.z};
    if (g_dist > 0.6f && H->world_ray(M, a, b, MML_WORLD_ALL | MML_WORLD_NO_PEOPLE, H->human_player(M), &hit)) {
        V3 h{hit.pos[0], hit.pos[1], hit.pos[2]};
        e = g_smooth - f * std::max(0.6f, Len(h - g_smooth) - 0.25f);
        g_walls++;
    }
    *eye = e;
    *fwd = f;
}

int View(MmlViewCamera *c, void *) {
    if (H->mission_state() == MML_MISSION_LOADING) return 0;
    const double now = Now();
    const float dt = static_cast<float>(std::clamp(now - g_last, 0.0, 0.1));
    g_last = now;
    V3 eye, fwd;
    if (g_want) {
        if (!g_have) Begin(c);
        Orbit(dt, &eye, &fwd);
        g_lastEye = eye;
        g_lastFwd = fwd;
    } else if (g_have && now < g_blendUntil) {
        // from where the orbit left off into the game's camera, eased
        float s = std::clamp(1.0f - static_cast<float>(g_blendUntil - now) / g_blendDuration, 0.0f, 1.0f);
        s = s * s * (3 - 2 * s);
        V3 ge{c->world[12], c->world[13], c->world[14]}, gf{c->world[8], c->world[9], c->world[10]};
        eye = g_lastEye + (ge - g_lastEye) * s;
        fwd = Norm(g_lastFwd + (gf - g_lastFwd) * s, gf);
    } else {
        g_have = false;
        return 0;
    }
    // forward and a world up: the host makes right and up orthonormal from them
    c->world[8] = fwd.x; c->world[9] = fwd.y; c->world[10] = fwd.z;
    c->world[12] = eye.x; c->world[13] = eye.y; c->world[14] = eye.z;
    c->world[4] = 0; c->world[5] = 1; c->world[6] = 0;
    c->flags |= MML_VIEW_OWN_SECTOR;   // (the room looked up at the new eye)
    g_frames++;
    return 1;
}

void TakeCamera() {
    if (g_cameraApi != CameraApi::None) return;
    if (MML_HAS(H, camera_action_capture) && H->camera_action_capture && H->camera_provider) {
        if (H->camera_provider(M, kDesktopCameraPriority, View, nullptr)) g_cameraApi = CameraApi::Provider;
    } else if (H->camera_override(M, View, nullptr)) {
        g_cameraApi = CameraApi::Legacy;
    }
}

void ReleaseCamera() {
    Capture(false);
    if (g_cameraApi == CameraApi::Provider) H->camera_provider(M, 0, nullptr, nullptr);
    if (g_cameraApi == CameraApi::Legacy) H->camera_override(M, nullptr, nullptr);
    g_cameraApi = CameraApi::None;
    g_have = false;
    g_blendUntil = 0;
}

} // namespace

void Settings() {
    auto num = [](const char *k, float def) { return static_cast<float>(H->config_number(M, k, def)); };
    Config d;
    g_cfg.on = H->config_number(M, "ragcam.on", d.on ? 1 : 0) != 0;
    g_cfg.look = num("ragcam.look", d.look);
    g_cfg.nearest = num("ragcam.near", d.nearest);
    g_cfg.furthest = std::max(num("ragcam.far", d.furthest), g_cfg.nearest);
    g_cfg.follow = num("ragcam.follow", d.follow);
    g_cfg.blend = num("ragcam.blend", d.blend);
    g_cfg.start = num("ragcam.start", d.start);
    if (g_slotX < 0) {
        g_slotX = H->action_slot("Aim X");
        g_slotY = H->action_slot("Aim Y");
        g_slotUp = H->action_slot("Cycle Up");
        g_slotDown = H->action_slot("Cycle Down");
        QueryPerformanceFrequency(&g_freq);
        g_last = Now();
    }
}

void Follow(const V3 *target) {
    bool want = target && g_cfg.on;
    if (want) {
        if (!g_want) {
            g_blendUntil = 0;
            g_last = Now();
            TakeCamera();
            Capture(true);
        }
        g_target = *target;
    } else if (g_want) {
        Capture(false);
        // The transition ends even if a higher-priority camera keeps View from running.
        g_blendDuration = g_cfg.blend;
        g_blendUntil = g_have && g_blendDuration > 0 ? Now() + g_blendDuration : 0;
    }
    g_want = want;
    if (!g_want && g_cameraApi != CameraApi::None && (!g_blendUntil || Now() >= g_blendUntil))
        ReleaseCamera();
}

void Stop() {
    ReleaseCamera();
    g_want = false;
}

std::string State() {
    const char *api = g_cameraApi == CameraApi::Provider ? "provider" : g_cameraApi == CameraApi::Legacy ? "legacy" : "none";
    return Fmt("{\"on\":%s,\"following\":%s,\"blending\":%s,\"overriding\":%s,\"api\":\"%s\",\"frames\":%u,\"walls\":%u,\"yaw\":%.1f,"
               "\"pitch\":%.1f,\"distance\":%.2f,\"wheel_seen\":%.3f}",
               g_cfg.on ? "true" : "false", g_want ? "true" : "false",
               (!g_want && g_blendUntil && Now() < g_blendUntil) ? "true" : "false",
               g_cameraApi != CameraApi::None ? "true" : "false", api,
               g_frames, g_walls, g_yaw / kRad, g_pitch / kRad, g_dist, g_wheelSeen);
}

} // namespace ragcam
