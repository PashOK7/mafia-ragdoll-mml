#pragma once
#include "mathx.h"
#include <cstdint>
#include <string>

namespace dropped_items {
struct ContactSample {
    uint64_t step = 0;
    uintptr_t actor = 0;
    uint32_t limb = 0, limbShape = 0, weaponShape = 0;
    float depth = 0, closingSpeed = 0;
    V3 weapon{}, limbCentre{}, point{}, normal{};
};

void Read();
bool OwnsVisual(void *visual);
void Prepare(const V3 &player, float dt);
void Sync();
void Reset();
void Contact(uint32_t body);
void TraceContact(uint32_t body, const ContactSample &sample);
std::string State();
}
