#pragma once
#include "mathx.h"
#include <cstdint>
#include <string>

namespace dropped_items {
void Read();
bool OwnsVisual(void *visual);
void Prepare(const V3 &player, float dt);
void Sync();
void Reset();
void Contact(uint32_t body);
std::string State();
}
