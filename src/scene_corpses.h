#pragma once

#include "mml/mml.h"
#include "ragdoll.h"

namespace scene_corpses {
using Adopt = bool (*)(void *, const MmlActorState &, const Ragdoll::PoseSnap &);

void Scan(const V3 &position, float radius, Adopt adopt);
bool Owns(const Ragdoll &body);
bool Apply(Ragdoll &body);
void Release(const Ragdoll &body, bool restore);
void Forget(void *actor);
void Reset();
} // namespace scene_corpses
