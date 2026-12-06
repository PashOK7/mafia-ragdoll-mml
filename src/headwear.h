#pragma once
#include <span>
#include <cstdint>
struct MmlPedestrian;
struct V3;
class Ragdoll;
namespace JPH { class BodyID; }
namespace headwear {
void Prepare();
void Tick(std::span<const MmlPedestrian> pedestrians);
void Advance(Ragdoll &body,float dt);
void FinishStep();
void Sync(float dt);
bool Near(V3 point);
void ApplyAirDrag(float dt);
bool OwnsBody(uint32_t body);
bool OwnsVisual(void *visual);
bool ReleasingFrom(uint32_t body,uint32_t wearerGroup);
void BodyContact(uint32_t propBody);
void FlightContact(uint32_t body,const JPH::BodyID &other,unsigned layer,V3 point,V3 normal,float approach);
void Reset();
}
