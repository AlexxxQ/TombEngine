#pragma once

#include "Types.h"

class GameBoundingBox;
class Vector3i;
enum class WaterStatus;
struct CollisionSetupData;
struct ItemInfo;
struct LaraInfo;

namespace DirectX::SimpleMath
{
    struct Vector3;
}

struct LaraSpasmState
{
    int HitFrame = 0;
    int HitDirection = 0;
    int LastContactTick = NO_VALUE;
    int DamageSource = NO_VALUE;
    int DamageTick = NO_VALUE;
};

bool IsLaraSpasmEnabled(WaterStatus status);
void ConfigureLaraCrawlSpasm(const ItemInfo& item, CollisionSetupData& setup);
void ConfigureLaraVehicleSpasm(const ItemInfo& item, const LaraInfo& player, CollisionSetupData& setup);
void CancelLaraSpasmOnMove(LaraInfo& player, CollisionSetupData& setup);
void ClearLaraSpasm(LaraInfo& player);
void ClearLaraSpasmDirection(LaraInfo& player);
void ResetLaraSpasm(LaraInfo& player);
void RestoreLaraSpasm(LaraInfo& player, int hitDirection, int hitFrame);

int SetLaraSpasmDamageSource(const ItemInfo& source);
void RestoreLaraSpasmDamageSource(int previousSource);
void RecordLaraSpasmDamage(ItemInfo& item, int damage);

void PrepareLaraSpasmCollision(const ItemInfo& item, LaraInfo& player, CollisionSetupData& setup);
LaraInfo* GetLaraContactSpasmTarget(LaraInfo* player, const GameBoundingBox& bounds, bool enabled, bool hardPush);
void ApplyLaraPushSpasm(const ItemInfo& source, ItemInfo& item, LaraInfo* player,
    const GameBoundingBox& bounds, const Vector3i& deltaPos, bool blockedByRoom);
void FinishLaraSpasmCollision(ItemInfo& item, LaraInfo& player, const CollisionSetupData& setup);

DirectX::SimpleMath::Vector3 GetLaraSpasmBoundsCenter(const ItemInfo& item);
