#pragma once
#include "Objects/Utils/VehicleHelpers.h"

struct CollisionInfo;
struct ItemInfo;

namespace TEN::Entities::Vehicles
{
	KayakInfo* GetKayakInfo(ItemInfo* kayakItem);
	void InitializeKayak(short itemNumber);
    inline constexpr auto KAYAK_ANIM_HIT_BACK = 10;
    inline constexpr auto KAYAK_ANIM_HIT_FRONT = 11;
    inline constexpr auto KAYAK_ANIM_HIT_RIGHT = 12;
    inline constexpr auto KAYAK_ANIM_HIT_LEFT = 29;

    bool IsKayakSpasmBlocked(int state);

	void KayakPlayerCollision(short itemNumber, ItemInfo* laraItem, CollisionInfo* coll);
	void DoKayakMount(ItemInfo* kayakItem, ItemInfo* laraItem, VehicleMountType mountType);

	void KayakPaddleTake(KayakInfo* kayak, ItemInfo* laraItem);
	void KayakPaddlePut(KayakInfo* kayak, ItemInfo* laraItem);

	void KayakDoRipple(ItemInfo* kayakItem, int xOffset, int zOffset);

	int  KayakGetCollisionAnimation(ItemInfo* kayakItem, int xDiff, int zDiff);
	int  KayakDoDynamics(int height, int verticalVelocity, int* y);
	void KayakDoCurrent(ItemInfo* kayakItem, ItemInfo* laraItem);
	bool KayakCanGetOut(ItemInfo* kayakItem, int dir);
	int  KayakDoShift(ItemInfo* kayakItem, Vector3i* pos, Vector3i* old);
	void KayakToBackground(ItemInfo* kayakItem, ItemInfo* laraItem);
	void KayakUserInput(ItemInfo* kayakItem, ItemInfo* laraItem);
	void KayakToItemCollision(ItemInfo* kayakItem, ItemInfo* laraItem);
	void KayakLaraRapidsDrown(ItemInfo* laraItem);
	bool KayakControl(ItemInfo* laraItem);
	void KayakItemControl(short itemNumber);
}
