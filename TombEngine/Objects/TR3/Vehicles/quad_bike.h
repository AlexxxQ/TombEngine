#pragma once
#include "Objects/Utils/VehicleHelpers.h"

struct CollisionInfo;
struct ItemInfo;

namespace TEN::Entities::Vehicles
{
	void InitializeQuadBike(short itemNumber);
    inline constexpr auto QBIKE_ANIM_HIT_FRONT = 11;
    inline constexpr auto QBIKE_ANIM_HIT_BACK = 12;
    inline constexpr auto QBIKE_ANIM_HIT_RIGHT = 13;
    inline constexpr auto QBIKE_ANIM_HIT_LEFT = 14;

    bool IsQuadBikeSpasmBlocked(int state);

	void QuadBikePlayerCollision(short itemNumber, ItemInfo* laraItem, CollisionInfo* coll);
	void DoQuadBikeMount(ItemInfo* quadBikeItem, ItemInfo* laraItem, VehicleMountType mountType);

	bool QuadBikeControl(ItemInfo* laraItem, CollisionInfo* coll);
}
