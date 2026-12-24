#pragma once
#include "Objects/Utils/VehicleHelpers.h"

struct CollisionInfo;
struct ItemInfo;

namespace TEN::Entities::Vehicles
{
	void InitializeMotorbike(short itemNumber);
    inline constexpr auto MOTORBIKE_ANIM_FRONT_HIT = 11;
    inline constexpr auto MOTORBIKE_ANIM_BACK_HIT = 12;
    inline constexpr auto MOTORBIKE_ANIM_LEFT_HIT = 13;
    inline constexpr auto MOTORBIKE_ANIM_RIGHT_HIT = 14;

    bool IsMotorbikeSpasmBlocked(int state);

	void MotorbikePlayerCollision(short itemNumber, ItemInfo* laraItem, CollisionInfo* coll);
	void DoMotorbikeMount(ItemInfo* motorbikeItem, ItemInfo* laraItem, VehicleMountType mountType);

	bool MotorbikeControl(ItemInfo* laraItem, CollisionInfo* coll);
}
