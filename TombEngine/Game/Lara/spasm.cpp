#include "framework.h"
#include "Game/Lara/spasm.h"

#include "Game/Animation/Animation.h"
#include "Game/collision/collide_room.h"
#include "Game/control/control.h"
#include "Game/items.h"
#include "Game/Lara/lara.h"
#include "Game/Lara/lara_helpers.h"
#include "Objects/TR2/Vehicles/skidoo.h"
#include "Objects/TR3/Vehicles/kayak.h"
#include "Objects/TR3/Vehicles/quad_bike.h"
#include "Objects/TR3/Vehicles/upv.h"
#include "Objects/TR4/Vehicles/motorbike.h"
#include "Renderer/Renderer.h"
#include "Scripting/Include/Flow/ScriptInterfaceFlowHandler.h"
#include "Specific/Input/Input.h"
#include "Specific/level.h"
#include "Specific/trutils.h"

using namespace TEN::Animation;
using namespace TEN::Input;
using namespace TEN::Math;
using namespace TEN::Renderer;
using namespace TEN::Utils;

constexpr auto SPASM_CONTACT_GRACE_TICKS = 2;
static int CurrentCreatureDamageSource = NO_VALUE;

struct LaraSpasmAnimation
{
    GAME_OBJECT_ID ObjectID;
    int Number;
};

static bool IsLaraCrouchTransition(const ItemInfo& item)
{
    const auto& animation = item.Animation;
    return animation.AnimObjectID == ID_LARA &&
        (animation.AnimNumber == LA_STAND_TO_CROUCH_START ||
            animation.AnimNumber == LA_STAND_TO_CROUCH_ABORT ||
            animation.AnimNumber == LA_CROUCH_TO_STAND);
}

static WaterStatus GetLaraSpasmWaterStatus(const ItemInfo& item)
{
    // UPV control keeps Lara's actual water status dry while she is riding.
    if (item.Animation.AnimObjectID == ID_UPV_LARA_ANIMS)
        return WaterStatus::Underwater;

    return GetLaraInfo(item).Control.WaterStatus;
}

static unsigned int GetLaraSpasmJointMask(const ItemInfo& item)
{
    // Keep the UPV grip chain, including the hips and torso, in the riding pose.
    constexpr auto UPV_SPASM_JOINTS = MESH_BITS(LM_HEAD) | MESH_BITS(LM_LTHIGH) | MESH_BITS(LM_LSHIN) |
        MESH_BITS(LM_LFOOT) | MESH_BITS(LM_RTHIGH) | MESH_BITS(LM_RSHIN) | MESH_BITS(LM_RFOOT);
    return item.Animation.AnimObjectID == ID_UPV_LARA_ANIMS ? UPV_SPASM_JOINTS : UINT_MAX;
}

static LaraSpasmAnimation GetLaraSpasmAnimation(const ItemInfo& item)
{
    using namespace TEN::Entities::Vehicles;

    const auto& player = GetLaraInfo(item);
    const auto objectID = item.Animation.AnimObjectID;
    const int state = item.Animation.ActiveState;
    const int direction = player.Spasm.HitDirection >= NORTH && player.Spasm.HitDirection < WEST ? player.Spasm.HitDirection : WEST;

    // Columns follow CardinalDirection: north, east, south, west.
    constexpr int SKIDOO_SPASM_ANIMATIONS[] =
        { SKIDOO_ANIM_HIT_FRONT, SKIDOO_ANIM_HIT_LEFT, SKIDOO_ANIM_HIT_BACK, SKIDOO_ANIM_HIT_RIGHT };
    constexpr int KAYAK_SPASM_ANIMATIONS[] =
        { KAYAK_ANIM_HIT_FRONT, KAYAK_ANIM_HIT_LEFT, KAYAK_ANIM_HIT_BACK, KAYAK_ANIM_HIT_RIGHT };
    constexpr int QUAD_BIKE_SPASM_ANIMATIONS[] =
        { QBIKE_ANIM_HIT_FRONT, QBIKE_ANIM_HIT_LEFT, QBIKE_ANIM_HIT_BACK, QBIKE_ANIM_HIT_RIGHT };
    constexpr int MOTORBIKE_SPASM_ANIMATIONS[] =
        { MOTORBIKE_ANIM_FRONT_HIT, MOTORBIKE_ANIM_LEFT_HIT, MOTORBIKE_ANIM_BACK_HIT, MOTORBIKE_ANIM_RIGHT_HIT };

    constexpr LaraAnim HIT_ANIMATIONS[][4] =
    {
        { LA_STAND_HIT_FRONT, LA_STAND_HIT_LEFT, LA_STAND_HIT_BACK, LA_STAND_HIT_RIGHT },
        { LA_CROUCH_HIT_FRONT, LA_CROUCH_HIT_LEFT, LA_CROUCH_HIT_BACK, LA_CROUCH_HIT_RIGHT },
        { LA_CRAWL_HIT_FRONT, LA_CRAWL_HIT_LEFT, LA_CRAWL_HIT_BACK, LA_CRAWL_HIT_RIGHT }
    };

    switch (objectID)
    {
    case ID_KAYAK_LARA_ANIMS:
        return { objectID, IsKayakSpasmBlocked(state) ? NO_VALUE : KAYAK_SPASM_ANIMATIONS[direction] };
    case ID_MOTORBIKE_LARA_ANIMS:
        return { objectID, IsMotorbikeSpasmBlocked(state) ? NO_VALUE : MOTORBIKE_SPASM_ANIMATIONS[direction] };
    case ID_SNOWMOBILE_LARA_ANIMS:
        return { objectID, IsSkidooSpasmBlocked(state) ? NO_VALUE : SKIDOO_SPASM_ANIMATIONS[direction] };
    case ID_QUAD_LARA_ANIMS:
        return { objectID, IsQuadBikeSpasmBlocked(state) ? NO_VALUE : QUAD_BIKE_SPASM_ANIMATIONS[direction] };
    case ID_UPV_LARA_ANIMS:
        if (player.Context.Vehicle != NO_VALUE && IsUPVRidingState(state))
            return { ID_LARA, HIT_ANIMATIONS[0][direction] };

        return { objectID, NO_VALUE };
    default:
        break;
    }

    if (player.Context.Vehicle != NO_VALUE || IsLaraCrouchTransition(item))
        return { objectID, NO_VALUE };

    const bool isCrawling = Contains(CRAWL_STATES, state);
    const int posture = isCrawling ? 2 : player.Control.IsLow ? 1 : 0;
    return { ID_LARA, HIT_ANIMATIONS[posture][direction] };
}

static float GetLaraSpasmStrength(const ItemInfo& item)
{
    const auto& animations = g_GameFlow->GetSettings()->Animations;
    if (IsLaraSwimming(GetLaraSpasmWaterStatus(item)))
        return std::clamp(animations.WaterSpasmEffectStrength, 0.0f, 1.0f);

    if (GetLaraInfo(item).Context.Vehicle != NO_VALUE)
        return 1.0f;

    return std::clamp(animations.SpasmEffectStrength, 0.0f, 1.0f);
}

static const FrameData* GetLaraSpasmFrame(const LaraInfo& player, const LaraSpasmAnimation& animation)
{
    if (player.Spasm.HitDirection < 0 || animation.Number == NO_VALUE)
        return nullptr;

    return &GetFrame(animation.ObjectID, animation.Number, player.Spasm.HitFrame);
}

Vector3 GetLaraSpasmBoundsCenter(const ItemInfo& item)
{
    const auto& player = GetLaraInfo(item);
    const auto* hitFrame = player.Spasm.HitDirection >= 0 && !IsLaraSwimming(GetLaraSpasmWaterStatus(item))
        ? GetLaraSpasmFrame(player, GetLaraSpasmAnimation(item)) : nullptr;
    if (!hitFrame)
        return GetFrame(item).BoundingBox.GetCenter();

    const float strength = GetLaraSpasmStrength(item);
    if (strength >= 1.0f)
        return hitFrame->BoundingBox.GetCenter();

    return Vector3::Lerp(GetFrame(item).BoundingBox.GetCenter(), hitFrame->BoundingBox.GetCenter(), strength);
}

bool IsLaraSpasmEnabled(WaterStatus status)
{
    const auto& animations = g_GameFlow->GetSettings()->Animations;
    return animations.SpasmEffect && status != WaterStatus::FlyCheat &&
        (!IsLaraSwimming(status) || animations.WaterSpasmEffect);
}

void ConfigureLaraCrawlSpasm(const ItemInfo& item, CollisionSetupData& setup)
{
    if (setup.EnableSpasm && Contains(CRAWL_STATES, item.Animation.ActiveState))
        setup.EnableSpasm = g_GameFlow->GetSettings()->Animations.CrawlSpasmEffect;
}

void ConfigureLaraVehicleSpasm(const ItemInfo& item, const LaraInfo& player, CollisionSetupData& setup)
{
    if (player.Context.Vehicle == NO_VALUE)
        return;

    if (GetLaraSpasmAnimation(item).Number == NO_VALUE)
        setup.DisableObjectPushAndSpasm();
    else if (item.Animation.AnimObjectID == ID_UPV_LARA_ANIMS)
    {
        setup.EnableObjectPush = false;
        setup.EnableSpasm = setup.EnableSpasm && IsLaraSpasmEnabled(GetLaraSpasmWaterStatus(item));
    }
}

void CancelLaraSpasmOnMove(LaraInfo& player, CollisionSetupData& setup)
{
    if (player.Spasm.HitDirection != NO_VALUE && (IsClicked(In::Forward) || IsClicked(In::Back)))
    {
        ClearLaraSpasm(player);
        setup.EnableSpasm = false;
    }
}

void ClearLaraSpasm(LaraInfo& player)
{
    ClearLaraSpasmDirection(player);
    player.Spasm.HitFrame = 0;
}

void ClearLaraSpasmDirection(LaraInfo& player)
{
    player.Spasm.HitDirection = NO_VALUE;
}

void ResetLaraSpasm(LaraInfo& player)
{
    RestoreLaraSpasm(player, NO_VALUE, 0);
}

void RestoreLaraSpasm(LaraInfo& player, int hitDirection, int hitFrame)
{
    player.Spasm = {};
    player.Spasm.HitDirection = hitDirection;
    player.Spasm.HitFrame = hitFrame;
    g_Renderer.ResetLaraSpasmBlend();
}

int SetLaraSpasmDamageSource(const ItemInfo& source)
{
    const int previousSource = CurrentCreatureDamageSource;
    CurrentCreatureDamageSource = Objects[source.ObjectNumber].intelligent ? source.Index : NO_VALUE;
    return previousSource;
}

void RestoreLaraSpasmDamageSource(int previousSource)
{
    CurrentCreatureDamageSource = previousSource;
}

void RecordLaraSpasmDamage(ItemInfo& item, int damage)
{
    if (damage <= 0 || CurrentCreatureDamageSource == NO_VALUE)
        return;

    auto& spasm = GetLaraInfo(item).Spasm;
    spasm.DamageSource = CurrentCreatureDamageSource;
    spasm.DamageTick = GlobalCounter;
}

void PrepareLaraSpasmCollision(const ItemInfo& item, LaraInfo& player, CollisionSetupData& setup)
{
    ConfigureLaraVehicleSpasm(item, player, setup);
    if (IsLaraCrouchTransition(item))
    {
        setup.EnableSpasm = false;
        ClearLaraSpasm(player);
        return;
    }

    if (player.Spasm.LastContactTick == NO_VALUE ||
        GlobalCounter - player.Spasm.LastContactTick > SPASM_CONTACT_GRACE_TICKS + 1)
        ClearLaraSpasm(player);
}

LaraInfo* GetLaraContactSpasmTarget(LaraInfo* player, const GameBoundingBox& bounds, bool enabled, bool hardPush)
{
    if (!player || !enabled || !(hardPush || bounds.GetHeight() > CLICK(1)) || player->Spasm.LastContactTick == GlobalCounter)
        return nullptr;

    return player;
}

static void ApplyLaraContactSpasm(const ItemInfo& source, ItemInfo& item, LaraInfo& player,
    const GameBoundingBox& bounds, const Vector3i& deltaPos, bool pushBlocked)
{
    const bool tookDamageFromContact = player.Spasm.DamageSource == source.Index &&
        (player.Spasm.DamageTick == GlobalCounter || player.Spasm.DamageTick == GlobalCounter - 1);
    if (pushBlocked && !tookDamageFromContact)
        return;

    player.Spasm.LastContactTick = GlobalCounter;
    if (tookDamageFromContact)
    {
        player.Spasm.DamageSource = NO_VALUE;
        player.Spasm.HitFrame = 0;
    }

    // Keep the first direction until the contact reaction expires.
    if (player.Spasm.HitDirection == NO_VALUE)
    {
        const int cx = (bounds.X1 + bounds.X2) / 2;
        const int cz = (bounds.Z1 + bounds.Z2) / 2;
        const float sinY = phd_sin(source.Pose.Orientation.y);
        const float cosY = phd_cos(source.Pose.Orientation.y);
        const int dx = deltaPos.x - (int)(cosY * cx + sinY * cz);
        const int dz = deltaPos.z - (int)(cosY * cz - sinY * cx);
        player.Spasm.HitDirection = GetQuadrant((short)(item.Pose.Orientation.y + ANGLE(180.0f) - phd_atan(dz, dx)));
    }

    if (player.Spasm.HitFrame == 0 && !tookDamageFromContact)
        DoDamage(&item, 0);

    player.Spasm.HitFrame = std::min(player.Spasm.HitFrame + 1, 34);
}

void ApplyLaraPushSpasm(const ItemInfo& source, ItemInfo& item, LaraInfo* player,
    const GameBoundingBox& bounds, const Vector3i& deltaPos, bool blockedByRoom)
{
    if (player)
        ApplyLaraContactSpasm(source, item, *player, bounds, deltaPos, blockedByRoom && Objects[source.ObjectNumber].intelligent);
}

static void UpdateLaraWaterSpasm(ItemInfo& item, LaraInfo& player)
{
    if (player.Spasm.LastContactTick == GlobalCounter)
        return;

    if (player.Spasm.DamageSource != NO_VALUE &&
        (player.Spasm.DamageTick == GlobalCounter || player.Spasm.DamageTick == GlobalCounter - 1))
    {
        const auto& source = g_Level.Items[player.Spasm.DamageSource];
        ApplyLaraContactSpasm(source, item, player, GameBoundingBox(&source), item.Pose.Position - source.Pose.Position, true);
        return;
    }

    if (player.Spasm.HitDirection == NO_VALUE)
        return;

    const auto animation = GetLaraSpasmAnimation(item);
    if (animation.Number != NO_VALUE)
    {
        const auto& anim = GetAnimData(animation.ObjectID, animation.Number);
        const int lastFrame = std::min(anim.EndFrameNumber, (int)anim.Frames.size() - 1);
        if (player.Spasm.HitFrame < lastFrame)
        {
            player.Spasm.HitFrame++;
            player.Spasm.LastContactTick = GlobalCounter;
            return;
        }
    }

    ClearLaraSpasm(player);
}


void FinishLaraSpasmCollision(ItemInfo& item, LaraInfo& player, const CollisionSetupData& setup)
{
    const auto waterStatus = GetLaraSpasmWaterStatus(item);
    if (setup.EnableSpasm && IsLaraSwimming(waterStatus) && IsLaraSpasmEnabled(waterStatus))
        UpdateLaraWaterSpasm(item, player);

    const int ticksSinceContact = GlobalCounter - player.Spasm.LastContactTick;
    const bool keepReaction = player.Spasm.LastContactTick != NO_VALUE &&
        (ticksSinceContact == 0 || (setup.EnableSpasm && ticksSinceContact <= SPASM_CONTACT_GRACE_TICKS));
    if (!keepReaction || player.Spasm.HitDirection == NO_VALUE)
        ClearLaraSpasm(player);
}

void Renderer::ResetLaraSpasmBlend()
{
    _laraSpasmBlend.LastHitTick = NO_VALUE;
    _laraSpasmBlend.Blend.FrameCount = 0;
    _laraSpasmBlend.InterpolateJoints = false;
}

void Renderer::UpdateLaraSpasmBlend(const RendererItem& item, bool isSpasmActive)
{
    auto& spasm = _laraSpasmBlend;
    auto& blend = spasm.Blend;
    spasm.InterpolateJoints = isSpasmActive || spasm.LastHitTick != NO_VALUE;
    if (isSpasmActive)
    {
        std::copy_n(item.AnimationTransforms, NUM_LARA_MESHES, spasm.HitTransforms.begin());
        std::copy_n(item.BoneOrientations, NUM_LARA_MESHES, blend.BoneOrientations.begin());
        spasm.LastHitTick = GlobalCounter;
        blend.FrameCount = 0;
        return;
    }

    if (spasm.LastHitTick == NO_VALUE)
        return;

    if (!blend.IsEnabled())
    {
        blend.FrameCount = GetInternalBlendDuration();
        blend.Curve = BezierCurve2::EaseOut;
    }

    blend.FrameNumber = GlobalCounter - spasm.LastHitTick;
    if (blend.FrameNumber < 0 || blend.FrameNumber >= blend.FrameCount)
    {
        // Keep joint interpolation for the final step back to the normal pose.
        blend.FrameCount = 0;
        spasm.LastHitTick = NO_VALUE;
    }
}

bool Renderer::BlendLaraSpasmPose(const Matrix* from, const Matrix* to, Matrix* result, float alpha, unsigned int jointMask)
{
    const auto& object = _moveableObjects[ID_LARA];
    if (!object || object->LinearizedBones.size() < NUM_LARA_MESHES)
        return false;

    if (alpha >= 1.0f || (alpha <= 0.0f && jointMask == UINT_MAX))
    {
        const auto* source = alpha <= 0.0f ? from : to;
        if (source != result)
            std::copy_n(source, NUM_LARA_MESHES, result);
        return true;
    }

    alpha = std::max(0.0f, alpha);
    std::array<Matrix, NUM_LARA_MESHES> blendedPose;
    for (int i = 0; i < NUM_LARA_MESHES; i++)
    {
        if (!(jointMask & MESH_BITS(i)))
        {
            blendedPose[i] = to[i];
            continue;
        }

        const auto* parent = object->LinearizedBones[i]->Parent;
        auto fromLocal = from[i];
        auto toLocal = to[i];
        if (parent)
        {
            const int index = parent->Index;
            if (from[index].Determinant() == 0.0f || to[index].Determinant() == 0.0f)
                return false;

            fromLocal *= from[index].Invert();
            toLocal *= to[index].Invert();
        }

        Vector3 fromScale, toScale, fromPosition, toPosition;
        Quaternion fromRotation, toRotation;
        if (!fromLocal.Decompose(fromScale, fromRotation, fromPosition) ||
            !toLocal.Decompose(toScale, toRotation, toPosition))
            return false;

        const auto localTransform = Matrix::CreateScale(Vector3::Lerp(fromScale, toScale, alpha)) *
            Matrix::CreateFromQuaternion(Quaternion::Slerp(fromRotation, toRotation, alpha)) *
            Matrix::CreateTranslation(Vector3::Lerp(fromPosition, toPosition, alpha));
        blendedPose[i] = parent ? localTransform * blendedPose[parent->Index] : localTransform;
    }

    std::copy(blendedPose.begin(), blendedPose.end(), result);
    return true;
}

void Renderer::ApplyLaraSpasmBlend(RendererItem& item, unsigned int jointMask)
{
    const auto& spasm = _laraSpasmBlend;
    if (!spasm.Blend.IsEnabled())
        return;

    BlendLaraSpasmPose(item, spasm.HitTransforms.data(), spasm.Blend.BoneOrientations.data(), spasm.Blend.GetAlpha(), jointMask);
}

int Renderer::InterpolateLaraSpasmJoints(const ItemInfo& item, RendererItem& rendererItem, float alpha)
{
    if (item.IsLara() && _laraSpasmBlend.InterpolateJoints &&
        BlendLaraSpasmPose(rendererItem.PrevAnimationTransforms, rendererItem.AnimationTransforms,
            rendererItem.InterpolatedAnimationTransforms, alpha))
        return NUM_LARA_MESHES;

    return 0;
}

void Renderer::BlendLaraSpasmPose(RendererItem& item, const Matrix* from, const Quaternion* fromOrientations,
    float alpha, unsigned int jointMask)
{
    auto& transforms = item.AnimationTransforms;
    const bool blended = BlendLaraSpasmPose(from, transforms, transforms, alpha, jointMask);
    for (int i = 0; i < NUM_LARA_MESHES; i++)
    {
        if (!(jointMask & MESH_BITS(i)))
            continue;

        if (!blended)
            transforms[i] = Matrix::Lerp(from[i], transforms[i], alpha);
        item.BoneOrientations[i] = Quaternion::Slerp(fromOrientations[i], item.BoneOrientations[i], alpha);
    }
}

void Renderer::ApplyLaraWaterSpasmRotations(RendererObject& object, const ItemInfo& item, const FrameData& hitFrame, float weight)
{
    const auto& neutralFrame = GetFrame(ID_LARA, LA_STAND_IDLE);
    const auto boneCount = object.LinearizedBones.size();
    if (neutralFrame.BoneOrientations.size() < boneCount || hitFrame.BoneOrientations.size() < boneCount)
        return;

    const auto jointMask = GetLaraSpasmJointMask(item);

    // Apply the hit's local rotation relative to standing idle to the active pose.
    for (auto* bone : object.LinearizedBones)
    {
        const int joint = bone->Index;
        if (jointMask != UINT_MAX && (joint >= NUM_LARA_MESHES || !(jointMask & MESH_BITS(joint))))
            continue;

        const auto neutral = Matrix::CreateFromQuaternion(neutralFrame.BoneOrientations[joint]);
        const auto hit = Matrix::CreateFromQuaternion(hitFrame.BoneOrientations[joint]);
        const auto delta = Quaternion::CreateFromRotationMatrix(hit * neutral.Transpose());
        bone->ExtraRotation *= Quaternion::Slerp(Quaternion::Identity, delta, weight);
    }
}

void Renderer::UpdateLaraPoseWithSpasm(RendererItem& rItem, RendererObject& playerObject, const ItemInfo& nativeItem,
    const RootMotionData& rootMotionCounteract, bool force, bool updateSpasmBlend)
{
    const auto spasmAnim = GetLaraSpasmAnimation(nativeItem);
    const auto* hitFrame = GetLaraSpasmFrame(GetLaraInfo(nativeItem), spasmAnim);
    const float spasmStrength = hitFrame ? GetLaraSpasmStrength(nativeItem) : 0.0f;
    const bool isSpasmActive = spasmStrength > 0.0f;
    const bool isSwimming = IsLaraSwimming(GetLaraSpasmWaterStatus(nativeItem));
    SetLaraExtraRotations(playerObject);

    if (isSpasmActive && !isSwimming && spasmStrength < 1.0f)
    {
        std::array<Matrix, NUM_LARA_MESHES> normalTransforms;
        std::array<Quaternion, NUM_LARA_MESHES> normalOrientations;
        UpdateLaraBodyPose(rItem, playerObject, nativeItem, rootMotionCounteract, nullptr);
        std::copy_n(rItem.AnimationTransforms, NUM_LARA_MESHES, normalTransforms.begin());
        std::copy_n(rItem.BoneOrientations, NUM_LARA_MESHES, normalOrientations.begin());
        SetLaraExtraRotations(playerObject);
        UpdateLaraBodyPose(rItem, playerObject, nativeItem, rootMotionCounteract, hitFrame);
        BlendLaraSpasmPose(rItem, normalTransforms.data(), normalOrientations.data(), spasmStrength);
    }
    else
    {
        if (isSwimming && isSpasmActive)
            ApplyLaraWaterSpasmRotations(playerObject, nativeItem, *hitFrame, spasmStrength);

        UpdateLaraBodyPose(rItem, playerObject, nativeItem, rootMotionCounteract,
            isSpasmActive && !isSwimming ? hitFrame : nullptr);
    }

    // Only the player tick records the hit pose and advances the visual transition.
    if (updateSpasmBlend)
        UpdateLaraSpasmBlend(rItem, isSpasmActive);

    if (!isSpasmActive && (!force || updateSpasmBlend) &&
        (spasmAnim.Number != NO_VALUE || IsLaraCrouchTransition(nativeItem)))
        ApplyLaraSpasmBlend(rItem, GetLaraSpasmJointMask(nativeItem));
}
