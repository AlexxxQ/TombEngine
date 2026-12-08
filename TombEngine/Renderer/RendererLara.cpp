#include "framework.h"
#include "Renderer/Renderer.h"

#include "Game/Animation/Animation.h"
#include "Game/effects/hair.h"
#include "Game/items.h"
#include "Game/Lara/lara.h"
#include "Game/Lara/lara_fire.h"
#include "Game/Lara/lara_helpers.h"
#include "Game/Lara/lara_tests.h"
#include "Game/control/control.h"
#include "Game/spotcam.h"
#include "Game/camera.h"
#include "Game/collision/sphere.h"
#include "Game/Setup.h"
#include "Math/Math.h"
#include "Scripting/Include/Flow/ScriptInterfaceFlowHandler.h"
#include "Scripting/Include/ScriptInterfaceLevel.h"
#include "Specific/level.h"

using namespace TEN::Animation;
using namespace TEN::Effects::Hair;
using namespace TEN::Math;
using namespace TEN::Renderer;

extern ScriptInterfaceFlowHandler *g_GameFlow;

bool ShouldAnimateUpperBody(const LaraWeaponType& weapon)
{
	const auto& nativeItem = *LaraItem;
	auto& player = Lara;

	switch (weapon)
	{
	case LaraWeaponType::RocketLauncher:
	case LaraWeaponType::HarpoonGun:
	case LaraWeaponType::GrenadeLauncher:
	case LaraWeaponType::Crossbow:
	case LaraWeaponType::Shotgun:
		if (nativeItem.Animation.ActiveState == LS_IDLE ||
			nativeItem.Animation.ActiveState == LS_TURN_LEFT_FAST ||
			nativeItem.Animation.ActiveState == LS_TURN_RIGHT_FAST ||
			nativeItem.Animation.ActiveState == LS_TURN_LEFT_SLOW ||
			nativeItem.Animation.ActiveState == LS_TURN_RIGHT_SLOW)
		{
			return true;
		}

		return false;

	case LaraWeaponType::HK:
	{
		// Animate upper body if player is shooting from shoulder or standing still/turning.
		if (player.RightArm.AnimNumber == 0 ||
			player.RightArm.AnimNumber == 2 ||
			player.RightArm.AnimNumber == 4)
		{
			return true;
		}
		else
		{
			if (nativeItem.Animation.ActiveState == LS_IDLE ||
				nativeItem.Animation.ActiveState == LS_TURN_LEFT_FAST ||
				nativeItem.Animation.ActiveState == LS_TURN_RIGHT_FAST ||
				nativeItem.Animation.ActiveState == LS_TURN_LEFT_SLOW ||
				nativeItem.Animation.ActiveState == LS_TURN_RIGHT_SLOW)
			{
				return true;
			}

			return false;
		}
	}

	break;

	default:
		return false;
		break;
	}
}

// HACK: Arm frames for pistols, uzis, and revolver currently remain absolute.
// Until the weapon system is rewritten from scratch, this will ensure correct behaviour. -- Sezz 2023.11.13
static int GetNormalizedArmAnimFrame(GAME_OBJECT_ID animObjectID, int frameNumber)
{
	int frameCount = 0;
	int animCount = (int)Objects[animObjectID].Animations.size();

	for (int i = 0; i < animCount; i++)
	{
		const auto& anim = GetAnimData(animObjectID, i);
		
		int currentAnimFrameCount = (int)anim.Frames.size();
		int nextFrameCount = (frameCount + currentAnimFrameCount);

		if (frameNumber < nextFrameCount)
			return frameNumber - frameCount;

		if (i == (animCount - 1) && frameNumber >= nextFrameCount)
			return currentAnimFrameCount - 1;

		frameCount = nextFrameCount;
	}

	return 0;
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

bool Renderer::BlendLaraSpasmPose(const Matrix* from, const Matrix* to, Matrix* result, float alpha)
{
    const auto& object = _moveableObjects[ID_LARA];
    if (!object || object->LinearizedBones.size() < NUM_LARA_MESHES)
        return false;

    if (alpha <= 0.0f || alpha >= 1.0f)
    {
        const auto* source = alpha <= 0.0f ? from : to;
        if (source != result)
            std::copy_n(source, NUM_LARA_MESHES, result);
        return true;
    }

    std::array<Matrix, NUM_LARA_MESHES> blendedPose;
    for (int i = 0; i < NUM_LARA_MESHES; i++)
    {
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

void Renderer::ApplyLaraSpasmBlend(RendererItem& item)
{
    const auto& spasm = _laraSpasmBlend;
    if (!spasm.Blend.IsEnabled())
        return;

    BlendLaraSpasmPose(item, spasm.HitTransforms.data(), spasm.Blend.BoneOrientations.data(), spasm.Blend.GetAlpha());
}

void Renderer::BlendLaraSpasmPose(RendererItem& item, const Matrix* from, const Quaternion* fromOrientations, float alpha)
{
    auto& transforms = item.AnimationTransforms;
    const bool blended = BlendLaraSpasmPose(from, transforms, transforms, alpha);
    for (int i = 0; i < NUM_LARA_MESHES; i++)
    {
        if (!blended)
            transforms[i] = Matrix::Lerp(from[i], transforms[i], alpha);
        item.BoneOrientations[i] = Quaternion::Slerp(fromOrientations[i], item.BoneOrientations[i], alpha);
    }
}

static void ApplyLaraWaterSpasmRotations(RendererObject& object, const FrameData& hitFrame, float weight)
{
    const auto& neutralFrame = GetFrame(ID_LARA, LA_STAND_IDLE);
    const auto boneCount = object.LinearizedBones.size();
    if (neutralFrame.BoneOrientations.size() < boneCount || hitFrame.BoneOrientations.size() < boneCount)
        return;

    // Apply the hit's local rotation relative to standing idle to the active swim pose.
    for (auto* bone : object.LinearizedBones)
    {
        const int joint = bone->Index;
        const auto neutral = Matrix::CreateFromQuaternion(neutralFrame.BoneOrientations[joint]);
        const auto hit = Matrix::CreateFromQuaternion(hitFrame.BoneOrientations[joint]);
        const auto delta = Quaternion::CreateFromRotationMatrix(hit * neutral.Transpose());
        bone->ExtraRotation *= Quaternion::Slerp(Quaternion::Identity, delta, weight);
    }
}

void Renderer::UpdateLaraBodyPose(RendererItem& rItem, RendererObject& playerObject, const ItemInfo& nativeItem,
    const RootMotionData& rootMotionCounteract, const FrameData* hitFrame, float waterSpasmWeight)
{
	// Clear extra rotations.
	for (auto* bonePtr : playerObject.LinearizedBones)
		bonePtr->ExtraRotation = Quaternion::Identity;

	// Update extra head and torso rotations.
	playerObject.LinearizedBones[LM_TORSO]->ExtraRotation = Lara.ExtraTorsoRot.ToQuaternion();
	playerObject.LinearizedBones[LM_HEAD]->ExtraRotation = Lara.ExtraHeadRot.ToQuaternion();

	// First calculate matrices for legs, hips, head, and torso.
	int mask = MESH_BITS(LM_HIPS) | MESH_BITS(LM_LTHIGH) | MESH_BITS(LM_LSHIN) | MESH_BITS(LM_LFOOT) | MESH_BITS(LM_RTHIGH) |
			   MESH_BITS(LM_RSHIN) | MESH_BITS(LM_RFOOT) | MESH_BITS(LM_TORSO) | MESH_BITS(LM_HEAD);
	
    const bool useFullHitPose = hitFrame && waterSpasmWeight == 0.0f;
    if (hitFrame && waterSpasmWeight > 0.0f)
        ApplyLaraWaterSpasmRotations(playerObject, *hitFrame, waterSpasmWeight);

	auto gunType = Lara.Control.Weapon.GunType;
	auto handStatus = Lara.Control.HandStatus;

	// HACK: Treat binoculars as two-handed weapon.
	if (Lara.Control.Look.IsUsingBinoculars && Lara.Control.HandStatus == HandStatus::Free)
	{
		gunType = LaraWeaponType::Shotgun;
		handStatus = HandStatus::WeaponReady;
	}

    const bool useBodyArms = (gunType != LaraWeaponType::Flare && (handStatus == HandStatus::Free || handStatus == HandStatus::Busy)) ||
        (gunType == LaraWeaponType::Flare && !Lara.Flare.ControlLeft);
    const bool useHitBodyFrame = useFullHitPose && !useBodyArms;
    const auto& frame = useHitBodyFrame ? *hitFrame : GetFrame(nativeItem);
    const auto* bodyBlend = !useHitBodyFrame && nativeItem.Animation.Blend.IsEnabled()
        ? &nativeItem.Animation.Blend : nullptr;
    UpdateAnimation(&rItem, playerObject, frame, mask, false, bodyBlend, &rootMotionCounteract);

	// Arms based on current weapon status.
    if (useBodyArms)
	{
        mask = MESH_BITS(LM_LINARM) | MESH_BITS(LM_LOUTARM) | MESH_BITS(LM_LHAND) |
            MESH_BITS(LM_RINARM) | MESH_BITS(LM_ROUTARM) | MESH_BITS(LM_RHAND);
        UpdateAnimation(&rItem, playerObject, frame, mask, false, bodyBlend);

        // Preserve the full-pose override when neither arm uses a separate animation.
        if (useFullHitPose)
            UpdateAnimation(&rItem, playerObject, *hitFrame, UINT_MAX);
	}
	else
	{
		// While handling weapon, extra rotation may be applied to arms.
		if (gunType == LaraWeaponType::Pistol || gunType == LaraWeaponType::Uzi)
		{
			playerObject.LinearizedBones[LM_LINARM]->ExtraRotation *= Lara.LeftArm.Orientation.ToQuaternion();
			playerObject.LinearizedBones[LM_RINARM]->ExtraRotation *= Lara.RightArm.Orientation.ToQuaternion();
		}
		else if (gunType == LaraWeaponType::Revolver)
		{
			playerObject.LinearizedBones[LM_LINARM]->ExtraRotation =
			playerObject.LinearizedBones[LM_RINARM]->ExtraRotation *= Lara.LeftArm.Orientation.ToQuaternion();
		}
		else
		{
			playerObject.LinearizedBones[LM_LINARM]->ExtraRotation =
			playerObject.LinearizedBones[LM_RINARM]->ExtraRotation *= Lara.RightArm.Orientation.ToQuaternion();
		}

		// HACK: Back guns are handled differently.
		switch (gunType)
		{
		case LaraWeaponType::Shotgun:
		case LaraWeaponType::HK:
		case LaraWeaponType::Crossbow:
		case LaraWeaponType::GrenadeLauncher:
		case LaraWeaponType::RocketLauncher:
		case LaraWeaponType::HarpoonGun:
		{
			// Left arm.
			mask = MESH_BITS(LM_LINARM) | MESH_BITS(LM_LOUTARM) | MESH_BITS(LM_LHAND);

            if (!useFullHitPose && ShouldAnimateUpperBody(gunType))
				mask |= MESH_BITS(LM_TORSO) | MESH_BITS(LM_HEAD);

			const auto& leftArmFrame = GetAnimData(Lara.LeftArm.AnimObjectID, Lara.LeftArm.AnimNumber).Frames[Lara.LeftArm.FrameNumber];
			UpdateAnimation(&rItem, playerObject, leftArmFrame, mask);

			// Right arm.
			mask = MESH_BITS(LM_RINARM) | MESH_BITS(LM_ROUTARM) | MESH_BITS(LM_RHAND);
            if (!useFullHitPose && ShouldAnimateUpperBody(Lara.Control.Weapon.GunType))
				mask |= MESH_BITS(LM_TORSO) | MESH_BITS(LM_HEAD);

			const auto& rightArmFrame = GetAnimData(Lara.RightArm.AnimObjectID, Lara.RightArm.AnimNumber).Frames[Lara.RightArm.FrameNumber];
			UpdateAnimation(&rItem, playerObject, rightArmFrame, mask);
		}
		break;

		case LaraWeaponType::Pistol:
		case LaraWeaponType::Uzi:
		case LaraWeaponType::Revolver:
		default:
		{
			// Left arm.
			bool movingModifier = !(gunType == LaraWeaponType::Revolver && LaraItem->Animation.Velocity.Length() < EPSILON) && Lara.LeftArm.FrameNumber;
			bool sideJumpModifier = !(gunType == LaraWeaponType::Revolver && IsSideJumpState(LaraItem->Animation.ActiveState));

			// HACK: Revolver is a special case because its right/left arm orientations aren't symmetrical and get messed up while moving.
			bool transformLeftUpperArm = (IsCrouching(LaraItem) || Lara.LeftArm.Locked || movingModifier) && sideJumpModifier;

			auto leftFrameNumber = GetNormalizedArmAnimFrame(Lara.LeftArm.AnimObjectID, Lara.LeftArm.FrameNumber);
			const auto& leftAnim = GetAnimData(Lara.LeftArm.AnimObjectID, Lara.LeftArm.AnimNumber);
			const auto& leftFrame = leftAnim.Frames[leftFrameNumber];

			int upperArmMask = MESH_BITS(LM_LINARM);
			mask = MESH_BITS(LM_LOUTARM) | MESH_BITS(LM_LHAND);
			if (transformLeftUpperArm)
			{
				UpdateAnimation(&rItem, playerObject, leftFrame, upperArmMask, true);
			}
			else
			{
				mask |= MESH_BITS(LM_LINARM);
			}

			UpdateAnimation(&rItem, playerObject, leftFrame, mask);

			// Right arm.
			movingModifier = !(gunType == LaraWeaponType::Revolver && LaraItem->Animation.Velocity.Length() < EPSILON) && Lara.RightArm.FrameNumber;

			// HACK: Same as above, but for right arm.
			bool transformRightUpperArm = IsCrouching(LaraItem) || Lara.RightArm.Locked || movingModifier;

			auto rightFrameNumber = GetNormalizedArmAnimFrame(Lara.RightArm.AnimObjectID, Lara.RightArm.FrameNumber);
			const auto& rightAnim = GetAnimData(Lara.RightArm.AnimObjectID, Lara.RightArm.AnimNumber);
			const auto& rightFrame = rightAnim.Frames[rightFrameNumber];

			upperArmMask = MESH_BITS(LM_RINARM);
			mask = MESH_BITS(LM_ROUTARM) | MESH_BITS(LM_RHAND);
			if (transformRightUpperArm)
			{
				UpdateAnimation(&rItem, playerObject, rightFrame, upperArmMask, true);
			}
			else
			{
				mask |= MESH_BITS(LM_RINARM);
			}

			UpdateAnimation(&rItem, playerObject, rightFrame, mask);
		}
		break;

		case LaraWeaponType::Flare:
		case LaraWeaponType::Torch:
		{
			// Left arm.
			auto leftFrameNumber = GetNormalizedArmAnimFrame(Lara.LeftArm.AnimObjectID, Lara.LeftArm.FrameNumber);
			const auto& leftAnim = GetAnimData(Lara.LeftArm.AnimObjectID, Lara.LeftArm.AnimNumber);
			const auto& leftFrame = GetAnimData(Lara.LeftArm.AnimObjectID, Lara.LeftArm.AnimNumber).Frames[leftFrameNumber];

			mask = MESH_BITS(LM_LINARM) | MESH_BITS(LM_LOUTARM) | MESH_BITS(LM_LHAND);

			// HACK: Mask head and torso when taking out flare.
            if (!useFullHitPose && !Lara.Control.IsLow &&
				Lara.LeftArm.AnimNumber > 1 &&
				Lara.LeftArm.AnimNumber < 4)
			{
				mask |= MESH_BITS(LM_TORSO) | MESH_BITS(LM_HEAD);
			}

			UpdateAnimation(&rItem, playerObject, leftFrame, mask);

			// Right arm.
			mask = MESH_BITS(LM_RINARM) | MESH_BITS(LM_ROUTARM) | MESH_BITS(LM_RHAND);
            UpdateAnimation(&rItem, playerObject, frame, mask);
		}
		break;
		}
	}
}

void Renderer::UpdateLaraAnimations(bool force, bool updateSpasmBlend)
{
    auto& rItem = _items[LaraItem->Index];
    rItem.ItemNumber = LaraItem->Index;
    const auto& nativeItem = g_Level.Items[rItem.ItemNumber];

    if ((!force && rItem.DoneAnimations) || _moveableObjects.empty())
        return;

    auto& playerObject = *_moveableObjects[ID_LARA];
    const auto& anim = GetAnimData(nativeItem);
    const auto rootMotionCounteract = anim.GetRootMotionCounteraction(nativeItem.Animation.FrameNumber);
    const auto orient = nativeItem.Pose.Orientation + rootMotionCounteract.Rotation;
    const auto rotMatrix = orient.ToRotationMatrix();
    const auto pos = nativeItem.Pose.Position.ToVector3() + Vector3::Transform(rootMotionCounteract.Translation, rotMatrix);

    _playerWorldMatrix = Matrix::CreateScale(nativeItem.Pose.Scale) * rotMatrix * Matrix::CreateTranslation(pos);
    rItem.World = _playerWorldMatrix;

    const auto spasmAnim = GetLaraSpasmAnimation(nativeItem);
    const auto* hitFrame = GetLaraSpasmFrame(nativeItem, &spasmAnim);
    const float spasmStrength = hitFrame ? GetLaraSpasmStrength(Lara) : 0.0f;
    const bool isSpasmActive = spasmStrength > 0.0f;
    const bool isSwimming = IsLaraSwimming(Lara.Control.WaterStatus);
    const float waterSpasmWeight = isSwimming && isSpasmActive ? spasmStrength : 0.0f;

    if (isSpasmActive && !isSwimming && spasmStrength < 1.0f)
    {
        std::array<Matrix, NUM_LARA_MESHES> normalTransforms;
        std::array<Quaternion, NUM_LARA_MESHES> normalOrientations;
        UpdateLaraBodyPose(rItem, playerObject, nativeItem, rootMotionCounteract, nullptr);
        std::copy_n(rItem.AnimationTransforms, NUM_LARA_MESHES, normalTransforms.begin());
        std::copy_n(rItem.BoneOrientations, NUM_LARA_MESHES, normalOrientations.begin());
        UpdateLaraBodyPose(rItem, playerObject, nativeItem, rootMotionCounteract, hitFrame);
        BlendLaraSpasmPose(rItem, normalTransforms.data(), normalOrientations.data(), spasmStrength);
    }
    else
    {
        UpdateLaraBodyPose(rItem, playerObject, nativeItem, rootMotionCounteract,
            isSpasmActive ? hitFrame : nullptr, waterSpasmWeight);
    }

    // Only the player tick records the hit pose and advances the visual transition.
    if (updateSpasmBlend)
        UpdateLaraSpasmBlend(rItem, isSpasmActive);

    if (spasmAnim.Number != NO_VALUE && !isSpasmActive && (!force || updateSpasmBlend))
        ApplyLaraSpasmBlend(rItem);

	// Copy matrices in player object.
	for (int m = 0; m < NUM_LARA_MESHES; m++)
		playerObject.AnimationTransforms[m] = rItem.AnimationTransforms[m];

	// Copy meshswap indices.
	rItem.SkinIndex = LaraItem->Model.GetSkinGlobalIndex();
	rItem.MeshIndex = LaraItem->Model.MeshIndex;
	rItem.DoneAnimations = true;
}

void Renderer::DrawLara(RenderView& view, RendererPass rendererPass)
{
	// TODO: Avoid Lara global.
	// Don't draw player if using optics (but still draw reflections).
	if (Lara.Control.Look.OpticRange != 0 && _currentMirror == nullptr)
		return;

	auto* item = &_items[LaraItem->Index];
	auto* nativeItem = &g_Level.Items[item->ItemNumber];

	if (nativeItem->Flags & IFLAG_INVISIBLE)
		return;

	_graphicsDevice->BindVertexBuffer(_moveablesVertexBuffer.get());
	_graphicsDevice->BindIndexBuffer(_moveablesIndexBuffer.get());

	auto& laraObj = *_moveableObjects[ID_LARA];
	auto skinMode = GetSkinningMode(laraObj, item->SkinIndex);

	RendererRoom* room = &_rooms[LaraItem->RoomNumber];

	_stObjects.Objects[0].World = item->InterpolatedWorld;
	ReflectMatrixOptionally(_stObjects.Objects[0].World);

	_stObjects.Objects[0].Color = item->Color;
	_stObjects.Objects[0].AmbientLight = item->AmbientLight;
	_stObjects.Skinned = (int)skinMode;

	for (int k = 0; k < item->MeshIndex.size(); k++)
		_stObjects.BoneLightModes[k] = (int)GetMesh(item->MeshIndex[k])->LightMode;

	bool acceptsShadows = laraObj.ShadowType == ShadowMode::None;
	BindMoveableLights(item->LightsToDraw, item->RoomNumber, item->PrevRoomNumber, item->LightFade, acceptsShadows);

	if (skinMode == SkinningMode::Full)
	{
		for (int m = 0; m < laraObj.AnimationTransforms.size(); m++)
			_stObjects.Bones[m] =  laraObj.BindPoseTransforms[m] * item->InterpolatedAnimationTransforms[m];
        UpdateConstantBuffer(&_stObjects, _cbObjects.get(), GetObjectsBufferPrefixSize(1));

		DrawMesh(item, GetMesh(item->SkinIndex), RendererObjectType::Moveable, 0, true, view, rendererPass);
	}

	memcpy(_stObjects.Bones, item->InterpolatedAnimationTransforms, laraObj.AnimationTransforms.size() * sizeof(Matrix));
    UpdateConstantBuffer(&_stObjects, _cbObjects.get(), GetObjectsBufferPrefixSize(1));

	for (int k = 0; k < item->MeshIndex.size(); k++)
	{
		if (!nativeItem->MeshBits.Test(k))
			continue;

		if (skinMode == SkinningMode::Full && g_Level.Meshes[nativeItem->Model.MeshIndex[k]].hidden)
			continue;

		DrawMesh(item, GetMesh(item->MeshIndex[k]), RendererObjectType::Moveable, k, false, view, rendererPass);
	}

	if (skinMode == SkinningMode::Classic)
		DrawLaraJoints(item, room, view, rendererPass);

	DrawLaraHolsters(item, room, view, rendererPass);
	DrawLaraHair(item, room, view, rendererPass);
}

// Reproduce BlendBoneMatrices for a classic vertex with one active bone.
static Matrix GetClassicLaraBone(const Matrix& bone)
{
    auto rotation = Quaternion::Identity;
    const float trace = bone._11 + bone._22 + bone._33;
    if (trace > 0.0f)
        rotation = Quaternion(bone._32 - bone._23, bone._13 - bone._31, bone._21 - bone._12, 1.0f + trace);
    else if (bone._11 > bone._22 && bone._11 > bone._33)
        rotation = Quaternion(1.0f + bone._11 - bone._22 - bone._33, bone._12 + bone._21, bone._13 + bone._31, bone._32 - bone._23);
    else if (bone._22 > bone._33)
        rotation = Quaternion(bone._12 + bone._21, 1.0f + bone._22 - bone._11 - bone._33, bone._23 + bone._32, bone._13 - bone._31);
    else
        rotation = Quaternion(bone._13 + bone._31, bone._23 + bone._32, 1.0f + bone._33 - bone._11 - bone._22, bone._21 - bone._12);

    rotation.Normalize();
    auto result = Matrix::CreateFromQuaternion(rotation).Transpose();
    result.Translation(bone.Translation());
    return result;
}

Matrix Renderer::GetLaraHairRootWorld(const RendererItem& item, int unitIndex, bool skinnedHair)
{
    const auto& root = item.InterpolatedAnimationTransforms[HairUnit::GetRootMeshID(unitIndex)];
    if (!skinnedHair && GetSkinningMode(*_moveableObjects[ID_LARA], item.SkinIndex) == SkinningMode::Classic)
        return GetClassicLaraBone(root) * item.InterpolatedWorld;

    return root * item.InterpolatedWorld;
}

void Renderer::DrawLaraHair(RendererItem* itemToDraw, RendererRoom* room, RenderView& view, RendererPass rendererPass)
{
	bool forceValue = g_GameFlow->CurrentFreezeMode == FreezeMode::Player;

	for (int i = 0; i < HairEffect.Units.size(); i++)
	{
		auto& unit = HairEffect.Units[i];
		if (!unit.IsEnabled)
			continue;

		const auto& object = Objects[unit.ObjectID];
		if (!object.loaded)
			continue;

		bool skinned = object.skinIndex != NO_VALUE && g_GameFlow->GetSettings()->Graphics.Skinning;
		bool flipped = skinned || GetJointOffset(unit.ObjectID, 1, false).z < 0.0f;
		auto objectType = i ? RendererObjectType::HairSecondary : RendererObjectType::HairPrimary;

		const auto& rendererObject = *_moveableObjects[unit.ObjectID];

		_stObjects.Objects[0].World = Matrix::Identity;
        _stObjects.Bones[0] = GetLaraHairRootWorld(*itemToDraw, i, skinned);
		_stObjects.Skinned = (int)(skinned ? SkinningMode::Full : SkinningMode::None);

		ReflectMatrixOptionally(_stObjects.Bones[0]);

		for (int j = 0; j < unit.Segments.size(); j++)
		{
			auto& segment = unit.Segments[j];

			if ((segment.Position - segment.PrevPosition).Length() > CLICK(2))
				segment.StoreInterpolationData();

			auto worldMatrix =
				Matrix::CreateFromQuaternion(
					Quaternion::Lerp(segment.PrevOrientation, segment.Orientation, GetInterpolationFactor(forceValue))) *
				Matrix::CreateTranslation(
					Vector3::Lerp(segment.PrevPosition, segment.Position, GetInterpolationFactor(forceValue)));

			if (flipped)
				worldMatrix = Matrix::CreateRotationY(PI) * worldMatrix;

			ReflectMatrixOptionally(worldMatrix);
			_stObjects.Bones[j + 1] = segment.GlobalTransform = worldMatrix;

			_stObjects.BoneLightModes[j] = (int)LightMode::Dynamic;
		}

        UpdateConstantBuffer(&_stObjects, _cbObjects.get(), GetObjectsBufferPrefixSize(1));

		if (skinned)
		{
			DrawMesh(itemToDraw, GetMesh(object.skinIndex), objectType, 0, true, view, rendererPass);
		}
		else
		{
			for (int j = 0; j < rendererObject.ObjectMeshes.size(); j++)
			{
				auto& rendererMesh = *rendererObject.ObjectMeshes[j];
				DrawMesh(itemToDraw, &rendererMesh, objectType, j, false, view, rendererPass);
			}
		}
	}
}

void Renderer::DrawLaraJoints(RendererItem* itemToDraw, RendererRoom* room, RenderView& view, RendererPass rendererPass)
{
	if (!_moveableObjects[Lara.Skin.SkinJoints].has_value())
		return;

	RendererObject& laraSkinJoints = *_moveableObjects[Lara.Skin.SkinJoints];

	for (int k = 1; k < laraSkinJoints.ObjectMeshes.size(); k++)
	{
		RendererMesh* mesh = laraSkinJoints.ObjectMeshes[k];
		DrawMesh(itemToDraw, mesh, RendererObjectType::Moveable, k, false, view, rendererPass);
	}
}

void Renderer::DrawLaraHolsters(RendererItem* itemToDraw, RendererRoom* room, RenderView& view, RendererPass rendererPass)
{
	auto leftHolsterID  = Lara.Control.Weapon.HolsterInfo.LeftHolster;
	auto rightHolsterID = Lara.Control.Weapon.HolsterInfo.RightHolster;
	auto backHolsterID  = Lara.Control.Weapon.HolsterInfo.BackHolster;

	if (_moveableObjects[(int)leftHolsterID])
	{
		RendererObject& holsterSkin = *_moveableObjects[(int)leftHolsterID];
		RendererMesh* mesh = holsterSkin.ObjectMeshes[LM_LTHIGH];
		DrawMesh(itemToDraw, mesh, RendererObjectType::Moveable, LM_LTHIGH, false, view, rendererPass);
	}

	if (_moveableObjects[(int)rightHolsterID])
	{
		RendererObject& holsterSkin = *_moveableObjects[(int)rightHolsterID];
		RendererMesh* mesh = holsterSkin.ObjectMeshes[LM_RTHIGH];
		DrawMesh(itemToDraw, mesh, RendererObjectType::Moveable, LM_RTHIGH, false, view, rendererPass);
	}

	if (backHolsterID != HolsterSlot::Empty && _moveableObjects[(int)backHolsterID])
	{
		RendererObject& holsterSkin = *_moveableObjects[(int)backHolsterID];
		RendererMesh* mesh = holsterSkin.ObjectMeshes[LM_TORSO];
		DrawMesh(itemToDraw, mesh, RendererObjectType::Moveable, LM_TORSO, false, view, rendererPass);
	}
}
