// NativeArmIk member definitions. Anatomical reference frames and controller
// roles stay distinct from the engine's immutable R Hand attachment route.
bool HasAnatomicalArmChain(void* skeleton, LONG handBone,
    const char* handName, const char* forearmName, const char* upperArmName) noexcept
{
    const auto namedHand = boneResolver_.ResolveBoneIndex(skeleton, handName);
    const auto forearm = boneResolver_.ResolveBoneIndex(skeleton, forearmName);
    const auto upper = boneResolver_.ResolveBoneIndex(skeleton, upperArmName);
    if (handBone < 2 || !namedHand.has_value() || !forearm.has_value() ||
        !upper.has_value() || *namedHand != handBone ||
        *forearm != handBone - 1 || *upper != handBone - 2)
    {
        return false;
    }
    __try
    {
        const auto* records = *reinterpret_cast<std::byte* const*>(skeleton);
        const LONG count = *reinterpret_cast<const LONG*>(
            static_cast<const std::byte*>(skeleton) + kSkeletonBoneCountOffset);
        if (records == nullptr || count <= 0 || count > static_cast<LONG>(kMaximumBones) ||
            handBone >= count)
        {
            return false;
        }
        return *reinterpret_cast<std::byte* const*>(records +
                static_cast<std::size_t>(handBone) * kBoneRecordStride + 4) ==
                    records + static_cast<std::size_t>(*forearm) * kBoneRecordStride &&
            *reinterpret_cast<std::byte* const*>(records +
                static_cast<std::size_t>(*forearm) * kBoneRecordStride + 4) ==
                    records + static_cast<std::size_t>(*upper) * kBoneRecordStride;
    }
    __except (EXCEPTION_EXECUTE_HANDLER)
    {
        return false;
    }
}

bool PlaceLeftDominantWrist(
    Matrix4& functionalWorld, std::optional<Matrix4>& handWorld,
    const std::array<float, 3>& wristLocal, const Matrix4& soldierWorld,
    const Matrix4& handFromFunctional,
    const Matrix4& attachmentHandFromFunctional) noexcept
{
    if (!handWorld.has_value())
    {
        return false;
    }
    const auto calibrated = bfvr::stereo::MakeD3D8CalibratedNativeHandWeaponPose(
        *handWorld, handFromFunctional, attachmentHandFromFunctional,
        soldierWorld, wristLocal);
    if (!calibrated.has_value())
    {
        return false;
    }
    handWorld = calibrated->handWorld;
    functionalWorld = calibrated->functionalWorld;
    return true;
}

bool HasBar1918ItemSkeleton(const void* bundleInterface) const noexcept
{
    // Johnson LMG shares BAR's FOV and camera offsets, but has Reload, not plupp.
    __try
    {
        auto* skeleton = *reinterpret_cast<std::byte* const*>(
            static_cast<const std::byte*>(bundleInterface) + 0x10);
        return skeleton != nullptr &&
            *reinterpret_cast<const LONG*>(skeleton + kSkeletonBoneCountOffset) == 5 &&
            boneResolver_.ResolveBoneIndex(skeleton, "plupp").has_value();
    }
    __except (EXCEPTION_EXECUTE_HANDLER)
    {
        return false;
    }
}

bool ReadRoleAlignment(void* soldier, void* skeleton, bool leftDominant,
    ActiveItemAlignmentSnapshot& alignment) noexcept
{
    if (!ReadActiveItemAlignment(soldier, alignment))
    {
        return false;
    }
    if (!leftDominant)
    {
        return true;
    }
    if (!alignment.referenceFrames.has_value() ||
        alignment.referenceSkeleton != skeleton ||
        !alignment.leftSupportPoseValid || alignment.nativeRightHandBone < 0)
    {
        return false;
    }
    const auto& reference = *alignment.referenceFrames;
    const auto sourceSupportFromFunctional =
        bfvr::stereo::MakeD3D8AttachedNativeHandMatrix(
            alignment.handFromFire, alignment.leftHandFromRightHand);
    if (!sourceSupportFromFunctional.has_value())
    {
        return false;
    }
    const auto leftMain = reference.palmLocalZ
        ? bfvr::stereo::MakeD3D8PalmMirroredWeaponSocket(alignment.handFromFire)
        : bfvr::stereo::MakeD3D8MirroredWeaponSocket(
            reference.rightHand, reference.leftHand, alignment.handFromFire);
    const auto rightSupport = reference.palmLocalZ
        ? bfvr::stereo::MakeD3D8PalmMirroredWeaponSocket(*sourceSupportFromFunctional)
        : bfvr::stereo::MakeD3D8MirroredWeaponSocket(
            reference.leftHand, reference.rightHand, *sourceSupportFromFunctional);
    if (!leftMain.has_value() || !rightSupport.has_value())
    {
        return false;
    }
    const auto supportFromMain = bfvr::stereo::MakeD3D8NativeHandFromFunctionalTransform(
        *leftMain, *rightSupport);
    if (!supportFromMain.has_value())
    {
        return false;
    }
    alignment.nativeAttachmentHandFromFire = alignment.handFromFire;
    alignment.nativeDominantHandLocal = alignment.nativeLeftHandLocal;
    alignment.nativeLeftHandLocal = alignment.nativeRightHandLocal;
    alignment.leftHandBone = alignment.nativeRightHandBone;
    alignment.handFromFire = *leftMain;
    alignment.leftHandFromRightHand = *supportFromMain;
    return true;
}

std::optional<std::array<float, 3>> ReadLeftRuntimeSupportWrist(
    void* soldier, void* skeleton, LONG supportBone,
    const bfvr::D3D8RuntimeControllerHand& hand,
    const std::array<float, 3>& stanceTranslation,
    const bfvr::settings::UserSettingsValues& settings) noexcept
{
    if (!IsTrackedGrip(hand))
    {
        return std::nullopt;
    }
    const auto grip = bfvr::MakeBFSoldierTrackedHandPose(
        hand, IdentityMatrix(), kTrackingToSkeletonPositionOffset,
        stanceTranslation, kBf1942WorldUnitsPerMeter);
    if (!grip.has_value())
    {
        return std::nullopt;
    }
    const auto offset = leftWristPositionBinding_.Update(
        soldier, skeleton, supportBone,
        {hand.gripPose.orientationX, hand.gripPose.orientationY,
         hand.gripPose.orientationZ, hand.gripPose.orientationW});
    if (!offset.has_value())
    {
        return std::nullopt;
    }
    return bfvr::stereo::ApplyArmVrHandPositionCalibration(
        {grip->local.values[3][0] + (*offset)[0],
         grip->local.values[3][1] + (*offset)[1],
         grip->local.values[3][2] + (*offset)[2]},
        {settings.rightHandPositionXCentimeters, settings.rightHandPositionYCentimeters,
         settings.rightHandPositionZCentimeters});
}

void ResetAttachmentPosePairer() noexcept
{
    AcquireSRWLockExclusive(&attachmentPosePairerLock_);
    attachmentPosePairer_.Reset();
    ReleaseSRWLockExclusive(&attachmentPosePairerLock_);
}

void FinalizeLeftWeaponAttachment(void* skeleton, const ArmIkRestore& anatomicalLeft) noexcept
{
    auto& candidate = leftWeaponAttachmentCandidate_;
    if (!candidate.valid)
    {
        return;
    }
    Matrix4 solvedLocal = {};
    if (candidate.skeleton != skeleton || !anatomicalLeft.active ||
        anatomicalLeft.boneRecord == nullptr ||
        !SafeCopyMatrix(reinterpret_cast<const Matrix4*>(
            anatomicalLeft.boneRecord + kBoneFinalMatrixOffset), solvedLocal))
    {
        candidate = {};
        bfvr::ClearWeaponViewOffset();
        return;
    }
    // Bind the model/fire to the endpoint Maya actually solved, not an
    // unreachable requested target. This also includes the native root pass.
    const Matrix4 solvedWorld = Multiply(solvedLocal, candidate.soldierWorld);
    const auto functional = bfvr::stereo::MakeD3D8FunctionalFromNativeHandTransform(
        solvedWorld, candidate.dominantHandFromFunctional);
    const auto virtualRight = functional.has_value()
        ? bfvr::stereo::MakeD3D8AttachedNativeHandMatrix(
            *functional, candidate.nativeAttachmentHandFromFunctional)
        : std::nullopt;
    const auto attachmentLocal = virtualRight.has_value()
        ? bfvr::stereo::MakeD3D8NativeHandFromFunctionalTransform(
            candidate.soldierWorld, *virtualRight)
        : std::nullopt;
    if (!functional.has_value() || !attachmentLocal.has_value())
    {
        candidate = {};
        bfvr::ClearWeaponViewOffset();
        return;
    }
    candidate.pose.targetHandWorld = solvedWorld;
    candidate.pose.controllerGunWorld = *functional;
    candidate.attachmentLocal = *attachmentLocal;
}

LeftWeaponAttachmentCandidate ConsumeLeftWeaponAttachment(
    void* interfacePointer, LONG boneIndex, const Matrix4* matrix,
    const void* callerReturn) noexcept
{
    const auto candidate = leftWeaponAttachmentCandidate_;
    if (candidate.valid && (candidate.activationEpoch == 0 ||
            candidate.activationEpoch != activationEpoch_))
    {
        leftWeaponAttachmentCandidate_ = {};
        pendingLocalActiveItemAttachment_ = {};
        return {};
    }
    if (!candidate.valid || callerReturn !=
            gameImage_ + kActiveItemAttachmentCallerReturnRva || boneIndex != 0)
    {
        return {};
    }
    leftWeaponAttachmentCandidate_ = {};
    // A substituted attachment is never an authored native calibration pair.
    ResetAttachmentPosePairer();
    const auto pending = pendingLocalActiveItemAttachment_;
    __try
    {
        bfvr::D3D8RuntimeControllerSample sample = {};
        LONG generation = 0;
        const auto* soldierBytes = static_cast<const std::byte*>(candidate.pose.soldier);
        if (!bfvr::ReadFreshAcceptedControllerInput(
                sample, generation, kControllerSampleMaximumAgeMs) ||
            interfacePointer == nullptr)
        {
            bfvr::ClearWeaponViewOffset();
            return {};
        }
        const auto selectedHand = bfvr::stereo::DominantHandIndex(
            bfvr::settings::DecodeUserSettings(
                bfvr::settings::ProcessUserSettingsRuntime().Current()).dominantHand ==
                    bfvr::settings::DominantHand::Left);
        const bfvr::stereo::NativeHandAttachmentIdentity prepared = {
            candidate.pose.soldier, candidate.skeleton, candidate.pose.activeItem,
            candidate.pose.activeItemIndex, candidate.pose.controllerGeneration,
            candidate.pose.physicalWeaponHand, candidate.activationEpoch};
        const bfvr::stereo::NativeHandAttachmentIdentity current = {
            bfvr::ReadCurrentBFSoldierVrCameraSoldier(),
            *reinterpret_cast<void* const*>(soldierBytes +
                kSoldierAnimationSkeletonOffset),
            static_cast<const std::byte*>(interfacePointer) - kAnimatedBundleInterfaceOffset,
            *reinterpret_cast<const LONG*>(soldierBytes + kSoldierActiveItemIndexOffset),
            generation, selectedHand, activationEpoch_};
        if (pending.soldier != candidate.pose.soldier ||
            pending.skeleton != candidate.skeleton || pending.handWorld != matrix ||
            soldierBytes[kSoldierFirstPersonStateOffset] == std::byte{0} ||
            !bfvr::stereo::IsNativeHandAttachmentEligible(
                prepared, current, IsLocalPlayerAlive(), sample.sessionFocused) ||
            !IsTrackedGrip(sample.hands[0]) || !IsTrackedAim(sample.hands[0]))
        {
            bfvr::ClearWeaponViewOffset();
            return {};
        }
        pendingLocalActiveItemAttachment_ = {};
        return candidate;
    }
    __except (EXCEPTION_EXECUTE_HANDLER)
    {
        bfvr::ClearWeaponViewOffset();
        return {};
    }
}

bool PublishLeftWeaponAttachment(const LeftWeaponAttachmentCandidate& candidate,
    void* interfacePointer) noexcept
{
    __try
    {
        // The verified original may return without copying for a null bundle
        // skeleton. Prove the destination actually received this candidate.
        const auto* skeleton = *reinterpret_cast<std::byte* const*>(
            static_cast<const std::byte*>(interfacePointer) + 0x10);
        const auto* records = skeleton == nullptr ? nullptr :
            *reinterpret_cast<std::byte* const*>(skeleton);
        if (records == nullptr ||
            *reinterpret_cast<const LONG*>(skeleton + kSkeletonBoneCountOffset) <= 0 ||
            *reinterpret_cast<const LONG*>(skeleton + kSkeletonBoneCountOffset) >
                static_cast<LONG>(kMaximumBones) ||
            std::memcmp(records + 0x8,
                &candidate.attachmentLocal, sizeof(Matrix4)) != 0)
        {
            bfvr::ClearWeaponViewOffset();
            return false;
        }
    }
    __except (EXCEPTION_EXECUTE_HANDLER)
    {
        bfvr::ClearWeaponViewOffset();
        return false;
    }
    const auto identity = IdentityMatrix();
    const auto& pose = candidate.pose;
    // Native draw already consumes the replacement. Never replay its delta.
    bfvr::PublishNativeArmWeaponVisualPose(
        identity, identity, pose.nativeHandWorld, pose.targetHandWorld,
        pose.controllerGunWorld, pose.controllerAimPointerWorld,
        pose.soldier, pose.activeItem, pose.activeItemIndex,
        pose.controllerGeneration, 0, pose.scopeTrackedGunWorld, pose.scopeTrackedGunValid);
    return true;
}
