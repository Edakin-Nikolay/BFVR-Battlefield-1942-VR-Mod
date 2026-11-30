    void ObserveActiveItemAttachment(
        void* animatedBundleInterface,
        LONG boneIndex,
        const Matrix4* handWorld,
        const void* callerReturn) noexcept
    {
        if (gameImage_ == nullptr || animatedBundleInterface == nullptr ||
            handWorld == nullptr || boneIndex != 0 ||
            callerReturn !=
                gameImage_ + kActiveItemAttachmentCallerReturnRva)
        {
            return;
        }
        const PendingLocalActiveItemAttachment pending =
            pendingLocalActiveItemAttachment_;
        pendingLocalActiveItemAttachment_ = {};
        void* const soldier = pending.soldier;
        if (soldier == nullptr || pending.handWorld != handWorld ||
            soldier != bfvr::ReadCurrentBFSoldierVrCameraSoldier() ||
            !IsLocalPlayerAlive())
        {
            return;
        }
        auto* const item = static_cast<std::byte*>(
            animatedBundleInterface) - kAnimatedBundleInterfaceOffset;
        LONG activeItemIndex = -1;
        __try
        {
            activeItemIndex =
                *reinterpret_cast<const LONG*>(
                    static_cast<const std::byte*>(soldier) +
                    kSoldierActiveItemIndexOffset);
        }
        __except (EXCEPTION_EXECUTE_HANDLER)
        {
            activeItemIndex = -1;
        }
        bfvr::BFSoldierAttachmentPoseSample currentSample = {};
        currentSample.skeleton = pending.skeleton;
        currentSample.leftHandBone = pending.leftHandBone;
        currentSample.controllerInjected = pending.controllerInjected;
        if (referenceFrameSourceValid_)
        {
            const auto world = bfvr::ReadBf1942ObjectTransform(soldier);
            if (world.has_value())
            {
                currentSample.soldierWorld = *world;
                currentSample.soldierWorldValid = true;
            }
        }
        if (!SafeCopyMatrix(handWorld, currentSample.rightHandLocal))
        {
            InterlockedIncrement(&activeItemAlignmentFailures_);
            return;
        }
        if (pending.leftHandWorld != nullptr && pending.leftHandBone >= 0)
        {
            currentSample.leftHandValid = SafeCopyMatrix(
                pending.leftHandWorld,
                currentSample.leftHandLocal);
        }
        AcquireSRWLockExclusive(&attachmentPosePairerLock_);
        const auto previousSample = attachmentPosePairer_.Advance(
            soldier,
            pending.skeleton,
            animatedBundleInterface,
            currentSample);
        ReleaseSRWLockExclusive(&attachmentPosePairerLock_);

        bool shouldCapture = false;
        AcquireSRWLockExclusive(&activeItemAlignmentLock_);
        if (activeItemSoldier_ != soldier ||
            activeItemInterface_ != animatedBundleInterface ||
            (referenceFrameSourceValid_ &&
                (activeItemIndex_ != activeItemIndex ||
                 activeItemReferenceSkeleton_ != pending.skeleton)))
        {
            activeItemSoldier_ = soldier;
            activeItemInterface_ = animatedBundleInterface;
            activeItem_ = item;
            activeItemIndex_ = activeItemIndex;
            activeItemAlignmentValid_ = false;
            activeItemHandFromFire_ = {};
            activeItemLeftHandFromRightHand_ = {};
            activeItemNativeLeftHandLocal_ = {};
            activeItemLeftHandBone_ = -1;
            activeItemLeftSupportPoseValid_ = false;
            activeItemReferenceFrames_.reset();
            activeItemReferenceSkeleton_ = pending.skeleton;
            InterlockedIncrement(&activeItemChanges_);
            if (InterlockedIncrement(&loggedActiveItemChanges_) <= 8)
            {
                WriteLog(
                    L"Native 1P arm observed a new game-selected active item: soldier=%p item=%p interface=%p activeItemIndex=%ld. Controller IK is withheld for one deferred native attachment pair; no shot is required.",
                    soldier,
                    item,
                    animatedBundleInterface,
                    activeItemIndex);
            }
        }
        else if (!activeItemAlignmentValid_)
        {
            shouldCapture = previousSample.has_value() &&
                bfvr::IsNativeAttachmentCalibrationSampleEligible(
                    referenceFrameSourceValid_, previousSample->controllerInjected);
        }
        ReleaseSRWLockExclusive(&activeItemAlignmentLock_);
        if (!shouldCapture)
        {
            return;
        }

        const auto soldierTransform = referenceFrameSourceValid_
            ? (previousSample->soldierWorldValid
                ? std::optional<Matrix4>(previousSample->soldierWorld)
                : std::nullopt)
            : bfvr::ReadBf1942ObjectTransform(soldier);
        if (!soldierTransform.has_value())
        {
            InterlockedIncrement(&activeItemAlignmentFailures_);
            return;
        }
        const Matrix4 nativeHandLocal = previousSample->rightHandLocal;
        const Matrix4 nativeHandWorld = Multiply(
            nativeHandLocal,
            *soldierTransform);
        const auto nativeFireWorld =
            bfvr::ReadBf1942ObjectTransform(item);
        if (!nativeFireWorld.has_value() || !IsFinite(nativeHandWorld))
        {
            InterlockedIncrement(&activeItemAlignmentFailures_);
            return;
        }
        const auto handFromFire =
            bfvr::stereo::MakeD3D8NativeHandFromFunctionalTransform(
                *nativeFireWorld,
                nativeHandWorld);
        if (!handFromFire.has_value())
        {
            InterlockedIncrement(&activeItemAlignmentFailures_);
            return;
        }

        Matrix4 nativeLeftHandLocal = previousSample->leftHandLocal;
        Matrix4 leftHandFromRightHand = {};
        bool hasLeftSupportPose = false;
        Matrix4 nativeLeftHandWorld = {};
        if (previousSample->leftHandValid &&
            previousSample->leftHandBone >= 0)
        {
            const auto inverseNativeHandWorld =
                Invert(nativeHandWorld);
            if (inverseNativeHandWorld.has_value())
            {
                nativeLeftHandWorld = Multiply(
                    nativeLeftHandLocal,
                    *soldierTransform);
                leftHandFromRightHand = Multiply(
                    nativeLeftHandWorld,
                    *inverseNativeHandWorld);
                hasLeftSupportPose =
                    IsFinite(nativeLeftHandWorld) &&
                    IsFinite(leftHandFromRightHand);
            }
            if (!hasLeftSupportPose)
            {
                InterlockedIncrement(&leftSupportCaptureFailures_);
            }
        }
        if (hasLeftSupportPose) primarySupportPoseCache_.Resolve(
            soldier, pending.skeleton, item, activeItemIndex,
            leftHandFromRightHand, appendLog_);

        // Capture immutable template frames alongside the exact native item
        // relation, not from either solved/animated wrist. Right default does
        // not traverse template bones. Unsupported sources remain unavailable.
        std::optional<bfvr::BFSoldierReferenceFrames> referenceFrames;
        bool barPalmCandidate = false;
        if (hasLeftSupportPose && referenceFrameSourceValid_ &&
            bfvr::settings::DecodeUserSettings(
                bfvr::settings::ProcessUserSettingsRuntime().Current())
                    .dominantHand == bfvr::settings::DominantHand::Left)
        {
            barPalmCandidate = bfvr::MatchesBFSoldierBar1918PalmTemplate(item, activeItemIndex) &&
                HasBar1918ItemSkeleton(animatedBundleInterface);
            referenceFrames = bfvr::ReadBFSoldierReferenceFrames(
                soldier, pending.skeleton, pending.rightHandBone,
                previousSample->leftHandBone,
                barPalmCandidate ? &boneResolver_ : nullptr);
            if (referenceFrames.has_value() &&
                (!HasAnatomicalArmChain(pending.skeleton, pending.rightHandBone,
                    "Bip01 R Hand", "Bip01 R Forearm", "Bip01 R UpperArm") ||
                 !HasAnatomicalArmChain(pending.skeleton, previousSample->leftHandBone,
                    "Bip01 L Hand", "Bip01 L Forearm", "Bip01 L UpperArm")))
            {
                referenceFrames.reset();
            }
        }
        bool published = false;
        AcquireSRWLockExclusive(&activeItemAlignmentLock_);
        if (activeItemSoldier_ == soldier &&
            activeItemInterface_ == animatedBundleInterface &&
            activeItem_ == item && !activeItemAlignmentValid_ &&
            (!referenceFrameSourceValid_ ||
                (activeItemIndex_ == activeItemIndex &&
                 activeItemReferenceSkeleton_ == pending.skeleton)))
        {
            activeItemHandFromFire_ = *handFromFire;
            activeItemReferenceFrames_ = referenceFrames;
            activeItemReferenceSkeleton_ = pending.skeleton;
            activeItemNativeRightHandLocal_ = nativeHandLocal;
            activeItemNativeRightHandBone_ = pending.rightHandBone;
            activeItemAlignmentValid_ = true;
            if (hasLeftSupportPose)
            {
                activeItemLeftHandFromRightHand_ = leftHandFromRightHand;
                activeItemNativeLeftHandLocal_ = nativeLeftHandLocal;
                activeItemLeftHandBone_ =
                    static_cast<LONG>(previousSample->leftHandBone);
                activeItemLeftSupportPoseValid_ = true;
            }
            published = true;
        }
        ReleaseSRWLockExclusive(&activeItemAlignmentLock_);
        if (published)
        {
            if (referenceFrameSourceValid_)
            {
                WriteLog(
                    L"Experimental left runtime reference capture: soldier=%p skeleton=%p item=%p rightBone=%ld leftBone=%ld referenceReady=%d barPalmCandidate=%d barPalmLocalZ=%d barGripRig=%d.",
                    soldier, pending.skeleton, item, pending.rightHandBone,
                    static_cast<LONG>(previousSample->leftHandBone),
                    referenceFrames.has_value() ? 1 : 0,
                    barPalmCandidate ? 1 : 0,
                    referenceFrames && referenceFrames->palmLocalZ ? 1 : 0,
                    referenceFrames && referenceFrames->barGripFingerBones ? 1 : 0);
            }
            InterlockedIncrement(&activeItemAlignments_);
            WriteLog(
                L"Native 1P arm adopted the selected item's authored hand-from-functional rotation: soldier=%p item=%p nativeHand=(%.4f,%.4f,%.4f) nativeFunctional=(%.4f,%.4f,%.4f). The same relation supports direct primary aim or inverse non-primary anatomical grip ownership.",
                soldier,
                item,
                nativeHandWorld.values[3][0],
                nativeHandWorld.values[3][1],
                nativeHandWorld.values[3][2],
                nativeFireWorld->values[3][0],
                nativeFireWorld->values[3][1],
                nativeFireWorld->values[3][2]);
            if (hasLeftSupportPose)
            {
                const float supportSpan = std::sqrt(DistanceSquared(
                    {nativeHandWorld.values[3][0],
                     nativeHandWorld.values[3][1],
                     nativeHandWorld.values[3][2]},
                    {nativeLeftHandWorld.values[3][0],
                     nativeLeftHandWorld.values[3][1],
                     nativeLeftHandWorld.values[3][2]}));
                InterlockedIncrement(&leftSupportCaptures_);
                WriteLog(
                    L"Native 1P off-hand probe captured the matched attachment-update native left-to-right-hand relation without applying it: soldier=%p item=%p activeItemIndex=%ld leftBone=%ld nativeLeft=(%.4f,%.4f,%.4f) handSpan=%.4f. Primary-slot visual support may preserve this relation; close sidearms use a user-captured cup because BF1942's native left pose is not assumed to be a grip.",
                    soldier,
                    item,
                    activeItemIndex,
                    static_cast<LONG>(previousSample->leftHandBone),
                    nativeLeftHandWorld.values[3][0],
                    nativeLeftHandWorld.values[3][1],
                    nativeLeftHandWorld.values[3][2],
                    supportSpan);
            }
        }
    }

    void ArmLocalActiveItemAttachmentObservation(
        void* skeleton, bool controllerInjected, bool visiblePass) noexcept
    {
        pendingLocalActiveItemAttachment_ = {};
        void* const soldier = bfvr::ReadCurrentBFSoldierVrCameraSoldier();
        if (skeleton == nullptr || soldier == nullptr || !IsLocalPlayerAlive())
        {
            return;
        }
        __try
        {
            const auto* const soldierBytes =
                static_cast<const std::byte*>(soldier);
            if (soldierBytes[kSoldierFirstPersonStateOffset] == std::byte{0} ||
                *reinterpret_cast<void* const*>(
                    soldierBytes + kSoldierAnimationSkeletonOffset) !=
                    skeleton)
            {
                return;
            }
            const void* const soldierTemplate =
                *reinterpret_cast<void* const*>(
                    soldierBytes + kSoldierTemplateOffset);
            if (soldierTemplate == nullptr)
            {
                return;
            }
            const LONG handBone = *reinterpret_cast<const LONG*>(
                static_cast<const std::byte*>(soldierTemplate) +
                kTemplateRightHandBoneOffset);
            const LONG boneCount = *reinterpret_cast<const LONG*>(
                static_cast<const std::byte*>(skeleton) +
                kSkeletonBoneCountOffset);
            std::byte* const boneRecords =
                *reinterpret_cast<std::byte* const*>(
                    static_cast<const std::byte*>(skeleton) +
                    kSkeletonBoneRecordsOffset);
            if (handBone < 0 || handBone >= boneCount ||
                handBone >= static_cast<LONG>(kMaximumBones) ||
                boneRecords == nullptr)
            {
                return;
            }
            const LONG leftHandBone = ResolveLeftHandBone(skeleton);
            const Matrix4* const leftHandWorld =
                leftHandBone >= 0 && leftHandBone < boneCount &&
                leftHandBone != handBone
                ? reinterpret_cast<const Matrix4*>(
                      boneRecords +
                      static_cast<std::size_t>(leftHandBone) *
                          kBoneRecordStride +
                      kBoneFinalMatrixOffset)
                : nullptr;
            pendingLocalActiveItemAttachment_ = {
                soldier, skeleton,
                reinterpret_cast<const Matrix4*>(
                    boneRecords +
                    static_cast<std::size_t>(handBone) * kBoneRecordStride +
                    kBoneFinalMatrixOffset),
                leftHandWorld,
                leftHandWorld == nullptr ? -1 : leftHandBone,
                handBone,
                controllerInjected,
                visiblePass};
        }
        __except (EXCEPTION_EXECUTE_HANDLER)
        {
            pendingLocalActiveItemAttachment_ = {};
        }
    }
