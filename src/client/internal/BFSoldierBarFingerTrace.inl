    using BarFingerLocals = std::array<std::array<Matrix4, 3>, 10>;

    static constexpr std::size_t kTraceBoneParentOffset = 0x4;
    static constexpr std::size_t kTraceBoneLocalOffset = 0x8;

    bool ReadBarFingerLocals(const PendingLocalActiveItemAttachment& pending,
        BarFingerLocals& locals, float& compositionError) const noexcept
    {
        __try
        {
            const auto* skeleton = static_cast<const std::byte*>(pending.skeleton);
            const auto* records = *reinterpret_cast<const std::byte* const*>(
                skeleton + kSkeletonBoneRecordsOffset);
            const LONG count = *reinterpret_cast<const LONG*>(skeleton + kSkeletonBoneCountOffset);
            if (records == nullptr || count != 67 || pending.leftHandBone != 21 ||
                pending.rightHandBone != 44)
            {
                return false;
            }
            for (std::size_t chain = 0; chain < locals.size(); ++chain)
            {
                const bool left = chain < 5;
                const auto digit = static_cast<unsigned>(chain % 5);
                const auto wrist = left ? pending.leftHandBone : pending.rightHandBone;
                const auto* parent = records + wrist * kBoneRecordStride;
                for (unsigned joint = 0; joint < locals[chain].size(); ++joint)
                {
                    char name[24] = {};
                    if (joint == 0)
                        sprintf_s(name, "Bip01 %c Finger%u", left ? 'L' : 'R', digit);
                    else
                        sprintf_s(name, "Bip01 %c Finger%u%u", left ? 'L' : 'R', digit, joint);
                    const auto index = boneResolver_.ResolveBoneIndex(pending.skeleton, name);
                    if (!index || *index <= wrist || *index >= count) return false;
                    const auto* record = records + *index * kBoneRecordStride;
                    if (*reinterpret_cast<const std::byte* const*>(
                            record + kTraceBoneParentOffset) != parent) return false;

                    auto& local = locals[chain][joint];
                    Matrix4 final = {}, parentFinal = {};
                    if (!SafeCopyMatrix(reinterpret_cast<const Matrix4*>(
                            record + kTraceBoneLocalOffset), local) ||
                        !SafeCopyMatrix(reinterpret_cast<const Matrix4*>(
                            record + kBoneFinalMatrixOffset), final) ||
                        !SafeCopyMatrix(reinterpret_cast<const Matrix4*>(
                            parent + kBoneFinalMatrixOffset), parentFinal)) return false;
                    const auto composed = Multiply(local, parentFinal);
                    for (std::size_t row = 0; row < 4; ++row)
                    {
                        if (std::fabs(local.values[row][3] - (row == 3 ? 1.0F : 0.0F)) > 0.0001F)
                            return false;
                        for (std::size_t col = 0; col < 4; ++col)
                        {
                            const float error = std::fabs(composed.values[row][col] - final.values[row][col]);
                            if (!std::isfinite(error)) return false;
                            if (error > compositionError) compositionError = error;
                        }
                    }
                    parent = record;
                }
            }
            return true;
        }
        __except (EXCEPTION_EXECUTE_HANDLER)
        {
            return false;
        }
    }

    void ObserveBarFingerLocals(const PendingLocalActiveItemAttachment& pending,
        void* itemInterface, const Matrix4* nativeWrist, LONG generation) noexcept
    {
        // Read only after native attachment/publish, never delaying freshness
        // checks. Native-only frames also provide useful deploy/reload samples.
        if (!pending.visiblePass || itemInterface == nullptr || nativeWrist == nullptr ||
            pending.handWorld != nativeWrist ||
            pending.soldier == nullptr || pending.skeleton == nullptr ||
            !TryAcquireSRWLockExclusive(&barFingerTraceLock_)) return;
        const DWORD now = GetTickCount();
        const bool due = barFingerTraceAttempts_ < 240 &&
            (barFingerTraceLastAt_ == 0 || now - barFingerTraceLastAt_ >= 200);
        if (due) barFingerTraceLastAt_ = now;
        ReleaseSRWLockExclusive(&barFingerTraceLock_);
        if (!due || pending.soldier != bfvr::ReadCurrentBFSoldierVrCameraSoldier() ||
            !IsLocalPlayerAlive() || !referenceFrameSourceValid_ ||
            bfvr::settings::DecodeUserSettings(bfvr::settings::ProcessUserSettingsRuntime().Current())
                .dominantHand != bfvr::settings::DominantHand::Left) return;

        const auto* item = static_cast<const std::byte*>(itemInterface) - kAnimatedBundleInterfaceOffset;
        LONG slot = -1;
        __try
        {
            const auto* soldier = static_cast<const std::byte*>(pending.soldier);
            if (soldier[kSoldierFirstPersonStateOffset] == std::byte{0} ||
                *reinterpret_cast<void* const*>(soldier + kSoldierAnimationSkeletonOffset) !=
                    pending.skeleton) return;
            slot = *reinterpret_cast<const LONG*>(soldier + kSoldierActiveItemIndexOffset);
        }
        __except (EXCEPTION_EXECUTE_HANDLER)
        {
            return;
        }
        if (!bfvr::MatchesBFSoldierBar1918PalmTemplate(item, slot) ||
            !HasBar1918ItemSkeleton(itemInterface)) return;

        AcquireSRWLockExclusive(&barFingerTraceLock_);
        const unsigned sample = ++barFingerTraceAttempts_;
        ReleaseSRWLockExclusive(&barFingerTraceLock_);
        if (sample > 240) return;
        BarFingerLocals locals = {};
        float compositionError = 0.0F;
        const bool captured = ReadBarFingerLocals(pending, locals, compositionError);
        if (!captured && sample != 1) return;
        WriteLog(L"BAR_FINGER_TRACE sample=%u tick=%lu generation=%ld soldier=%p skeleton=%p item=%p "
            L"injected=%d captured=%d composeError=%.6f", sample, now, generation, pending.soldier,
            pending.skeleton, item, pending.controllerInjected ? 1 : 0, captured ? 1 : 0,
            compositionError);
        if (!captured) return;

        // Each line contains three L joints, then three R joints; each joint
        // is four XYZ rows of a D3D8 row-vector local (rotation, translation).
        for (std::size_t digit = 0; digit < 5; ++digit)
        {
            wchar_t line[840] = {};
            int used = swprintf_s(line, L"BAR_FINGER_LOCAL sample=%u digit=%zu", sample, digit);
            for (std::size_t side = 0; side < 2 && used > 0; ++side)
            {
                for (const auto& local : locals[side * 5 + digit])
                {
                    const int written = _snwprintf_s(line + used, std::size(line) - used, _TRUNCATE,
                        L" | %.6f %.6f %.6f %.6f %.6f %.6f %.6f %.6f %.6f %.6f %.6f %.6f",
                        local.values[0][0], local.values[0][1], local.values[0][2],
                        local.values[1][0], local.values[1][1], local.values[1][2],
                        local.values[2][0], local.values[2][1], local.values[2][2],
                        local.values[3][0], local.values[3][1], local.values[3][2]);
                    if (written < 0) { used = -1; break; }
                    used += written;
                }
            }
            if (used > 0) appendLog_(line);
        }
    }
