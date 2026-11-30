    // Deep-only BAR support trace. Passive diagnostic only: never changes grip,
    // phase, IK, aim, weapon, contact, steering, or solver behavior. Reuses the
    // shared trace lock with its own bounded interval/cap.

    bool ReserveBarSupportTraceSample() noexcept
    {
        AcquireSRWLockExclusive(&barFingerTraceLock_);
        const DWORD now = GetTickCount();
        const bool due = barSupportSampleCount_ < kBarSupportSampleMaximum &&
            (barSupportSampleLastAt_ == 0 ||
             now - barSupportSampleLastAt_ >= kBarSupportSampleIntervalMs);
        bool reserved = false;
        if (due)
        {
            barSupportSampleLastAt_ = now;
            reserved = true;
            ++barSupportSampleCount_;
        }
        ReleaseSRWLockExclusive(&barFingerTraceLock_);
        return reserved;
    }

    void ObserveBarSupportTrace(
        const Matrix4& preGun,
        const Matrix4& postGun,
        const Matrix4& soldierWorld,
        const std::array<float, 3>& rightTargetPosition,
        const std::byte* rightBoneRecord,
        bool rightActive,
        bool offsetApplied,
        bool postCandidateValid,
        const BarSupportTraceStage& stage,
        LONG generation,
        LONG epoch) noexcept
    {
        // Called outside the skeleton hook's lexical SEH scope; only trivially
        // destructible values are passed by value/ref. Logs concise flags or a
        // single invalid reason per reserved sample; no invented metrics.
        const DWORD now = GetTickCount();
        if (!postCandidateValid)
        {
            WriteLog(
                L"BAR_SUPPORT_TRACE invalid tick=%lu generation=%ld epoch=%ld reason=notFinalized",
                now, generation, epoch);
            return;
        }
        if (!rightActive || rightBoneRecord == nullptr)
        {
            WriteLog(
                L"BAR_SUPPORT_TRACE invalid tick=%lu generation=%ld epoch=%ld reason=rightRestoreInactive",
                now, generation, epoch);
            return;
        }
        Matrix4 rightFinal = {};
        if (!SafeCopyMatrix(reinterpret_cast<const Matrix4*>(
                rightBoneRecord + kBoneFinalMatrixOffset), rightFinal))
        {
            WriteLog(
                L"BAR_SUPPORT_TRACE invalid tick=%lu generation=%ld epoch=%ld reason=rightFinalCopyFailed",
                now, generation, epoch);
            return;
        }
        // Soldier-local point matrix for the anatomical right support target.
        Matrix4 localRight = IdentityMatrix();
        localRight.values[3][0] = rightTargetPosition[0];
        localRight.values[3][1] = rightTargetPosition[1];
        localRight.values[3][2] = rightTargetPosition[2];
        const auto pointWorld =
            bfvr::stereo::MakeD3D8AttachedNativeHandMatrix(soldierWorld, localRight);
        if (!pointWorld.has_value())
        {
            WriteLog(
                L"BAR_SUPPORT_TRACE invalid tick=%lu generation=%ld epoch=%ld reason=pointWorldFailed",
                now, generation, epoch);
            return;
        }
        // Anchor: requested right target in the pre-finalization gun frame.
        // Target: same point in the post-finalization gun frame. Basis is how far
        // the gun moved the target. Achieved: solved right endpoint in the
        // post-finalization gun frame; IK is solved minus target. All signed
        // gun-local metres.
        const auto anchor =
            bfvr::stereo::MakeD3D8NativeHandFromFunctionalTransform(preGun, *pointWorld);
        const auto targetPostGun =
            bfvr::stereo::MakeD3D8NativeHandFromFunctionalTransform(postGun, *pointWorld);
        const Matrix4 rightFinalWorld = Multiply(rightFinal, soldierWorld);
        const auto achievedPostGun =
            bfvr::stereo::MakeD3D8NativeHandFromFunctionalTransform(postGun, rightFinalWorld);
        if (!anchor.has_value() || !targetPostGun.has_value() ||
            !achievedPostGun.has_value())
        {
            WriteLog(
                L"BAR_SUPPORT_TRACE invalid tick=%lu generation=%ld epoch=%ld reason=transformFailed",
                now, generation, epoch);
            return;
        }
        const auto& anchorT = anchor->values[3];
        const auto& targetT = targetPostGun->values[3];
        const auto& achievedT = achievedPostGun->values[3];
        // First-pass native solve error magnitude vs the same right target, in
        // skeleton space (world units == metres). NaN when the first-pass
        // snapshot is invalid so no false zero is reported.
        const float dx = stage.firstPassRightFinal.values[3][0] - rightTargetPosition[0];
        const float dy = stage.firstPassRightFinal.values[3][1] - rightTargetPosition[1];
        const float dz = stage.firstPassRightFinal.values[3][2] - rightTargetPosition[2];
        const float rawFirstErr = stage.firstValid
            ? std::sqrt(dx * dx + dy * dy + dz * dz)
            : std::numeric_limits<float>::quiet_NaN();
        // Nonfinite (degenerate/unknown geometry) first error is reported as
        // invalid rather than a false zero.
        const float firstErrMag = std::isfinite(rawFirstErr)
            ? rawFirstErr
            : std::numeric_limits<float>::quiet_NaN();
        const float reach = stage.reachMargin.has_value()
            ? *stage.reachMargin
            : std::numeric_limits<float>::quiet_NaN();
        WriteLog(
            L"BAR_SUPPORT_TRACE tick=%lu generation=%ld epoch=%ld offsetApplied=%d anchor=(%.4f,%.4f,%.4f) basis=(%.4f,%.4f,%.4f) ik=(%.4f,%.4f,%.4f) firstValid=%d firstErr_m=%.4f foundationRight=%d foundationLeft=%d secondPass=%d keepNativeRight=%d reachValid=%d reach_m=%.4f",
            now, generation, epoch, offsetApplied ? 1 : 0,
            anchorT[0], anchorT[1], anchorT[2],
            targetT[0] - anchorT[0], targetT[1] - anchorT[1], targetT[2] - anchorT[2],
            achievedT[0] - targetT[0], achievedT[1] - targetT[1], achievedT[2] - targetT[2],
            stage.firstValid ? 1 : 0, firstErrMag,
            stage.foundationRight ? 1 : 0, stage.foundationLeft ? 1 : 0,
            stage.foundationSecondPass ? 1 : 0, stage.keepNativeRight ? 1 : 0,
            stage.reachMargin.has_value() ? 1 : 0, reach);
    }
