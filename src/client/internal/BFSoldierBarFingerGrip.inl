    void InitializeBarGripPhaseSource() noexcept
    {
        barGripStateString_ = nullptr;
        InterlockedExchange(&barGripReported_, 0);
        if (gameImage_ == nullptr) return;
        // updateAnimations applies the +0x304 machine to first person, and
        // may layer +0x38c; update reads the shared state vector and constructor
        // copies the authored name into the state's +0x130 game string.
        constexpr BYTE apply[] = {0x46, 0x83, 0xC7, 0x44, 0x83, 0xFE, 0x02, 0x7C, 0xD5,
            0x8D, 0xB5, 0x8C, 0x03, 0x00, 0x00, 0x8B, 0xCE, 0xE8, 0x26, 0x04, 0x2F, 0x00};
        constexpr BYTE machine[] = {0x8D, 0xBD, 0xC0, 0x02, 0x00, 0x00, 0x8A, 0x85,
            0x90, 0x02, 0x00, 0x00, 0x84, 0xC0, 0x74, 0x04, 0x85, 0xF6, 0x74, 0x14};
        constexpr BYTE stateIndex[] = {0x8B, 0x41, 0x20, 0xC3};
        constexpr BYTE manager[] = {0x8B, 0x15};
        constexpr BYTE stateVector[] = {0x8B, 0x7A, 0x18, 0x3B, 0xFB, 0x0F, 0x84, 0xF4,
            0x01, 0x00, 0x00, 0x8B, 0x4A, 0x1C, 0x2B, 0xCF, 0xC1, 0xF9, 0x02};
        constexpr BYTE stateName[] = {0x52, 0x8D, 0x8E, 0x30, 0x01, 0x00, 0x00, 0xFF, 0x15};
        constexpr BYTE stateClip[] = {0x8D, 0x8F, 0x4C, 0x01, 0x00, 0x00};
        constexpr BYTE blendDone[] = {0x89, 0x5E, 0x38, 0xC7, 0x46, 0x34, 0x00, 0x00, 0x80, 0x3F};
        constexpr BYTE signedIndex[] = {0x8B, 0x4E, 0x20, 0x85, 0xC9, 0x0F, 0x8C, 0x8F, 0, 0, 0};
        constexpr BYTE outgoingBranch[] = {0x8B, 0x46, 0x38, 0x85, 0xC0, 0x8B, 0x7C, 0x24, 0x18,
            0x8B, 0x5C, 0x24, 0x10, 0x74, 0x23};
        constexpr BYTE stateBlend[] = {0x8B, 0x46, 0x3C, 0x57, 0x51, 0xD9, 0x1C, 0x24,
            0x50, 0x53, 0xE8, 0x38, 0x84, 0x05, 0x00};
        if (!HasExpectedPrefix(gameImage_ + 0xFB3A4, apply, sizeof(apply)) ||
            !HasExpectedPrefix(gameImage_ + 0xFB37C, machine, sizeof(machine)) ||
            !HasExpectedPrefix(gameImage_ + 0x3EB7E0, stateIndex, sizeof(stateIndex)) ||
            !HasExpectedPrefix(gameImage_ + 0x213C60, manager, sizeof(manager)) ||
            !HasExpectedPrefix(gameImage_ + 0x213C83, stateVector, sizeof(stateVector)) ||
            !HasExpectedPrefix(gameImage_ + 0x215D1C, stateName, sizeof(stateName)) ||
            !HasExpectedPrefix(gameImage_ + 0x213D6E, stateClip, sizeof(stateClip)) ||
            !HasExpectedPrefix(gameImage_ + 0x213D18, blendDone, sizeof(blendDone)) ||
            !HasExpectedPrefix(gameImage_ + 0x213291, signedIndex, sizeof(signedIndex)) ||
            !HasExpectedPrefix(gameImage_ + 0x2132D6, outgoingBranch, sizeof(outgoingBranch)) ||
            !HasExpectedPrefix(gameImage_ + 0x2132F9, stateBlend, sizeof(stateBlend))) return;
        __try
        {
            const void* managerSlot = nullptr;
            std::memcpy(&managerSlot, gameImage_ + 0x213C62, sizeof(managerSlot));
            if (managerSlot != gameImage_ + 0x5C9664) return;
            const auto module = GetModuleHandleW(L"BFCPRT.dll");
            if (module != nullptr)
                barGripStateString_ = reinterpret_cast<BarGripStateStringFn>(GetProcAddress(module,
                    "?c_str@?$basic_string@DU?$char_traits@D@std@@V?$allocator@D@2@@std@@QBEPBDXZ"));
        }
        __except (EXCEPTION_EXECUTE_HANDLER)
        {
            barGripStateString_ = nullptr;
        }
    }

    struct BarGripPhase
    {
        char name[48] = {};
        LONG overlay = LONG_MIN;
        float weight = 0;
        bool outgoing = false;
        bool clipValid = false;
    };

    bool ReadBarGripPhase(const void* soldier, BarGripPhase& phase) const noexcept
    {
        if (barGripStateString_ == nullptr) return false;
        __try
        {
            const auto* bytes = static_cast<const std::byte*>(soldier);
            const auto* machine = bytes + 0x304;
            phase.overlay = *reinterpret_cast<const LONG*>(bytes + 0x3AC);
            phase.weight = *reinterpret_cast<const float*>(machine + 0x34);
            phase.outgoing = *reinterpret_cast<const void* const*>(machine + 0x38) != nullptr;
            const auto current = *reinterpret_cast<const LONG*>(machine + 0x20);
            const auto* manager = *reinterpret_cast<const std::byte* const*>(gameImage_ + 0x5C9664);
            if (manager == nullptr || current < 0 ||
                current != *reinterpret_cast<const LONG*>(machine + 0x24) ||
                *reinterpret_cast<const void* const*>(machine + 0x2C) == nullptr) return false;
            const auto begin = *reinterpret_cast<const std::uintptr_t*>(manager + 0x18);
            const auto end = *reinterpret_cast<const std::uintptr_t*>(manager + 0x1C);
            if (begin == 0 || end < begin || (end - begin) % sizeof(void*) != 0 ||
                end - begin > 65536 * sizeof(void*) ||
                static_cast<std::uintptr_t>(current) >= (end - begin) / sizeof(void*)) return false;
            const auto* state = reinterpret_cast<const std::byte* const*>(begin)[current];
            if (state == nullptr || *reinterpret_cast<const LONG*>(state + 0x12C) != current)
                return false;
            const char* source = barGripStateString_(state + 0x130);
            if (source == nullptr) return false;
            for (std::size_t i = 0; i < std::size(phase.name) - 1; ++i)
            {
                phase.name[i] = source[i];
                if (phase.name[i] == '\0')
                {
                    constexpr std::uintptr_t clipStride = 0xC;
                    const auto clip = *reinterpret_cast<const std::uintptr_t*>(machine + 0x2C);
                    const auto clipBegin = *reinterpret_cast<const std::uintptr_t*>(state + 0x150);
                    const auto clipEnd = *reinterpret_cast<const std::uintptr_t*>(state + 0x154);
                    phase.clipValid = clipBegin != 0 && clipEnd > clipBegin &&
                        (clipEnd - clipBegin) % clipStride == 0 &&
                        clip >= clipBegin && clip < clipEnd && (clip - clipBegin) % clipStride == 0 &&
                        *reinterpret_cast<const void* const*>(clip) != nullptr;
                    return phase.clipValid;
                }
            }
            return false;
        }
        __except (EXCEPTION_EXECUTE_HANDLER)
        {
            return false;
        }
    }

    struct BarFingerFinalChain
    {
        bfvr::stereo::FingerChain local = {}, original = {}, replacement = {};
        std::array<Matrix4*, 3> final = {};
        Matrix4 wrist = {};
    };

    template<std::size_t N>
    bool PrepareBarFingerFinals(const PendingLocalActiveItemAttachment& pending,
        const std::array<bfvr::BarGripFingerBones::Chain, N>& bones,
        std::array<BarFingerFinalChain, N>& chains, LONG wristOverride = -1) noexcept
    {
        __try
        {
            const auto* skeleton = static_cast<const std::byte*>(pending.skeleton);
            auto* records = *reinterpret_cast<std::byte* const*>(skeleton + kSkeletonBoneRecordsOffset);
            const LONG count = *reinterpret_cast<const LONG*>(skeleton + kSkeletonBoneCountOffset);
            if (records == nullptr || count != 67) return false;
            for (std::size_t i = 0; i < chains.size(); ++i)
            {
                auto& chain = chains[i];
                const LONG wrist = wristOverride >= 0 ? wristOverride :
                    (i < 2 ? pending.leftHandBone : pending.rightHandBone);
                if (wrist < 0 || wrist >= count) return false;
                const auto* parent = records + wrist * kBoneRecordStride;
                if (!SafeCopyMatrix(reinterpret_cast<const Matrix4*>(parent + kBoneFinalMatrixOffset),
                        chain.wrist)) return false;
                Matrix4 parentFinal = chain.wrist;
                for (std::size_t j = 0; j < chain.local.size(); ++j)
                {
                    const int index = bones[i][j];
                    if (index <= wrist || index >= count) return false;
                    auto* record = records + index * kBoneRecordStride;
                    if (*reinterpret_cast<const std::byte* const*>(record + kTraceBoneParentOffset) != parent ||
                        *reinterpret_cast<const void* const*>(record + 0x88) != nullptr ||
                        *reinterpret_cast<const LONG*>(record + 0xDC) != -1 ||
                        *reinterpret_cast<const LONG*>(record + kBoneIkHandleIndexOffset) != -1)
                        return false;
                    chain.final[j] = reinterpret_cast<Matrix4*>(record + kBoneFinalMatrixOffset);
                    if (!SafeCopyMatrix(reinterpret_cast<const Matrix4*>(record + kTraceBoneLocalOffset),
                            chain.local[j]) || !SafeCopyMatrix(chain.final[j], chain.original[j])) return false;
                    const auto native = Multiply(chain.local[j], parentFinal);
                    for (std::size_t row = 0; row < 4; ++row)
                        for (std::size_t col = 0; col < 4; ++col)
                            if (!(std::fabs(native.values[row][col] -
                                    chain.original[j].values[row][col]) < 0.0005F)) return false;
                    parent = record;
                    parentFinal = chain.original[j];
                }
            }
            return true;
        }
        __except (EXCEPTION_EXECUTE_HANDLER)
        {
            return false;
        }
    }

    static bool CopyBarFingerFinal(Matrix4* destination, const Matrix4& source) noexcept
    {
        __try
        {
            std::memcpy(destination, &source, sizeof(source));
            return true;
        }
        __except (EXCEPTION_EXECUTE_HANDLER)
        {
            return false;
        }
    }

    template<std::size_t N>
    bool CommitBarFingerFinals(
        std::array<BarFingerFinalChain, N>& chains, std::size_t chainCount) noexcept
    {
        if (chainCount > chains.size()) return false;
        for (std::size_t i = 0; i < chainCount * 3; ++i)
        {
            auto& chain = chains[i / 3];
            if (CopyBarFingerFinal(chain.final[i % 3], chain.replacement[i % 3]))
                continue;
            for (std::size_t rollback = 0; rollback <= i; ++rollback)
                (void)CopyBarFingerFinal(
                    chains[rollback / 3].final[rollback % 3],
                    chains[rollback / 3].original[rollback % 3]);
            return false;
        }
        return true;
    }

    void TryApplyBarFingerGrip(const PendingLocalActiveItemAttachment& pending,
        const LeftWeaponAttachmentCandidate& candidate, bool attached) noexcept
    {
        using bfvr::stereo::BarFingerGripSource;
        struct HeldPose
        {
            const void* soldier = nullptr;
            const void* skeleton = nullptr;
            const void* item = nullptr;
            LONG epoch = 0;
            std::optional<std::array<bfvr::stereo::FingerChain, 4>> locals;
            std::optional<std::array<bfvr::stereo::FingerChain, 3>> extraLeftLocals;
            std::array<std::optional<bfvr::stereo::FingerChain>, 3> extraRightLocals = {};
        };
        static thread_local HeldPose held;
        if (!attached || !candidate.barGripFingerBones)
        {
            held.locals.reset();
            held.extraLeftLocals.reset();
            held.extraRightLocals = {};
            return;
        }
        if (held.soldier != pending.soldier || held.skeleton != pending.skeleton ||
            held.item != candidate.pose.activeItem || held.epoch != candidate.activationEpoch)
        {
            held.locals.reset();
            held.extraLeftLocals.reset();
            held.extraRightLocals = {};
            held.soldier = pending.soldier;
            held.skeleton = pending.skeleton;
            held.item = candidate.pose.activeItem;
            held.epoch = candidate.activationEpoch;
        }
        BarGripPhase phase;
        const char* state = phase.name;
        std::array<Matrix4, 3> rightExtraRoot = {};
        std::array<Matrix4, 3> rightExtraEnd = {};
        const auto source = ReadBarGripPhase(pending.soldier, phase)
            ? bfvr::stereo::SelectBar1918FingerGripSource(
                state, phase.weight, phase.outgoing, phase.overlay, held.locals.has_value())
            : BarFingerGripSource::Native;
        if (source == BarFingerGripSource::Native)
        {
            if (appendLog_ != nullptr)
            {
                const LONG bit = std::strstr(state, "Reload") != nullptr ? 4 :
                    std::strstr(state, "RaiseWeapon") != nullptr ? 8 : state[0] == '\0' ? 16 :
                    std::strstr(state, "Idle") != nullptr ? 512 : 32;
                if ((InterlockedOr(&barGripReported_, bit) & bit) == 0)
                    WriteLog(L"BAR_FINGER_GRIP skipped=phase state=%hs overlay=%ld weight=%.4f outgoing=%d clip=%d heldBase=%d.",
                        state[0] ? state : "unknown", phase.overlay, phase.weight, phase.outgoing,
                        phase.clipValid, held.locals.has_value());
            }
            return;
        }
        std::array<BarFingerFinalChain, 4> chains = {};
        if (!PrepareBarFingerFinals(pending, candidate.barGripFingerBones->primary, chains))
        {
            if ((InterlockedOr(&barGripReported_, 64) & 64) == 0)
                WriteLog(L"BAR_FINGER_GRIP skipped=rig state=%hs.", state);
            return;
        }
        const auto count = bfvr::stereo::Bar1918GripFingerChainCount(candidate.barSupportHeld);
        const bool capture = source == BarFingerGripSource::Capture;
        for (std::size_t i = 0; i < (capture ? chains.size() : count); ++i)
        {
            auto& target = chains[i];
            const auto mirrored = bfvr::stereo::MakeD3D8MirroredFingerFinals(
                source == BarFingerGripSource::Held ? (*held.locals)[i ^ 2] : chains[i ^ 2].local,
                target.local, target.wrist);
            if (!mirrored)
            {
                if ((InterlockedOr(&barGripReported_, 128) & 128) == 0)
                    WriteLog(L"BAR_FINGER_GRIP skipped=local state=%hs chain=%zu.", state, i);
                return;
            }
            target.replacement = *mirrored;
        }

        const std::optional<Matrix4> functionalLocal = candidate.barSupportHeld
            ? bfvr::stereo::MakeD3D8NativeHandFromFunctionalTransform(
                candidate.soldierWorld, candidate.pose.controllerGunWorld)
            : std::nullopt;
        bool rightThumbApplied = false;
        if (candidate.barSupportHeld && functionalLocal)
        {
            const auto adjusted =
                bfvr::stereo::MakeD3D8BarThumbTowardsForegrip(
                    chains[2].replacement, *functionalLocal);
            if (adjusted)
            {
                chains[2].replacement = *adjusted;
                rightThumbApplied = true;
            }
        }

        // Touch only consumed final digit matrices after the exact attachment
        // has been installed. Native animation locals never need restoration.
        if (!CommitBarFingerFinals(chains, count)) return;

        std::array<BarFingerFinalChain, 3> extraChains = {};
        bool extraReady = source != BarFingerGripSource::Held ||
            held.extraLeftLocals.has_value();
        for (const auto& chain : candidate.barGripFingerBones->extraLeft)
            extraReady = extraReady && chain.has_value();
        std::array<bfvr::BarGripFingerBones::Chain, 3> extraBones = {};
        if (extraReady)
        {
            for (std::size_t i = 0; i < extraBones.size(); ++i)
                extraBones[i] = *candidate.barGripFingerBones->extraLeft[i];
            extraReady = PrepareBarFingerFinals(
                pending, extraBones, extraChains, pending.leftHandBone);
        }
        if (extraReady)
        {
            for (std::size_t i = 0; i < extraChains.size(); ++i)
            {
                const auto& target = extraChains[i];
                const auto& pose = source == BarFingerGripSource::Held &&
                    held.extraLeftLocals
                    ? (*held.extraLeftLocals)[i] : target.local;
                const auto finals =
                    bfvr::stereo::MakeD3D8RelaxedBarGripFingerFinals(
                        pose, target.local, target.wrist);
                if (!finals)
                {
                    extraReady = false;
                    break;
                }
                extraChains[i].replacement = *finals;
            }
            if (extraReady) extraReady = CommitBarFingerFinals(extraChains, extraChains.size());
        }
        if (capture)
        {
            auto& locals = held.locals.emplace();
            for (std::size_t i = 0; i < chains.size(); ++i) locals[i] = chains[i].local;
            if (extraReady)
            {
                auto& extraLocals = held.extraLeftLocals.emplace();
                for (std::size_t i = 0; i < extraChains.size(); ++i)
                    extraLocals[i] = extraChains[i].local;
            }
        }
        const LONG bit = candidate.barSupportHeld ? 2 : 1;
        if ((InterlockedOr(&barGripReported_, bit) & bit) == 0)
        {
            WriteLog(L"BAR_FINGER_GRIP state=%hs generation=%ld heldRight=%d joints=%zu overlay=%ld.",
                state, candidate.pose.controllerGeneration, candidate.barSupportHeld ? 1 : 0, count * 3,
                phase.overlay);
        }
        if (source == BarFingerGripSource::Held && std::strstr(state, "Idle") != nullptr &&
            (InterlockedOr(&barGripReported_, 256) & 256) == 0)
        {
            WriteLog(L"BAR_FINGER_GRIP held-idle state=%hs weight=%.4f joints=%zu.",
                state, phase.weight, count * 3);
        }
        if (extraReady && (InterlockedOr(&barGripReported_, 1024) & 1024) == 0)
        {
            const char* extraSource = source == BarFingerGripSource::Held ? "held" :
                source == BarFingerGripSource::Capture ? "capture" : "live";
            WriteLog(L"BAR_FINGER_GRIP extraLeft source=%hs success=1 joints=9 state=%hs.",
                extraSource, state);
        }
        unsigned rightExtraMask = 0;
        std::array<BarFingerFinalChain, 4> rollChains = {};
        if (capture)
            for (auto& locals : held.extraRightLocals) locals.reset();
        if (capture || candidate.barSupportHeld)
        {
            for (std::size_t i = 0; i < candidate.barGripFingerBones->extraRight.size(); ++i)
            {
                const auto& optionalBones = candidate.barGripFingerBones->extraRight[i];
                if (!optionalBones) continue;
                std::array<bfvr::BarGripFingerBones::Chain, 1> bones = {*optionalBones};
                std::array<BarFingerFinalChain, 1> chain = {};
                if (!PrepareBarFingerFinals(
                    pending, bones, chain, pending.rightHandBone)) continue;
                if (capture) held.extraRightLocals[i] = chain[0].local;
                if (!candidate.barSupportHeld) continue;
                if (source == BarFingerGripSource::Held && !held.extraRightLocals[i]) continue;
                const auto& pose = source == BarFingerGripSource::Held
                    ? *held.extraRightLocals[i] : chain[0].local;
                const auto finals = bfvr::stereo::MakeD3D8RelaxedBarGripFingerFinals(
                    pose, chain[0].local, chain[0].wrist, i == 2 ? 10.0F : 6.0F);
                if (!finals) continue;
                chain[0].replacement = *finals;
                if (!CommitBarFingerFinals(chain, chain.size())) continue;
                rightExtraMask |= 1u << i;
                rollChains[i + 1] = chain[0];
                rollChains[i + 1].original = chain[0].replacement;
                if (barFingerTraceEnabled_ &&
                    (InterlockedCompareExchange(&barGripReported_, 8192, 8192) & 8192) == 0)
                {
                    rightExtraRoot[i] = chain[0].replacement[0];
                    rightExtraEnd[i] = chain[0].replacement[2];
                }
            }
        }
        // R15 cosmetic: roll the exact committed right-hand finger finals about
        // the wrist->thumb-root axis by -2 deg so the four digit roots seat
        // nearer the gun longitudinal line. Reuses the R14 committed baseline
        // (never native pre-R14) on a separate chain set; only the fully
        // committed held BAR grip qualifies. Best-effort grouped rollback only.
        constexpr float kBarFingerRollDegrees = -2.0F;
        int rollDeg = 0;
        bool rollCommitFailed = false;
        if (candidate.barSupportHeld && rightThumbApplied &&
            count == chains.size() && rightExtraMask == 7u)
        {
            const std::array<bfvr::stereo::FingerChain, 4> r14 = {
                chains[3].replacement, rollChains[1].replacement,
                rollChains[2].replacement, rollChains[3].replacement};
            const auto rolled = bfvr::stereo::MakeD3D8BarSupportDigitRoll(
                r14, chains[2].wrist, chains[2].replacement[0], kBarFingerRollDegrees);
            if (rolled)
            {
                rollChains[0] = chains[3];
                rollChains[0].original = chains[3].replacement;
                rollChains[0].replacement = (*rolled)[0];
                for (std::size_t i = 1; i < rollChains.size(); ++i)
                    rollChains[i].replacement = (*rolled)[i];
                if (CommitBarFingerFinals(rollChains, rollChains.size()))
                {
                    rollDeg = static_cast<int>(kBarFingerRollDegrees);
                    chains[3].replacement = (*rolled)[0];
                    if (barFingerTraceEnabled_ &&
                        (InterlockedCompareExchange(&barGripReported_, 8192, 8192) & 8192) == 0)
                    {
                        for (std::size_t i = 0; i < rightExtraRoot.size(); ++i)
                        {
                            rightExtraRoot[i] = (*rolled)[i + 1][0];
                            rightExtraEnd[i] = (*rolled)[i + 1][2];
                        }
                    }
                }
                else
                    rollCommitFailed = true;
            }
        }
        if (rightThumbApplied &&
            (InterlockedOr(&barGripReported_, 2048) & 2048) == 0)
            WriteLog(L"BAR_FINGER_GRIP rightThumb source=mirrored+support success=1.");
        if (rightExtraMask != 0 &&
            (InterlockedOr(&barGripReported_, 4096) & 4096) == 0)
            WriteLog(L"BAR_FINGER_GRIP rightExtra source=%hs mask=%u joints=%u.",
                source == BarFingerGripSource::Held ? "held" :
                    source == BarFingerGripSource::Capture ? "capture" : "live",
                rightExtraMask, static_cast<unsigned>(
                    ((rightExtraMask & 1u) != 0) + ((rightExtraMask & 2u) != 0) +
                    ((rightExtraMask & 4u) != 0)) * 3);
        // Deep-only one-shot palm-edge fit probe. Reuses committed finals only;
        // no pose/behavior change, no game-memory re-read. Gun-local coordinate
        // of a bone = bone * inverse(functionalLocal) via the existing
        // MakeD3D8NativeHandFromFunctionalTransform (fails closed to nullopt
        // when the rigid inverse is invalid).
        if (barFingerTraceEnabled_ && rightThumbApplied && functionalLocal &&
            rightExtraMask == 7u &&
            !rollCommitFailed &&
            (InterlockedCompareExchange(&barGripReported_, 8192, 8192) & 8192) == 0)
        {
            const auto toGun = [&](const Matrix4& m) -> std::optional<Matrix4>
            {
                return bfvr::stereo::MakeD3D8NativeHandFromFunctionalTransform(*functionalLocal, m);
            };
            const auto wrist = toGun(chains[2].wrist);
            const auto thumbR = toGun(chains[2].replacement[0]);
            const auto thumbE = toGun(chains[2].replacement[2]);
            const auto ixR = toGun(chains[3].replacement[0]);
            const auto ixE = toGun(chains[3].replacement[2]);
            const auto miR = toGun(rightExtraRoot[0]);
            const auto miE = toGun(rightExtraEnd[0]);
            const auto riR = toGun(rightExtraRoot[1]);
            const auto riE = toGun(rightExtraEnd[1]);
            const auto piR = toGun(rightExtraRoot[2]);
            const auto piE = toGun(rightExtraEnd[2]);
            if (wrist && thumbR && thumbE && ixR && ixE && miR && miE &&
                riR && riE && piR && piE &&
                (InterlockedOr(&barGripReported_, 8192) & 8192) == 0)
            {
                WriteLog(
                    L"BAR_PALM_LANDMARKS deep=1 state=%hs gen=%ld ovr=%ld "
                    L"wr=(%.4f,%.4f,%.4f) wx=(%.4f,%.4f,%.4f) wz=(%.4f,%.4f,%.4f) "
                    L"thr=(%.4f,%.4f,%.4f) the=(%.4f,%.4f,%.4f) "
                    L"ixr=(%.4f,%.4f,%.4f) ixe=(%.4f,%.4f,%.4f) "
                    L"mir=(%.4f,%.4f,%.4f) mie=(%.4f,%.4f,%.4f) "
                    L"rir=(%.4f,%.4f,%.4f) rie=(%.4f,%.4f,%.4f) "
                    L"pir=(%.4f,%.4f,%.4f) pie=(%.4f,%.4f,%.4f) roll_deg=%d.",
                    state, candidate.pose.controllerGeneration, phase.overlay,
                    wrist->values[3][0], wrist->values[3][1], wrist->values[3][2],
                    wrist->values[0][0], wrist->values[0][1], wrist->values[0][2],
                    wrist->values[2][0], wrist->values[2][1], wrist->values[2][2],
                    thumbR->values[3][0], thumbR->values[3][1], thumbR->values[3][2],
                    thumbE->values[3][0], thumbE->values[3][1], thumbE->values[3][2],
                    ixR->values[3][0], ixR->values[3][1], ixR->values[3][2],
                    ixE->values[3][0], ixE->values[3][1], ixE->values[3][2],
                    miR->values[3][0], miR->values[3][1], miR->values[3][2],
                    miE->values[3][0], miE->values[3][1], miE->values[3][2],
                    riR->values[3][0], riR->values[3][1], riR->values[3][2],
                    riE->values[3][0], riE->values[3][1], riE->values[3][2],
                    piR->values[3][0], piR->values[3][1], piR->values[3][2],
                    piE->values[3][0], piE->values[3][1], piE->values[3][2], rollDeg);
            }
        }
    }
