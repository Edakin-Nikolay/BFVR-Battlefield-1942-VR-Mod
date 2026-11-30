#include "client/BFSoldierReferenceFrames.h"
#include "client/BFSoldierBoneResolver.h"
#include "stereo/NativeHandRetargetMath.h"
#include "stereo/WeaponFireAimMath.h"

#include <windows.h>

#include <array>
#include <cstddef>
#include <cstdint>
#include <cstring>

namespace
{
constexpr std::ptrdiff_t kTemplateCloneRva = 0x000FF975;
constexpr std::ptrdiff_t kSkeletonCloneRva = 0x000FF273;
constexpr std::size_t kTemplateOffset = 0x4C;
constexpr std::size_t kLiveSkeletonOffset = 0x298;
constexpr std::size_t kTemplateSkeletonOffset = 0x334;
constexpr std::size_t kSkeletonCountOffset = 4;
constexpr std::size_t kSkeletonRecordsOffset = 0;
constexpr std::size_t kBoneStride = 0xE8;
constexpr std::size_t kBoneNameIndexOffset = 0;
constexpr std::size_t kBoneParentOffset = 4;
constexpr std::size_t kBoneLocalMatrixOffset = 8;
constexpr std::size_t kMaximumBones = 256;

constexpr BYTE kTemplateClonePattern[] = {
    0x8B,0x87,0x34,0x03,0x00,0x00,0x50,0xE8,0x3F,0xF8,0xFF,0xFF,
    0x8B,0x8F,0x34,0x03,0x00,0x00,0x51,0x8B,0x8E,0x9C,0x02,0x00,
    0x00,0xE8,0x2D,0xF8,0xFF,0xFF};
constexpr BYTE kSkeletonClonePattern[] = {
    0x8B,0x06,0x8B,0x75,0x00,0x03,0xC2,0x03,0xF2,0xB9,0x3A,0x00,
    0x00,0x00,0x8B,0xF8,0xF3,0xA5,0xC7,0x40,0x04,0x00,0x00,0x00,0x00};

bool HasPattern(const void* address, const BYTE* pattern, std::size_t size) noexcept
{
    __try
    {
        return address != nullptr && std::memcmp(address, pattern, size) == 0;
    }
    __except (EXCEPTION_EXECUTE_HANDLER)
    {
        return false;
    }
}

struct Bone
{
    short nameIndex = -1;
    int parent = -1;
    bfvr::stereo::Matrix4 local = {};
};

bool ParentIndex(const std::byte* records, const void* parent,
    int count, int& index) noexcept
{
    index = -1;
    if (parent == nullptr)
    {
        return true;
    }
    const auto begin = reinterpret_cast<std::uintptr_t>(records);
    const auto address = reinterpret_cast<std::uintptr_t>(parent);
    if (address < begin || address - begin >=
            static_cast<std::size_t>(count) * kBoneStride ||
        (address - begin) % kBoneStride != 0)
    {
        return false;
    }
    index = static_cast<int>((address - begin) / kBoneStride);
    return true;
}

bfvr::stereo::Matrix4 Identity() noexcept
{
    bfvr::stereo::Matrix4 matrix = {};
    for (std::size_t i = 0; i < 4; ++i)
    {
        matrix.values[i][i] = 1;
    }
    return matrix;
}

bool ReadBone(const std::byte* records, int index, int count,
    bool reference, Bone& bone) noexcept
{
    __try
    {
        const std::byte* record = records +
            static_cast<std::size_t>(index) * kBoneStride;
        const void* parent = nullptr;
        std::memcpy(static_cast<void*>(&parent), record + kBoneParentOffset, sizeof(parent));
        std::memcpy(&bone.nameIndex, record + kBoneNameIndexOffset,
            sizeof(bone.nameIndex));
        if (!ParentIndex(records, parent, count, bone.parent))
        {
            return false;
        }
        if (reference)
        {
            const void* extraTransform = nullptr;
            int aliasBone = -1;
            int ikHandle = -1;
            std::memcpy(static_cast<void*>(&extraTransform), record + 0x88, sizeof(extraTransform));
            std::memcpy(&aliasBone, record + 0xDC, sizeof(aliasBone));
            std::memcpy(&ikHandle, record + 0xE0, sizeof(ikHandle));
            // These modifiers change Skeleton::transform semantics. Do not
            // reinterpret them as bind matrices or silently ignore them.
            if (extraTransform != nullptr || aliasBone != -1 || ikHandle != -1)
            {
                return false;
            }
            std::memcpy(&bone.local, record + kBoneLocalMatrixOffset,
                sizeof(bone.local));
            return bfvr::stereo::MakeD3D8AttachedNativeHandMatrix(
                Identity(), bone.local).has_value();
        }
        return true;
    }
    __except (EXCEPTION_EXECUTE_HANDLER)
    {
        return false;
    }
}

std::optional<bfvr::stereo::Matrix4> ComposeGlobal(
    const std::array<Bone, kMaximumBones>& bones,
    int count, int index) noexcept
{
    auto global = Identity();
    int steps = 0;
    while (index >= 0)
    {
        if (index >= count || ++steps > count)
        {
            return std::nullopt;
        }
        const Bone& bone = bones[static_cast<std::size_t>(index)];
        const auto composed = bfvr::stereo::MakeD3D8AttachedNativeHandMatrix(
            bone.local, global);
        if (!composed.has_value())
        {
            return std::nullopt;
        }
        global = *composed;
        index = bone.parent;
    }
    return global;
}

bool ReadPalmSymmetry(const bfvr::BFSoldierBoneResolver& resolver, void* live,
    const std::array<Bone, kMaximumBones>& bones, int count, int rightHand, int leftHand) noexcept
{
    bfvr::stereo::PalmLandmarks right = {}, left = {};
    constexpr const char* rightNames[] = {"Bip01 R Finger0", "Bip01 R Finger1", "Bip01 R Finger4"};
    constexpr const char* leftNames[] = {"Bip01 L Finger0", "Bip01 L Finger1", "Bip01 L Finger4"};
    for (std::size_t i = 0; i < right.size(); ++i)
    {
        const auto r = resolver.ResolveBoneIndex(live, rightNames[i]);
        const auto l = resolver.ResolveBoneIndex(live, leftNames[i]);
        if (!r || !l || *r < 0 || *l < 0 || *r >= count || *l >= count ||
            bones[*r].parent != rightHand || bones[*l].parent != leftHand)
        {
            return false;
        }
        for (std::size_t axis = 0; axis < 3; ++axis)
        {
            right[i][axis] = bones[*r].local.values[3][axis];
            left[i][axis] = bones[*l].local.values[3][axis];
        }
    }
    return bfvr::stereo::HasD3D8LocalZPalmSymmetry(right, left);
}

std::optional<bfvr::BarGripFingerBones> ReadBarGripFingerBones(
    const bfvr::BFSoldierBoneResolver& resolver, void* live,
    const std::array<Bone, kMaximumBones>& bones, int count, int rightHand, int leftHand) noexcept
{
    if (count != 67) return std::nullopt;
    constexpr const char* names[][3] = {
        {"Bip01 L Finger0", "Bip01 L Finger01", "Bip01 L Finger02"},
        {"Bip01 L Finger1", "Bip01 L Finger11", "Bip01 L Finger12"},
        {"Bip01 R Finger0", "Bip01 R Finger01", "Bip01 R Finger02"},
        {"Bip01 R Finger1", "Bip01 R Finger11", "Bip01 R Finger12"}};
    bfvr::BarGripFingerBones result = {};
    for (std::size_t chain = 0; chain < result.primary.size(); ++chain)
    {
        int parent = chain < 2 ? leftHand : rightHand;
        for (std::size_t joint = 0; joint < result.primary[chain].size(); ++joint)
        {
            const auto index = resolver.ResolveBoneIndex(live, names[chain][joint]);
            if (!index || *index <= parent || *index >= count || bones[*index].parent != parent)
                return std::nullopt;
            result.primary[chain][joint] = parent = *index;
        }
        for (int i = 0; i < count; ++i)
        {
            for (std::size_t joint = 0; joint < result.primary[chain].size(); ++joint)
            {
                if (bones[i].parent == result.primary[chain][joint] &&
                    (joint + 1 == result.primary[chain].size() || i != result.primary[chain][joint + 1]))
                    return std::nullopt;
            }
        }
    }

    constexpr const char* extraNames[][3] = {
        {"Bip01 L Finger2", "Bip01 L Finger21", "Bip01 L Finger22"},
        {"Bip01 L Finger3", "Bip01 L Finger31", "Bip01 L Finger32"},
        {"Bip01 L Finger4", "Bip01 L Finger41", "Bip01 L Finger42"}};
    const auto readOptionalChains = [&](const char* const (&chainNames)[3][3],
        int wrist, std::array<std::optional<bfvr::BarGripFingerBones::Chain>, 3>& output,
        bool checkOtherExtras) noexcept
    {
        for (std::size_t chain = 0; chain < output.size(); ++chain)
        {
            bfvr::BarGripFingerBones::Chain indices = {};
            int parent = wrist;
            bool valid = true;
            for (std::size_t joint = 0; joint < indices.size(); ++joint)
            {
                const auto index = resolver.ResolveBoneIndex(live, chainNames[chain][joint]);
                if (!index || *index <= parent || *index >= count || bones[*index].parent != parent)
                {
                    valid = false;
                    break;
                }
                for (const auto& primary : result.primary)
                    for (int primaryIndex : primary)
                        valid = valid && *index != primaryIndex;
                for (const auto& prior : output)
                    if (prior)
                        for (int priorIndex : *prior) valid = valid && *index != priorIndex;
                if (checkOtherExtras)
                    for (const auto& prior : result.extraLeft)
                        if (prior)
                            for (int priorIndex : *prior) valid = valid && *index != priorIndex;
                if (!valid) break;
                indices[joint] = parent = *index;
            }
            if (!valid) continue;
            for (int i = 0; i < count && valid; ++i)
                for (std::size_t joint = 0; joint < indices.size(); ++joint)
                    if (bones[i].parent == indices[joint] &&
                        (joint + 1 == indices.size() || i != indices[joint + 1]))
                    {
                        valid = false;
                        break;
                    }
            if (valid) output[chain] = indices;
        }
    };
    constexpr const char* rightExtraNames[3][3] = {
        {"Bip01 R Finger2", "Bip01 R Finger21", "Bip01 R Finger22"},
        {"Bip01 R Finger3", "Bip01 R Finger31", "Bip01 R Finger32"},
        {"Bip01 R Finger4", "Bip01 R Finger41", "Bip01 R Finger42"}};
    readOptionalChains(extraNames, leftHand, result.extraLeft, false);
    readOptionalChains(rightExtraNames, rightHand, result.extraRight, true);
    return result;
}

}

namespace bfvr
{
static_assert(sizeof(void*) == 4, "BF1942 reference layouts are x86 only");

bool ValidateBFSoldierReferenceFrameSource(void* gameImage) noexcept
{
    if (gameImage == nullptr)
    {
        return false;
    }
    const auto* image = static_cast<const std::byte*>(gameImage);
    return HasPattern(image + kTemplateCloneRva, kTemplateClonePattern,
                      sizeof(kTemplateClonePattern)) &&
        HasPattern(image + kSkeletonCloneRva, kSkeletonClonePattern,
                   sizeof(kSkeletonClonePattern));
}

std::optional<BFSoldierReferenceFrames> ReadBFSoldierReferenceFrames(
    void* soldier, void* expectedLiveSkeleton, int rightHandBone,
    int leftHandBone, const BFSoldierBoneResolver* palmResolver) noexcept
{
    if (soldier == nullptr || expectedLiveSkeleton == nullptr ||
        rightHandBone < 0 || leftHandBone < 0 || rightHandBone == leftHandBone)
    {
        return std::nullopt;
    }
    BFSoldierReferenceFrames result = {};
    __try
    {
        auto* object = static_cast<std::byte*>(soldier);
        void* live = nullptr;
        void* modelTemplate = nullptr;
        std::memcpy(static_cast<void*>(&modelTemplate), object + kTemplateOffset, sizeof(modelTemplate));
        std::memcpy(static_cast<void*>(&live), object + kLiveSkeletonOffset, sizeof(live));
        if (modelTemplate == nullptr || live != expectedLiveSkeleton)
        {
            return std::nullopt;
        }
        void* templateSkeleton = nullptr;
        std::memcpy(static_cast<void*>(&templateSkeleton),
                    static_cast<std::byte*>(modelTemplate) + kTemplateSkeletonOffset,
                    sizeof(templateSkeleton));
        if (templateSkeleton == nullptr || templateSkeleton == live)
        {
            return std::nullopt;
        }
        auto* liveBytes = static_cast<std::byte*>(live);
        auto* templateBytes = static_cast<std::byte*>(templateSkeleton);
        int liveCount = 0;
        int templateCount = 0;
        std::memcpy(&liveCount, liveBytes + kSkeletonCountOffset, sizeof(liveCount));
        std::memcpy(&templateCount, templateBytes + kSkeletonCountOffset, sizeof(templateCount));
        if (liveCount < 1 || liveCount > static_cast<int>(kMaximumBones) ||
            templateCount != liveCount || rightHandBone >= liveCount ||
            leftHandBone >= liveCount)
        {
            return std::nullopt;
        }
        const std::byte* liveRecords = nullptr;
        const std::byte* templateRecords = nullptr;
        std::memcpy(static_cast<void*>(&liveRecords), liveBytes + kSkeletonRecordsOffset, sizeof(liveRecords));
        std::memcpy(static_cast<void*>(&templateRecords), templateBytes + kSkeletonRecordsOffset, sizeof(templateRecords));
        if (liveRecords == nullptr || templateRecords == nullptr ||
            liveRecords == templateRecords)
        {
            return std::nullopt;
        }
        std::array<Bone, kMaximumBones> referenceBones = {};
        for (int i = 0; i < liveCount; ++i)
        {
            Bone liveBone = {};
            Bone& templateBone = referenceBones[static_cast<std::size_t>(i)];
            if (!ReadBone(liveRecords, i, liveCount, false, liveBone) ||
                !ReadBone(templateRecords, i, liveCount, true, templateBone) ||
                liveBone.nameIndex != templateBone.nameIndex ||
                liveBone.parent != templateBone.parent ||
                templateBone.parent == i)
            {
                return std::nullopt;
            }
        }
        // Reject cycles even outside the two arm paths: topology is one
        // reference contract, not a collection of independently trusted bones.
        for (int i = 0; i < liveCount; ++i)
        {
            int parent = i;
            for (int steps = 0; parent >= 0; ++steps)
            {
                if (steps >= liveCount)
                {
                    return std::nullopt;
                }
                parent = referenceBones[static_cast<std::size_t>(parent)].parent;
            }
        }
        const auto right = ComposeGlobal(referenceBones, liveCount, rightHandBone);
        const auto left = ComposeGlobal(referenceBones, liveCount, leftHandBone);
        if (!right.has_value() || !left.has_value())
        {
            return std::nullopt;
        }
        result.rightHand = *right;
        result.leftHand = *left;
        result.palmLocalZ = palmResolver != nullptr && ReadPalmSymmetry(
            *palmResolver, live, referenceBones, liveCount, rightHandBone, leftHandBone);
        if (result.palmLocalZ)
            result.barGripFingerBones = ReadBarGripFingerBones(
                *palmResolver, live, referenceBones, liveCount, rightHandBone, leftHandBone);
    }
    __except (EXCEPTION_EXECUTE_HANDLER)
    {
        return std::nullopt;
    }
    return result;
}

} // namespace bfvr
