#pragma once

namespace bfvr::stereo
{

struct NativeHandAttachmentIdentity
{
    const void* soldier = nullptr;
    const void* skeleton = nullptr;
    const void* item = nullptr;
    int itemIndex = -1;
    int controllerGeneration = 0;
    unsigned int physicalWeaponHand = 1;
    long activationEpoch = 0;
};

[[nodiscard]] inline bool AreNativeHandPoseSamplesMatched(
    long firstGeneration, unsigned int firstHand,
    long secondGeneration, unsigned int secondHand) noexcept
{
    return firstGeneration > 0 && firstGeneration == secondGeneration &&
        firstHand < 2 && firstHand == secondHand;
}

// Permission for a fresh prepared attachment, not authority to call game code.
// The caller separately proves the exact callsite/bone/matrix pointer and age.
[[nodiscard]] inline bool IsNativeHandAttachmentEligible(
    const NativeHandAttachmentIdentity& prepared,
    const NativeHandAttachmentIdentity& current,
    bool alive, bool focused) noexcept
{
    return alive && focused && prepared.soldier != nullptr &&
        prepared.skeleton != nullptr && prepared.item != nullptr &&
        prepared.itemIndex >= 0 && prepared.controllerGeneration > 0 &&
        prepared.activationEpoch != 0 && prepared.activationEpoch == current.activationEpoch &&
        prepared.physicalWeaponHand < 2 &&
        prepared.soldier == current.soldier &&
        prepared.skeleton == current.skeleton &&
        prepared.item == current.item && prepared.itemIndex == current.itemIndex &&
        prepared.controllerGeneration == current.controllerGeneration &&
        prepared.physicalWeaponHand == current.physicalWeaponHand;
}

} // namespace bfvr::stereo
