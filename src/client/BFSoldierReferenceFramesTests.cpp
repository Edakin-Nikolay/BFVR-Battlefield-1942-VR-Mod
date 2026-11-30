#include "client/BFSoldierReferenceFrames.h"
#include "client/BFSoldierNativeArmMath.h"
#include "stereo/WeaponFireAimMath.h"

#include <array>
#include <cmath>
#include <cstddef>
#include <cstdint>
#include <cstdio>
#include <cstring>
#include <limits>
#include <vector>

namespace
{
namespace stereo = bfvr::stereo;
namespace native_arm_math = bfvr::native_arm_math;
constexpr std::size_t kBoneStride = 0xE8;
constexpr std::size_t kCount = 4;
using Skeleton = std::array<std::byte, 8 + kBoneStride * kCount>;
using Object = std::array<std::byte, 0x29C>;
using ModelTemplate = std::array<std::byte, 0x338>;

bool Expect(bool condition, const char* message) noexcept
{
    if (!condition) std::fprintf(stderr, "FAIL: %s\n", message);
    return condition;
}

template<class T>
void Put(void* base, std::size_t offset, const T& value) noexcept
{
    std::memcpy(static_cast<std::byte*>(base) + offset,
        static_cast<const void*>(&value), sizeof(value));
}

template<class T>
void PutPointer(void* base, std::size_t offset, T* value) noexcept
{
    Put(base, offset, value);
}

stereo::Matrix4 Matrix(float angle, float x, float y, float z) noexcept
{
    stereo::Matrix4 m = {};
    m.values[0][0] = std::cos(angle);
    m.values[0][1] = std::sin(angle);
    m.values[1][0] = -std::sin(angle);
    m.values[1][1] = std::cos(angle);
    m.values[2][2] = m.values[3][3] = 1.0F;
    m.values[3][0] = x;
    m.values[3][1] = y;
    m.values[3][2] = z;
    return m;
}

struct Fixture
{
    Object soldier = {};
    ModelTemplate model = {};
    Skeleton live = {};
    Skeleton reference = {};
    std::array<std::byte, kBoneStride * kCount> liveRecords = {};
    std::array<std::byte, kBoneStride * kCount> referenceRecords = {};

    Fixture() noexcept
    {
        constexpr int count = static_cast<int>(kCount);
        Put(live.data(), 4, count);
        Put(reference.data(), 4, count);
        PutPointer(live.data(), 0, liveRecords.data());
        PutPointer(reference.data(), 0, referenceRecords.data());
        PutPointer(model.data(), 0x334, reference.data());
        PutPointer(soldier.data(), 0x4C, model.data());
        PutPointer(soldier.data(), 0x298, live.data());
        const short names[] = {1, 2, 3, 4};
        const int parents[] = {-1, 0, 1, 1};
        const stereo::Matrix4 refs[] = {
            Matrix(0.35F, 2, 3, 4), Matrix(-0.2F, 5, 1, 0),
            Matrix(0.1F, 0, 6, 1), Matrix(-0.4F, 1, 0, 7)};
        const stereo::Matrix4 anim = Matrix(0.0F, 90, 90, 90);
        for (std::size_t i = 0; i < kCount; ++i)
        {
            auto fill = [&](std::byte* records, const stereo::Matrix4& local) {
                std::byte* bone = records + i * kBoneStride;
                Put(bone, 0, names[i]);
                void* parent = parents[i] < 0 ? nullptr :
                    records + static_cast<std::size_t>(parents[i]) * kBoneStride;
                PutPointer(bone, 4, parent);
                Put(bone, 8, local);
            };
            fill(liveRecords.data(), anim);
            fill(referenceRecords.data(), refs[i]);
            const void* noExtra = nullptr;
            const int noIndex = -1;
            Put(referenceRecords.data() + i * kBoneStride, 0x88, noExtra);
            Put(referenceRecords.data() + i * kBoneStride, 0xDC, noIndex);
            Put(referenceRecords.data() + i * kBoneStride, 0xE0, noIndex);
        }
    }

    std::optional<bfvr::BFSoldierReferenceFrames> Read() noexcept
    {
        return bfvr::ReadBFSoldierReferenceFrames(
            soldier.data(), live.data(), 2, 3);
    }
};

bool ReadsTemplateHierarchy() noexcept
{
    Fixture f;
    const auto result = f.Read();
    // Child * parent * root, in the reader's row-vector composition order.
    auto expectedR = native_arm_math::Multiply(
        native_arm_math::Multiply(Matrix(0.1F, 0, 6, 1), Matrix(-0.2F, 5, 1, 0)),
        Matrix(0.35F, 2, 3, 4));
    auto expectedL = native_arm_math::Multiply(
        native_arm_math::Multiply(Matrix(-0.4F, 1, 0, 7), Matrix(-0.2F, 5, 1, 0)),
        Matrix(0.35F, 2, 3, 4));
    if (!result.has_value())
    {
        return Expect(false, "valid fixture rejected");
    }
    for (std::size_t row = 0; row < 4; ++row)
    {
        for (std::size_t column = 0; column < 4; ++column)
        {
            if (!Expect(std::fabs(result->rightHand.values[row][column] -
                    expectedR.values[row][column]) < 0.0001F &&
                    std::fabs(result->leftHand.values[row][column] -
                    expectedL.values[row][column]) < 0.0001F,
                    "template child * parent * root mismatch"))
            {
                return false;
            }
        }
    }
    return true;
}

bool RejectsBadBindingsAndStructure() noexcept
{
    Fixture f;
    bool ok = true;
    ok &= Expect(!bfvr::ReadBFSoldierReferenceFrames(nullptr, f.live.data(), 2, 3),
                 "null soldier accepted");
    ok &= Expect(!bfvr::ReadBFSoldierReferenceFrames(f.soldier.data(), nullptr, 2, 3),
                 "null expected skeleton accepted");
    auto stale = f.live;
    ok &= Expect(!bfvr::ReadBFSoldierReferenceFrames(f.soldier.data(), stale.data(), 2, 3),
                 "stale live skeleton accepted");
    ok &= Expect(!bfvr::ReadBFSoldierReferenceFrames(f.soldier.data(), f.live.data(), 2, 2),
                 "same hand index accepted");
    ok &= Expect(!bfvr::ReadBFSoldierReferenceFrames(f.soldier.data(), f.live.data(), 4, 3),
                 "out-of-range hand accepted");
    PutPointer(f.soldier.data(), 0x4C, static_cast<std::byte*>(nullptr));
    ok &= Expect(!f.Read(), "null template accepted");
    PutPointer(f.soldier.data(), 0x4C, f.model.data());
    PutPointer(f.model.data(), 0x334, static_cast<std::byte*>(nullptr));
    ok &= Expect(!f.Read(), "null reference skeleton accepted");
    PutPointer(f.model.data(), 0x334, f.reference.data());
    Put(f.reference.data(), 4, 0);
    ok &= Expect(!f.Read(), "zero reference count accepted");
    Put(f.reference.data(), 4, static_cast<int>(kCount));
    Put(f.live.data(), 4, static_cast<int>(kCount + 1));
    ok &= Expect(!f.Read(), "mismatched skeleton counts accepted");
    Put(f.live.data(), 4, static_cast<int>(kCount));
    Put(f.live.data(), 4, 257);
    ok &= Expect(!f.Read(), "oversized skeleton accepted");
    Put(f.live.data(), 4, static_cast<int>(kCount));

    const short oldName = 4;
    Put(f.liveRecords.data() + 3 * kBoneStride, 0, static_cast<short>(9));
    ok &= Expect(!f.Read(), "mismatched name accepted");
    Put(f.liveRecords.data() + 3 * kBoneStride, 0, oldName);

    void* oldParent = f.liveRecords.data() + kBoneStride;
    void* wrongParent = f.liveRecords.data() + 2 * kBoneStride;
    Put(f.liveRecords.data() + 3 * kBoneStride, 4, wrongParent);
    ok &= Expect(!f.Read(), "topology mismatch accepted");
    Put(f.liveRecords.data() + 3 * kBoneStride, 4, oldParent);

    void* root = nullptr;
    void* self = f.referenceRecords.data();
    Put(f.referenceRecords.data(), 4, self);
    PutPointer(f.liveRecords.data(), 4, f.liveRecords.data());
    ok &= Expect(!f.Read(), "self cycle accepted");
    Put(f.referenceRecords.data(), 4, root);
    Put(f.liveRecords.data(), 4, root);
    void* bone0 = f.referenceRecords.data();
    void* bone1 = f.referenceRecords.data() + kBoneStride;
    Put(f.referenceRecords.data(), 4, bone1);
    Put(f.referenceRecords.data() + kBoneStride, 4, bone0);
    PutPointer(f.liveRecords.data(), 4, f.liveRecords.data() + kBoneStride);
    ok &= Expect(!f.Read(), "multi-node cycle accepted");
    Put(f.referenceRecords.data(), 4, root);
    Put(f.liveRecords.data(), 4, root);
    Put(f.referenceRecords.data() + kBoneStride, 4, f.referenceRecords.data());

    PutPointer(f.reference.data(), 0, f.liveRecords.data());
    ok &= Expect(!f.Read(), "shared live/reference records accepted");
    PutPointer(f.reference.data(), 0, f.referenceRecords.data());
    PutPointer(f.model.data(), 0x334, f.live.data());
    ok &= Expect(!f.Read(), "live skeleton reused as reference accepted");
    PutPointer(f.model.data(), 0x334, f.reference.data());

    const void* extra = f.referenceRecords.data() + 8;
    Put(f.referenceRecords.data(), 0x88, extra);
    ok &= Expect(!f.Read(), "reference extra-transform pointer accepted");
    Put(f.referenceRecords.data(), 0x88, static_cast<const void*>(nullptr));
    const int index = 3;
    Put(f.referenceRecords.data(), 0xDC, index);
    ok &= Expect(!f.Read(), "reference alias-bone index accepted");
    Put(f.referenceRecords.data(), 0xDC, -1);
    Put(f.referenceRecords.data(), 0xE0, index);
    ok &= Expect(!f.Read(), "reference IK-handle index accepted");
    Put(f.referenceRecords.data(), 0xE0, -1);
    // Parent boundaries must be checked before dereference.
    PutPointer(f.referenceRecords.data(), 4,
        f.referenceRecords.data() + f.referenceRecords.size());
    ok &= Expect(!f.Read(), "out-of-range reference parent accepted");
    PutPointer(f.referenceRecords.data(), 4, f.referenceRecords.data() + 1);
    ok &= Expect(!f.Read(), "misaligned reference parent accepted");
    Put(f.referenceRecords.data(), 4, root);
    auto invalid = Matrix(0, 0, 0, 0);
    invalid.values[0][0] = std::numeric_limits<float>::quiet_NaN();
    Put(f.referenceRecords.data(), 8, invalid);
    ok &= Expect(!f.Read(), "nonfinite reference accepted");
    invalid = Matrix(0, 0, 0, 0);
    invalid.values[0][0] = 2;
    Put(f.referenceRecords.data(), 8, invalid);
    ok &= Expect(!f.Read(), "nonrigid reference accepted");
    return ok;
}

bool RejectsUnsupportedSource()
{
    if (!Expect(!bfvr::ValidateBFSoldierReferenceFrameSource(nullptr),
            "null game image accepted"))
    {
        return false;
    }
    std::vector<std::byte> image(0xFF975 + 64);
    if (!Expect(!bfvr::ValidateBFSoldierReferenceFrameSource(image.data()),
            "unrecognized image accepted"))
    {
        return false;
    }
    const unsigned char templateClone[] = {
        0x8B,0x87,0x34,0x03,0x00,0x00,0x50,0xE8,0x3F,0xF8,0xFF,0xFF,
        0x8B,0x8F,0x34,0x03,0x00,0x00,0x51,0x8B,0x8E,0x9C,0x02,0x00,
        0x00,0xE8,0x2D,0xF8,0xFF,0xFF};
    const unsigned char skeletonClone[] = {
        0x8B,0x06,0x8B,0x75,0x00,0x03,0xC2,0x03,0xF2,0xB9,0x3A,0x00,
        0x00,0x00,0x8B,0xF8,0xF3,0xA5,0xC7,0x40,0x04,0x00,0x00,0x00,0x00};
    std::memcpy(image.data() + 0xFF975, templateClone, sizeof(templateClone));
    if (!Expect(!bfvr::ValidateBFSoldierReferenceFrameSource(image.data()),
            "one matching signature enabled source"))
    {
        return false;
    }
    std::memcpy(image.data() + 0xFF273, skeletonClone, sizeof(skeletonClone));
    if (!Expect(bfvr::ValidateBFSoldierReferenceFrameSource(image.data()),
            "supported source signatures rejected"))
    {
        return false;
    }
    image[0xFF975 + sizeof(templateClone) - 1] = std::byte{0};
    return Expect(!bfvr::ValidateBFSoldierReferenceFrameSource(image.data()),
        "modified clone instruction accepted");
}

} // namespace

int main()
{
    try
    {
        const bool passed = ReadsTemplateHierarchy() &&
            RejectsBadBindingsAndStructure() && RejectsUnsupportedSource();
        if (!passed) return 1;
        std::puts("BFVR soldier reference-frame tests passed.");
        return 0;
    }
    catch (...)
    {
        return 1;
    }
}
