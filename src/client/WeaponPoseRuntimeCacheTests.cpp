#include "client/ScopedOffHandSupportPoseCache.h"
#include "client/WeaponPoseRuntimeCache.h"
#include "settings/UserSettings.h"
#include "stereo/StereoMath.h"

#include <windows.h>

#include <array>
#include <iostream>
#include <string>
namespace
{
namespace st = bfvr::settings;
using bfvr::stereo::Matrix4;

struct ScopedUserConfigEnv
{
    ScopedUserConfigEnv()
    {
        std::array<wchar_t, 32768> buf = {};
        const DWORD len = GetEnvironmentVariableW(
            L"BFVR_USER_CONFIG_PATH", buf.data(),
            static_cast<DWORD>(buf.size()));
        had_ = len > 0 && len < buf.size();
        if (had_) old_ = buf.data();
    }
    ~ScopedUserConfigEnv()
    {
        if (!directory_.empty())
        {
            if (!temporaryFile_.empty()) DeleteFileW(temporaryFile_.c_str());
            if (!configFile_.empty()) DeleteFileW(configFile_.c_str());
            RemoveDirectoryW(directory_.c_str());
        }
        SetEnvironmentVariableW(
            L"BFVR_USER_CONFIG_PATH", had_ ? old_.c_str() : nullptr);
    }
    ScopedUserConfigEnv(const ScopedUserConfigEnv&) = delete;
    ScopedUserConfigEnv& operator=(const ScopedUserConfigEnv&) = delete;
    std::wstring old_;
    std::wstring directory_;
    std::wstring configFile_;
    std::wstring temporaryFile_;
    bool had_ = false;
};
std::wstring MakeTestDirectory()
{
    std::array<wchar_t, MAX_PATH> root = {};
    const DWORD length = GetTempPathW(static_cast<DWORD>(root.size()), root.data());
    if (length == 0 || length >= root.size())
        return {};
    std::wstring d = root.data();
    d += L"BFVRWeaponPoseCacheTests-";
    d += std::to_wstring(GetCurrentProcessId());
    d += L"-";
    d += std::to_wstring(GetTickCount64());
    return CreateDirectoryW(d.c_str(), nullptr) != FALSE ? d : std::wstring{};
}

bool Matches(const Matrix4& a, const Matrix4& b) noexcept
{
    for (std::size_t r = 0; r < 4; ++r)
        for (std::size_t c = 0; c < 4; ++c)
            if (a.values[r][c] != b.values[r][c]) return false;
    return true;
}

Matrix4 Distinct(float base) noexcept
{
    Matrix4 m = {};
    for (std::size_t r = 0; r < 4; ++r)
        for (std::size_t c = 0; c < 4; ++c)
            m.values[r][c] = base + static_cast<float>(r * 4 + c);
    return m;
}

int g_soldier = 0;
void PublishHand(unsigned int hand, const Matrix4& t = {}, bool tv = false) noexcept
{
    bfvr::PublishNativeArmWeaponVisualPose(
        {}, {}, {}, {}, {}, {}, &g_soldier, nullptr, -1, 1, hand, t, tv);
}

bool TestDefaultRightAcceptsTag1RejectsTag0()
{
    bfvr::ClearWeaponViewOffset();
    PublishHand(1);
    bfvr::NativeArmWeaponVisualPose p = {};
    if (!bfvr::ReadFreshNativeArmWeaponVisualPose(p, 60000)) return false;
    PublishHand(0);
    return !bfvr::ReadFreshNativeArmWeaponVisualPose(p, 60000);
}

bool TestScopeTrackedGunRoundTrip()
{
    const Matrix4 t = Distinct(1.5F);
    PublishHand(1, t, true);
    bfvr::NativeArmWeaponVisualPose v = {};
    if (!bfvr::ReadFreshNativeArmWeaponVisualPose(v, 60000) ||
        v.scopeTrackedGunValid != true || !Matches(v.scopeTrackedGunWorld, t))
        return false;
    const Matrix4 t2 = Distinct(9.25F);
    PublishHand(1, t2, false);
    bfvr::NativeArmWeaponVisualPose w = {};
    return bfvr::ReadFreshNativeArmWeaponVisualPose(w, 60000) &&
        w.scopeTrackedGunValid == false && Matches(w.scopeTrackedGunWorld, t2);
}

bool TestScopedOffHandRoundTrip()
{
    const Matrix4 gun = Distinct(0.5F);
    const Matrix4 sup = Distinct(4.5F);
    bfvr::PublishScopedOffHandSupportPose(42, gun, sup, true, 7, 1);
    bfvr::ScopedOffHandSupportPose p = {};
    if (!bfvr::ReadFreshScopedOffHandSupportPose(42, p, 60000) ||
        p.controllerGeneration != 7 || p.physicalWeaponHand != 1 ||
        !Matches(p.oneHandGunWorld, gun) || !Matches(p.predictedSupportWorld, sup))
        return false;
    return !bfvr::ReadFreshScopedOffHandSupportPose(99, p, 60000) &&
        !bfvr::ReadFreshScopedOffHandSupportPose(0, p, 60000);
}

bool CommitDominant(st::DominantHand hand)
{
    st::UserSettingsValues values;
    values.dominantHand = hand;
    st::UserSettings settings;
    st::EncodeUserSettings(values, settings);
    return bfvr::settings::ProcessUserSettingsRuntime().Commit(settings);
}

bool TestCommitDominantLeft()
{
    if (!CommitDominant(st::DominantHand::Left)) return false;
    PublishHand(0);
    bfvr::NativeArmWeaponVisualPose a = {};
    if (!bfvr::ReadFreshNativeArmWeaponVisualPose(a, 60000)) return false;
    PublishHand(1);
    bfvr::NativeArmWeaponVisualPose b = {};
    return !bfvr::ReadFreshNativeArmWeaponVisualPose(b, 60000);
}

bool TestSwitchRightRejectsOldLeft()
{
    if (!CommitDominant(st::DominantHand::Left)) return false;
    PublishHand(0);
    bfvr::NativeArmWeaponVisualPose p = {};
    if (!bfvr::ReadFreshNativeArmWeaponVisualPose(p, 60000) ||
        !CommitDominant(st::DominantHand::Right)) return false;
    return !bfvr::ReadFreshNativeArmWeaponVisualPose(p, 60000);
}

bool TestInvalidHandNullSoldierClearReject()
{
    PublishHand(2);
    bfvr::NativeArmWeaponVisualPose a = {};
    if (bfvr::ReadFreshNativeArmWeaponVisualPose(a, 60000)) return false;
    bfvr::PublishNativeArmWeaponVisualPose(
        {}, {}, {}, {}, {}, {}, nullptr, nullptr, -1, 1, 1, {}, false);
    bfvr::NativeArmWeaponVisualPose b = {};
    if (bfvr::ReadFreshNativeArmWeaponVisualPose(b, 60000)) return false;
    bfvr::ClearWeaponViewOffset();
    bfvr::NativeArmWeaponVisualPose c = {};
    return !bfvr::ReadFreshNativeArmWeaponVisualPose(c, 60000);
}

bool TestFailedCommitReturnsFailure()
{
    st::UserSettings invalid;
    invalid.values["dominant_hand"] = "neither";
    return !bfvr::settings::ProcessUserSettingsRuntime().Commit(invalid);
}
} // namespace

int wmain()
{
    try
    {
    ScopedUserConfigEnv envGuard;
    const std::wstring dir = MakeTestDirectory();
    if (dir.empty())
    {
        std::cerr << "Cannot create the weapon pose cache test directory.\n";
        return 1;
    }
    envGuard.directory_ = dir;
    const std::wstring config = dir + L"\\UserConfig.txt";
    envGuard.configFile_ = config;
    envGuard.temporaryFile_ = config + L"." +
        std::to_wstring(GetCurrentProcessId()) + L".tmp";
    if (!SetEnvironmentVariableW(L"BFVR_USER_CONFIG_PATH", config.c_str()))
    {
        std::cerr << "Cannot override BFVR_USER_CONFIG_PATH.\n";
        return 1;
    }
    bfvr::settings::ProcessUserSettingsRuntime().Initialize(dir.c_str());
    if (!bfvr::settings::ProcessUserSettingsRuntime().IsReady())
    {
        std::cerr << "Weapon pose runtime did not initialize.\n";
        return 1;
    }
    const bool ok = TestDefaultRightAcceptsTag1RejectsTag0() &&
        TestScopeTrackedGunRoundTrip() && TestScopedOffHandRoundTrip() &&
        TestCommitDominantLeft() && TestSwitchRightRejectsOldLeft() &&
        TestInvalidHandNullSoldierClearReject() && TestFailedCommitReturnsFailure();
    if (!ok)
    {
        std::cerr << "BFVR weapon pose runtime cache tests failed.\n";
        return 1;
    }
    std::cout << "BFVR weapon pose runtime cache tests passed.\n";
    return 0;
    }
    catch (...)
    {
        std::cerr << "BFVR weapon cache test threw an exception.\n";
        return 1;
    }
}
