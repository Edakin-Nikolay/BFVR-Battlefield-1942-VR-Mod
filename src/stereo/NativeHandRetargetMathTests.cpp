#include "stereo/NativeHandRetargetMath.h"
#include "stereo/NativeHandAttachmentPolicy.h"
#include "stereo/ScopeViewMath.h"
#include "stereo/WeaponFireAimMath.h"
#include "stereo/OffHandWeaponSteeringMath.h"

#include <cmath>
#include <cstdio>
#include <limits>
#include <numbers>
#include <string_view>

namespace
{

using bfvr::stereo::Matrix4;
constexpr float kEpsilon = 0.0002F;

Matrix4 Identity() noexcept
{
    Matrix4 m = {};
    for (std::size_t i = 0; i < 4; ++i)
        m.values[i][i] = 1.0F;
    return m;
}

Matrix4 Multiply(const Matrix4& a, const Matrix4& b) noexcept
{
    Matrix4 out = {};
    for (std::size_t r = 0; r < 4; ++r)
        for (std::size_t c = 0; c < 4; ++c)
            for (std::size_t k = 0; k < 4; ++k)
                out.values[r][c] += a.values[r][k] * b.values[k][c];
    return out;
}

Matrix4 Rotation(float x, float y, float z) noexcept
{
    auto rx = Identity(), ry = Identity(), rz = Identity();
    const float cx = std::cos(x), sx = std::sin(x);
    const float cy = std::cos(y), sy = std::sin(y);
    const float cz = std::cos(z), sz = std::sin(z);
    rx.values[1][1] = cx; rx.values[1][2] = sx;
    rx.values[2][1] = -sx; rx.values[2][2] = cx;
    ry.values[0][0] = cy; ry.values[0][2] = -sy;
    ry.values[2][0] = sy; ry.values[2][2] = cy;
    rz.values[0][0] = cz; rz.values[0][1] = sz;
    rz.values[1][0] = -sz; rz.values[1][1] = cz;
    return Multiply(Multiply(rx, ry), rz);
}

Matrix4 Pose(float x, float y, float z, float a, float b, float c) noexcept
{
    auto m = Rotation(a, b, c);
    m.values[3][0] = x; m.values[3][1] = y; m.values[3][2] = z;
    return m;
}

Matrix4 Mirror() noexcept
{
    auto m = Identity();
    m.values[0][0] = -1.0F;
    return m;
}

Matrix4 InverseRigid(const Matrix4& m) noexcept
{
    auto inverse = Identity();
    for (std::size_t r = 0; r < 3; ++r)
    {
        for (std::size_t c = 0; c < 3; ++c)
        {
            inverse.values[r][c] = m.values[c][r];
            inverse.values[3][c] -= m.values[3][r] * m.values[c][r];
        }
    }
    return inverse;
}

float Determinant(const Matrix4& m) noexcept
{
    return m.values[0][0] * (m.values[1][1] * m.values[2][2] - m.values[1][2] * m.values[2][1])
        - m.values[0][1] * (m.values[1][0] * m.values[2][2] - m.values[1][2] * m.values[2][0])
        + m.values[0][2] * (m.values[1][0] * m.values[2][1] - m.values[1][1] * m.values[2][0]);
}

bool Near(const Matrix4& a, const Matrix4& b) noexcept
{
    for (std::size_t r = 0; r < 4; ++r)
        for (std::size_t c = 0; c < 4; ++c)
            if (!std::isfinite(a.values[r][c]) ||
                !std::isfinite(b.values[r][c]) ||
                std::fabs(a.values[r][c] - b.values[r][c]) > kEpsilon)
                return false;
    return true;
}

bool Expect(bool value, std::string_view label)
{
    if (!value)
        std::fprintf(stderr, "[FAIL] %.*s\n", static_cast<int>(label.size()), label.data());
    return value;
}

bool TestCompositionAndReverse()
{
    const auto br = Pose(1.2F, -0.4F, 2.1F, 0.31F, -0.47F, 0.22F);
    const auto bl = Pose(-0.8F, 1.3F, 0.6F, -0.28F, 0.39F, 0.51F);
    const auto q = Pose(0.17F, -0.23F, 0.41F, 0.42F, 0.19F, -0.33F);
    const auto mirrored = bfvr::stereo::MakeD3D8MirroredHandFromFunctionalTransform(br, bl, q);
    if (!mirrored.has_value())
        return Expect(false, "valid reference poses rejected");
    const auto expected = Multiply(
        Multiply(Multiply(Multiply(bl, Mirror()), InverseRigid(br)), q),
        Mirror());
    const auto reverse = bfvr::stereo::MakeD3D8MirroredHandFromFunctionalTransform(bl, br, *mirrored);
    if (!reverse.has_value())
        return Expect(false, "reverse retarget rejected");
    return Expect(Near(*mirrored, expected), "explicit full matrix order mismatch") &&
        Expect(Near(*reverse, q), "R-to-L-to-R changed full relation") &&
        Expect(std::fabs(Determinant(*mirrored) - 1) < kEpsilon,
            "retarget produced an improper reflection");
}

bool TestBarSupportEndpointReached()
{
    auto solved = Identity();
    const std::array<float, 3> zero = {};
    solved.values[3][0] = 0.0005F;
    if (!Expect(bfvr::stereo::IsD3D8BarSupportEndpointReached(solved, zero), "BAR endpoint near"))
        return false;
    solved.values[3][0] = 0.001F;
    if (!Expect(bfvr::stereo::IsD3D8BarSupportEndpointReached(solved, zero), "BAR endpoint inclusive 1mm"))
        return false;
    solved.values[3][0] = 0.0008F; solved.values[3][1] = 0.0008F;
    if (!Expect(!bfvr::stereo::IsD3D8BarSupportEndpointReached(solved, zero), "BAR endpoint Euclidean outside"))
        return false;
    auto invalid = zero; invalid[0] = std::numeric_limits<float>::infinity();
    if (!Expect(!bfvr::stereo::IsD3D8BarSupportEndpointReached(Identity(), invalid), "BAR endpoint nonfinite target"))
        return false;
    solved = Identity(); solved.values[0][0] = 2.0F;
    return Expect(!bfvr::stereo::IsD3D8BarSupportEndpointReached(solved, zero), "BAR endpoint nonrigid solved");
}

bool TestRestAndMovingFunctionalPose()
{
    const auto br = Pose(0.3F, 0.8F, -0.1F, 0.17F, 0.52F, -0.29F);
    const auto bl = Pose(-0.4F, 0.7F, 0.2F, -0.35F, -0.61F, 0.43F);
    const auto f0 = Pose(0.2F, 0.9F, 0.3F, 0.41F, -0.2F, 0.14F);
    const auto sourceRelation = Multiply(br, InverseRigid(f0));
    const auto targetRelation =
        bfvr::stereo::MakeD3D8MirroredHandFromFunctionalTransform(br, bl, sourceRelation);
    if (!targetRelation.has_value())
        return Expect(false, "rest relation rejected");
    const auto reflectedF0 = Multiply(Multiply(Mirror(), f0), Mirror());
    if (!Expect(Near(Multiply(*targetRelation, reflectedF0), bl),
            "source rest did not reconstruct the distinct target reference"))
        return false;

    const auto targetFunctional = Pose(-0.2F, 0.6F, 0.8F, -0.22F, 0.64F, 0.38F);
    const auto sourceFunctional = Multiply(Multiply(Mirror(), targetFunctional), Mirror());
    const auto sourcePose = Multiply(sourceRelation, sourceFunctional);
    const auto targetPose = Multiply(*targetRelation, targetFunctional);
    const auto expected = Multiply(
        Multiply(Multiply(Multiply(bl, Mirror()), InverseRigid(br)), sourcePose),
        Mirror());
    // Reflection is in soldier space. Apply world transport only after it.
    const auto soldierWorld = Pose(37, -2, 81, 0.23F, -0.82F, -0.19F);
    const auto transported = Multiply(targetPose, soldierWorld);
    const auto wrongWorldReflection = Multiply(
        Multiply(Mirror(), Multiply(targetPose, soldierWorld)), Mirror());
    return Expect(Near(targetPose, expected), "moving weapon changed retarget relation") &&
        Expect(Near(transported, Multiply(expected, soldierWorld)),
            "rotated/translated soldier transport mismatch") &&
        Expect(!Near(transported, wrongWorldReflection),
            "fixture failed to distinguish soldier-space from world-space X reflection") &&
        Expect(Near(Multiply(transported, InverseRigid(soldierWorld)), targetPose),
            "world-to-soldier inverse changed retargeted hand");
}

bool TestWeaponSocketIgnoresRestPosition()
{
    const auto br = Pose(0.35F, 0.71F, 0.12F, 0.31F, -0.47F, 0.22F);
    const auto bl = Pose(-0.21F, 0.83F, 0.05F, -0.28F, 0.39F, 0.51F);
    const auto trigger = Pose(0.04F, -0.06F, 0.10F, 0.42F, 0.19F, -0.33F);
    const auto foregrip = Pose(-0.03F, -0.05F, 0.47F, 0.13F, -0.64F, 0.25F);
    const auto left = bfvr::stereo::MakeD3D8MirroredWeaponSocket(br, bl, trigger);
    const auto right = bfvr::stereo::MakeD3D8MirroredWeaponSocket(bl, br, foregrip);
    if (!left || !right) return Expect(false, "valid mirrored sockets rejected");
    auto brAxes = br;
    auto blAxes = bl;
    for (std::size_t i = 0; i < 3; ++i)
        brAxes.values[3][i] = blAxes.values[3][i] = 0.0F;
    const auto expectedLeft = Multiply(Multiply(Multiply(Multiply(
        blAxes, Mirror()), InverseRigid(brAxes)), trigger), Mirror());
    const auto expectedRight = Multiply(Multiply(Multiply(Multiply(
        brAxes, Mirror()), InverseRigid(blAxes)), foregrip), Mirror());
    const auto pose = Pose(12.0F, -0.3F, 25.0F, 0.2F, -0.3F, 0.1F);
    const auto rightFromLeft = Multiply(*right, InverseRigid(*left));
    return Expect(Near(*left, expectedLeft) && Near(*right, expectedRight),
        "rest offsets moved a weapon socket or lost its anatomical axes") &&
        Expect(Near(Multiply(rightFromLeft, Multiply(*left, pose)),
            Multiply(expectedRight, pose)), "support span no longer reaches the same weapon socket");
}

bool TestLocalZPalmSocket()
{
    using namespace bfvr::stereo;
    const PalmLandmarks right = {{{0.015F, 0.012F, -0.044F},
        {0.100F, 0.001F, -0.029F}, {0.088F, 0.0F, 0.040F}}};
    const PalmLandmarks left = {{{0.012F, 0.015F, 0.040F},
        {0.099F, 0.001F, 0.029F}, {0.086F, 0.0F, -0.042F}}};
    auto wrongAxes = left;
    wrongAxes[0][2] = -wrongAxes[0][2];
    const auto socket = Pose(0.04F, -0.06F, 0.10F, 0.42F, 0.19F, -0.33F);
    const auto mirrored = MakeD3D8PalmMirroredWeaponSocket(socket);
    if (!Expect(mirrored.has_value(), "valid palm mirror rejected")) return false;
    const auto roundTrip = MakeD3D8PalmMirroredWeaponSocket(*mirrored);
    auto palmZ = Identity();
    palmZ.values[2][2] = -1.0F;
    const auto contact = Pose(0.10F, 0.001F, -0.029F, 0, 0, 0);
    const auto sourceContact = Multiply(contact, socket);
    const auto targetContact = Multiply(Multiply(contact, palmZ), *mirrored);
    const auto expectedContact = Multiply(sourceContact, Mirror());
    return Expect(HasD3D8LocalZPalmSymmetry(right, left) &&
            !HasD3D8LocalZPalmSymmetry(right, wrongAxes) && !HasD3D8LocalZPalmSymmetry({}, {}),
            "palm landmark geometry gate did not discriminate axes") &&
        Expect(roundTrip && Near(*roundTrip, socket) && !MakeD3D8PalmMirroredWeaponSocket(Mirror()),
            "palm mirror did not preserve rigidity or recover the original socket") &&
        Expect(Near(targetContact, expectedContact),
            "anatomical contact was not reflected in weapon space");
}

bool TestBarFingerGrip()
{
    using namespace bfvr::stereo;
    const FingerChain source = {
        Pose(0.099F, -0.006F, -0.029F, 0.22F, -0.5F, 0.7F),
        Pose(0.041F, 0, 0, 0.03F, 0.1F, -1.0F),
        Pose(0.029F, 0, 0, -0.13F, 0, -0.5F)};
    FingerChain target = {
        Pose(0.099F, -0.002F, 0.029F, -0.06F, -0.07F, -0.9F),
        Pose(0.041F, 0, 0, 0.0F, 0.1F, -0.5F),
        Pose(0.029F, 0, 0, -0.13F, 0, -1.5F)};
    const auto wrist = Pose(0.42F, -0.15F, 0.30F, 0.31F, -0.67F, 0.11F);
    const auto grip = MakeD3D8MirroredFingerFinals(source, target, wrist);
    if (!Expect(grip.has_value(), "verified-size finger chain rejected")) return false;
    auto mirror = Identity();
    mirror.values[2][2] = -1;
    auto parent = wrist;
    for (std::size_t i = 0; i < grip->size(); ++i)
    {
        auto expected = Multiply(Multiply(mirror, source[i]), mirror);
        expected.values[3] = target[i].values[3];
        parent = Multiply(expected, parent);
        if (!Expect(Near((*grip)[i], parent) && std::fabs(Determinant((*grip)[i]) - 1) < kEpsilon,
                "digit reflection lost its parent, target origin, or proper rotation")) return false;
    }
    auto bad = source;
    bad[1].values[3][2] = 0.01F;
    const bool misplaced = MakeD3D8MirroredFingerFinals(bad, target, wrist).has_value();
    bad = source;
    bad[1].values[1][1] = std::numeric_limits<float>::quiet_NaN();
    return Expect(!misplaced && !MakeD3D8MirroredFingerFinals(bad, target, wrist),
            "incompatible or non-finite chain was accepted") &&
        Expect(Bar1918GripFingerChainCount(true) == 4 && Bar1918GripFingerChainCount(false) == 2,
             "right thumb/index must drop out on the first frame without support IK");
}

bool TestBarSupportDigitRoll()
{
    using namespace bfvr::stereo;
    const auto wrist = Pose(1, 2, 3, 0.2F, -0.3F, 0.4F);
    const auto thumb = Pose(wrist.values[3][0] + wrist.values[2][0],
        wrist.values[3][1] + wrist.values[2][1], wrist.values[3][2] + wrist.values[2][2],
        0.2F, -0.3F, 0.4F);
    std::array<FingerChain, 4> fingers = {};
    for (std::size_t f = 0; f < 4; ++f)
        for (std::size_t j = 0; j < 3; ++j)
            fingers[f][j] = Multiply(Pose(0.1F + 0.02F * static_cast<float>(f),
                0.1F + 0.01F * static_cast<float>(j), 0.2F, 0.1F, 0.2F, 0.3F), wrist);
    fingers[0][0] = Multiply(Pose(0, 0, 0.2F, 0, 0, 0), wrist);
    auto zero = MakeD3D8BarSupportDigitRoll(fingers, wrist, thumb, 0);
    bool exactZero = zero.has_value();
    if (zero)
        for (std::size_t f = 0; f < 4; ++f)
            for (std::size_t j = 0; j < 3; ++j)
                for (std::size_t r = 0; r < 4; ++r)
                    for (std::size_t c = 0; c < 4; ++c)
                        exactZero = exactZero &&
                            (*zero)[f][j].values[r][c] == fingers[f][j].values[r][c];
    if (!Expect(exactZero, "zero roll must preserve exact matrices")) return false;
    for (float degrees : {-2.0F, 2.0F})
    {
        const auto rolled = MakeD3D8BarSupportDigitRoll(fingers, wrist, thumb, degrees);
        if (!Expect(rolled.has_value(), "boundary digit roll rejected")) return false;
        const float angle = degrees * std::numbers::pi_v<float> / 180.0F;
        auto turn = Identity();
        turn.values[0][0] = std::cos(angle); turn.values[0][1] = std::sin(angle);
        turn.values[1][0] = -std::sin(angle); turn.values[1][1] = std::cos(angle);
        for (std::size_t f = 0; f < 4; ++f)
            for (std::size_t j = 0; j < 3; ++j)
            {
                const auto expected = Multiply(Multiply(Multiply(fingers[f][j],
                    InverseRigid(wrist)), turn), wrist);
                if (!Expect(Near((*rolled)[f][j], expected),
                    "signed row-vector roll mismatch")) return false;
            }
        if (!Expect(std::fabs((*rolled)[0][0].values[3][0] - fingers[0][0].values[3][0]) < kEpsilon &&
            std::fabs((*rolled)[0][0].values[3][1] - fingers[0][0].values[3][1]) < kEpsilon &&
            std::fabs((*rolled)[0][0].values[3][2] - fingers[0][0].values[3][2]) < kEpsilon,
            "digit on roll axis moved")) return false;
    }
    auto bad = fingers; bad[2][1].values[0][0] = std::numeric_limits<float>::quiet_NaN();
    auto degenerate = thumb; degenerate.values[3] = wrist.values[3];
    return Expect(!MakeD3D8BarSupportDigitRoll(bad, wrist, thumb, 1) &&
        !MakeD3D8BarSupportDigitRoll(fingers, wrist, degenerate, 1) &&
        !MakeD3D8BarSupportDigitRoll(fingers, wrist, degenerate, 0) &&
        !MakeD3D8BarSupportDigitRoll(fingers, wrist, thumb, 2.01F) &&
        !MakeD3D8BarSupportDigitRoll(fingers, wrist, thumb,
            std::numeric_limits<float>::quiet_NaN()), "invalid roll input accepted");
}

bool TestBarPureMathTrials()
{
    using namespace bfvr::stereo;
    constexpr float turn = 6.0F * std::numbers::pi_v<float> / 180.0F;
    const auto close = [](float a, float b) { return std::fabs(a - b) < 0.0001F; };
    FingerChain thumbFinals = {
        Pose(0, 0, 0, 0, 0, 0), Pose(0.03F, 0, 0, 0, 0, 0), Pose(0.06F, 0, 0, 0, 0, 0)};
    auto functional = Identity();
    functional.values[0][0] = 0; functional.values[0][1] = -1;
    functional.values[1][0] = 1; functional.values[1][1] = 0;
    auto thumb = MakeD3D8BarThumbTowardsForegrip(thumbFinals, functional);
    if (!Expect(thumb.has_value(), "valid rotated thumb fixture rejected")) return false;
    const float expectedThumbX = 0.06F * std::cos(turn);
    const float expectedThumbY = 0.06F * std::sin(turn);
    if (!Expect(close((*thumb)[2].values[3][0], expectedThumbX) &&
            close((*thumb)[2].values[3][1], expectedThumbY) &&
            close((*thumb)[0].values[3][0], 0) &&
            close((*thumb)[0].values[3][1], 0) &&
            close(std::hypot((*thumb)[2].values[3][0] - (*thumb)[0].values[3][0],
                (*thumb)[2].values[3][1] - (*thumb)[0].values[3][1]), 0.06F) &&
            std::fabs((*thumb)[0].values[0][1]) > 0.05F &&
            std::fabs((*thumb)[2].values[0][1] - thumbFinals[2].values[0][1]) > 0.05F,
            "thumb did not make the independently predicted bounded rigid turn")) return false;
    functional.values[0][0] = 1; functional.values[0][1] = 0;
    functional = Identity();
    functional.values[0][0] = -1;
    functional.values[1][1] = -1;
    const auto alignedThumb = MakeD3D8BarThumbTowardsForegrip(thumbFinals, functional);
    bool alignedUnchanged = alignedThumb.has_value();
    if (alignedThumb)
        for (std::size_t i = 0; i < alignedThumb->size(); ++i)
            alignedUnchanged = alignedUnchanged && Near((*alignedThumb)[i], thumbFinals[i]);
    if (!Expect(alignedUnchanged,
            "aligned thumb overshot foregrip")) return false;
    auto invalid = functional;
    invalid.values[0][0] = std::numeric_limits<float>::quiet_NaN();
    if (!Expect(!MakeD3D8BarThumbTowardsForegrip(thumbFinals, invalid),
            "invalid weapon basis accepted")) return false;

    const auto wrist = Pose(0.3F, -0.2F, 0.1F, -0.25F, 0.4F, 0.15F);
    FingerChain target = {
        Pose(0, 0, 0, 0, 0, 0), Pose(0.03F, 0, 0, 0, 0, std::numbers::pi_v<float> / 2.0F),
        Pose(0.025F, 0, 0, 0, 0, 0)};
    FingerChain pose = target;
    auto relaxed = MakeD3D8RelaxedBarGripFingerFinals(pose, target, wrist);
    if (!Expect(relaxed.has_value(), "valid left flexion fixture rejected")) return false;
    const float pipLocalX = 0.03F;
    const float pipLocalY = 0.0F;
    const float dipLocalX = 0.03F + 0.025F * std::sin(turn);
    const float dipLocalY = 0.025F * std::cos(turn);
    const auto wristPoint = [&wrist](float x, float y, float z)
    {
        return std::array<float, 3>{
            x * wrist.values[0][0] + y * wrist.values[1][0] + z * wrist.values[2][0] + wrist.values[3][0],
            x * wrist.values[0][1] + y * wrist.values[1][1] + z * wrist.values[2][1] + wrist.values[3][1],
            x * wrist.values[0][2] + y * wrist.values[1][2] + z * wrist.values[2][2] + wrist.values[3][2]};
    };
    const auto expectedPip = wristPoint(pipLocalX, pipLocalY, 0);
    const auto expectedDip = wristPoint(dipLocalX, dipLocalY, 0);
    const float pipX = (*relaxed)[1].values[3][0], pipY = (*relaxed)[1].values[3][1];
    const float pipZ = (*relaxed)[1].values[3][2];
    const float dipX = (*relaxed)[2].values[3][0], dipY = (*relaxed)[2].values[3][1];
    const float dipZ = (*relaxed)[2].values[3][2];
    auto degenerate = target;
    degenerate[2].values[3][0] = 0;
    degenerate[2].values[3][1] = 0;
    degenerate[2].values[3][2] = 0;
    auto degeneratePose = degenerate;
    auto nonfinite = pose;
    nonfinite[1].values[0][0] = std::numeric_limits<float>::infinity();
    const auto relaxedTen =
        MakeD3D8RelaxedBarGripFingerFinals(pose, target, wrist, 10.0F);
    const float turnTen = 10.0F * std::numbers::pi_v<float> / 180.0F;
    const auto expectedTenDip = wristPoint(
        0.03F + 0.025F * std::sin(turnTen), 0.025F * std::cos(turnTen), 0);
    FingerChain smallBendTarget = {
        Pose(0, 0, 0, 0, 0, 0),
        Pose(0.03F, 0, 0, 0, 0, 4.0F * std::numbers::pi_v<float> / 180.0F),
        Pose(0.025F, 0, 0, 0, 0, 0)};
    const auto smallBend = MakeD3D8RelaxedBarGripFingerFinals(
        smallBendTarget, smallBendTarget, wrist, 10.0F);
    const auto expectedStraightPip = wristPoint(0.03F, 0, 0);
    const auto expectedStraightDip = wristPoint(0.055F, 0, 0);
    const auto lessBent = MakeD3D8RelaxedBarGripFingerFinals(
        pose, target, wrist, 6.0F);
    return Expect(close(pipX, expectedPip[0]) && close(pipY, expectedPip[1]) &&
            close(pipZ, expectedPip[2]) && close(dipX, expectedDip[0]) &&
            close(dipY, expectedDip[1]) && close(dipZ, expectedDip[2]) &&
            Near((*relaxed)[0], Multiply(target[0], wrist)) &&
            std::fabs((*relaxed)[1].values[0][0] - wrist.values[0][0]) > 0.05F &&
            close(std::hypot(pipX - (*relaxed)[0].values[3][0],
                pipY - (*relaxed)[0].values[3][1],
                pipZ - (*relaxed)[0].values[3][2]), 0.03F) &&
            close(std::hypot(dipX - pipX, dipY - pipY, dipZ - pipZ), 0.025F),
            "left outputs differ from independent row-vector flexion fixture") &&
        Expect(relaxedTen.has_value() &&
            close((*relaxedTen)[1].values[3][0], expectedPip[0]) &&
            close((*relaxedTen)[1].values[3][1], expectedPip[1]) &&
            close((*relaxedTen)[1].values[3][2], expectedPip[2]) &&
            close((*relaxedTen)[2].values[3][0], expectedTenDip[0]) &&
            close((*relaxedTen)[2].values[3][1], expectedTenDip[1]) &&
            close((*relaxedTen)[2].values[3][2], expectedTenDip[2]) &&
            Near((*relaxedTen)[0], (*relaxed)[0]) &&
            close(std::hypot((*relaxedTen)[1].values[3][0] - (*relaxedTen)[0].values[3][0],
                (*relaxedTen)[1].values[3][1] - (*relaxedTen)[0].values[3][1],
                (*relaxedTen)[1].values[3][2] - (*relaxedTen)[0].values[3][2]), 0.03F) &&
            close(std::hypot((*relaxedTen)[2].values[3][0] - (*relaxedTen)[1].values[3][0],
                (*relaxedTen)[2].values[3][1] - (*relaxedTen)[1].values[3][1],
                (*relaxedTen)[2].values[3][2] - (*relaxedTen)[1].values[3][2]), 0.025F) &&
            lessBent.has_value() && smallBend.has_value() &&
            Near((*lessBent)[2], (*relaxed)[2]) &&
            close((*smallBend)[1].values[3][0], expectedStraightPip[0]) &&
            close((*smallBend)[1].values[3][1], expectedStraightPip[1]) &&
            close((*smallBend)[1].values[3][2], expectedStraightPip[2]) &&
            close((*smallBend)[2].values[3][0], expectedStraightDip[0]) &&
            close((*smallBend)[2].values[3][1], expectedStraightDip[1]) &&
            close((*smallBend)[2].values[3][2], expectedStraightDip[2]),
            "10-degree finger bend moved the PIP base or stretched/overshot its chain") &&
        Expect(!MakeD3D8RelaxedBarGripFingerFinals(degeneratePose, degenerate, wrist) &&
            !MakeD3D8RelaxedBarGripFingerFinals(nonfinite, target, wrist) &&
            !MakeD3D8RelaxedBarGripFingerFinals(pose, target, wrist,
                std::numeric_limits<float>::quiet_NaN()) &&
            !MakeD3D8RelaxedBarGripFingerFinals(pose, target, wrist, 5.99F) &&
            !MakeD3D8RelaxedBarGripFingerFinals(pose, target, wrist, 10.01F),
            "degenerate, nonfinite, or out-of-range bend input accepted");
}

bool TestBarFingerGripPhases()
{
    using bfvr::stereo::SelectBar1918FingerGripSource;
    using enum bfvr::stereo::BarFingerGripSource;
    return Expect(SelectBar1918FingerGripSource("ub_standaimbar1918", 1, false, -2, false) == Capture &&
            SelectBar1918FingerGripSource("Ub_StandAimBar1918", 0.3F, false, -1, false) == Native &&
            SelectBar1918FingerGripSource("Ub_IdleBar19181", 1, false, -2, false) == Native &&
            SelectBar1918FingerGripSource("Ub_StandAimBar1918", 1, false, -2, true) == Held &&
            SelectBar1918FingerGripSource("Ub_IdleBar19181", 0, false, -2, true) == Held &&
            SelectBar1918FingerGripSource("Ub_IdleBar19181", 1, false, -2, true) == Held &&
            SelectBar1918FingerGripSource("Ub_CrouchIdleBar19183", 0.4F, false, -1, true) == Held &&
            SelectBar1918FingerGripSource("Ub_StandAimBar1918", 0.2F, false, 0, true) == Held &&
            SelectBar1918FingerGripSource("Ub_FireBar1918", 0.3F, false, 0, true) == Held &&
            SelectBar1918FingerGripSource("Ub_FireBar1918", 1, false, 0, true) == Live,
            "BAR grip must hold through verified idle and single-clip fades without sampling them") &&
        Expect(SelectBar1918FingerGripSource("Ub_IdleBar19181", 0.3F, true, -2, true) == Native &&
            SelectBar1918FingerGripSource("Ub_StandBar1918", 1, false, 1, true) == Native &&
            SelectBar1918FingerGripSource("Ub_StandBar1918", 1, false, -3, true) == Native &&
            SelectBar1918FingerGripSource("Ub_StandReloadBar1918", 0.1F, false, -2, true) == Native &&
            SelectBar1918FingerGripSource("Ub_LieReloadBar1918", 1, false, 0, true) == Native &&
            SelectBar1918FingerGripSource("Ub_StandRaiseWeaponBar1918", 1, false, -2, true) == Native &&
            SelectBar1918FingerGripSource("Ub_StandAimJohnsonLMG", 1, false, 0, true) == Native &&
            SelectBar1918FingerGripSource("Ub_StandBar1918",
                std::numeric_limits<float>::quiet_NaN(), false, -2, true) == Native &&
            SelectBar1918FingerGripSource("Ub_StandBar1918", 1.01F, false, -2, true) == Native,
            "protected or unresolved animation phase accepted a cached grip");
}

bool TestIdentityBasis()
{
    auto q = Identity();
    q.values[0][0] = 0.0F; q.values[0][2] = 1.0F;
    q.values[2][0] = -1.0F; q.values[2][2] = 0.0F;
    q.values[3][0] = 0.2F; q.values[3][1] = 0.3F; q.values[3][2] = 0.4F;
    const auto got = bfvr::stereo::MakeD3D8MirroredHandFromFunctionalTransform(Identity(), Identity(), q);
    if (!got.has_value())
        return Expect(false, "identity-reference case rejected");
    auto expected = Identity();
    expected.values[0][0] = 0; expected.values[0][2] = -1;
    expected.values[2][0] = 1; expected.values[2][2] = 0;
    expected.values[3][0] = -0.2F;
    expected.values[3][1] = 0.3F;
    expected.values[3][2] = 0.4F;
    return Expect(Near(*got, expected), "known basis/translation reflection mismatch");
}

bool TestInvalidInputs()
{
    const auto valid = Identity();
    const auto rejects = [&](const Matrix4& bad)
    {
        return !bfvr::stereo::MakeD3D8MirroredHandFromFunctionalTransform(bad, valid, valid) &&
            !bfvr::stereo::MakeD3D8MirroredHandFromFunctionalTransform(valid, bad, valid) &&
            !bfvr::stereo::MakeD3D8MirroredHandFromFunctionalTransform(valid, valid, bad);
    };
    auto bad = valid;
    bad.values[0][0] = std::numeric_limits<float>::quiet_NaN();
    if (!Expect(rejects(bad), "NaN accepted")) return false;
    bad = valid;
    bad.values[3][1] = std::numeric_limits<float>::infinity();
    if (!Expect(rejects(bad), "infinity accepted")) return false;
    bad = valid;
    bad.values[0][0] = 2;
    if (!Expect(rejects(bad), "scale accepted")) return false;
    bad = valid;
    bad.values[0][1] = 0.5F;
    if (!Expect(rejects(bad), "shear accepted")) return false;
    bad = valid;
    bad.values[0][0] = 0;
    if (!Expect(rejects(bad), "singular matrix accepted")) return false;
    bad = valid;
    bad.values[0][0] = -1;
    if (!Expect(rejects(bad), "improper reflection accepted")) return false;
    bad = valid;
    bad.values[1][3] = 0.1F;
    return Expect(rejects(bad), "perspective matrix accepted");
}

bool TestAttachmentIdentity()
{
    using bfvr::stereo::AreNativeHandPoseSamplesMatched;
    if (!Expect(AreNativeHandPoseSamplesMatched(7, 0, 7, 0),
            "matched scope source/support rejected") ||
        !Expect(!AreNativeHandPoseSamplesMatched(7, 0, 8, 0),
            "scope source/support generation mismatch accepted") ||
        !Expect(!AreNativeHandPoseSamplesMatched(7, 0, 7, 1),
            "scope source/support role mismatch accepted") ||
        !Expect(!AreNativeHandPoseSamplesMatched(0, 0, 0, 0),
            "uninitialized scope source/support accepted"))
        return false;
    int soldier = 0, skeleton = 0, item = 0, other = 0;
    const bfvr::stereo::NativeHandAttachmentIdentity prepared = {
        &soldier, &skeleton, &item, 3, 71, 0, 9};
    using bfvr::stereo::IsNativeHandAttachmentEligible;
    if (!Expect(IsNativeHandAttachmentEligible(prepared, prepared, true, true),
            "exact live/focused attachment rejected") ||
        !Expect(!IsNativeHandAttachmentEligible(prepared, prepared, false, true),
            "dead attachment accepted") ||
        !Expect(!IsNativeHandAttachmentEligible(prepared, prepared, true, false),
            "unfocused attachment accepted"))
    {
        return false;
    }
    auto changed = prepared;
    changed.soldier = &other;
    if (!Expect(!IsNativeHandAttachmentEligible(prepared, changed, true, true),
            "soldier mismatch accepted")) return false;
    changed = prepared; changed.skeleton = &other;
    if (!Expect(!IsNativeHandAttachmentEligible(prepared, changed, true, true),
            "skeleton mismatch accepted")) return false;
    changed = prepared; changed.item = &other;
    if (!Expect(!IsNativeHandAttachmentEligible(prepared, changed, true, true),
            "item mismatch accepted")) return false;
    changed = prepared; ++changed.itemIndex;
    if (!Expect(!IsNativeHandAttachmentEligible(prepared, changed, true, true),
            "slot mismatch accepted")) return false;
    changed = prepared; ++changed.controllerGeneration;
    if (!Expect(!IsNativeHandAttachmentEligible(prepared, changed, true, true),
            "generation mismatch accepted")) return false;
    changed = prepared; changed.physicalWeaponHand = 1;
    if (!Expect(!IsNativeHandAttachmentEligible(prepared, changed, true, true),
            "hand-role mismatch accepted")) return false;
    changed = prepared; ++changed.activationEpoch;
    if (!Expect(!IsNativeHandAttachmentEligible(prepared, changed, true, true),
            "stale activation epoch accepted")) return false;
    changed = prepared; changed.activationEpoch = 0;
    if (!Expect(!IsNativeHandAttachmentEligible(changed, changed, true, true),
            "inactive hook epoch accepted")) return false;
    changed = prepared; changed.item = nullptr;
    if (!Expect(!IsNativeHandAttachmentEligible(changed, changed, true, true),
            "missing item identity accepted")) return false;
    changed = prepared; changed.controllerGeneration = 0;
    if (!Expect(!IsNativeHandAttachmentEligible(changed, changed, true, true),
            "uninitialized generation accepted")) return false;
    changed = prepared; changed.physicalWeaponHand = 2;
    return Expect(!IsNativeHandAttachmentEligible(changed, changed, true, true),
        "invalid physical hand accepted");
}

bool TestCalibratedSteeringAttachmentAndScope()
{
    const auto sourceRelation = Pose(0.15F, -0.09F, 0.23F, 0.2F, -0.3F, 0.12F);
    const auto relation = bfvr::stereo::MakeD3D8MirroredHandFromFunctionalTransform(
        Pose(0.3F, 0.8F, 0.1F, 0.1F, 0.2F, 0.3F),
        Pose(-0.4F, 0.75F, 0.08F, -0.3F, 0.2F, -0.1F), sourceRelation);
    if (!relation.has_value()) return Expect(false, "integration relation rejected");
    const auto soldier = Pose(31, 2, -45, 0.2F, 0.7F, -0.1F);
    const auto provisionalGun = Multiply(Pose(-0.2F, 0.6F, 0.5F, -0.3F, 0.4F, 0.2F), soldier);
    const auto provisionalHand = bfvr::stereo::MakeD3D8ControllerDirectedNativeHandMatrix(
        provisionalGun, *relation);
    if (!provisionalHand.has_value()) return Expect(false, "provisional hand rejected");
    const std::array<float, 3> wrist = {-0.27F, 0.69F, 0.56F};
    const auto before = bfvr::stereo::MakeD3D8CalibratedNativeHandWeaponPose(
        *provisionalHand, *relation, sourceRelation, soldier, wrist);
    if (!before.has_value()) return Expect(false, "calibrated pivot rejected");
    const auto wristWorld = Multiply(Pose(wrist[0], wrist[1], wrist[2], 0, 0, 0), soldier);
    for (std::size_t axis = 0; axis < 3; ++axis)
        if (!Expect(std::fabs(before->handWorld.values[3][axis] -
                wristWorld.values[3][axis]) < kEpsilon, "calibration lost wrist pivot"))
            return false;

    // Rotate the weapon around the calibrated physical wrist, not the raw grip.
    const auto pivot = Pose(before->handWorld.values[3][0],
        before->handWorld.values[3][1], before->handWorld.values[3][2], 0, 0, 0);
    const auto swing = Multiply(Multiply(InverseRigid(pivot),
        Rotation(0.1F, -0.35F, 0.24F)), pivot);
    const auto steeredGun = Multiply(before->functionalWorld, swing);
    const auto steeredHand = bfvr::stereo::MakeD3D8ControllerDirectedNativeHandMatrix(
        steeredGun, *relation);
    if (!steeredHand.has_value()) return Expect(false, "steered hand rejected");
    const auto after = bfvr::stereo::MakeD3D8CalibratedNativeHandWeaponPose(
        *steeredHand, *relation, sourceRelation, soldier, wrist);
    if (!after.has_value()) return Expect(false, "steered calibration rejected");
    if (!Expect(Near(after->functionalWorld, steeredGun),
            "final wrist calibration moved a correctly steered weapon") ||
        !Expect(Near(after->handWorld, Multiply(*relation, steeredGun)),
            "anatomical hand disagrees with full functional relation") ||
        !Expect(Near(Multiply(after->attachmentLocal, soldier),
                Multiply(sourceRelation, steeredGun)),
            "virtual native R attachment disagrees with weapon basis"))
        return false;

    const auto correction = bfvr::stereo::MakeD3D8ScopeAimCorrection(
        after->functionalWorld, provisionalGun);
    if (!correction.has_value()) return Expect(false, "scope correction rejected");
    const auto scoped = bfvr::stereo::ApplyD3D8ScopeAimCorrection(*correction, provisionalGun);
    if (!scoped.has_value()) return Expect(false, "scope fallback rejected");
    for (std::size_t row = 0; row < 3; ++row)
        for (std::size_t col = 0; col < 3; ++col)
            if (!Expect(std::fabs(scoped->values[row][col] -
                    after->functionalWorld.values[row][col]) < kEpsilon,
                    "scope fallback direction disagrees with final weapon"))
                return false;
    auto badWrist = wrist;
    badWrist[0] = std::numeric_limits<float>::quiet_NaN();
    return Expect(!bfvr::stereo::MakeD3D8CalibratedNativeHandWeaponPose(
        *steeredHand, *relation, sourceRelation, soldier, badWrist),
        "nonfinite wrist calibration accepted") &&
        Expect(!bfvr::stereo::MakeD3D8CalibratedNativeHandWeaponPose(
            *steeredHand, *relation, sourceRelation, Mirror(), wrist),
            "improper soldier frame accepted");
}

bool TestScopedSupportKeepsCalibratedPivot()
{
    // Native support and raw scope hands differ by one common origin.
    // Wrist calibration remains part of the pivot in both coordinate spaces.
    const auto soldier = Pose(13, 4, -21, 0.13F, -0.63F, 0.24F);
    const auto pivot = Multiply(Pose(-0.27F, 0.69F, 0.56F, 0.1F, 0.4F, -0.3F), soldier);
    const auto predicted = Multiply(Pose(0.32F, 0.05F, 0.51F, 0.2F, -0.1F, 0.3F), pivot);
    auto tracked = predicted;
    tracked.values[3][0] += 0.08F;
    tracked.values[3][1] -= 0.04F;
    const float bodyOrigin[] = {0.0973F, 0.6767F, -0.1299F};
    std::array<float, 3> worldOrigin = {};
    for (std::size_t col = 0; col < 3; ++col)
        for (std::size_t row = 0; row < 3; ++row)
            worldOrigin[col] += bodyOrigin[row] * soldier.values[row][col];
    auto scopePivot = pivot;
    auto scopeTracked = tracked;
    auto expectedScopeSupport = predicted;
    for (std::size_t axis = 0; axis < 3; ++axis)
    {
        scopePivot.values[3][axis] -= worldOrigin[axis];
        scopeTracked.values[3][axis] -= worldOrigin[axis];
        expectedScopeSupport.values[3][axis] -= worldOrigin[axis];
    }
    const auto relation = bfvr::stereo::MakeD3D8ScopeAimCorrection(predicted, pivot);
    if (!relation.has_value()) return Expect(false, "support relation rejected");
    const auto scopeSupport = bfvr::stereo::ApplyD3D8ScopeAimCorrection(*relation, scopePivot);
    if (!scopeSupport.has_value()) return Expect(false, "scope support rejected");
    if (!Expect(Near(*scopeSupport, expectedScopeSupport),
            "scope lost the calibrated pivot or common-origin cancellation"))
        return false;
    const auto nativeSteering = bfvr::stereo::ComputeBoundedOffHandWeaponSteering(
        pivot, predicted, tracked, 3.14159265F, 1);
    const auto scopeSteering = bfvr::stereo::ComputeBoundedOffHandWeaponSteering(
        scopePivot, *scopeSupport, scopeTracked, 3.14159265F, 1);
    if (!nativeSteering.has_value() || !scopeSteering.has_value())
        return Expect(false, "ordinary/scoped steering fixture rejected");
    for (std::size_t row = 0; row < 3; ++row)
        for (std::size_t col = 0; col < 3; ++col)
            if (!Expect(std::fabs(nativeSteering->gunWorld.values[row][col] -
                    scopeSteering->gunWorld.values[row][col]) < kEpsilon,
                    "scope support steers differently at the same calibrated pivot"))
                return false;
    return true;
}

bool TestBarVisualSupportOffset()
{
    const auto target = Pose(1, 2, 3, 0.2F, -0.3F, 0.1F);
    const auto identity = Identity();
    const auto changed = bfvr::stereo::ApplyD3D8BarSupportVisualOffset(
        target, identity, identity);
    if (!changed ||
        !Expect(std::fabs(changed->values[3][0] - 1.02F) < kEpsilon &&
            std::fabs(changed->values[3][1] - 2.0F) < kEpsilon &&
            std::fabs(changed->values[3][2] - 3.05F) < kEpsilon,
            "identity calibration axes/vertical offset incorrect"))
        return false;
    for (std::size_t r = 0; r < 3; ++r)
        for (std::size_t c = 0; c < 4; ++c)
            if (!Expect(changed->values[r][c] == target.values[r][c],
                    "visual offset changed supported orientation"))
                return false;

    auto yaw = Identity();
    yaw.values[0][0] = 0; yaw.values[0][2] = -1;
    yaw.values[2][0] = 1; yaw.values[2][2] = 0;
    const auto yawed = bfvr::stereo::ApplyD3D8BarSupportVisualOffset(
        target, yaw, identity);
    if (!yawed ||
        !Expect(std::fabs(yawed->values[3][0] - 1.05F) < kEpsilon &&
            std::fabs(yawed->values[3][2] - 2.98F) < kEpsilon,
            "functional +Z did not map to soldier +X"))
        return false;

    auto soldier = Pose(9, -4, 6, 0.1F, 0.4F, -0.2F);
    const auto inverseSoldier =
        bfvr::stereo::MakeD3D8FunctionalFromNativeHandTransform(
            Identity(), soldier);
    const auto functional = Multiply(Pose(-3, 2, 8, -0.2F, 0.3F, 0.5F), soldier);
    const auto translatedRotated = inverseSoldier
        ? bfvr::stereo::ApplyD3D8BarSupportVisualOffset(target, functional, *inverseSoldier)
        : std::nullopt;
    if (!translatedRotated) return Expect(false, "translated/rotated fixture rejected");
    float expectedY = target.values[3][1];
    for (std::size_t axis = 0; axis < 3; ++axis)
        expectedY += 0.02F * functional.values[0][axis] *
                inverseSoldier->values[axis][1] +
            0.05F * functional.values[2][axis] *
                inverseSoldier->values[axis][1];
    if (!Expect(std::fabs(translatedRotated->values[3][1] -
            expectedY) < kEpsilon,
            "translation leaked into functional-to-soldier direction"))
        return false;

    auto invalid = functional;
    invalid.values[0][0] = std::numeric_limits<float>::infinity();
    auto invalidInverse = Identity();
    invalidInverse.values[3][0] = std::numeric_limits<float>::quiet_NaN();
    return Expect(!bfvr::stereo::ApplyD3D8BarSupportVisualOffset(
            target, invalid, identity), "nonfinite functional frame accepted") &&
        Expect(!bfvr::stereo::ApplyD3D8BarSupportVisualOffset(
            target, functional, invalidInverse),
            "invalid inverse soldier frame accepted");
}

} // namespace

int main()
{
    return TestCompositionAndReverse() && TestBarSupportEndpointReached() && TestRestAndMovingFunctionalPose() &&
        TestIdentityBasis() && TestWeaponSocketIgnoresRestPosition() && TestLocalZPalmSocket() &&
        TestBarFingerGrip() &&
        TestBarSupportDigitRoll() &&
        TestBarPureMathTrials() &&
        TestBarFingerGripPhases() &&
        TestInvalidInputs() && TestAttachmentIdentity() &&
        TestCalibratedSteeringAttachmentAndScope() &&
        TestScopedSupportKeepsCalibratedPivot() &&
        TestBarVisualSupportOffset() ? 0 : 1;
}
