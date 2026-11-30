#include "stereo/NativeHandRetargetMath.h"

#include "stereo/WeaponFireAimMath.h"
#include <algorithm>
#include <cmath>
#include <numbers>

namespace bfvr::stereo
{
namespace
{
constexpr float kBarFingerTurnLimitDegrees = 10.0F;
constexpr float kBarFingerDefaultTurnLimitDegrees = 6.0F;
constexpr float kBarThumbTurnLimit = 6.0F * std::numbers::pi_v<float> / 180.0F;

struct FingerDirection { float x, y, z; };
FingerDirection Sub(FingerDirection a, FingerDirection b) noexcept { return {a.x - b.x, a.y - b.y, a.z - b.z}; }
FingerDirection Cross(FingerDirection a, FingerDirection b) noexcept
{
    return {a.y*b.z-a.z*b.y, a.z*b.x-a.x*b.z, a.x*b.y-a.y*b.x};
}
float Dot(FingerDirection a, FingerDirection b) noexcept { return a.x*b.x+a.y*b.y+a.z*b.z; }
float Length(FingerDirection a) noexcept { return std::sqrt(Dot(a,a)); }
bool Unit(FingerDirection& a) noexcept
{
    const float n=Length(a);
    if (!(std::isfinite(n) && n > 1.0e-5F)) return false;
    a.x/=n; a.y/=n; a.z/=n; return true;
}
Matrix4 AxisRotation(FingerDirection a, float angle) noexcept
{
    const float s = std::sin(angle), c = std::cos(angle), t = 1.0F - c;
    Matrix4 r = {};
    r.values[0][0] = c + a.x * a.x * t; r.values[0][1] = a.x * a.y * t + a.z * s; r.values[0][2] = a.x * a.z * t - a.y * s;
    r.values[1][0] = a.y * a.x * t - a.z * s; r.values[1][1] = c + a.y * a.y * t; r.values[1][2] = a.y * a.z * t + a.x * s;
    r.values[2][0] = a.z * a.x * t + a.y * s; r.values[2][1] = a.z * a.y * t - a.x * s; r.values[2][2] = c + a.z * a.z * t;
    r.values[3][3] = 1.0F;
    return r;
}
Matrix4 TurnAbout(const Matrix4& m, FingerDirection pivot, const Matrix4& r) noexcept
{
    Matrix4 out=m;
    for (int row=0; row<3; ++row)
        for (int col=0; col<3; ++col) {
            out.values[row][col]=0;
            for (int k=0;k<3;++k) out.values[row][col]+=m.values[row][k]*r.values[k][col];
        }
    const FingerDirection p={m.values[3][0]-pivot.x,m.values[3][1]-pivot.y,m.values[3][2]-pivot.z};
    out.values[3][0]=pivot.x+p.x*r.values[0][0]+p.y*r.values[1][0]+p.z*r.values[2][0];
    out.values[3][1]=pivot.y+p.x*r.values[0][1]+p.y*r.values[1][1]+p.z*r.values[2][1];
    out.values[3][2]=pivot.z+p.x*r.values[0][2]+p.y*r.values[1][2]+p.z*r.values[2][2];
    return out;
}
bool Rigid(const Matrix4& m) noexcept
{
    Matrix4 id={}; for(int i=0;i<4;++i) id.values[i][i]=1;
    return MakeD3D8AttachedNativeHandMatrix(id,m).has_value();
}
}

std::optional<Matrix4> MakeD3D8MirroredHandFromFunctionalTransform(
    const Matrix4& sourceReference,
    const Matrix4& targetReference,
    const Matrix4& sourceHandFromFunctional) noexcept
{
    // Reuse the validated full rigid inverse/composition, including translation.
    auto relative = MakeD3D8FunctionalFromNativeHandTransform(
        sourceHandFromFunctional, sourceReference);
    if (!relative.has_value())
    {
        return std::nullopt;
    }
    // S * relative * S stays proper rigid; never pass an improper single
    // reflection to native IK, quaternion conversion, or the attachment cache.
    for (std::size_t axis = 1; axis < 4; ++axis)
    {
        relative->values[0][axis] = -relative->values[0][axis];
        relative->values[axis][0] = -relative->values[axis][0];
    }
    return MakeD3D8AttachedNativeHandMatrix(*relative, targetReference);
}

std::optional<FingerChain> MakeD3D8BarThumbTowardsForegrip(
    const FingerChain& chain, const Matrix4& functionalLocal) noexcept
{
    if (!Rigid(functionalLocal)) return std::nullopt;
    for (const auto& m:chain) if(!Rigid(m)) return std::nullopt;
    const FingerDirection pivot={chain[0].values[3][0],chain[0].values[3][1],chain[0].values[3][2]};
    FingerDirection lever=Sub({chain[2].values[3][0],chain[2].values[3][1],chain[2].values[3][2]},pivot);
    FingerDirection goal={-functionalLocal.values[0][0],-functionalLocal.values[0][1],-functionalLocal.values[0][2]};
    if(!Unit(lever)||!Unit(goal)) return std::nullopt;
    FingerDirection axis=Cross(lever,goal);
    const float sine=Length(axis), cosine=std::clamp(Dot(lever,goal),-1.0F,1.0F);
    if(sine<1e-5F) return chain;
    if(!Unit(axis)) return chain;
    const float angle=std::min(std::atan2(sine,cosine),kBarThumbTurnLimit);
    const auto rot=AxisRotation(axis,angle);
    FingerChain out = chain;
    for (auto& matrix : out) matrix = TurnAbout(matrix, pivot, rot);
    for (const auto& matrix : out)
        if (!Rigid(matrix)) return std::nullopt;
    return out;
}

std::optional<std::array<FingerChain, 4>> MakeD3D8BarSupportDigitRoll(
    const std::array<FingerChain, 4>& fingers, const Matrix4& wrist,
    const Matrix4& thumbRoot, float degrees) noexcept
{
    if (!std::isfinite(degrees) || std::fabs(degrees) > 2.0F ||
        !Rigid(wrist) || !Rigid(thumbRoot)) return std::nullopt;
    for (const auto& chain : fingers)
        for (const auto& joint : chain) if (!Rigid(joint)) return std::nullopt;
    const FingerDirection pivot = {wrist.values[3][0], wrist.values[3][1], wrist.values[3][2]};
    FingerDirection axis = {thumbRoot.values[3][0] - pivot.x,
        thumbRoot.values[3][1] - pivot.y, thumbRoot.values[3][2] - pivot.z};
    if (!Unit(axis)) return std::nullopt;
    if (degrees == 0.0F) return fingers;
    const auto rotation = AxisRotation(axis, degrees * std::numbers::pi_v<float> / 180.0F);
    auto result = fingers;
    for (auto& chain : result)
        for (auto& joint : chain) joint = TurnAbout(joint, pivot, rotation);
    for (const auto& chain : result)
        for (const auto& joint : chain) if (!Rigid(joint)) return std::nullopt;
    return result;
}

std::optional<FingerChain> MakeD3D8RelaxedBarGripFingerFinals(
    const FingerChain& pose, const FingerChain& target, const Matrix4& wrist,
    float maxExtensionDegrees) noexcept
{
    FingerChain finals={};
    if(!std::isfinite(maxExtensionDegrees) ||
        maxExtensionDegrees < kBarFingerDefaultTurnLimitDegrees ||
        maxExtensionDegrees > kBarFingerTurnLimitDegrees || !Rigid(wrist))
        return std::nullopt;
    Matrix4 parent=wrist;
    for(std::size_t i=0;i<finals.size();++i)
    {
        if(!Rigid(pose[i])||!Rigid(target[i])) return std::nullopt;
        const FingerDirection mismatch={
            pose[i].values[3][0]-target[i].values[3][0],
            pose[i].values[3][1]-target[i].values[3][1],
            pose[i].values[3][2]-target[i].values[3][2]};
        if(Dot(mismatch,mismatch)>0.005F*0.005F) return std::nullopt;
        Matrix4 local=pose[i];
        for(int axis=0;axis<3;++axis) local.values[3][axis]=target[i].values[3][axis];
        const auto final=MakeD3D8AttachedNativeHandMatrix(parent,local);
        if(!final) return std::nullopt;
        finals[i]=parent=*final;
    }
    FingerDirection mcp={finals[0].values[3][0],finals[0].values[3][1],finals[0].values[3][2]};
    FingerDirection pip={finals[1].values[3][0],finals[1].values[3][1],finals[1].values[3][2]};
    FingerDirection dip={finals[2].values[3][0],finals[2].values[3][1],finals[2].values[3][2]};
    FingerDirection proximal=Sub(pip,mcp), middle=Sub(dip,pip);
    if(!Unit(proximal)||!Unit(middle)) return std::nullopt;
    FingerDirection axis=Cross(middle,proximal); const float sine=Length(axis);
    const float angle=std::atan2(sine,std::clamp(Dot(middle,proximal),-1.0F,1.0F));
    if(sine<1e-5F || angle<1e-5F) return finals;
    Unit(axis);
    const float maxExtension = maxExtensionDegrees * std::numbers::pi_v<float> / 180.0F;
    const auto rot=AxisRotation(axis,std::min(angle,maxExtension));
    finals[1]=TurnAbout(finals[1],pip,rot);
    finals[2]=TurnAbout(finals[2],pip,rot);
    for(const auto& final:finals) if(!Rigid(final)) return std::nullopt;
    return finals;
}

std::optional<Matrix4> MakeD3D8MirroredWeaponSocket(
    const Matrix4& sourceReference, const Matrix4& targetReference,
    const Matrix4& sourceHandFromFunctional) noexcept
{
    auto socket = MakeD3D8MirroredHandFromFunctionalTransform(
        sourceReference, targetReference, sourceHandFromFunctional);
    if (socket.has_value())
    {
        socket->values[3][0] = -sourceHandFromFunctional.values[3][0];
        socket->values[3][1] = sourceHandFromFunctional.values[3][1];
        socket->values[3][2] = sourceHandFromFunctional.values[3][2];
    }
    return socket;
}

bool HasD3D8LocalZPalmSymmetry(const PalmLandmarks& right, const PalmLandmarks& left) noexcept
{
    // Require all three roots to agree within 10 mm; a symmetric but
    // degenerate or differently oriented palm is not this rig convention.
    if (!(right[0][2] < -0.02F && right[1][2] < -0.015F &&
          right[2][2] > 0.02F && right[1][0] - right[0][0] > 0.05F))
    {
        return false;
    }
    for (std::size_t i = 0; i < right.size(); ++i)
    {
        const float x = left[i][0] - right[i][0];
        const float y = left[i][1] - right[i][1];
        const float z = left[i][2] + right[i][2];
        if (!(x * x + y * y + z * z <= 0.0001F))
        {
            return false;
        }
    }
    return true;
}

std::optional<Matrix4> MakeD3D8PalmMirroredWeaponSocket(
    const Matrix4& sourceHandFromFunctional) noexcept
{
    Matrix4 result = sourceHandFromFunctional;
    for (std::size_t i = 0; i < 4; ++i)
    {
        result.values[2][i] = -result.values[2][i];
        result.values[i][0] = -result.values[i][0];
    }
    Matrix4 identity = {};
    for (std::size_t i = 0; i < 4; ++i) identity.values[i][i] = 1.0F;
    return MakeD3D8AttachedNativeHandMatrix(identity, result);
}

BarFingerGripSource SelectBar1918FingerGripSource(
    std::string_view state, float weight, bool outgoing, std::int32_t overlayState,
    bool hasHeldPose) noexcept
{
    using enum BarFingerGripSource;
    // -2/-1 cannot apply a clip; 0 is StopDummyState.
    if (outgoing || overlayState < -2 || overlayState > 0 ||
        !(weight >= 0.0F && weight <= 1.0F)) return Native;

    const auto matches = [state](std::string_view name)
    {
        return std::ranges::equal(state, name, [](char a, char b)
        {
            const auto lower = [](char c) { return c >= 'A' && c <= 'Z' ? c + 'a' - 'A' : c; };
            return lower(a) == lower(b);
        });
    };
    constexpr std::string_view neutral[] = {
        "Ub_StandBar1918", "Ub_StandAimBar1918", "Ub_CrouchBar1918", "Ub_LieBar1918"};
    constexpr std::string_view idle[] = {
        "Ub_IdleBar19181", "Ub_IdleBar19182", "Ub_IdleBar19183",
        "Ub_CrouchIdleBar19181", "Ub_CrouchIdleBar19182", "Ub_CrouchIdleBar19183"};
    constexpr std::string_view fire[] = {
        "Ub_FireBar1918", "Ub_FireEndBar1918", "Ub_LieFireBar1918", "Ub_LieFireEndBar1918"};
    if (std::ranges::any_of(neutral, matches))
        return hasHeldPose ? Held : weight == 1.0F ? Capture : Native;
    if (std::ranges::any_of(idle, matches))
        return hasHeldPose ? Held : Native;
    if (std::ranges::any_of(fire, matches))
        return weight == 1.0F ? Live : hasHeldPose ? Held : Native;
    return Native;
}

std::optional<FingerChain> MakeD3D8MirroredFingerFinals(
    const FingerChain& source, const FingerChain& target, const Matrix4& wrist) noexcept
{
    Matrix4 identity = {};
    for (std::size_t i = 0; i < 4; ++i) identity.values[i][i] = 1.0F;
    FingerChain result = {};
    Matrix4 parent = wrist;
    for (std::size_t joint = 0; joint < result.size(); ++joint)
    {
        const auto& t = target[joint];
        const auto& s = source[joint];
        if (!MakeD3D8AttachedNativeHandMatrix(identity, s) ||
            !MakeD3D8AttachedNativeHandMatrix(identity, t)) return std::nullopt;
        const auto& tp = t.values[3];
        const auto& sp = s.values[3];
        const float dx = tp[0] - sp[0], dy = tp[1] - sp[1], dz = tp[2] + sp[2];
        if (dx * dx + dy * dy + dz * dz > 0.005F * 0.005F ||
            (joint != 0 && (tp[0] < 0.015F || tp[0] > 0.045F ||
                std::fabs(tp[1]) > 0.0005F || std::fabs(tp[2]) > 0.0005F ||
                std::fabs(sp[1]) > 0.0005F || std::fabs(sp[2]) > 0.0005F)))
            return std::nullopt;
        Matrix4 mirrored = t;
        for (std::size_t row = 0; row < 3; ++row)
            for (std::size_t col = 0; col < 3; ++col)
                mirrored.values[row][col] =
                    (row == 2) != (col == 2) ? -s.values[row][col] : s.values[row][col];
        const auto final = MakeD3D8AttachedNativeHandMatrix(parent, mirrored);
        if (!final) return std::nullopt;
        result[joint] = parent = *final;
    }
    return result;
}

std::optional<CalibratedNativeHandWeaponPose>
MakeD3D8CalibratedNativeHandWeaponPose(
    const Matrix4& desiredHandWorld,
    const Matrix4& handFromFunctional,
    const Matrix4& attachmentHandFromFunctional,
    const Matrix4& soldierWorld,
    const std::array<float, 3>& calibratedWristLocal) noexcept
{
    for (const float value : calibratedWristLocal)
    {
        if (!std::isfinite(value))
        {
            return std::nullopt;
        }
    }
    Matrix4 identity = {};
    for (std::size_t i = 0; i < 4; ++i) identity.values[i][i] = 1;
    const auto inverseSoldier = MakeD3D8NativeHandFromFunctionalTransform(
        soldierWorld, identity);
    if (!inverseSoldier.has_value()) return std::nullopt;
    auto handLocal = MakeD3D8AttachedNativeHandMatrix(
        *inverseSoldier, desiredHandWorld);
    if (!handLocal.has_value()) return std::nullopt;
    for (std::size_t i = 0; i < 3; ++i)
        handLocal->values[3][i] = calibratedWristLocal[i];
    const auto handWorld = MakeD3D8AttachedNativeHandMatrix(soldierWorld, *handLocal);
    if (!handWorld.has_value()) return std::nullopt;
    const auto functional = MakeD3D8FunctionalFromNativeHandTransform(
        *handWorld, handFromFunctional);
    if (!functional.has_value()) return std::nullopt;
    const auto attachmentWorld = MakeD3D8AttachedNativeHandMatrix(
        *functional, attachmentHandFromFunctional);
    if (!attachmentWorld.has_value()) return std::nullopt;
    const auto attachmentLocal = MakeD3D8AttachedNativeHandMatrix(
        *inverseSoldier, *attachmentWorld);
    if (!attachmentLocal.has_value()) return std::nullopt;
    return CalibratedNativeHandWeaponPose{*handWorld, *functional, *attachmentLocal};
}

std::optional<Matrix4> ApplyD3D8BarSupportVisualOffset(
    const Matrix4& supportedTargetLocal,
    const Matrix4& functionalWorld,
    const Matrix4& inverseSoldierWorld) noexcept
{
    Matrix4 identity = {};
    for (std::size_t i = 0; i < 4; ++i) identity.values[i][i] = 1.0F;
    if (!MakeD3D8AttachedNativeHandMatrix(identity, supportedTargetLocal))
        return std::nullopt;
    const auto functionalToSoldier =
        MakeD3D8AttachedNativeHandMatrix(inverseSoldierWorld, functionalWorld);
    if (!functionalToSoldier) return std::nullopt;
    Matrix4 result = supportedTargetLocal;
    for (std::size_t axis = 0; axis < 3; ++axis)
        result.values[3][axis] +=
            kBarSupportVisualRightMetres * functionalToSoldier->values[0][axis] +
            kBarSupportVisualForwardMetres * functionalToSoldier->values[2][axis];
    return MakeD3D8AttachedNativeHandMatrix(identity, result)
        ? std::optional<Matrix4>(result) : std::nullopt;
}

bool IsD3D8BarSupportEndpointReached(
    const Matrix4& solved, const std::array<float, 3>& target) noexcept
{
    if (!Rigid(solved)) return false;
    const float dx = solved.values[3][0] - target[0];
    const float dy = solved.values[3][1] - target[1];
    const float dz = solved.values[3][2] - target[2];
    return std::isfinite(dx) && std::isfinite(dy) && std::isfinite(dz) &&
        dx * dx + dy * dy + dz * dz <= 0.001F * 0.001F;
}

} // namespace bfvr::stereo
