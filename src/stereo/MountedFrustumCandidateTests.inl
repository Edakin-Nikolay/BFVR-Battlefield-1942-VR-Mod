// Included inside the MountedCameraMathTests anonymous namespace; reuses the
// test TU's Identity/Translation/Yaw/Multiply/kTolerance/kHalfPi/NearlyEqual.

using bfvr::stereo::LocalPlane;
using bfvr::stereo::TransformLocalPlanesToWorld;

inline bool PlaneNear(
    const LocalPlane& first,
    const LocalPlane& second) noexcept
{
    return NearlyEqual(first.normal, second.normal) &&
        std::fabs(first.d - second.d) <= kTolerance;
}

inline std::array<LocalPlane, 6> SixDistinguishableLocalPlanes() noexcept
{
    // Six unit camera-local planes on the positive and negative axes.
    std::array<LocalPlane, 6> planes{};
    planes[0] = {Vec3{1.0F, 0.0F, 0.0F}, 2.0F};   // +X
    planes[1] = {Vec3{0.0F, 1.0F, 0.0F}, -1.0F};  // +Y
    planes[2] = {Vec3{0.0F, 0.0F, 1.0F}, 0.1F};   // +Z
    planes[3] = {Vec3{-1.0F, 0.0F, 0.0F}, 3.0F};  // -X
    planes[4] = {Vec3{0.0F, -1.0F, 0.0F}, 0.5F};  // -Y
    planes[5] = {Vec3{0.0F, 0.0F, -1.0F}, -0.4F}; // -Z
    return planes;
}

// Frozen D3D8 camera-to-world: yaw +pi/2 (R rows (0,0,-1),(0,1,0),(1,0,0)),
// translation t=(1,2,3).
inline Matrix4 YawPlusPiOver2Camera() noexcept
{
    return Multiply(Yaw(kHalfPi), Translation(1.0F, 2.0F, 3.0F));
}

bool TestMountedFrustumCandidateAnalyticalYawPlusPiOver2() noexcept
{
    const auto camera = YawPlusPiOver2Camera();
    if (!bfvr::stereo::IsD3D8MountedCameraPoseRigid(camera))
    {
        return false;
    }
    const auto planes = SixDistinguishableLocalPlanes();
    const auto world = TransformLocalPlanesToWorld(planes, camera);
    if (!world.has_value())
    {
        return false;
    }
    // Expected world planes from n'=n*R and d'=d*dot(n',n') - dot(n',t),
    // t=(1,2,3).
    const std::array<LocalPlane, 6> expected = {
        LocalPlane{Vec3{0.0F, 0.0F, -1.0F}, 5.0F},  // +X -> (0,0,-1) d=5
        LocalPlane{Vec3{0.0F, 1.0F, 0.0F}, -3.0F},  // +Y -> (0,1,0) d=-3
        LocalPlane{Vec3{1.0F, 0.0F, 0.0F}, -0.9F},  // +Z -> (1,0,0) d=-0.9
        LocalPlane{Vec3{0.0F, 0.0F, 1.0F}, 0.0F},   // -X -> (0,0,1) d=0
        LocalPlane{Vec3{0.0F, -1.0F, 0.0F}, 2.5F},  // -Y -> (0,-1,0) d=2.5
        LocalPlane{Vec3{-1.0F, 0.0F, 0.0F}, 0.6F}}; // -Z -> (-1,0,0) d=0.6
    for (std::size_t i = 0; i < 6; ++i)
    {
        if (!PlaneNear((*world)[i], expected[i]))
        {
            return false;
        }
    }
    return true;
}

bool TestMountedFrustumCandidateIdentityUnchanged() noexcept
{
    const auto world = TransformLocalPlanesToWorld(
        SixDistinguishableLocalPlanes(), Identity());
    if (!world.has_value())
    {
        return false;
    }
    const auto local = SixDistinguishableLocalPlanes();
    for (std::size_t i = 0; i < 6; ++i)
    {
        if (!PlaneNear((*world)[i], local[i]))
        {
            return false;
        }
    }
    return true;
}

bool TestMountedFrustumCandidateDifferentFrozenCameraChangesWorld() noexcept
{
    const auto local = SixDistinguishableLocalPlanes();
    const auto yawWorld = TransformLocalPlanesToWorld(local, YawPlusPiOver2Camera());
    const auto identityWorld = TransformLocalPlanesToWorld(local, Identity());
    if (!yawWorld.has_value() || !identityWorld.has_value())
    {
        return false;
    }
    // Same local array, different frozen camera: the world output differs.
    return !PlaneNear((*yawWorld)[0], (*identityWorld)[0]) &&
        std::fabs((*yawWorld)[0].d - 5.0F) <= kTolerance &&
        std::fabs((*identityWorld)[0].d - 2.0F) <= kTolerance;
}

bool TestMountedFrustumCandidateInputUnchanged() noexcept
{
    auto local = SixDistinguishableLocalPlanes();
    const auto before = local;
    const auto world = TransformLocalPlanesToWorld(local, YawPlusPiOver2Camera());
    if (!world.has_value())
    {
        return false;
    }
    for (std::size_t i = 0; i < 6; ++i)
    {
        if (!PlaneNear(local[i], before[i]))
        {
            return false;
        }
    }
    return true;
}

bool TestMountedFrustumCandidatePriorWorldReuseDiffers() noexcept
{
    // Previous frozen camera is nontrivial (yaw +pi/2, translation (1,2,3)).
    const auto previousCamera = YawPlusPiOver2Camera();
    const auto local = SixDistinguishableLocalPlanes();
    const auto previousWorld = TransformLocalPlanesToWorld(local, previousCamera);
    if (!previousWorld.has_value())
    {
        return false;
    }
    // Correct next world: same local geometry, next frozen pose (pure translation
    // keeps the expected values exact).
    const Matrix4 nextCamera = Translation(4.0F, 5.0F, 6.0F);
    const auto correctNext = TransformLocalPlanesToWorld(local, nextCamera);
    // Wrong chain: reuse the previous world output as if it were local geometry.
    const auto wrongNext = TransformLocalPlanesToWorld(*previousWorld, nextCamera);
    if (!correctNext.has_value() || !wrongNext.has_value())
    {
        return false;
    }
    // Analytical +X plane for both branches:
    //   correctNext[0]   = local +X under translation (4,5,6) = (1,0,0) d=-2
    //   previousWorld[0] = local +X under yaw+pi/2          = (0,0,-1) d=5
    //   wrongNext[0]     = that world plane under (4,5,6)   = (0,0,-1) d=11
    const LocalPlane correctExpected{Vec3{1.0F, 0.0F, 0.0F}, -2.0F};
    const LocalPlane wrongExpected{Vec3{0.0F, 0.0F, -1.0F}, 11.0F};
    if (!PlaneNear((*correctNext)[0], correctExpected)) return false;
    if (!PlaneNear((*wrongNext)[0], wrongExpected)) return false;
    // The two chains must disagree on that plane.
    return !PlaneNear((*correctNext)[0], (*wrongNext)[0]);
}

bool TestMountedFrustumCandidateRejectsBadPlaneLateInArray() noexcept
{
    auto local = SixDistinguishableLocalPlanes();
    local[5].normal = Vec3{0.0F, std::numeric_limits<float>::quiet_NaN(), 0.0F};
    return !TransformLocalPlanesToWorld(local, YawPlusPiOver2Camera()).has_value();
}

bool TestMountedFrustumCandidateRejectsZeroNormal() noexcept
{
    auto local = SixDistinguishableLocalPlanes();
    local[2].normal = Vec3{0.0F, 0.0F, 0.0F};
    return !TransformLocalPlanesToWorld(local, YawPlusPiOver2Camera()).has_value();
}

bool TestMountedFrustumCandidateRejectsNonunitNormal() noexcept
{
    auto local = SixDistinguishableLocalPlanes();
    local[0].normal = Vec3{2.0F, 0.0F, 0.0F}; // length 2, not unit
    return !TransformLocalPlanesToWorld(local, YawPlusPiOver2Camera()).has_value();
}

bool TestMountedFrustumCandidateRejectsNonfiniteOffset() noexcept
{
    auto local = SixDistinguishableLocalPlanes();
    local[3].d = std::numeric_limits<float>::infinity();
    return !TransformLocalPlanesToWorld(local, YawPlusPiOver2Camera()).has_value();
}

bool TestMountedFrustumCandidateRejectsNonfiniteCamera() noexcept
{
    Matrix4 camera = YawPlusPiOver2Camera();
    camera.values[0][0] = std::numeric_limits<float>::infinity();
    return !TransformLocalPlanesToWorld(
        SixDistinguishableLocalPlanes(), camera).has_value();
}

bool TestMountedFrustumCandidateRejectsReflectedAndScaledCamera() noexcept
{
    // Scaled: a row longer than unit length -> not rigid-affine.
    Matrix4 scaled = YawPlusPiOver2Camera();
    scaled.values[0][2] *= 2.0F;
    if (TransformLocalPlanesToWorld(SixDistinguishableLocalPlanes(), scaled)
            .has_value())
    {
        return false;
    }
    // Reflected: flip a row to invert the determinant -> not proper-rigid.
    Matrix4 reflected = YawPlusPiOver2Camera();
    reflected.values[1][1] = -reflected.values[1][1];
    return !TransformLocalPlanesToWorld(
        SixDistinguishableLocalPlanes(), reflected).has_value();
}

bool TestMountedFrustumCandidateFiniteInputOverflowRejected() noexcept
{
    // A rigid, finite frozen pose with the largest representable translation.
    const float maxFinite = std::numeric_limits<float>::max();
    const Matrix4 camera = Translation(maxFinite, maxFinite, maxFinite);
    if (!bfvr::stereo::IsD3D8MountedCameraPoseRigid(camera))
    {
        return false; // pose itself must be valid for this to test the helper
    }
    // Unit diagonal normal and a maximal offset, opposite the translation so the
    // d' = d - dot(n',t) sum overflows float while every input stays finite.
    const float invSqrt3 = 1.0F / std::sqrt(3.0F);
    std::array<LocalPlane, 6> local{};
    for (std::size_t i = 0; i < 6; ++i)
    {
        local[i].normal = Vec3{invSqrt3, invSqrt3, invSqrt3};
        local[i].d = -maxFinite;
    }
    // dot(n',t) = sqrt(3)*maxFinite -> inf, so d' is non-finite: fail-closed.
    return !TransformLocalPlanesToWorld(local, camera).has_value();
}
