# BFVR Changelog

This file records user-visible changes to BFVR. GitHub Release notes should use
the current version's section once it is released.

## [Unreleased]

### Added

- Development branch: experimental `dominant_hand = right|left` routes combat
  buttons, menu pointers, single-hand haptics, native weapon/arm poses,
  infantry aim/fire, scope and support. Left-hand poses use each native
  reference frame and a separate weapon attachment; unsupported frames fail
  closed. Default remains `right`. Infantry moves with the support stick and
  turns, jumps, and crouches with the dominant stick; vehicle controls stay
  unchanged. The left-mode foregrip gate and steering use the same calibrated
  support wrist as visible IK. Left-mode foregrip steering starts from the
  support direction at grab instead of snapping to the authored direction,
  and blends back to one-hand aim after release. The experimental R3 finger
  mirroring was removed after it visibly deformed the hands.
  An experimental BAR1918 grip uses palm-local axes for both held wrists
  when the item and rig match. In verified grip animation states it also
  mirrors the left thumb and index finger, and the right pair only while
  holding the foregrip. The held pose stays stable through verified standing
  and crouching idle cycles. In a left-handed BAR1918 hold the visually held
  right wrist shifts 2 cm right and 5 cm forward; that offset applies only to
  this item's held support wrist, not to other items or steering. Reload,
  weapon raise, and uncertain states keep their native finger poses.
  The held right thumb turns slightly toward the foregrip; the left middle,
  ring, and little fingers relax slightly. Wrist placement is unchanged.
  On the exact BAR1918 rig in left mode the supported right middle,
  ring, and little fingers also relax slightly, retaining the accepted
  thumb and left placement.
  The held right little finger relaxes slightly further; the
  palm and other fingers are unchanged.
  In left-handed BAR support the right shoulder is left native when the
  first IK pass already meets the foregrip target.
  On the already accepted held left-dominant BAR a pilot rolls only the
  four anatomical right non-thumb digit finals, as a group, by -2 degrees
  about the wrist-to-thumb-root axis; the wrist, thumb, left hand, native
  locals, and the R14 fallback stay untouched. The R14 landmarks estimate
  the four digit roots 1.5-1.8 mm nearer the functional gun axis but do
  not establish wood contact or a seam fix. Headset verification is
  pending and no built or accepted change is claimed.

- The mounted (tank and aircraft) VR head offset is now clamped to the station
  interior volume, so the head cannot move outside the hull and "look through"
  armor. The clamp measures the head offset in the vehicle's own axes, reduces only
  the axis that crosses a boundary, and leaves the camera orientation unchanged.
  Inside the volume the presented camera is identical to the previous behavior, so
  the existing decoupled mounted camera is not altered. A diagnostic counter reports
  how often the clamp actually moved the head when diagnostics are enabled.

### Changed

- Aim Smoothing now also stabilizes the ordinary held weapon, not only the
  scoped view. Hand micro-motion below the established 1.5-degree boundary is
  attenuated while deliberate movement passes through raw; the scoped pass keeps
  its own separate history. Controls > Aim Smoothing applies the change live.
- Two-hand support steering now fades out when both hands are closer to the
  right grip than a full foregrip span, so a close two-hand hold no longer turns
  tiny positional errors into large weapon swings. A normal foregrip span keeps
  the full directional response.
- Two-hand support steering now caps the applied swing at 120 degrees instead of
  fading it back toward zero, so the correction no longer reverses as the support
  hand moves further around. A support direction at or beyond 150 degrees is
  rejected fail-closed, preventing the unstable near-opposite rotation that could
  suddenly pitch the weapon up or down.

### Added

- The desktop mirror can show either eye. Set `BFVR_MIRROR_EYE=left` (or
  `right`) before launch; the default remains the right eye. The headset
  presentation is unchanged.

## [1.0.3] - 2026-10-24

### Added

- The DirectSound 3D listener now follows the VR camera orientation when the
  active audio backend exposes `IDirectSound3DListener`. BFVR does not bundle,
  install, replace, or reconfigure `dsound.dll` or DSOAL. Optional listener
  position tracking is available in `UserConfig.txt` and defaults off.

### Fixed

- Fixed intermittent scoped-view orientation snaps near the backward-facing
  aim direction by keeping the corrected weapon direction and deriving camera
  up from world-up; head roll and weapon-reticle roll remain independent.
- Fixed VR placement of animated meshes when BF42++ 2.0's
  `fixAnimatedMeshLighting` feature substitutes its programmable vertex shader;
  soldier hands and vehicle tracks no longer get treated as camera-locked
  geometry. The existing animated-mesh draw-site checks remain in place.

### Credits

- Thanks to Casqade for the DSOAL and BF42++ animated-mesh fixes that informed
  the audio-listener and animated-mesh improvements in this release.

## [1.0.2]

-Increased left hand grab radius from 12cm to 18cm.
-Increased scope aim smoothing radius from 0.35 degrees to 1.5 degrees.
-Doubled controller-motion turret/cannon sensitivity for land vehicles, sea vehicles, and mounted weapons compared to the original implementation and raised its input allowance to BF1942’s native maximum. There is now a sensitivity slider for it as well.
-Reduced the time it takes to trigger a view recenter when holding the reload button from 2.5 seconds to 2.
-Added a Show 'hands+arms, hands only, none' setting.
-Added a death cam comfort vignette effect with independent toggle.
-Added configurable 3D crosshair colors: White, Red, Blue, Green, Pink, Purple, Orange, and Yellow.
-Added a 3D crosshair toggle for knives/throwables/gadgets (off, on, hitmarker only).
-Added an opacity slider for 3D crosshairs.
-Added mouse cursor smoothing in menus to reduce shakiness.
-Added Color profiles (Original/Filmic/Vibrant).
-Added Exposure, Contrast, and Saturation sliders.
-Added optional Battlefield-style 'kill sound' with toggle (very satisfying!).
-Added Broadcast messages "Roger," "Negative," and "Go go go!" to the Quick Menu.
-VR Quick menu, settings menu, and main menu UI now use the same UI sounds BF and its mods do.
-Added the ability to toggle the native game HUD on/off.
-Added a toggle to keep the HUD upright or to follow your sideways head tilt.
-A fix was implemented to allow WMR Headset users using the Oasis driver to play (hopefully!).
-Fixed the left hand weapon grip/socket positions on the Russian DP, the MP18, Japanese Type5 rifle, Chinese AK47, and Saiga12k.
-Removed ability for controller motion to move your camera/head view in a non-gunner passenger position in vehicles. You can still turn your view with the right stick. It may still happen in some vehicles, especially in mods.
-Fixed ground shadow rendering for vehicles and soldiers so that they now render correctly.
-Slightly improved the way foliage between you and the water renders with SSR Water enabled.
-Potential improvement in performance when looking in the direction of large groups of soldiers.
-Redid the arm IK. Elbows should now be far less likely to flail wildly in random directions.
-Attempted to align the hands with the controllers better, but I admit it is inconsistent weapon to weapon. I have also added some sliders that allow you to align them to your liking as well.
-Fixed an offset in the wrists that would cause the ingame hands to swing out of alignment when you twisted your controllers.
-Fixed a bug that would leave your weapon/arms out of alignment when landing after a paradrop.
-Changed the relationship between head tilt and controller tilt when it comes to scoped weapon views. It should feel more natural now.
-Fixed an ambient occlusion rendering artifact that created a visible box-shaped brightness cutoff across floors, walls, and ceilings. AO now renders consistently across the full view.

## [1.0.1] - 2026-08-11

### Added

- Added compatibility for SteamVR OpenXR and Virtual Desktop through both its
  VDXR runtime and SteamVR mode.
- Added two saved aircraft control options: **Aircraft Pitch + Roll on Same
  Stick** and **Swap Aircraft Sticks**. Together they allow pitch/yaw or
  pitch/roll on either physical stick. Both default off, preserving the v1.0.0
  layout of left-stick throttle/roll and right-stick pitch/yaw.
- Added structural recognition of community packages that bundle BF42++ as a
  `dsound.dll` proxy, without restricting support to one exact proxy hash.

### Changed

- BFVR now supports either separately installed `bf42++.dll` or a recognized
  bundled BF42++ `dsound.dll`. When both are present, BFVR uses the bundled
  proxy and does not inject the second copy.
- BFVR disables Battlefield 1942's internal frame limiter only inside the
  BFVR-launched process, producing **far smoother gameplay** across the tested
  packages without editing `VideoDefault.con` or changing ordinary flat-game
  launches.

### Fixed

- Fixed OpenXR instance startup on runtimes that require applications to
  request OpenXR 1.0, including the tested SteamVR and VDXR paths.
- Fixed SteamVR presentation synchronization so BFVR's shared-image GPU work
  overlaps the runtime's normal frame pacing instead of creating an additional
  serial wait.
- Isolated BFVR's D3D8-to-D3D9 presentation path from package-local dgVoodoo
  and DXVK/Vulkan renderer files while leaving those package files unchanged
  for ordinary Battlefield launches.

### Compatibility validated

- Meta Quest Link using the Meta OpenXR runtime.
- SteamVR OpenXR.
- Virtual Desktop using VDXR and using SteamVR mode.
- A Battlefield 1942 Anthology non-Vulkan/dgVoodoo installation.
- The Moongamers dgVoodoo package, which already bundles BF42++ as
  `dsound.dll`.
- A Battlefield 1942 Anthology VK/Vulkan installation with separately
  installed BF42++.
- Confirmed that BFVR will work on at least 4-6 different available versions of BF1942. The likelihood is that it will work for you.

## [1.0.0] - 2026-08-10

- Initial public BFVR release.
