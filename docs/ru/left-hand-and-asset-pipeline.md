# Left-hand и ассет-пайплайн BF1942/BFVR — итоги исследований

Дата: 17.11.2026. Статус: ассетный round-trip доказан; asset-only left-hand признан нерабочим; визуальный left-hand требует runtime-ветки BFVR. Фаза 1 (dominant_hand setting + DominantHandMath helper + tests) реализована в feature/left-hand-runtime и зелёная: Win32+x64 build, полный ctest 40/40.

## 1. Что доказано

- RFA: распаковка/упаковка работает через Python `refractor_flat_archive` и MDT `rfaUnpack/rfaPack`.
- `.sm`: импорт/экспорт через Blender 3.6.5 + BF1942-аддон работает; игра загружает заменённый меш.
- `.baf`: Python-писатель даёт точный round-trip (52 кости / 166 кадров для `1pReloadBar1918`, max_value_error=0). Gmax-экспорт ненадёжен: обрезает поток; `bit.set` в Gmax требует 0/1, не boolean.
- Игра чувствительна к корректности BAF: обрезанный BAF вызывает crash при загрузке карты. Round-trip с исходным порядком костей и полным потоком выглядит идентично оригиналу.
- Update-архив `StandardMesh_002.rfa` визуально не подхватился; надёжно сработал патч `StandardMesh_001.rfa`. Для тестов использовать `_001`/base, не полагаться на `_002`.

## 2. Почему asset-only left-hand не работает

- BFVR не читает имя корня `.ske` и не крепит оружие к кости по имени.
- Оружие/правая рука задаются runtime из `hands[kRightControllerHand]` / `controllerRightHandWorld`.
- Левая рука уже ведётся runtime IK (`TryInjectFreeLeftHand`, `OffHandSupportPolicy`).
- Переименование `Bar1918.ske` root в `Bip01 L Hand` + зеркальные BAF не переносят оружие и ломают руки: скелет и runtime расходятся по ожидаемым костям.
- Вывод: визуальный left-hand — задача runtime-кода BFVR, не ассет-пакета.

## 3. Runtime-аудит (file:line)

- `src/client/BFSoldierNativeArmIk.cpp:78-79` — `kLeftControllerHand=0`, `kRightControllerHand=1`.
- `:62` — `kTemplateRightHandBoneOffset=0x33C`.
- `:1009-1039` — `controllerWeaponPose` из `sample.hands[kRightControllerHand]`.
- `:96` — `kLeftHandBoneName="Bip01 L Hand"`; `:880-905` — `ResolveLeftHandBone`.
- `:1343-1379` — left input; `:1633` — `TryInjectFreeLeftHand`; `:1696-1820` — free left hand; `:1874-1898` — support от правой руки.
- `src/client/BFSoldierVrArmFoundation.cpp:32` — `kRightHandName="Bip01 R Hand"`; `:249-256` — резолв по имени + индекс шаблона.
- `src/stereo/OffHandSupportPolicy.h:94`, `.cpp:270` — `leftHandFromRightHand`, visual-only left IK.
- `src/stereo/WeaponPoseMath.cpp`, `src/client/WeaponPoseRuntimeCache.*` — оружие из dominant/right контроллера.
- `hands[1]` также: `src/openxr/OpenXRPresentation.cpp:1699`, `src/openxr/OpenXRQuickMenu.cpp:398`, `src/client/D3D8SharedPresentationBridge.cpp:849`.
- `UserSettings`: handedness нет; есть `leftHandPositionX/Y/ZCentimeters` (`UserSettings.h:152-156`, `.cpp:1313-1321`, `:1512-1516`).
- Docs: `docs/vr-improvement-plan.md` P6.2-P6.6 — input-only handedness план; visual parity вне scope. `docs/first-person-arms-research.md:166-191` — native `addSkeletonIK` есть, но installed 1P infantry не подтверждён; левую кость резолвить по имени, не индексом; BF1942 left-handed X.

## 4. План runtime left-hand

Фаза 1: `UserSettings.handedness` (right/left, default right) + encode/decode/round-trip tests; pure helper `DominantHandIndex` + tests. Default behavior unchanged.

Фаза 2: input/HUD/haptics от dominant-руки: `ControllerInputOverlay.cpp`, `OpenXRPresentation.cpp:1699`, `OpenXRQuickMenu.cpp:398`, `D3D8SharedPresentationBridge.cpp:849`, haptics routing.

Фаза 3: визуальное оружие/руки: параметризовать `BFSoldierNativeArmIk` dominant/support индексы и имена костей; `controllerWeaponPose` от dominant; free/support от второй руки; `BFSoldierVrArmFoundation` резолв под handedness. Right-hand default бит-в-бит, fail-closed.

Фаза 4: `OffHandSupportPolicy` зеркальная калибровка `leftHandFromRightHand`, socket offsets; pure math mirror-тесты с left-handed X.

Фаза 5: гарнитура: стрельба/прицел, перезарядка, two-hand support, смена оружия, меню/HUD, смерть/техника. Без headset-теста не claim визуальный результат.

Не делать: прямой вызов native solver; хардкод индексов костей; asset-only rename `.ske`/BAF; отдельный mirror presentation layer без input (рассинхрон aim/fire).

## 5. Инструменты и пути

- Python: `F:\programming\Python311\python.exe` (embeddable, `python-lzo`).
- RFA CLI: `F:\programming\bf1942-tools\bf42_rfa.py`.
- RFA lib: `F:\programming\bf1942-tools\tools\bf1942-extract-scripts\BF1942-Extraction-Readout-Scripts-main\refractor_flat_archive.py`.
- BAF read/write: `F:\programming\bf1942-tools\work\baf_python.py`.
- BAF mirror (ordered, сохраняет порядок костей): `F:\programming\bf1942-tools\work\baf_mirror_ordered.py`.
- Left-hand артефакты (не установлены): `work\out\left_baf_ordered`, `work\out\left_bar1918`.
- Blender: `F:\programming\blender-3.6.5\blender-3.6.5-windows-x64\blender.exe`, аддон `bf1942_addon`.
- Gmax: `F:\programming\gmax`, gamepack `gamepacks\bf1942`; запуск `F:\programming\bf1942-tools\Start-Gmax-BF1942.cmd` (авто-Continue news modal).
- MDT: `F:\programming\Battlefield 1942 kit\Mod Development Tools`.
- Игра основная: `h:\Games\Battlefield 1942` (держим чистой).
- Тестовая игра: `G:\Strata\workspace\BF1942_vr\test2\Battlefield 1942`.
- Бэкапы test2: `test2\_asset-backup-20261117`; откат `F:\programming\bf1942-tools\Restore-Test2Assets.cmd`.
- Основные бэкапы: `F:\programming\bf1942-tools\work\backup\{animations,Objects,StandardMesh_001}.orig.rfa`.

## 6. Форматы (кратко)

BAF: header long=3, short numBones, names (short len + NUL), long numFrames, byte precision; per bone short numData + 7 streams; stream short dataLeft + segments (byte flags/tnum, byte nxtHeader, RLE 1 short или tnum shorts). Channels: 0=qx,1=qy,2=qz,3=qw,4=posx,5=posz,6=posy. Mirror X: negate ch1,ch2,ch4. Non-RLE writer допустим, chunks <=125.

SKE: header long=1, long numBones; per bone short nameLen+NUL, short parent raw (-1 root), 12 float. Bar1918.ske: root Bip01 R Hand, base/Mag/trigger/plupp.

Objects.con BAR1918: createSkeleton animations/Bar1918.ske (строки 52,85), useSkeletonPartAsMain Bar1918, bindToSkeletonPart trigger/Mag/plupp, soldierCameraPosition -0.03/-0.02/-0.07, soldierZoomPosition -0.04/0/0.

## 7. Организация работы

- Ассетные тесты ставить только в test2, основную игру держать чистой.
- Субагенты: использовать доступные OpenCode Go; ChatGPT-подписка временно недоступна по сети; локальные агенты не запущены.
- Перед правками кода читать README/AI_DEVELOPER_HANDOFF/DEVELOPMENT; pure math tests + ctest; headset claims только после теста.
