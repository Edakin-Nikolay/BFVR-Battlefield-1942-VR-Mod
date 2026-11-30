# Left-hand и ассет-пайплайн BF1942/BFVR — итоги исследований

Дата: 17.11.2026. Статус: ассетный round-trip доказан; asset-only left-hand признан нерабочим; визуальный left-hand требует runtime-ветки BFVR. Фаза 1 (dominant_hand setting + DominantHandMath helper + tests) реализована в feature/left-hand-runtime и зелёная: Win32+x64 build, полный ctest 40/40.

## 1. Что доказано

- RFA: распаковка/упаковка работает через Python `refractor_flat_archive` и MDT `rfaUnpack/rfaPack`.
- `.sm`: импорт/экспорт через Blender 3.6.5 + BF1942-аддон работает; игра загружает заменённый меш.
- `.baf`: Python-писатель даёт точный round-trip (52 кости / 166 кадров для `1pReloadBar1918`, max_value_error=0). Gmax-экспорт ненадёжен: обрезает поток; `bit.set` в Gmax требует 0/1, не boolean.
- Игра чувствительна к корректности BAF: обрезанный BAF вызывает crash при загрузке карты. Round-trip с исходным порядком костей и полным потоком выглядит идентично оригиналу.
- Update-архив `StandardMesh_002.rfa` визуально не подхватился; надёжно сработал патч `StandardMesh_001.rfa`. Для тестов использовать `_001`/base, не полагаться на `_002`.

## 2. Почему текущий asset-only эксперимент не работает

- BFVR не читает имя корня `.ske` и не крепит оружие к кости по имени.
- Оружие/правая рука задаются runtime из `hands[kRightControllerHand]` / `controllerRightHandWorld`.
- Левая рука уже ведётся runtime IK (`TryInjectFreeLeftHand`, `OffHandSupportPolicy`).
- Переименование `Bar1918.ske` root в `Bip01 L Hand` + зеркальные BAF не переносят оружие и ломают руки: скелет и runtime расходятся по ожидаемым костям.
- Вывод для BFVR: необходимо учитывать runtime-код. Это не доказательство невозможности ассетного left-hand в обычной игре.
- Причина деформаций пока не изолирована: простое отражение локальных каналов разных L/R-костей не учитывает их bind/rest-базисы и родителей. Сохранение порядка BAF не помогло. Для корректного ретаргетинга нужны преобразования через общий базис скелета и обратный переход в базис целевой кости; одна смена знаков не проверена как правильная.

## 3. Runtime-аудит (file:line)

- `src/client/BFSoldierNativeArmIk.cpp:78-79` — `kLeftControllerHand=0`, `kRightControllerHand=1`.
- `:62` — `kTemplateRightHandBoneOffset=0x33C`.
- `:1009-1039` — `controllerWeaponPose` из `sample.hands[kRightControllerHand]`.
- `:96` — `kLeftHandBoneName="Bip01 L Hand"`; `:880-905` — `ResolveLeftHandBone`.
- `:1343-1379` — left input; `:1633` — `TryInjectFreeLeftHand`; `:1696-1820` — free left hand; `:1874-1898` — support от правой руки.
- `src/client/BFSoldierVrArmFoundation.cpp:32` — `kRightHandName="Bip01 R Hand"`; `:249-256` — резолв по имени + индекс шаблона.
- `src/stereo/OffHandSupportPolicy.h:94`, `.cpp:270` — `leftHandFromRightHand`, visual-only left IK.
- `src/stereo/WeaponPoseMath.cpp`, `src/client/WeaponPoseRuntimeCache.*` — оружие из dominant/right контроллера.
- `hands[1]` также: `src/openxr/OpenXRPresentation.cpp`, `src/openxr/OpenXRQuickMenu.cpp`. В `src/client/D3D8SharedPresentationBridge.cpp:849` это только лог физических контроллеров, менять его нельзя.
- На момент исходного аудита handedness отсутствовал; Фаза 1 добавила `UserSettingsValues::dominantHand`, конфиг `dominant_hand`.
- Docs: `docs/vr-improvement-plan.md` P6.2-P6.6 — input-only handedness план; visual parity вне scope. `docs/first-person-arms-research.md:166-191` — native `addSkeletonIK` есть, но installed 1P infantry не подтверждён; левую кость резолвить по имени, не индексом; BF1942 left-handed X.

## 4. План runtime left-hand

Фаза 1: `UserSettings.handedness` (right/left, default right) + encode/decode/round-trip tests; pure helper `DominantHandIndex` + tests. Default behavior unchanged.

Фаза 2: кнопки, указатели меню и haptics от dominant-руки. Физические стики, motion-aim техники, поза HUD, оружие/IK и diagnostic bridge не меняются. Prone остаётся действием вспомогательной руки, reload — доминирующей. Map action остаётся объединением обеих физических Menu-кнопок. Полноценная поддержка левого гриппа зависит от Фазы 3.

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

BAF: header long=3, short numBones, names (short len + NUL), long numFrames, byte precision; per bone short numData + 7 streams; stream short dataLeft + segments (byte flags/tnum, byte nxtHeader, RLE 1 short или tnum shorts). Channels: 0=qx,1=qy,2=qz,3=qw,4=posx,5=posz,6=posy. Формула negate ch1,ch2,ch4 испытывалась, но не является доказанным ретаргетингом L/R костей. Non-RLE writer проверен для стоячей перезарядки BAR1918, chunks <=125.

SKE: header long=1, long numBones; per bone short nameLen+NUL, short parent raw (-1 root), 12 float. Bar1918.ske: root Bip01 R Hand, base/Mag/trigger/plupp.

Objects.con BAR1918: createSkeleton animations/Bar1918.ske (строки 52,85), useSkeletonPartAsMain Bar1918, bindToSkeletonPart trigger/Mag/plupp, soldierCameraPosition -0.03/-0.02/-0.07, soldierZoomPosition -0.04/0/0.

## 7. Организация работы

- Ассетные тесты ставить только в test2, основную игру держать чистой.
- Субагенты: использовать доступные OpenCode Go; ChatGPT-подписка временно недоступна по сети; локальные агенты не запущены.
- Перед правками кода читать README/AI_DEVELOPER_HANDOFF/DEVELOPMENT; pure math tests + ctest; headset claims только после теста.

## 8. Чекпоинт Фазы 2

- Ветка `feature/left-hand-runtime`; Фаза 1 — коммит `9e13c32`.
- Реализована маршрутизация fire/alt-fire/reload на dominant,
  use/prone/scoreboard на support; QuickMenu/Settings и native menu pointer,
  recenter-secondary и одиночная вибрация — dominant. Вибрация двух рук/смерти
  и map either-hand не изменены.
- Стики движения/поворота и управление техникой сохранены физическими.
  `D3D8SharedPresentationBridge::LogControllerSample` остаётся физическим логом.
- Пока НЕТ переноса weapon pose, aim/fire-ray, arm IK, support-grip,
  калибровки и controller-layout PNG. Это отдельные следующие этапы.
  Поэтому левый грип может одновременно запускать ADS и старый support:
  промежуточная сборка не устанавливается в test2.
- Ключ `dominant_hand = left` пока только ручной, меню переключения нет.
  Для согласованности x86/x64 редактировать конфиг только при закрытом BFVR.
- Сборки изолированы: `build/bfvr-win32-lefthand`,
  `build/bfvr-x64-lefthand`. Основная игра и существующие binaries test2
  на этом этапе не меняются.
- Проверка pure mapping, настройки и haptic physical-path тестами;
  сборка/ctest не доказывают поведение в гарнитуре.
- Фаза 2 проверена: Win32 build, x64 presenter build, полный ctest **40/40**.
  Лог: `test/logs/test-suite-2026-11-17-23-40-15.log`. `git diff --check`
  без ошибок (предупреждения LF/CRLF — политика checkout).
- `free_bulk` выполнил дополнительный read-only аудит menu/haptic routing;
  найденный hardcode native back-to-game hover исправлен.

## 9. Фаза 3: attachment preflight, 18.11.2026

Фаза 3 **не завершена**. Runtime-routing оружия/IK/aim/support пока не изменён.
Добавлен и отдельно тестируется полный rigid inverse attachment:
`MakeD3D8AttachedNativeHandMatrix(functionalWorld, handFromFunctional)`.
Это математический примитив, а не источник левого хвата или bind/rest данных.
Существующая rotation-only функция и её runtime-вызовы оставлены без изменений.

Подтверждённая цепочка (символы надёжнее меняющихся номеров строк):

- `BFSoldierNativeArmIk::ArmLocalActiveItemAttachmentObservation` читает индекс
  native R Hand из шаблона `+0x33C`; `SetRelativeBoneTransformHook` наблюдает
  именно переданную движком матрицу. Перевод IK на L Hand не меняет attachment.
- `ObserveActiveItemAttachment` получает `handFromFire` из native **R** Hand
  и item world transform; `leftHandFromRightHand` относится к исходной
  праворукой анимации. Ни одна связь не доказывает левый основной хват.
- `TryInject` строит gun/pointer от физического правого контроллера,
  `TryInjectFreeLeftHand` ведёт native L Hand от физического левого.
  `BFSoldierVrArmFoundation` и `BFSoldierNativeArmPole` оперируют анатомическими
  R/L цепями и плечами, не dominant/support ролями.
- `PublishNativeArmWeaponVisualPose` → `WeaponPoseRuntimeCache` →
  `InfantryAuthoritativeAimRuntime` и `WeaponAimOverlay::WeaponFireHook`:
  визуальная поза служит источником authoritative aim/fire. В cache есть
  soldier/item/generation, но нет идентичности dominant-контроллера.
  `ControllerInputOverlay` отдельно проверяет tracking правого aim.
- `TrackedScopeAim::ReadFreshTrackedScopeAim` — независимый источник позы
  правого контроллера и левого support при скрытом native arm update.
  Его нельзя пропустить при дальнейшем переключении ролей.

Математический контракт: BF1942 row vectors, active rigid transforms,
одни единицы длины (в arm runtime — метры). Для каждой кости отдельно:
`handFromFunctional = nativeHandWorld * inverse(nativeFunctionalWorld)`;
`desiredHandWorld = handFromFunctional * desiredFunctionalWorld`;
обратно `desiredFunctionalWorld = inverse(handFromFunctional) * desiredHandWorld`.
Полная связь сохраняет wrist/child translation. Старый
`MakeD3D8ControllerDirectedNativeHandMatrix` намеренно берёт позицию контроллера
и использует только rotation связи; это **не** полный attachment inverse.

Граница следующего runtime-патча:

1. Получить/проверить реальные базисы обеих рук и левый основной хват относительно
   functional weapon frame. Текущую animated support pose не считать rest/bind.
   Не угадывать новые поля bone record и индексы костей.
2. Разделить неизменный native R attachment anchor, анатомические R/L IK targets
   и dominant/support controller roles. Доказать, как weapon получает левый
   functional transform независимо от свободной/поддерживающей правой кисти.
   Виртуальный R attachment anchor сам по себе не решает конфликт с её IK.
3. Вывести правый support socket в его собственном базисе. Простые inverse
   `leftFromRight`, X-negation или mirror local quaternion этого не делают.
   Существующие праворукие corrections/calibration не применять к нему молча.
4. Одновременно перевести gun/pointer, tracking gates, scope и поддержку;
   при несовместимых identity/generation/roles, native IK ownership или
   отсутствующей калибровке не публиковать смешанную позу.
   Первый кадр/warm-up не должен обходить эту проверку прямым aim.
5. Сохранить правую ветку, проверить deterministic math/lifecycle, обе
   архитектуры и полный suite; затем отдельная headset-проверка.

Нет доказанной runtime left-grip калибровки, полного переноса attachment и
headset validation. Поэтому сборка остаётся development-only, без staging
в test2 и без объявления playable left-handed mode.

Проверка preflight: Win32 client/launcher/translator/tests и x64 presenter
собраны в изолированных `lefthand` build dirs; полный Win32 ctest **40/40**.
Новые случаи включены в существующий `BFVRWeaponFireAimMathTests`:
non-commuting transforms, отдельные синтетические R/L frames, полный
inverse round-trip, известные point/basis vectors, прежняя rotation-only
позиция и отказ для NaN/Inf/scale/shear/reflection/singular/non-affine inputs.
Синтетические frames не являются измеренными BF1942 bind/rest matrices.
Headset validation отсутствует; runtime right-hand регрессии этим не исключены.
Независимое ревью math/test diff: существенных замечаний нет. clang-tidy
двух изменённых `.cpp`: 0 errors, 40 warnings в существующем коде;
в новом helper и новых тестах предупреждений нет. cppcheck не установлен.

## 10. Фаза 3: экспериментальный coordinated runtime, 19.11.2026

Разделы 8–9 — исторические чекпоинты. В коде теперь связаны dominant weapon
pose, анатомические IK targets, authoritative aim/fire и support. Это **не**
подтверждение визуального паритета, удобного хвата или live mod coverage.

- Сигнатура `AnimatedBundle::setRelativeBoneTransform` покрывает синхронное
  копирование 16 dwords в weapon bone local matrix. Exact local active item
  получает отдельную virtual R attachment-матрицу без изменения кости R Hand;
  указатель на стек в игре не сохраняется.
- `BFSoldierReferenceFrames` проверяет сигнатуры template skeleton cloning
  (`template +0x334` → soldier skeleton), names/parent topology, count/range,
  cycles и proper rigid matrices. Global reference собирается как
  `local(+0x8) * parentGlobal`; animated locals — не fallback.
  `+0x88` — extra transform pointer, не inverse bind. Reference extra transforms,
  alias (`+0xDC`) и IK (`+0xE0`) отвергаются.
  До left IK отдельно проверяются canonical Hand/Forearm/UpperArm names,
  их последовательность и реальные parent pointers обеих цепей.
- В left mode L Hand — dominant IK, R Hand — free/support IK. Foundation/pole
  получают анатомические R/L shoulders/handles, а не controller roles.
  Physical XYZ настройки сохранены.
- BF1942 row-vector common/soldier space, X right/Y up/Z forward, одна
  единица длины, `S=diag(-1,1,1,1)`, reference bases `BR/BL`, source relation `QR`:
  Оси `QL` из `BL*S*inverse(BR)*QR*S`. Позиция сокета отражается отдельно
  из `QR` в координатах оружия: смещения rest-кистей не двигают хват по модели.
  Source L support переносится тем же методом с обменом references, затем
  в frame dominant L кисти. Это приближение, **не измеренный left-grip socket**.
- Полный inverse `QL` восстанавливает functional gun из калиброванной L кисти;
  оригинальный `QR` независимо задаёт virtual R attachment. Последний не
  является IK target правой руки. Native draw уже перемещён, draw delta —
  identity; native-arm fire использует direct gun matrix.
  После native/foundation solve поза дополнительно выводится из фактической
  финальной L-матрицы: недостижимый requested target не считается solved wrist.
- Two-hand steering получает gun orientation с pivot в calibrated L wrist,
  не в смещённом functional origin. После steering/smoothing/recoil полный
  weapon origin восстанавливается из той же кисти. Scope сохраняет left XYZ
  калибровку: общий tracking/stance origin сокращается в support spans,
  но user calibration не отбрасывается.
  Left-mode free IK, acquisition и unscoped steering используют одну и ту же
  позицию калиброванной R-кисти из совпадающего tracking generation.
- Scope entry использует raw tracked basis, сохранённый **с тем же generation**
  в native left pose; support cache также tagged generation/physical hand.
  Разные поколения/роли не смешиваются при калибровке. Scope остаётся прежним
  **direction-only** fire fallback: его матрица не доказывает muzzle origin,
  native scoped projectile origin сохраняется. Translation correction при
  последующем движении не объявляется полной физической позой оружия.
- Left pose публикуется после exact caller/bone/pointer, live focused
  soldier/skeleton/item/index/generation/role/activation-epoch checks и чтения
  обратно действительно скопированного root. Cache отвергает другую dominant
  hand. Warm-up без reference/alignment не публикует отдельный прямой left aim.
- Substituted frames не используются как native calibration: pairer
  сбрасывается, его операции защищены SRW lock. Left deferred sample сохраняет
  собственный soldier world, чтобы не смешивать origins разных кадров.
  Activation epoch исключает старые TLS candidates после повторного запуска.
  Даже если substituted attachment был отвергнут, sample с injected руками
  не становится authored left calibration; для неё требуется новая native пара.
- Правый rotation-only pose pipeline сохранён. Новые template traversal,
   full-frame placement и substitution — left-only. В пехоте движение и
   off-hand heading берутся со вспомогательной руки; поворот, прыжок и
   crouch — с доминирующей. Vehicle sticks/motion aim, IPC и GPU cadence
   не менялись. Праворукий session
   calibration recorder в left mode отключён, его данные не трактуются как левые.
- R3: перенос вращений 15 пар пальцев по bind-базисам сработал, но деформировал
  кисти в гарнитуре. В R4 вмешательство в кости пальцев удалено. Эргономика
  левой рукояти и правого цевья требует проверенного pose source.
- R4: леворукий двуручный steering запоминает направление на правую кисть при
  захвате в системе оружия и реагирует на изменение этого направления.
  Отпускание сразу освобождает правую кисть, а поправка ствола спадает за 120 мс
  вокруг текущей левой кисти. Смена привязки и потеря tracking сбрасывают
  переход. Радиус захвата и праворукий steering не менялись.
- R5 проверяет ориентацию ладоней отдельно от пальцев, только на BAR1918.
  Три парных корня пальцев в `UsSoldier.ske` зеркальны по локальной Z кисти
  (расхождение до 6 мм). Прежнее преобразование по общей bind-позе расходится
  с этим отражением примерно на 93°. Для подтверждённого рига оси сокетов
  отражаются в Z кисти и X оружия. Позиции сокетов, анимация пальцев и steering
  сохраняются. Проверка BAR1918 использует свойства шаблона и `plupp` в
  пяти-костном скелете оружия: у Johnson LMG совпадают свойства, но кость
  называется `Reload`. При несовпадении остаётся R4.

Добавлены `BFVRNativeHandRetargetMathTests`, `BFVRBFSoldierReferenceFramesTests`
и `BFVRWeaponPoseRuntimeCacheTests` (suite — 43 targets):
asymmetric frames, rest reconstruction, inverse/involution,
proper determinant, known bases, wrist → steering → full functional/attachment
→ scope direction/support, common-origin cancellation, identity/generation/
epoch отказ, source signatures и malformed native layouts.
Cache tests переключают dominant setting только в собственном временном config
и проверяют реальные hand/source tags; пользовательские конфиги не открываются.

Первый headset-тест (Quest 3, VirtualDesktopXR) подтвердил управление оружием
слева, но показал неверное положение кистей/оружия и отказ хвата за цевьё.
Второй тест (R2) подтвердил положение кистей и захват цевья; пальцы сохранили
праворукие позы. Пользователь заметил возможный сдвиг оружия вправо при
двуручном хвате. R3 подтвердил деформацию пальцев и скачки при смене хвата;
в логе при захвате применялся доворот примерно 4–23°. В гарнитуре R4 захват
уже не дёргал ствол: четыре первых угла steering составили 0–0,02°.
После отпускания при заметном довороте возврат к одноручному направлению
остаётся заметным; покадровых данных об углах нет. Пальцы снова принимают
нативные праворукие позы, поэтому правильный левый хват ещё не подтверждён.
Unknown exe не блокируется:
недоказанный native/reference путь fail-closed.
Handedness менять только с перезапуском процессов. В test2 не устанавливать
без отдельного backup актуального payload, config и прогресса.

До R2–R4 clang-tidy проверил 14 translation units:
**0 errors, 17 warnings**, без skips/tool errors. Предупреждения в основном
о легко перепутываемых однотипных параметрах; часть относится к существующему
коду. cppcheck не установлен. `git diff --check` пройден.
Ограниченные независимые reviews не нашли подтверждённых blockers, но не
заменяют lifecycle/thread stress и headset-проверку. Hardware acceptance отсутствует.
