# Комфорт mounted-мест (P12.1) — карта источников движения по коду

Статус: **карта по коду, P12.1**. База `913ddb6`, ветка `feature/p12-mounted-comfort`, отдельный worktree
`build/bfvr-p12-source`. Только чтение исходников и чистая математика; headset-проверки нет, build не
запускался, `CHANGELOG.md` не менялся. Ветки `feature/v1.0.4`/`next`, полигон `test2` и общая копия репозитория не тронуты.

## 1. Разделение потоков ввода и камеры

Два независимых источника сходятся в один нативный RenderView:

```
HMD: HeadDelta_D3D8 * cameraSource (строки-векторы, world units/метр); cameraSource = нативная камера
    кадра (coupled) либо decoupled-композиция; центральный RenderView → x86-клиент строит матрицы
    для каждого глаза при стереоповторе.
Правый стик → нативные mouseLook X/Y; на SurfaceVehicle это работает независимо от статуса оружия.
Ограниченная дельта грипа → нативные mouseLook X/Y добавкой только на SurfaceVehicle и только Armed;
    точная нативная привязка места остаётся неустановленной.
Левый стик (SurfaceVehicle): MapSurfaceVehicleDrive → нативные yaw/steer и throttle РАЗДЕЛЬНО
    (c_PIYaw steering, c_PIThrottle gas/reverse).
Клавиатура/мышь: нативный маршрут, не тронут.
```

- `src/client/ControllerInputOverlay.cpp:850–882` — смена mode/control object сбрасывает infantry aim,
  digital locomotion и `VehicleMotionAim` (ребейзлайн без скачка башни).
- `ControllerInputOverlay.cpp:910–970` — grip-трекинг требует флаги GripActive+GripPositionValid+
  GripPositionTracked; статус оружия `ReadOccupiedVehicleWeaponStatus` только для SurfaceVehicle;
  чувствительность масштабирует inputPerMetre и максимум за сэмпл.
- `ControllerInputOverlay.cpp:1189–1264` — точные callsites: левый стик → steering+throttle, правый
  стик → MouseLookX/Y, grip-delta → MouseLookX/Y добавкой; комментарий 1230–1233: стик-маршрут
  сознательно НЕ за weapon-proof гейтом, гейт — только для грипа.
- `src/stereo/VehicleMotionAimMath.cpp:47–121` — ноль при выключении/потере трекинга/назад-во-времени
  или дубликате времени сэмпла; скачок больше `maximumTrackedStepMetres` обнуляет аккумулятор; дедзона
  с накоплением, кламп за сэмпл.
- Поз HMD в эти native-маршруты (native look и motion-delta) не входит; на танке пользователь
  наблюдал, что голова не управляет башней. Это контекстный результат, не гарантия изоляции HMD
  во всех маршрутах и местах; причина укачивания не установлена.
- Сбросы при смене mode/control object ребейзлайнят motion-aim, но не гарантируют отсутствие
  скачка камеры/прыжка после сброса.

## 2. Resolver: Armed/Unarmed/Unknown и eligibility камеры

- `src/client/MountedWeaponAimResolver.cpp:139–229` — `ReadFirstVehicleWeapon`: QueryInterface →
  PlayerControlObject → GetWeapons. Непустой правдоподобный вектор оружия (count ≤
  kMaximumPlausibleWeaponCount, первый не null) → **Armed**; доказуемо пустой → **Unarmed**;
  нечитаемость (vtable, размер, SEH) → **Unknown**.
- `MountedWeaponAimResolver.cpp:475–543` — `ReadOccupiedMountedWeaponStationPose`: игрок жив, current
  control object ≠ default, матрица огня читается, затем копия `GetTransformation(currentControlObject)`
  в `stationWorld`. Матрица огня — условие допуска, НЕ источник камеры. `stationWorld` — полный world
  transform текущего control object; корпус/неподвижная рама отдельно не проверены; классификации
  «открытое/закрытое» здесь нет.
- Input-proof (Armed) и camera-proof не идентичны: камера дополнительно требует fire-позу и station-позу.

## 3. Coupled/decoupled камера и пер-глазная стерео

- Coupled по умолчанию: `cameraSource = source` (`src/client/D3D8RenderViewPoseHook.cpp:673`;
  композиция 753–857).
- Quick Menu (x64) публикует sequence toggle (`src/presenter/BFVRPresenter.cpp:866–892`, только с
  runtimeTimedProducer); x86 потребляет его (`D3D8RenderViewPoseHook.cpp:756–772`) только при
  действительном занятом месте; toggle вне станции игнорируется (`MountedCameraMath.cpp:279–314`:
  stationIdentity==0 → toggleIgnored), смена identity места сбрасывает decouple.
- Decoupled: один раз фиксируется `C_in_seat = C_native * inverse(S_world)`
  (`src/stereo/MountedCameraMath.cpp:140–158`), далее переиспользуется `C_in_seat * S_world` (:160–172).
  Отбрасывается только та относительная подача камеры/орудия, которой нет в S_world; захваченный
  офсет/ориентация и всё текущее движение S (включая roll/pitch, без выравнивания) сохраняются.
- Отказ-fail-closed: невалидный якорь или композиция → возврат к native coupled
  (`D3D8RenderViewPoseHook.cpp:827–855`); невалидная композиция головы → нативный вид без изменений
  (`:869–874`); кламп-отказ → нативный вид (`:892–899`).
- Композиция HMD: `D3D8RenderViewPoseHook.cpp:859–910`, `src/stereo/StereoMath.cpp:569–597` —
  относительная голова (reference vs current, world units/метр) умножается на cameraSource.
- Кламп объёмом действует только при активном decoupled-якоре того же control object; active runtime
  всегда передаёт `MountedStationClass::Unknown` (`D3D8RenderViewPoseHook.cpp:877–911`), то есть
  generic-объём; Air/Land есть в чистой математике (`MountedCameraMath.cpp:195–208`) и здесь не
  используются. Кламп меняет позицию в осях станции, не поворот (RotationOnly, тест :351).
- Culling-подготовка (`:974–1037`): DispatchFrustum может применить lastCameraSource + текущую голову
  до позднего setter камеры; клампа в этой рекомпозиции нет. Vertical frustum pad 1.50 → 2.00
  (`MountedCameraMath.cpp:268–277`) — только для видимости/куллинга, НЕ изменение FOV и не изменение позы.
- Стерео-пара: `src/client/D3D8StereoPairProbe.cpp:827–848` и
  `src/client/D3D8SharedPresentationBridge.cpp:1854–1901` — x86-клиент строит матрицы для каждого
  глаза при стереоповторе из центрального RenderView; это защита от двойного применения, а не
  runtime-доказательство.
- Нативные оси оружия и отдельный взгляд головы сохраняются во всех ветках.

## 4. Открытые/закрытые станции: наблюдаемое и неизвестное

| Параметр | Открытое (стационарный/пулемёт) | Закрытый танк |
|---|---|---|
| Resolver/policy | тот же код, действует только при eligibility | тот же код, действует только при eligibility |
| Наблюдаемое пользователем | укачивание на открытых местах | головы-к-башне нет |
| Классификация open/closed в коде | нет | нет |
| P10-маска кабины | не runtime, решение не даёт | дизайн, не интегрирована |

Неизвестно (не утверждать): какой mode выбран при симптомах; точная identity, иерархия и pivot текущего
control object; несёт ли сам S_world движение оружия. Существующие чистые тесты покрывают только
изолированную математику: `MountedCameraMathTests.cpp:103/137/168/351/508` (движение станции
сохраняется, наследование pivot орудия нет, локальная политика toggle, кламп сохраняет поворот, выбор
объёмов) и `VehicleMotionAimMathTests.cpp:105/147/191` (ребейзлайн при потере, скачок как нулевая
референция, только armed surface места) — полного proof композиции нет.

## 5. Передача в P12.2

Ограничить baseline; развести три сигнала — место/шасси, движение native камеры относительно места при
стике/грипе, движение головы. Фокус: смешанные оси, двойные вклады, смена мест, потеря трекинга. Только
гипотезы; без opt-in прототипа не повторять старые гарнитурные тесты укачивания; отдельный изолированный
тест не трогать; имена классов станций и runtime-диагностики не выдумывать.
