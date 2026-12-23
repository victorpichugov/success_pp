# SatelliteScenario — C++ порт Julia-модуля `EngeeAerospace`

C++20-реализация системы сценарного моделирования спутниковых группировок
`SatelliteScenario` из Julia-пакета `engeeaerospace.jl`
(ветка `BLOCKS-2528-satelliteScenario_and_methods_4`).

## Архитектура

```
satellite_scenario/
├── src/scenario/
│   ├── core/                    # Базовые типы и утилиты
│   │   ├── time.h/.cpp          #   DateTime (мс от эпохи), JulianDate, арифметика
│   │   ├── linalg.h             #   Vec3, Dcm, Matrix (плоская row-major)
│   │   ├── tables.h/.cpp        #   Table (замена DataFrame): Time + числовые колонки
│   │   ├── constants.h          #   Физические константы (μ, R_E, J2, ω_E, ...)
│   │   ├── geodesy.h/.cpp       #   GeographicToITRF, ITRFToGeographic, ITRFToNED
│   │   ├── transform.h/.cpp     #   ITRF→GCRF (CIP-модель: IAU2006 + опц. aeroCIP2006)
│   │   ├── format.h/.cpp        #   FormatJuliaNumber — печать чисел как в Julia
│   │   ├── validation.h/.cpp    #   ScenarioError, CheckPositive, CheckBetweenScalar, ...
│   │   └── color.h/.cpp         #   Rgb, ParseColor ("red", "#FF8800")
│   │
│   ├── propagators/             # пропагаторы орбит
│   │   ├── kepler.h/.cpp        #   TwoBodyKeplerian (аналитический, μ = 3.986005e14)
│   │   ├── sgp4.h/.cpp          #   SGP4 (упрощённый: J2-дрейф Ω/ω)
│   │   ├── sdp4.h/.cpp          #   SDP4 (глубокий космос, B* drag)
│   │   ├── ephemeris.h/.cpp     #   Ephemeris (Makima/PCHIP-интерполяция таблиц)
│   │   ├── gps.h/.cpp           #   GPS-альманах (19 коэффициентов, week/tow)
│   │   ├── trajectory.h/.cpp    #   Trajectory (piecewise-linear + slerp) для платформ
│   │   └── makima.h/.cpp        #   Makima-сплайны (интерполяция)
│   │
│   ├── objects/                 # объекты сценария
│   │   ├── satellite.h/.cpp     #   Satellite (TBK/SGP4/SDP4/Ephemeris/GPS/States)
│   │   ├── ground_station.h/.cpp #  GroundStation (lat/lon/alt, mask)
│   │   ├── platform.h/.cpp      #   Platform (Trajectory-propagator, type = 7)
│   │   ├── gimbal.h/.cpp        #   Gimbal (MountingLocation/Angles)
│   │   ├── assets.h/.cpp        #   ConicalSensor, Transmitter, Receiver,
│   │   │                        #   Access, Link, Eclipse, FieldOfView
│   │   ├── options.h/.cpp       #   CoordinateAxes, CentralBodyOptions, EclipseType
│   │   └── visual_model.h/.cpp  #   Visual3DModel (заглушка)
│   │
│   ├── simulator.h/.cpp         # Simulator: реестр объектов, SimID, MemoizeSimID
│   ├── simulator_histories.cpp  # Истории состояний: Simulate/Advance/Reset
│   ├── satellite_scenario.h/.cpp # SatelliteScenario: публичный API сценария
│   ├── scenario_factories.cpp   # Фабрики: satellite/groundStation/gimbal/platform/...
│   ├── scenario_time.cpp        # Время: SetStartTime/StopTime, default window,
│   │                            #   numericalPropagator, CheckScenarioEditable
│   └── scenario_internal.h      # Внутренние хелперы (AssetRef, AttachAsset, ...)
│
├── tests/                       # 10 gtest-файлов (96 тестов)
│   ├── core_test.cpp            #   Время, числа, валидация, геодезия, таблицы
│   ├── propagators_test.cpp     #   TwoBodyKeplerian, SGP4, SDP4, GPS, Ephemeris, TLE
│   ├── objects_test.cpp         #   Свойства satellite/gs/gimbal/platform, states
│   ├── scenario_construction_test.cpp
│   ├── scenario_properties_test.cpp
│   ├── scenario_advance_test.cpp
│   ├── scenario_satellite_test.cpp
│   ├── scenario_ground_station_test.cpp
│   ├── scenario_gimbal_platform_test.cpp
│   ├── scenario_states_test.cpp
│   ├── test_support.h           #   DataPath, NearRelative, RgbOf, EXPECT_THROW_MESSAGE
│   └── data/                    #   Фикстуры: TLE, OMM, SEM, JLD2
│
└── CMakeLists.txt
```

### Типы объектов (NodeType)

| Код | Тип |
|-----|-----|
| 1 | Satellite |
| 2 | GroundStation |
| 3 | ConicalSensor |
| 4 | Gimbal |
| 5 | Transmitter |
| 6 | Receiver |
| 7 | Platform |

### Типы пропагаторов (PropagatorType)

| Код | Тип |
|-----|-----|
| 0 | None |
| 1 | TwoBodyKeplerian (TBK) |
| 2 | SGP4 |
| 3 | SDP4 |
| 4 | Ephemeris |
| 5 | GPS (альманах) |
| 6 | Trajectory (платформа) |
| 7 | InitialState (RK4 + J2) |

## Зависимости

- **Компилятор**: GCC 12+ / Clang 15+ (C++20)
- **CMake**: 3.22+
- **GTest**: 1.14+ (системный или FetchContent)

## Сборка и запуск

### Полная сборка (CMake)

```bash
cd satellite_scenario

# Конфигурация (Debug с -Werror)
cmake -S . -B build -DCMAKE_BUILD_TYPE=Debug

# Сборка
cmake --build build -j$(nproc)

# Запуск всех тестов
cd build && ctest --output-on-failure
```

### Быстрая сборка одного теста (без CMake)

```bash
cd satellite_scenario

# Компиляция библиотеки + теста (объекты кэшируются по mtime)
g++ -std=c++20 -g -O1 -Wall -Wextra -Wpedantic -Isrc \
    tests/scenario_gimbal_platform_test.cpp \
    src/scenario/core/*.cpp src/scenario/propagators/*.cpp \
    src/scenario/objects/*.cpp src/scenario/*.cpp \
    -lgtest -lgtest_main -pthread -o /tmp/test_bin

# Запуск (обязательно из корня satellite_scenario/ — DataPath ищет tests/data)
cd /home/victor/Desktop/success_pp/satellite_scenario
/tmp/test_bin
```

### Данные для тестов

Тесты ищут файлы данных в порядке:
1. Переменная окружения `SCENARIO_TEST_DATA`
2. Каталог `tests/data/` рядом с исходником теста
3. `./tests/data/`

```bash
# Явное указание каталога данных (ctest запускается из build/)
export SCENARIO_TEST_DATA=/path/to/tests/data
cd build && ctest --output-on-failure
```

## Примеры использования

### 1. Минимальный сценарий: спутник + станция + симуляция

```cpp
#include "scenario/satellite_scenario.h"

using namespace scenario;

int main() {
    // Сценарий: 2024-01-01 .. 2024-01-01T01:00, шаг 60 с, авто-режим
    SatelliteScenario sc(
        DateTime(2024, 1, 1), DateTime(2024, 1, 1, 1), Seconds(60));

    // Спутник: a = 7000 км, круговая экваториальная орбита
    auto sat = sc.satellite(7000e3);

    // Станция: широта 55.75°, долгота 37.62°
    auto gs = sc.groundStation(55.75, 37.62);

    // Пакетная симуляция (auto mode)
    sc.Simulate();

    // Состояния в инерциальной системе (GCRF)
    auto states = sc.States(sat->id(), "inertial");
    // states.position — Matrix 3 x N (метры)
    // states.velocity — Matrix 3 x N (м/с)
    // states.time     — vector<DateTime>

    // Состояния в географической системе (широта/долгота в градусах, alt в м)
    auto geo = sc.States(sat->id(), "geographic");

    // Состояния в ECEF (ITRF)
    auto ecef = sc.States(sat->id(), "ecef");

    return 0;
}
```

### 2. Спутник из TLE-файла

```cpp
#include "scenario/propagators/sgp4.h"
#include "scenario/satellite_scenario.h"

using namespace scenario;

int main() {
    SatelliteScenario sc(DateTime(2020, 6, 2, 18, 43, 16),
                         DateTime(2020, 6, 3), Seconds(60));

    // Чтение TLE-файла (3 спутника)
    auto sats = sc.satellitesFromFile("tests/data/threeSatelliteConstellation.tle");
    // sats.size() == 3, каждый — SGP4/SDP4 пропагатор

    sc.Simulate();
    return 0;
}
```

### 3. Гимбал, сенсор, передатчик, приёмник

```cpp
#include "scenario/satellite_scenario.h"
#include "scenario/objects/assets.h"

using namespace scenario;

int main() {
    SatelliteScenario sc(DateTime(2024, 1, 1), DateTime(2024, 1, 2), Seconds(60));

    auto sat = sc.satellite(7000e3);
    auto gs  = sc.groundStation(55.75, 37.62);

    // Гимбал на спутнике
    GimbalOptions gim_options;
    gim_options.mounting_location = Vec3{1.0, 2.0, 3.0};
    gim_options.mounting_angles   = Vec3{10.0, 20.0, 30.0};
    auto gim = sc.gimbal(sat->id(), gim_options);

    // Конический сенсор на гимбале
    ConicalSensorOptions sensor_options;
    sensor_options.max_view_angle = 45.0;  // градусы, допуск (0, 180)
    auto sensor = sc.conicalSensor(gim->id(), sensor_options);

    // Передатчик на спутнике
    TransmitterScenarioOptions tx_options;
    tx_options.frequency = 14e9;  // 14 ГГц
    tx_options.power     = 17.0;  // дБм
    auto tx = sc.transmitter(sat->id(), tx_options);

    // Приёмник на станции
    auto rx = sc.receiver(gs->id());

    // Анализ доступа
    auto ac = sc.access({AssetRefOf(*sat), AssetRefOf(*gs)});

    sc.Simulate();
    return 0;
}
```

### 4. Платформа (траектория полёта)

```cpp
#include "scenario/satellite_scenario.h"
#include "scenario/propagators/trajectory.h"
#include "scenario/core/tables.h"

using namespace scenario;

int main() {
    SatelliteScenario sc(DateTime(2024, 1, 1), DateTime(2024, 1, 1, 1), Seconds(60));

    // Траектория платформы: geographic, 7 точек
    std::vector<DateTime> times = {
        DateTime(2024, 1, 1),
        DateTime(2024, 1, 1) + Seconds(600),
        // ... ещё 5 точек
    };
    std::vector<double> lat = { /* градусы → радианы */ };
    std::vector<double> lon = { /* ... */ };
    std::vector<double> alt = { /* метры */ };

    Trajectory::Options traj_options;
    traj_options.coord_frame = "geographic";
    traj_options.position_table = Table(times, {"X", "Y", "Z"}, {lat, lon, alt});

    auto pltf = sc.platform(Trajectory(traj_options));
    sc.Simulate();

    // Состояния платформы
    auto states = sc.States(pltf->id(), "geographic");
    return 0;
}
```

### 5. Ручной режим (advance/restart)

```cpp
#include "scenario/satellite_scenario.h"

using namespace scenario;

int main() {
    SatelliteScenario sc(DateTime(2024, 1, 1), DateTime(2024, 1, 2), Seconds(60));
    sc.SetAutoSimulate(false);  // ручной режим

    auto sat = sc.satellite(7000e3);

    // Пошаговое продвижение
    bool running = sc.Advance();  // первый вызов → StartTime, status = InProgress
    while (running) {
        // ... обработка каждого шага
        running = sc.Advance();
    }
    // status = Completed, SimulationTime = StopTime

    // Перезапуск
    sc.Restart();  // status = NotStarted, time_index = 0
    return 0;
}
```

### 6. Орбитальные элементы (TwoBodyKeplerian напрямую)

```cpp
#include "scenario/propagators/kepler.h"

using namespace scenario;

int main() {
    TwoBodyKeplerian::Options options;
    options.semi_major_axis       = 7000e3;        // метры
    options.eccentricity          = 0.001;
    options.inclination           = Deg2Rad(53.0); // радианы
    options.right_ascension_of_ascending_node = Deg2Rad(0.0);
    options.argument_of_periapsis = Deg2Rad(0.0);
    options.true_anomaly_at_initial_time = Deg2Rad(0.0);
    options.initial_time          = DateTime(2024, 1, 1);

    TwoBodyKeplerian prop(options);

    //Propagation в момент времени
    prop.Propagate(DateTime(2024, 1, 1) + Seconds(3600));
    // prop.position() — Vec3 (метры, GCRF)
    // prop.velocity() — Vec3 (м/с, GCRF)

    // Период орбиты
    // prop.period() — секунды
    return 0;
}
```

## Расчёты и модели

### Координатные системы

| Система | Обозначение | Описание |
|---------|-------------|----------|
| GCRF | "inertial" | Инерциальная (J2000), выход по умолчанию |
| ITRF/ECEF | "ecef" | Земная закреплённая |
| Географическая | "geographic" | Широта (°), долгота (°), высота (м) |

### Преобразования

- **ITRF → GCRF**: матрица поворота через CIP-модель (IAU2006-полином +
  опциональные таблицы aeroCIP2006). Без aeroCIP2006 (`CipTables::Empty()`)
  отклонение от Julia ~0.0023 рад.
- **Geographic → ITRF**: WGS-84 эллипсоид (a = 6378137 м, f = 1/298.257223563).
- **ITRF → Geographic**: бисекция широты (maxiter = 100, tol = 1e-15).

### Пропагаторы

| Тип | Модель | Точность |
|-----|--------|----------|
| TBK | Двухтяловая задача Кеплера (аналитически) | Точная для круговых/эллиптических орбит без возмущений |
| SGP4 | Uploughanteed модель с J2-дрейфом Ω/ω | Упрощённая (без J3, без резонансов) |
| SDP4 | Глубокий космос + B* drag | Для P/2π > 225 мин |
| GPS | Альманах (19 коэффициентов) | Позиционирование по спутниковому альманаху |
| Ephemeris | Makima-интерполяция таблиц | Точность зависит от шага таблицы |
| Trajectory | Piecewise-linear + slerp | Для платформ |

### Физические константы

| Константа | Значение | Источник |
|-----------|----------|----------|
| μ (kMuEarth) | 3.986005 × 10¹⁴ м³/с² | propagators.jl |
| R_E (kEquatorialRadius) | 6378137 м | sim_constants.jl |
| ω_E (kOmegaEDot) | 7.2921151467 × 10⁻⁵ рад/с | sim_constants.jl |
| f (kWgs84Flattening) | 1/298.257223563 | spaceweather.jl |

### Единицы измерения

| Величина | Единица |
|----------|---------|
| Позиция | метры |
| Скорость | м/с |
| Время | миллисекунды (DateTime), секунды (пропагаторы) |
| Углы (в API) | радианы (пропагаторы), градусы (географические) |
| Углы (опции) | градусы (MaxViewAngle, inclination в factories) |

## Отклонения от Julia-реализации

Документированные отклонения (полный список — в шапках каждого файла):

1. **CIP-модель**: без aeroCIP2006.jld2 → IAU2006-полином; отклонение ~0.0023 рад.
2. **Численный пропагатор**: RK4 + J2 вместо OrdinaryDiffEq (нет ODE-библиотеки).
3. **SGP4/SDP4**: упрощённые модели (без J3, без резонансов) — как в Julia-источнике.
4. **RINEX**: не портирован (низкоуровневый rinexread вне скоупа).
5. **Object-формы фабрик**: `conicalSensor(parent; ...)` без явного сценария →
   только явный вызов метода `SatelliteScenario`.
6. **JLD2**: файлы данных (aeroCIP, aeroiers, space weather) не читаются.
7. **Анализ сценария**: `aer`/`latency`/`dopplershift`/`coordinateAxes`/`get`/`set`/
   `show`/`hide` — не портированы (требуется низкоуровневая геометрия).
8. **Валидация типов**: Julia MethodError на строковые аргументы → статическая
   проверка компилятором (перегрузка не компилируется).

## Тесты

96 тестов в 10 файлах, покрытых Julia-тестсетами:

| Julia testset | C++ файл | Тестов |
|---------------|----------|--------|
| test_satellite_scenario.jl (9 наборов) | construction/properties/advance | 18 |
| _satellite.jl (10) | scenario_satellite_test | 9 |
| _objects.jl (11) | objects_test + scenario_states_test | 19 |
| _combinations.jl (6) | scenario_ground_station_test | 6 |
| _gimbal.jl (4) | scenario_gimbal_platform_test | 10 |
| _platform.jl (6) | scenario_gimbal_platform_test | — |
| _platform_methods.jl (наборы 1–2) | scenario_gimbal_platform_test | — |
| _propagators.jl (4) | propagators_test | 18 |
| _readers.jl (TLE/OMM/SEM) | propagators_test | — |
| test_core/test_transform/* | core_test | 16 |

```bash
# Все тесты (ctest работает только из каталога сборки build/)
cd build && ctest --output-on-failure

# Или из корня проекта одной командой
cmake --build build -j$(nproc) && (cd build && ctest --output-on-failure)

# Один файл
./scenario_tests --gtest_filter="ScenarioGimbalPlatform.*"

# С списком тестов
cd build && ctest -N
```
