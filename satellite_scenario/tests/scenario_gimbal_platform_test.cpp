// Тесты фабрик gimbal/platform + вложенных активов и анализов — перенос
// test/test_core/test_satellite_scenario/test_satellite_scenario_gimbal.jl,
// test_satellite_scenario_platform.jl и test_satellite_scenario_platform_methods.jl
// (наборы 1-2: conicalSensor/transmitter/receiver и
// access/link/eclipse/fieldOfView).
//
// Отклонения от Julia (документированы в тестах):
// * Julia «unknown option»-проверки (MaxViewAngle/Viewer/CoordinateFrame/
//   StartTime у table-фабрики, Name-массивы, MarkerSize-массивы, 2-элементные
//   цвета) в C++ выражаются отсутствием поля в *Options — непроходимо
//   компилятором; проверка опущена.
// * Julia `platform(sc, position; StartTime = ...)` бросает «unknown option»
//   (StartTime не входит в _PLATFORM_TABLE_OPTIONS); C++ start_time просто
//   игнорируется в table-фабрике — проверка опущена.
// * Julia `gimbal(sc, sat; Name = 5)` / `MountingLocation = "1 2 3"` —
//   проверки типов; C++ сигнатура фиксирована.
// * Julia `attitude(sc, pltf)` работает для платформ; C++ Attitude() — только
//   спутники; история.attitude() читается напрямую.
// * Julia object-формы фабрик (conicalSensor(parent; ...) через реестр
//   _ASSET_SCENARIOS, без явного сценария) в C++ не переносится: сценарий
//   задаётся явным вызовом метода SatelliteScenario — object-формы опущены.
// * Наборы 3-9 platform_methods.jl (aer/latency/dopplershift/coordinateAxes/
//   get/set/show/hide/delete) требуют непортированных публичных API C++ и
//   опущены целиком (решение прошлой сессии; см. шапку tests/).
// * Julia Num* counters = число объектов всех типов; C++ num_* = число
//   объектов в списках реестра (те же значения) — совпадает.
#include <cmath>
#include <limits>
#include <memory>
#include <string>
#include <vector>

#include "gtest/gtest.h"

#include "scenario/core/geodesy.h"
#include "scenario/core/linalg.h"
#include "scenario/core/tables.h"
#include "scenario/core/time.h"
#include "scenario/objects/assets.h"
#include "scenario/objects/gimbal.h"
#include "scenario/objects/options.h"
#include "scenario/objects/platform.h"
#include "scenario/objects/satellite.h"
#include "scenario/propagators/trajectory.h"
#include "scenario/satellite_scenario.h"
#include "test_support.h"

namespace scenario {
namespace {

using test_support::NearRelative;
using test_support::RgbOf;

// _PLATFORM_TIMES: 37 точек, 5 минут, 2024-01-01..2024-01-01T03:00.
std::vector<DateTime> PlatformTimes() {
  std::vector<DateTime> times;
  for (int i = 0; i < 37; ++i) {
    times.push_back(DateTime(2024, 1, 1) + Seconds(300 * i));
  }
  return times;
}

// _platform_position: lat 55.75..56.0, lon -3.2..-3.0, alt 1000..1200 (град/м).
Table PlatformPosition() {
  const std::vector<DateTime> times = PlatformTimes();
  const std::size_t n = times.size();
  std::vector<double> lat(n);
  std::vector<double> lon(n);
  std::vector<double> alt(n);
  for (std::size_t i = 0; i < n; ++i) {
    lat[i] = 55.75 + (56.0 - 55.75) * static_cast<double>(i) / static_cast<double>(n - 1);
    lon[i] = -3.2 + (-3.0 + 3.2) * static_cast<double>(i) / static_cast<double>(n - 1);
    alt[i] = 1000.0 + 200.0 * static_cast<double>(i) / static_cast<double>(n - 1);
  }
  return Table(times, {"X", "Y", "Z"}, {lat, lon, alt});
}

// _platform_velocity: (0, 0, 1.5).
Table PlatformVelocity(const std::vector<DateTime>& times) {
  const std::size_t n = times.size();
  std::vector<double> vx(n, 0.0);
  std::vector<double> vy(n, 0.0);
  std::vector<double> vz(n, 1.5);
  return Table(times, {"Vx", "Vy", "Vz"}, {vx, vy, vz});
}

// _platform_attitude: (1, 0, 0, 0) — единичный кватернион.
Table PlatformAttitude(const std::vector<DateTime>& times) {
  const std::size_t n = times.size();
  std::vector<double> qw(n, 1.0);
  std::vector<double> qx(n, 0.0);
  std::vector<double> qy(n, 0.0);
  std::vector<double> qz(n, 0.0);
  return Table(times, {"qw", "qx", "qy", "qz"}, {qw, qx, qy, qz});
}

// _platform_trajectory: 2 точки (45°/47°, 30°/31°, 500/1500 м) в радианах.
Trajectory PlatformTrajectory() {
  std::vector<DateTime> times = {DateTime(2024, 1, 1), DateTime(2024, 1, 1, 1)};
  std::vector<double> xs = {Deg2Rad(45.0), Deg2Rad(47.0)};
  std::vector<double> ys = {Deg2Rad(30.0), Deg2Rad(31.0)};
  std::vector<double> zs = {500.0, 1500.0};
  Trajectory::Options options;
  options.position_table = Table(times, {"X", "Y", "Z"}, {xs, ys, zs});
  return Trajectory(options);
}

// _METHODS_TRAJECTORY (platform_methods.jl:22-26): geographic, 7 точек,
// lat -10..10, lon 0..30, alt 1000..2000 (радианы/метры).
Trajectory MethodsTrajectory() {
  const DateTime t0 = DateTime(2024, 1, 1);
  std::vector<DateTime> times;
  for (int i = 0; i < 7; ++i) {
    times.push_back(t0 + Seconds(600 * i));
  }
  std::vector<double> xs(7);
  std::vector<double> ys(7);
  std::vector<double> zs(7);
  for (int i = 0; i < 7; ++i) {
    xs[i] = Deg2Rad(-10.0 + 20.0 * static_cast<double>(i) / 6.0);
    ys[i] = Deg2Rad(0.0 + 30.0 * static_cast<double>(i) / 6.0);
    zs[i] = 1000.0 + 1000.0 * static_cast<double>(i) / 6.0;
  }
  Trajectory::Options options;
  options.coord_frame = "geographic";
  options.position_table = Table(times, {"X", "Y", "Z"}, {xs, ys, zs});
  return Trajectory(options);
}

// _methods_scenario (platform_methods.jl:28-38): TBK-спутник (a = 7000e3,
// e = 0, i = 0), станция в подспутниковой точке (geographic states),
// платформа на MethodsTrajectory. Возвращает (sc, sat, gs, pltf).
struct MethodsScenario {
  std::shared_ptr<SatelliteScenario> sc;
  std::shared_ptr<Satellite> sat;
  std::shared_ptr<GroundStation> gs;
  std::shared_ptr<Platform> pltf;
};

MethodsScenario MakeMethodsScenario() {
  const std::shared_ptr<SatelliteScenario> sc =
      std::make_shared<SatelliteScenario>(DateTime(2024, 1, 1), DateTime(2024, 1, 1, 1),
                                          Seconds(60));
  const std::shared_ptr<Satellite> sat = sc->satellite(7000e3);
  const std::shared_ptr<GroundStation> gs = sc->groundStation(55.75, 37.62);
  const std::shared_ptr<Platform> pltf = sc->platform(MethodsTrajectory());
  return MethodsScenario{sc, sat, gs, pltf};
}

// _methods_ids: список ID объектов.
template <typename T>
std::vector<std::int64_t> MethodsIds(const std::vector<std::shared_ptr<T>>& list) {
  std::vector<std::int64_t> ids;
  ids.reserve(list.size());
  for (const std::shared_ptr<T>& object : list) {
    ids.push_back(object->id());
  }
  return ids;
}

// ---------------------------------------------------------------------------
// gimbal factory (gimbal.jl:9-51).
// ---------------------------------------------------------------------------
TEST(ScenarioGimbalPlatform, GimbalFactory) {
  SatelliteScenario sc(DateTime(2024, 1, 1), DateTime(2024, 1, 2), Seconds(60));
  const std::shared_ptr<Satellite> sat = sc.satellite(7000e3);
  const std::shared_ptr<GroundStation> gs = sc.groundStation(55.75, 37.62);

  GimbalOptions options;
  options.name = "G1";
  options.mounting_location = Vec3{1.0, 2.0, 3.0};
  options.mounting_angles = Vec3{10.0, 20.0, 30.0};
  const std::shared_ptr<Gimbal> gim = sc.gimbal(sat->id(), options);
  ASSERT_NE(gim, nullptr);
  EXPECT_EQ(gim->name(), "G1");
  EXPECT_DOUBLE_EQ(gim->mounting_location().x, 1.0);
  EXPECT_DOUBLE_EQ(gim->mounting_location().y, 2.0);
  EXPECT_DOUBLE_EQ(gim->mounting_location().z, 3.0);
  EXPECT_DOUBLE_EQ(gim->mounting_angles().x, 10.0);
  EXPECT_DOUBLE_EQ(gim->mounting_angles().y, 20.0);
  EXPECT_DOUBLE_EQ(gim->mounting_angles().z, 30.0);
  EXPECT_EQ(gim->parent_simulator_id(), sat->id());
  EXPECT_EQ(gim->parent_type(), kSatellite);
  EXPECT_EQ(gim->grand_parent_simulator_id(), sat->id());
  EXPECT_EQ(gim->grand_parent_type(), kSatellite);
  EXPECT_EQ(sc.simulator()->num_gimbals, 1);
  EXPECT_EQ(sc.simulator()->gimbals[0].get(), gim.get());

  // Второй гимбал на станции: имя "Gimbal $(ID)" (gimbal.jl:55); ID = 4.
  const std::shared_ptr<Gimbal> gim2 = sc.gimbal(gs->id());
  EXPECT_EQ(gim2->name(), "Gimbal " + std::to_string(gim2->id()));
  EXPECT_EQ(gim2->parent_type(), kGroundStation);
  EXPECT_EQ(sc.simulator()->gimbals[1].get(), gim2.get());

  // Дочерний гимбал на гимбале: ParentType = 4, GrandParent = спутник.
  GimbalOptions child_options;
  child_options.mounting_angles = Vec3{1.0, 0.0, 0.0};
  const std::shared_ptr<Gimbal> child = sc.gimbal(gim->id(), child_options);
  EXPECT_EQ(child->parent_simulator_id(), gim->id());
  EXPECT_EQ(child->parent_type(), kGimbal);
  EXPECT_EQ(child->grand_parent_simulator_id(), sat->id());

  // По ID родителя.
  const std::shared_ptr<Gimbal> by_id = sc.gimbal(sat->id());
  EXPECT_EQ(by_id->parent_simulator_id(), sat->id());
  EXPECT_EQ(by_id->parent_type(), kSatellite);

  EXPECT_TRUE(sc.NeedToSimulate());
}

// ---------------------------------------------------------------------------
// gimbal validation (gimbal.jl:53-72).
// ---------------------------------------------------------------------------
TEST(ScenarioGimbalPlatform, GimbalValidation) {
  SatelliteScenario sc(DateTime(2024, 1, 1), DateTime(2024, 1, 2), Seconds(60));
  const std::shared_ptr<Satellite> sat = sc.satellite(7000e3);

  // Бесконечный угол mounting: CheckVector3 (finite).
  GimbalOptions inf_angles;
  inf_angles.mounting_angles = Vec3{1.0, 2.0, std::numeric_limits<double>::infinity()};
  EXPECT_THROW(sc.gimbal(sat->id(), inf_angles), ScenarioError);

  // Несуществующий родитель: «gimbal parent with ID 10000 is not found».
  EXPECT_THROW_MESSAGE(sc.gimbal(10000), "`gimbal` parent with ID 10000");
}

// ---------------------------------------------------------------------------
// platform trajectory (platform.jl:42-107).
// ---------------------------------------------------------------------------
TEST(ScenarioGimbalPlatform, PlatformTrajectory) {
  SatelliteScenario sc(DateTime(2024, 1, 1), DateTime(2024, 1, 2), Seconds(600));
  const Trajectory trajectory = PlatformTrajectory();
  const std::shared_ptr<Platform> pltf = sc.platform(trajectory);
  ASSERT_NE(pltf, nullptr);
  EXPECT_EQ(sc.simulator()->platforms[0].get(), pltf.get());
  EXPECT_EQ(sc.simulator()->num_platforms, 1);
  EXPECT_EQ(pltf->type(), kPlatform);
  EXPECT_EQ(pltf->propagator_type(), kPropagatorTrajectory);
  EXPECT_EQ(pltf->grand_parent_simulator_id(), pltf->id());
  EXPECT_EQ(pltf->grand_parent_type(), kPlatform);
  EXPECT_EQ(pltf->name(), "Platform " + std::to_string(pltf->id()));
  // Значения по умолчанию (platform.h:45-51).
  EXPECT_NEAR(pltf->marker_color()[0], 0.7176, 1e-12);
  EXPECT_NEAR(pltf->marker_color()[1], 0.2745, 1e-12);
  EXPECT_NEAR(pltf->marker_color()[2], 1.0, 1e-12);
  EXPECT_DOUBLE_EQ(pltf->marker_size(), 6.0);
  EXPECT_TRUE(pltf->show_label());
  EXPECT_NEAR(pltf->label_font_color()[0], 1.0, 1e-12);
  EXPECT_DOUBLE_EQ(pltf->label_font_size(), 15.0);
  EXPECT_EQ(pltf->visual_3d_model(), "");
  EXPECT_DOUBLE_EQ(pltf->visual_3d_model_scale(), 1.0);
  EXPECT_TRUE(sc.PlatformsAddedBefore());
  EXPECT_TRUE(sc.NeedToSimulate());

  // Массив траекторий: StartTime/Name/MarkerSize/ShowLabel.
  PlatformOptions multi_options;
  multi_options.start_time = DateTime(2024, 1, 1, 1);
  multi_options.name = "aircraft";
  multi_options.marker_size = 12.0;
  multi_options.show_label = false;
  const std::vector<std::shared_ptr<Platform>> pltfs =
      sc.platforms({std::make_shared<Trajectory>(trajectory),
                    std::make_shared<Trajectory>(trajectory)},
                   multi_options);
  EXPECT_EQ(pltfs.size(), 2u);
  EXPECT_EQ(pltfs[0]->name(), "aircraft");
  EXPECT_EQ(pltfs[1]->name(), "aircraft");
  EXPECT_DOUBLE_EQ(pltfs[0]->marker_size(), 12.0);
  EXPECT_FALSE(pltfs[0]->show_label());
  EXPECT_EQ(sc.simulator()->num_platforms, 3);

  // Имя для одной платформы.
  PlatformOptions single_options;
  single_options.name = "one";
  const std::vector<std::shared_ptr<Platform>> named =
      sc.platforms({std::make_shared<Trajectory>(trajectory)}, single_options);
  EXPECT_EQ(named[0]->name(), "one");

  // Отклонение: Julia StartTime-массив по платформам — C++ одно значение.
  // setPlatformName!: C++ set_name публичный (Julia ReadOnly — отклонение).
  pltf->set_name("renamed");
  EXPECT_EQ(pltf->name(), "renamed");
}

// ---------------------------------------------------------------------------
// platform tables (platform.jl:109-186).
// ---------------------------------------------------------------------------
TEST(ScenarioGimbalPlatform, PlatformTables) {
  SatelliteScenario sc(DateTime(2024, 1, 1), DateTime(2024, 1, 2), Seconds(600));
  const Table position = PlatformPosition();
  const Table velocity = PlatformVelocity(position.time());
  const Table attitude = PlatformAttitude(position.time());

  PlatformOptions options;
  options.name = "UAV";
  options.attitude = attitude;
  const std::shared_ptr<Platform> pltf = sc.platformFromTable(position, velocity, options);
  ASSERT_NE(pltf, nullptr);
  EXPECT_EQ(pltf->name(), "UAV");
  ASSERT_NE(pltf->propagator_trajectory(), nullptr);
  EXPECT_EQ(pltf->propagator_trajectory()->coord_frame(), "geographic");
  EXPECT_TRUE(pltf->propagator_trajectory()->position_table().time() == position.time());
  // Углы траектории — в радианах (C++ хранит как есть; Julia deg2rad).
  EXPECT_TRUE(NearRelative(pltf->propagator_trajectory()->position_table().Column("X")[0],
                           Deg2Rad(55.75), 1e-12));
  EXPECT_TRUE(NearRelative(pltf->propagator_trajectory()->position_table().Column("Y")[0],
                           Deg2Rad(-3.2), 1e-12));
  EXPECT_DOUBLE_EQ(pltf->propagator_trajectory()->position_table().Column("Z")[0], 1000.0);
  ASSERT_TRUE(pltf->propagator_trajectory()->velocity_table().has_value());
  EXPECT_DOUBLE_EQ(pltf->propagator_trajectory()->velocity_table()->Column("Vz")[0], 1.5);
  ASSERT_TRUE(pltf->propagator_trajectory()->attitude_table().has_value());
  EXPECT_DOUBLE_EQ(pltf->propagator_trajectory()->attitude_table()->Column("qw")[0], 1.0);

  sc.Simulate();

  // states geographic: lat/lon в градусах, alt в метрах (objects.jl-эквивалент).
  const SatelliteScenario::AssetStates geo = sc.States(pltf->id(), "geographic");
  EXPECT_TRUE(geo.time[0] == DateTime(2024, 1, 1));
  EXPECT_NEAR(geo.position.at(0, 0), 55.75, 1e-9);
  EXPECT_NEAR(geo.position.at(1, 0), -3.2, 1e-9);
  EXPECT_NEAR(geo.position.at(2, 0), 1000.0, 1e-9);
  for (std::size_t i = 0; i < geo.velocity.cols(); ++i) {
    EXPECT_TRUE(std::isfinite(geo.velocity.at(0, i)));
    EXPECT_TRUE(std::isfinite(geo.velocity.at(1, i)));
    EXPECT_TRUE(std::isfinite(geo.velocity.at(2, i)));
  }

  // states ecef: скорость = табличная (0, 0, 1.5) (Julia velITRF[:, 1] == [0,0,1.5]).
  const SatelliteScenario::AssetStates ecef = sc.States(pltf->id(), "ecef");
  EXPECT_NEAR(ecef.velocity.at(0, 0), 0.0, 1e-9);
  EXPECT_NEAR(ecef.velocity.at(1, 0), 0.0, 1e-9);
  EXPECT_NEAR(ecef.velocity.at(2, 0), 1.5, 1e-9);
  EXPECT_EQ(ecef.position.cols(), 145u);  // 24 ч / 600 с = 145 точек

  // Attitude history: единичный кватернион -> эйлер [0, 0, 0].
  EXPECT_EQ(pltf->attitude_history().cols(), 145u);
  EXPECT_NEAR(pltf->attitude_history().at(0, 144), 0.0, 1e-9);
  EXPECT_NEAR(pltf->attitude_history().at(1, 144), 0.0, 1e-9);
  EXPECT_NEAR(pltf->attitude_history().at(2, 144), 0.0, 1e-9);

  EXPECT_EQ(sc.simulator()->num_platforms, 1);
}

// ---------------------------------------------------------------------------
// multi-platform tables (platform.jl:188-267).
// ---------------------------------------------------------------------------
TEST(ScenarioGimbalPlatform, PlatformMultiTables) {
  SatelliteScenario sc(DateTime(2024, 1, 1), DateTime(2024, 1, 2), Seconds(600));
  const std::vector<DateTime> times = PlatformTimes();
  const std::size_t n = times.size();
  std::vector<double> lat1(n), lon1(n), alt1(n), lat2(n), lon2(n), alt2(n);
  std::vector<double> vx1(n, 0.0), vy1(n, 0.0), vz1(n, 1.0);
  std::vector<double> vx2(n, 0.0), vy2(n, 0.0), vz2(n, 2.0);
  std::vector<double> qw1(n, 1.0), qx1(n, 0.0), qy1(n, 0.0), qz1(n, 0.0);
  std::vector<double> qw2(n, 1.0), qx2(n, 0.0), qy2(n, 0.0), qz2(n, 0.5);
  for (std::size_t i = 0; i < n; ++i) {
    lat1[i] = 10.0 + 1.0 * static_cast<double>(i) / static_cast<double>(n - 1);
    lon1[i] = 20.0 + 1.0 * static_cast<double>(i) / static_cast<double>(n - 1);
    alt1[i] = 100.0 + 100.0 * static_cast<double>(i) / static_cast<double>(n - 1);
    lat2[i] = -10.0 - 1.0 * static_cast<double>(i) / static_cast<double>(n - 1);
    lon2[i] = -20.0 - 1.0 * static_cast<double>(i) / static_cast<double>(n - 1);
    alt2[i] = 300.0 + 100.0 * static_cast<double>(i) / static_cast<double>(n - 1);
  }
  Table position(times, {"X1", "Y1", "Z1", "X2", "Y2", "Z2"},
                 {lat1, lon1, alt1, lat2, lon2, alt2});
  Table velocity(times, {"Vx1", "Vy1", "Vz1", "Vx2", "Vy2", "Vz2"},
                 {vx1, vy1, vz1, vx2, vy2, vz2});
  Table attitude(times, {"qw1", "qx1", "qy1", "qz1", "qw2", "qx2", "qy2", "qz2"},
                 {qw1, qx1, qy1, qz1, qw2, qx2, qy2, qz2});

  // Отклонение: Julia MarkerSize/Visual3DModelScale — массивы по платформам;
  // C++ PlatformOptions — одно значение на все.
  PlatformOptions options;
  options.marker_size = 6.0;
  const std::vector<std::shared_ptr<Platform>> pltfs =
      sc.platformsFromTable(position, velocity, attitude, options);
  EXPECT_EQ(pltfs.size(), 2u);
  // Имена из групп колонок (X1, X2) при отсутствии Name (platform.jl:82).
  EXPECT_EQ(pltfs[0]->name(), "X1");
  EXPECT_EQ(pltfs[1]->name(), "X2");
  EXPECT_DOUBLE_EQ(pltfs[0]->marker_size(), 6.0);
  EXPECT_DOUBLE_EQ(pltfs[1]->marker_size(), 6.0);
  EXPECT_TRUE(NearRelative(pltfs[1]->propagator_trajectory()->position_table().Column("Y")[0],
                           Deg2Rad(-20.0), 1e-12));
  EXPECT_DOUBLE_EQ(pltfs[1]->propagator_trajectory()->velocity_table()->Column("Vz")[0], 2.0);
  EXPECT_DOUBLE_EQ(pltfs[1]->propagator_trajectory()->attitude_table()->Column("qz")[0], 0.5);

  sc.Simulate();
  const SatelliteScenario::AssetStates pos2 = sc.States(pltfs[1]->id(), "geographic");
  EXPECT_NEAR(pos2.position.at(0, 0), -10.0, 1e-9);
  EXPECT_NEAR(pos2.position.at(2, 0), 300.0, 1e-9);

  // Общее имя для всех платформ.
  PlatformOptions convoy_options;
  convoy_options.name = "convoy";
  const std::vector<std::shared_ptr<Platform>> convoy =
      sc.platformsFromTable(position, std::nullopt, std::nullopt, convoy_options);
  EXPECT_EQ(convoy[0]->name(), "convoy");
  EXPECT_EQ(convoy[1]->name(), "convoy");

  EXPECT_EQ(sc.simulator()->num_platforms, 4);
}

// ---------------------------------------------------------------------------
// platform default times (platform.jl:269-308).
// ---------------------------------------------------------------------------
TEST(ScenarioGimbalPlatform, PlatformDefaultTimes) {
  // Julia: SatelliteScenario() -> now(); таблицаplatform переносит окно на
  // эпоху таблицы и расширяет его до последней строки (3 часа), sample 60 с.
  SatelliteScenario sc;
  sc.platformFromTable(PlatformPosition());
  EXPECT_TRUE(sc.StartTime() == DateTime(2024, 1, 1));
  EXPECT_TRUE(sc.StopTime() == DateTime(2024, 1, 1, 3));
  EXPECT_EQ(sc.SampleTime(), Seconds(60));
  EXPECT_TRUE(sc.EarliestProvidedEpoch() == DateTime(2024, 1, 1));

  // Явный StartTime для траектории: окно переносится на StartTime.
  SatelliteScenario sc_traj;
  PlatformOptions options;
  options.start_time = DateTime(2024, 1, 1, 1);
  sc_traj.platform(PlatformTrajectory(), options);
  EXPECT_TRUE(sc_traj.StartTime() == DateTime(2024, 1, 1, 1));

  // Фиксированное окно: эпоха таблицы (2024-01-01) вне окна -> ошибка.
  SatelliteScenario sc_fixed(DateTime(2024, 1, 1, 4), DateTime(2024, 1, 2), Seconds(60));
  EXPECT_THROW(sc_fixed.platformFromTable(PlatformPosition()), ScenarioError);
}

// ---------------------------------------------------------------------------
// platform validation (platform.jl:310-392).
// ---------------------------------------------------------------------------
TEST(ScenarioGimbalPlatform, PlatformValidation) {
  SatelliteScenario sc(DateTime(2024, 1, 1), DateTime(2024, 1, 2), Seconds(600));
  const Table position = PlatformPosition();
  const Table velocity = PlatformVelocity(position.time());
  const Table attitude = PlatformAttitude(position.time());

  // Пустая таблица.
  Table empty(std::vector<DateTime>{}, {"X", "Y", "Z"}, {{}, {}, {}});
  EXPECT_THROW(sc.platformFromTable(empty), ScenarioError);

  // Лишняя колонка (4 % 3 != 0).
  std::vector<double> w(37, 0.0);
  Table extra(position.time(), {"X", "Y", "Z", "W"},
              {position.Column("X"), position.Column("Y"), position.Column("Z"), w});
  EXPECT_THROW(sc.platformFromTable(extra), ScenarioError);

  // Неконечное значение.
  Table not_finite(position.time(), {"X", "Y", "Z"},
                   {std::vector<double>(position.Column("X")),
                    std::vector<double>(position.Column("Y")),
                    std::vector<double>(37, std::numeric_limits<double>::infinity())});
  EXPECT_THROW(sc.platformFromTable(not_finite), ScenarioError);

  // Неверная широта/долгота (CheckGroundStationCoordinates).
  Table bad_lat(position.time(), {"X", "Y", "Z"},
                {std::vector<double>(37, 100.0), position.Column("Y"),
                 position.Column("Z")});
  EXPECT_THROW(sc.platformFromTable(bad_lat), ScenarioError);
  Table bad_lon(position.time(), {"X", "Y", "Z"},
                {position.Column("X"), std::vector<double>(37, 200.0),
                 position.Column("Z")});
  EXPECT_THROW(sc.platformFromTable(bad_lon), ScenarioError);

  // Пустой список траекторий.
  EXPECT_THROW(sc.platforms({}), ScenarioError);

  // Velocity с другим временем.
  const std::vector<DateTime> short_times(position.time().begin(),
                                          position.time().begin() + 36);
  Table short_velocity(short_times, {"Vx", "Vy", "Vz"},
                       {std::vector<double>(36, 0.0), std::vector<double>(36, 0.0),
                        std::vector<double>(36, 1.5)});
  EXPECT_THROW(sc.platformFromTable(position, short_velocity), ScenarioError);

  // Две группы позиций + одна velocity.
  Table single_velocity(position.time(), {"Vx", "Vy", "Vz"},
                        {std::vector<double>(37, 0.0), std::vector<double>(37, 0.0),
                         std::vector<double>(37, 1.5)});
  Table two_positions(position.time(), {"X1", "Y1", "Z1", "X2", "Y2", "Z2"},
                      {position.Column("X"), position.Column("Y"), position.Column("Z"),
                       position.Column("X"), position.Column("Y"), position.Column("Z")});
  EXPECT_THROW(sc.platformsFromTable(two_positions, single_velocity, std::nullopt,
                                     PlatformOptions{}),
               ScenarioError);

  // Attitude без qw-колонки (3 % 4 != 0).
  Table bad_attitude(position.time(), {"qx", "qy", "qz"},
                     {std::vector<double>(37, 0.0), std::vector<double>(37, 0.0),
                      std::vector<double>(37, 0.0)});
  EXPECT_THROW(sc.platformsFromTable(position, std::nullopt, bad_attitude,
                                     PlatformOptions{}),
               ScenarioError);

  // Visual3DModelScale <= 0.
  PlatformOptions bad_scale;
  bad_scale.visual_3d_model_scale = -1.0;
  EXPECT_THROW_MESSAGE(sc.platformFromTable(position, bad_scale),
                       "`Visual3DModelScale` must be positive");

  // Столкновение с землёй: altitude < 0 -> ошибка при симуляции.
  Table below_ground(position.time(), {"X", "Y", "Z"},
                     {std::vector<double>(37, 55.75), position.Column("Y"),
                      std::vector<double>(37, -100.0)});
  SatelliteScenario sc_collision(DateTime(2024, 1, 1), DateTime(2024, 1, 1, 3),
                                 Seconds(600));
  const std::shared_ptr<Platform> collision =
      sc_collision.platformFromTable(below_ground);
  EXPECT_THROW(sc_collision.Simulate(), ScenarioError);
}

// ---------------------------------------------------------------------------
// platform as gimbal parent (platform.jl:394-421).
// ---------------------------------------------------------------------------
TEST(ScenarioGimbalPlatform, PlatformAsGimbalParent) {
  SatelliteScenario sc(DateTime(2024, 1, 1), DateTime(2024, 1, 2), Seconds(600));
  const std::shared_ptr<Platform> pltf = sc.platformFromTable(PlatformPosition());
  const std::shared_ptr<Gimbal> gim = sc.gimbal(pltf->id());
  EXPECT_EQ(gim->parent_simulator_id(), pltf->id());
  EXPECT_EQ(gim->parent_type(), kPlatform);
  EXPECT_EQ(gim->grand_parent_simulator_id(), pltf->id());
  EXPECT_EQ(gim->grand_parent_type(), kPlatform);

  const std::shared_ptr<Gimbal> by_id = sc.gimbal(pltf->id());
  EXPECT_EQ(by_id->parent_type(), kPlatform);
}

// ---------------------------------------------------------------------------
// conical sensor / transmitter / receiver factories
// (platform_methods.jl:81-185).
// ---------------------------------------------------------------------------
TEST(ScenarioGimbalPlatform, MountedAssetFactories) {
  const MethodsScenario m = MakeMethodsScenario();
  SatelliteScenario& sc = *m.sc;
  Simulator& sim = *sc.simulator();

  // sensor = conicalSensor(sat; MaxViewAngle = 45)
  ConicalSensorOptions sensor_options;
  sensor_options.max_view_angle = 45.0;
  const std::shared_ptr<ConicalSensor> sensor = sc.conicalSensor(m.sat->id(), sensor_options);
  ASSERT_NE(sensor, nullptr);
  EXPECT_DOUBLE_EQ(sensor->type(), kConicalSensor);
  EXPECT_DOUBLE_EQ(sensor->max_view_angle(), 45.0);
  EXPECT_DOUBLE_EQ(sensor->mounting_location().x, 0.0);
  EXPECT_DOUBLE_EQ(sensor->mounting_location().y, 0.0);
  EXPECT_DOUBLE_EQ(sensor->mounting_location().z, 0.0);
  EXPECT_EQ(sensor->parent_simulator_id(), m.sat->id());
  EXPECT_EQ(sensor->parent_type(), kSatellite);
  EXPECT_EQ(sim.conical_sensors[0].get(), sensor.get());
  EXPECT_EQ(MethodsIds(m.sat->conical_sensors()),
            std::vector<std::int64_t>{sensor->id()});
  EXPECT_EQ(sim.num_conical_sensors, 1);

  // gim = gimbal(pltf; MountingLocation = [1 2 3], MountingAngles = [10 20 30])
  GimbalOptions gim_options;
  gim_options.mounting_location = Vec3{1.0, 2.0, 3.0};
  gim_options.mounting_angles = Vec3{10.0, 20.0, 30.0};
  const std::shared_ptr<Gimbal> gim = sc.gimbal(m.pltf->id(), gim_options);
  ASSERT_NE(gim, nullptr);
  EXPECT_EQ(gim->type(), kGimbal);
  EXPECT_EQ(gim->parent_simulator_id(), m.pltf->id());
  EXPECT_EQ(gim->parent_type(), kPlatform);
  EXPECT_DOUBLE_EQ(gim->mounting_location().x, 1.0);
  EXPECT_DOUBLE_EQ(gim->mounting_location().y, 2.0);
  EXPECT_DOUBLE_EQ(gim->mounting_location().z, 3.0);
  EXPECT_DOUBLE_EQ(gim->mounting_angles().x, 10.0);
  EXPECT_DOUBLE_EQ(gim->mounting_angles().y, 20.0);
  EXPECT_DOUBLE_EQ(gim->mounting_angles().z, 30.0);
  EXPECT_EQ(MethodsIds(m.pltf->gimbals()), std::vector<std::int64_t>{gim->id()});
  EXPECT_EQ(sim.num_gimbals, 1);

  // sensorOnGimbal = conicalSensor(gim): ParentType = 4, MaxViewAngle = 30.
  const std::shared_ptr<ConicalSensor> sensor_on_gimbal = sc.conicalSensor(gim->id());
  EXPECT_DOUBLE_EQ(sensor_on_gimbal->max_view_angle(), 30.0);
  EXPECT_EQ(sensor_on_gimbal->parent_simulator_id(), gim->id());
  EXPECT_EQ(sensor_on_gimbal->parent_type(), kGimbal);
  EXPECT_EQ(MethodsIds(gim->conical_sensors()),
            std::vector<std::int64_t>{sensor_on_gimbal->id()});
  EXPECT_EQ(sim.num_conical_sensors, 2);

  // tx = transmitter(sat; Frequency = 1.4e10)
  TransmitterScenarioOptions tx_options;
  tx_options.frequency = 1.4e10;
  const std::shared_ptr<Transmitter> tx = sc.transmitter(m.sat->id(), tx_options);
  EXPECT_DOUBLE_EQ(tx->type(), kTransmitter);
  EXPECT_DOUBLE_EQ(tx->frequency(), 1.4e10);
  EXPECT_DOUBLE_EQ(tx->bit_rate(), 10.0);
  EXPECT_DOUBLE_EQ(tx->power(), 17.0);
  EXPECT_DOUBLE_EQ(tx->system_loss(), 5.0);
  EXPECT_EQ(tx->parent_simulator_id(), m.sat->id());
  EXPECT_EQ(tx->parent_type(), kSatellite);
  EXPECT_EQ(sim.num_transmitters, 1);
  EXPECT_EQ(MethodsIds(m.sat->transmitters()), std::vector<std::int64_t>{tx->id()});

  // rx = receiver(gs)
  const std::shared_ptr<Receiver> rx = sc.receiver(m.gs->id());
  EXPECT_DOUBLE_EQ(rx->type(), kReceiver);
  EXPECT_DOUBLE_EQ(rx->gain_to_noise_temperature_ratio(), 3.0);
  EXPECT_DOUBLE_EQ(rx->required_eb_no(), 10.0);
  EXPECT_DOUBLE_EQ(rx->system_loss(), 5.0);
  EXPECT_DOUBLE_EQ(rx->pre_receiver_loss(), 3.0);
  EXPECT_EQ(rx->parent_simulator_id(), m.gs->id());
  EXPECT_EQ(rx->parent_type(), kGroundStation);
  EXPECT_EQ(MethodsIds(m.gs->receivers()), std::vector<std::int64_t>{rx->id()});

  // object-form factories + доп. активы.
  const std::shared_ptr<Transmitter> plain_tx = sc.transmitter(m.sat->id());
  EXPECT_DOUBLE_EQ(plain_tx->frequency(), 14e9);
  EXPECT_EQ(plain_tx->antenna_block().antenna_type, 1);
  const std::shared_ptr<Receiver> plain_rx = sc.receiver(gim->id());
  EXPECT_EQ(plain_rx->parent_type(), kGimbal);
  const std::shared_ptr<Transmitter> tx_on_gimbal = sc.transmitter(gim->id());
  const std::shared_ptr<ConicalSensor> plain_sensor = sc.conicalSensor(gim->id());
  const std::vector<std::int64_t> sat_tx_ids{tx->id(), plain_tx->id()};
  EXPECT_EQ(MethodsIds(m.sat->transmitters()), sat_tx_ids);
  const std::vector<std::int64_t> gim_tx_ids{tx_on_gimbal->id()};
  EXPECT_EQ(MethodsIds(gim->transmitters()), gim_tx_ids);
  const std::vector<std::int64_t> gim_rx_ids{plain_rx->id()};
  EXPECT_EQ(MethodsIds(gim->receivers()), gim_rx_ids);
  EXPECT_EQ(gim->conical_sensors().size(), 2u);
  EXPECT_EQ(sim.num_transmitters, 3);
  EXPECT_EQ(sim.num_receivers, 2);
  EXPECT_EQ(sim.num_conical_sensors, 3);
  EXPECT_TRUE(sc.NeedToSimulate());

  // Валидация.
  // Отклонение: Julia бросает «unknown option» на `Name`; C++ — фикс. опции.
  ConicalSensorOptions zero_angle;
  zero_angle.max_view_angle = 0.0;
  EXPECT_THROW(sc.conicalSensor(m.sat->id(), zero_angle), ScenarioError);
  ConicalSensorOptions max_angle;
  max_angle.max_view_angle = 180.0;
  EXPECT_THROW(sc.conicalSensor(m.sat->id(), max_angle), ScenarioError);
  ConicalSensorOptions huge_angle;
  huge_angle.max_view_angle = 200.0;
  EXPECT_THROW_MESSAGE(sc.conicalSensor(m.sat->id(), huge_angle), "must be in (0, 180)");
  // Отклонение: Julia `Name` — unknown option; C++ поля нет.
  TransmitterScenarioOptions zero_frequency;
  zero_frequency.frequency = 0.0;
  EXPECT_THROW(sc.transmitter(m.sat->id(), zero_frequency), ScenarioError);
  TransmitterScenarioOptions negative_bit_rate;
  negative_bit_rate.bit_rate = -1.0;
  EXPECT_THROW(sc.transmitter(m.sat->id(), negative_bit_rate), ScenarioError);
  // Отклонение: Julia `Name` — unknown option; C++ поля нет.
  EXPECT_THROW_MESSAGE(sc.conicalSensor(100500), "not found");
  // MountingLocation из 2 элементов: CheckVector3 -> «three-element».
  // Отклонение: Julia конструирует [1.0, 2.0] (2-элементный SVector);
  // C++ Vec3 фиксирован (3), поэтому проверка «three-element» недостижима.
  EXPECT_THROW(sc.gimbal(10000), ScenarioError);
}

// ---------------------------------------------------------------------------
// access / link / eclipse / fieldOfView factories
// (platform_methods.jl:187-271).
// ---------------------------------------------------------------------------
TEST(ScenarioGimbalPlatform, AnalysisFactories) {
  const MethodsScenario m = MakeMethodsScenario();
  SatelliteScenario& sc = *m.sc;
  Simulator& sim = *sc.simulator();

  const std::shared_ptr<Gimbal> outer_gimbal = sc.gimbal(m.sat->id());
  const std::shared_ptr<Gimbal> inner_gimbal = sc.gimbal(outer_gimbal->id());
  ConicalSensorOptions sensor_options;
  sensor_options.max_view_angle = 45.0;
  const std::shared_ptr<ConicalSensor> sensor =
      sc.conicalSensor(inner_gimbal->id(), sensor_options);
  TransmitterScenarioOptions tx_options;
  tx_options.frequency = 1.4e10;
  const std::shared_ptr<Transmitter> tx = sc.transmitter(m.sat->id(), tx_options);
  TransmitterScenarioOptions tx_gimbal_options;
  tx_gimbal_options.frequency = 1.5754e9;
  const std::shared_ptr<Transmitter> tx_on_gimbal =
      sc.transmitter(inner_gimbal->id(), tx_gimbal_options);
  const std::shared_ptr<Receiver> rx = sc.receiver(m.gs->id());
  const std::shared_ptr<Receiver> rx_on_sat = sc.receiver(m.sat->id());

  // ac = access(sc, sat, gs)
  const std::shared_ptr<Access> ac = sc.access({AssetRefOf(*m.sat), AssetRefOf(*m.gs)});
  ASSERT_NE(ac, nullptr);
  EXPECT_EQ(ac->sequence(), std::vector<std::int64_t>({m.sat->id(), m.gs->id()}));
  EXPECT_EQ(ac->node_type(), std::vector<std::int64_t>({kSatellite, kGroundStation}));
  EXPECT_EQ(sim.accesses[0].get(), ac.get());
  EXPECT_EQ(sim.num_accesses, 1);
  EXPECT_EQ(MethodsIds(m.sat->accesses()), std::vector<std::int64_t>{ac->id()});
  EXPECT_EQ(MethodsIds(m.gs->accesses()), std::vector<std::int64_t>{ac->id()});
  EXPECT_EQ(sc.Accesses()[0].get(), ac.get());
  // AccessMap: 0-базовый вектор по SimID (Julia — 1-базовый).
  EXPECT_NE(std::find(sc.access_map()[m.sat->id() - 1].begin(),
                      sc.access_map()[m.sat->id() - 1].end(), ac->id()),
            sc.access_map()[m.sat->id() - 1].end());
  EXPECT_NE(std::find(sc.access_map()[m.gs->id() - 1].begin(),
                      sc.access_map()[m.gs->id() - 1].end(), ac->id()),
            sc.access_map()[m.gs->id() - 1].end());

  // chain = access(sc, sat, sensor, gs): 중간 узел — конический сенсор (тип 3).
  const std::shared_ptr<Access> chain =
      sc.access({AssetRefOf(*m.sat), AssetRefOf(*sensor), AssetRefOf(*m.gs)});
  EXPECT_EQ(chain->sequence(),
            std::vector<std::int64_t>({m.sat->id(), sensor->id(), m.gs->id()}));
  EXPECT_EQ(chain->node_type(),
            std::vector<std::int64_t>({kSatellite, kConicalSensor, kGroundStation}));
  EXPECT_EQ(sim.num_accesses, 2);
  EXPECT_EQ(MethodsIds(m.sat->accesses()),
            std::vector<std::int64_t>({ac->id(), chain->id()}));

  // lk = link(sc, tx, rx, txOnGimbal, rxOnSat)
  const std::shared_ptr<Link> lk =
      sc.link({AssetRefOf(*tx), AssetRefOf(*rx), AssetRefOf(*tx_on_gimbal),
               AssetRefOf(*rx_on_sat)});
  EXPECT_EQ(lk->sequence(),
            std::vector<std::int64_t>({tx->id(), rx->id(), tx_on_gimbal->id(),
                                       rx_on_sat->id()}));
  EXPECT_EQ(lk->node_type(),
            std::vector<std::int64_t>({kTransmitter, kReceiver, kTransmitter, kReceiver}));
  EXPECT_EQ(sim.links[0].get(), lk.get());
  EXPECT_EQ(sim.num_links, 1);
  EXPECT_EQ(sc.Links()[0].get(), lk.get());
  // LinkMap: 0-базовый по SimID.
  EXPECT_NE(std::find(sc.link_map()[tx->id() - 1].begin(),
                      sc.link_map()[tx->id() - 1].end(), lk->id()),
            sc.link_map()[tx->id() - 1].end());
  EXPECT_NE(std::find(sc.link_map()[rx->id() - 1].begin(),
                      sc.link_map()[rx->id() - 1].end(), lk->id()),
            sc.link_map()[rx->id() - 1].end());

  // ecl = eclipse(sc, sat; EclipseModel = "cylindrical")
  EclipseScenarioOptions ecl_options;
  ecl_options.eclipse_model = "cylindrical";
  const std::shared_ptr<Eclipse> ecl = sc.eclipse(m.sat->id(), ecl_options);
  EXPECT_EQ(ecl->source_id(), m.sat->id());
  EXPECT_EQ(ecl->source_type(), kSatellite);
  EXPECT_EQ(ecl->eclipse_model(), 1);
  EXPECT_FALSE(ecl->include_lunar_eclipse());
  EXPECT_EQ(sim.eclipses[0].get(), ecl.get());
  EXPECT_EQ(MethodsIds(m.sat->eclipse()), std::vector<std::int64_t>{ecl->id()});

  // fov = fieldOfView(sc, sensor)
  const std::shared_ptr<FieldOfView> fov = sc.fieldOfView(sensor->id());
  EXPECT_EQ(fov->source_id(), sensor->id());
  EXPECT_EQ(sim.fields_of_view[0].get(), fov.get());
  EXPECT_EQ(sim.num_fields_of_view, 1);
  EXPECT_TRUE(sc.NeedToSimulate());

  // eclipse(sat).EclipseModel == 0 (двойной конус по умолчанию).
  EXPECT_EQ(sc.eclipse(m.sat->id())->eclipse_model(), 0);

  // Валидация.
  // Отклонение: Julia MethodError на unknown option — статическая проверка.
  EXPECT_THROW(sc.access({AssetRefOf(*m.sat)}), ScenarioError);
  EXPECT_THROW(sc.access({AssetRefOf(*m.sat), AssetRefOf(*tx)}), ScenarioError);
  EXPECT_THROW(sc.link({AssetRefOf(*rx), AssetRefOf(*tx)}), ScenarioError);
  EXPECT_THROW(sc.link({AssetRefOf(*tx), AssetRefOf(*m.sat)}), ScenarioError);
  EXPECT_THROW(sc.link({AssetRefOf(*tx), AssetRefOf(*m.sat), AssetRefOf(*rx)}),
               ScenarioError);
  EXPECT_THROW_MESSAGE(sc.link({AssetRefOf(*rx), AssetRefOf(*tx)}),
                       "the first `link` node must be a transmitter");
  EXPECT_THROW(sc.eclipse(sensor->id()), ScenarioError);
  EclipseScenarioOptions bogus_model;
  bogus_model.eclipse_model = "bogus";
  EXPECT_THROW_MESSAGE(sc.eclipse(m.sat->id(), bogus_model), "`EclipseModel`");
  EXPECT_THROW(sc.fieldOfView(m.sat->id()), ScenarioError);

  // Отклонение: Julia object-формы (access(sat, gs), link(tx, rxOnSat),
  // eclipse(gs), fieldOfView(sensor), access(1, 2)) в C++ не переносится —
  // сценарий задаётся явным вызовом метода SatelliteScenario.
}

}  // namespace
}  // namespace scenario