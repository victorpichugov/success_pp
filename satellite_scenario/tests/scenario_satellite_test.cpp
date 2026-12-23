// Тесты фабрик satellite(...) — перенос
// test/test_core/test_satellite_scenario/test_satellite_scenario_satellite.jl.
//
// Отклонения от Julia (документированы в каждом тесте):
// - Julia Satellite/PropagatorType возвращают NamedTuple; C++ — поля объекта
//   (mass_ref(), propagator_type(), ...).
// - RINEX-вход (satellite(scen, RINEXdata)) не переносится (низкоуровневый
//   rinexread вне скоупа) — тест пропущен.
// - Julia `sat.Name = "test"` бросает ErrorException (ReadOnly-поле); C++
//   set_name публичный — проверка не переносится.
#include <cmath>
#include <string>
#include <vector>

#include "gtest/gtest.h"

#include "scenario/core/geodesy.h"
#include "scenario/core/transform.h"
#include "scenario/core/linalg.h"
#include "scenario/core/tables.h"
#include "scenario/core/time.h"
#include "scenario/objects/assets.h"
#include "scenario/objects/options.h"
#include "scenario/objects/satellite.h"
#include "scenario/propagators/ephemeris.h"
#include "scenario/propagators/kepler.h"
#include "scenario/propagators/sgp4.h"
#include "scenario/satellite_scenario.h"
#include "test_support.h"

namespace scenario {

namespace {

using test_support::NearRelative;
using test_support::RgbOf;

// Поле Vector для матрицы состояний 3xN (Julia statesMatrix).
Matrix StatesMatrix(double a1, double a2) {
  Matrix out(3, 2);
  out.at(0, 0) = a1;
  out.at(1, 0) = 0.0;
  out.at(2, 0) = 0.0;
  out.at(0, 1) = a2;
  out.at(1, 1) = 0.0;
  out.at(2, 1) = 0.0;
  return out;
}

}  // namespace

// ---------------------------------------------------------------------------
// satellite(sc; SemiMajorAxis = 7000e3, ...) — Name=Value опции.
// ---------------------------------------------------------------------------
TEST(ScenarioSatellite, NameValueOptions) {
  SatelliteScenario sc(DateTime(2024, 1, 1), DateTime(2024, 1, 2), Seconds(60));

  // Значения по умолчанию (satellite.jl: TBK, InitialTime == StartTime).
  const std::shared_ptr<Satellite> sat = sc.satellite();
  ASSERT_NE(sat, nullptr);
  EXPECT_EQ(sat->id(), 1);
  EXPECT_EQ(sc.Satellites().size(), 1u);
  EXPECT_EQ(sat->propagator_type(), kPropagatorTBK);
  ASSERT_NE(sat->propagator_tbk(), nullptr);
  EXPECT_DOUBLE_EQ(sat->propagator_tbk()->semi_major_axis(), 7000e3);
  EXPECT_TRUE(sat->propagator_tbk()->initial_time() == DateTime(2024, 1, 1));

  // Полный набор опций (objects.jl: Mass/DragArea/Pointing).
  sc = SatelliteScenario(DateTime(2024, 1, 1), DateTime(2024, 1, 2), Seconds(60));
  SatelliteOptions options;
  options.mass = 120.0;
  options.drag_area = 12.0;
  options.pointing_mode = kPointingSatellite;
  options.pointing_target_id = 1;
  const std::shared_ptr<Satellite> sat2 =
      sc.satellite(7000e3, 1e-3, 53.0, 40.0, 20.0, 10.0, options);
  ASSERT_NE(sat2, nullptr);
  EXPECT_EQ(sc.Satellites()[0].get(), sat2.get());
  EXPECT_TRUE(NearRelative(sat2->propagator_tbk()->inclination(), Deg2Rad(53.0), 1e-12));
  EXPECT_TRUE(NearRelative(sat2->propagator_tbk()->raan(), Deg2Rad(40.0), 1e-12));
  EXPECT_TRUE(NearRelative(sat2->propagator_tbk()->argument_of_periapsis(),
                           Deg2Rad(20.0), 1e-12));
  EXPECT_TRUE(NearRelative(sat2->propagator_tbk()->true_anomaly_at_initial_time(),
                           Deg2Rad(10.0), 1e-12));
  EXPECT_DOUBLE_EQ(sat2->propagator_tbk()->eccentricity(), 1e-3);
  EXPECT_TRUE(sat2->propagator_tbk()->initial_time() == DateTime(2024, 1, 1));
  EXPECT_DOUBLE_EQ(sat2->mass(), 120.0);
  EXPECT_DOUBLE_EQ(sat2->drag_area(), 12.0);
  EXPECT_EQ(sat2->pointing_mode(), kPointingSatellite);
  EXPECT_EQ(sat2->pointing_target_id(), 1);
  EXPECT_TRUE(sc.NeedToSimulate());

  // Физические свойства по умолчанию (objects.jl:440).
  sc = SatelliteScenario(DateTime(2024, 1, 1), DateTime(2024, 1, 2), Seconds(60));
  sc.satellite(7000e3);
  const std::shared_ptr<Satellite> sat_def = sc.Satellites()[0];
  EXPECT_DOUBLE_EQ(sat_def->mass(), 4.0);
  EXPECT_DOUBLE_EQ(sat_def->drag_coefficient(), 2.179);
  EXPECT_DOUBLE_EQ(sat_def->drag_area(), 1.0);
  EXPECT_DOUBLE_EQ(sat_def->reflectivity_coefficient(), 1.8);
  EXPECT_DOUBLE_EQ(sat_def->srp_area(), 1.0);
  EXPECT_EQ(sat_def->pointing_mode(), kPointingNadir);

  // Инкремент ID (objects.jl:70).
  sc = SatelliteScenario(DateTime(2024, 1, 1), DateTime(2024, 1, 2), Seconds(60));
  const std::shared_ptr<Satellite> first = sc.satellite(7000e3);
  const std::shared_ptr<Satellite> second = sc.satellite(8000e3);
  EXPECT_EQ(first->id(), 1);
  EXPECT_EQ(second->id(), 2);
}

// ---------------------------------------------------------------------------
// Позиционная форма: satellite(sc, [a...], e, [i...], ...) — broadcast.
// ---------------------------------------------------------------------------
TEST(ScenarioSatellite, PositionalForm) {
  SatelliteScenario sc(DateTime(2024, 1, 1), DateTime(2024, 1, 2), Seconds(60));

  const std::vector<std::shared_ptr<Satellite>> ids =
      sc.satellites({7000e3, 8000e3}, {0.0, 0.0}, {53.0, 45.0}, {0.0, 0.0}, {0.0, 0.0},
                    {10.0, 20.0});
  EXPECT_EQ(ids.size(), 2u);
  EXPECT_EQ(ids[0]->id(), 1);
  EXPECT_EQ(ids[1]->id(), 2);
  EXPECT_DOUBLE_EQ(sc.Satellites()[0]->propagator_tbk()->semi_major_axis(), 7000e3);
  EXPECT_DOUBLE_EQ(sc.Satellites()[1]->propagator_tbk()->semi_major_axis(), 8000e3);
  EXPECT_TRUE(NearRelative(sc.Satellites()[1]->propagator_tbk()->inclination(),
                           Deg2Rad(45.0), 1e-12));
  EXPECT_TRUE(NearRelative(sc.Satellites()[1]->propagator_tbk()
                               ->true_anomaly_at_initial_time(),
                           Deg2Rad(20.0), 1e-12));

  // Скалярная форма с broadcast: добавляет ещё один спутник (objects.jl:100).
  EXPECT_EQ(sc.satellites({7000e3}, 0.0, 53.0, 0.0, 0.0, 0.0).size(), 1u);
  EXPECT_EQ(sc.Satellites().size(), 3u);

  // Валидация (objects.jl:103-112).
  EXPECT_THROW(sc.satellites({7000e3, 8000e3}, {0.0, 0.1, 0.2}, {53.0, 53.0}, {0.0, 0.0},
                             {0.0, 0.0}, {0.0, 0.0}),
               ScenarioError);
  EXPECT_THROW(sc.satellites({7000e3, std::numeric_limits<double>::infinity()}, {0.0, 0.0},
                             {53.0, 53.0}, {0.0, 0.0}, {0.0, 0.0}, {0.0, 0.0}),
               ScenarioError);
  EXPECT_THROW(sc.satellite(0.0), ScenarioError);
  EXPECT_THROW(sc.satellite(-7000e3), ScenarioError);
  EXPECT_THROW(sc.satellite(7000e3, 1.0), ScenarioError);
  EXPECT_THROW(sc.satellite(7000e3, -0.5), ScenarioError);
  EXPECT_THROW(sc.satellite(7000e3, 0.0, 120.0), ScenarioError);
  EXPECT_THROW(sc.satellite(std::numeric_limits<double>::quiet_NaN()), ScenarioError);
}

// ---------------------------------------------------------------------------
// satellite(sc, propagator) — объекты пропагаторов (objects.jl:115-198).
// ---------------------------------------------------------------------------
TEST(ScenarioSatellite, FromPropagatorObjects) {
  SatelliteScenario sc(DateTime(2024, 1, 1), DateTime(2024, 1, 2), Seconds(60));

  TwoBodyKeplerian::Options tbk_options;
  tbk_options.semi_major_axis = 7000e3;
  tbk_options.eccentricity = 1e-3;
  tbk_options.inclination = Deg2Rad(53.0);
  tbk_options.initial_time = DateTime(2024, 1, 1);
  const TwoBodyKeplerian tbk(tbk_options);
  EXPECT_EQ(sc.satellite(tbk)->id(), 1);
  EXPECT_EQ(sc.Satellites()[0]->propagator_type(), kPropagatorTBK);

  SGP4::Options sgp4_options;
  sgp4_options.epoch = DateTime(2024, 1, 1);
  sgp4_options.semi_major_axis = 6978.137;
  const SGP4 sgp4(sgp4_options);
  EXPECT_EQ(sc.satellite(sgp4)->id(), 2);
  EXPECT_EQ(sc.Satellites()[1]->propagator_type(), kPropagatorSGP4);

  SDP4::Options sdp4_options;
  sdp4_options.epoch = DateTime(2024, 1, 1);
  sdp4_options.semi_major_axis = 42164.0;
  const SDP4 sdp4(sdp4_options);
  EXPECT_EQ(sc.satellite(sdp4)->id(), 3);
  EXPECT_EQ(sc.Satellites()[2]->propagator_type(), kPropagatorSDP4);

  GPS::Options gps_options;
  gps_options.initial_time = DateTime(2024, 1, 1);
  const GPS gps(gps_options);
  EXPECT_EQ(sc.satellite(gps)->id(), 4);
  EXPECT_EQ(sc.Satellites()[3]->propagator_type(), kPropagatorGPS);

  // Начальные состояния (type 7).
  EXPECT_EQ(sc.satellite(std::vector<double>{7000e3, 0.0, 0.0, 0.0, 7546.0, 0.0})
                ->id(),
            5);
  EXPECT_EQ(sc.Satellites()[4]->propagator_type(), kPropagatorInitialState);
  EXPECT_DOUBLE_EQ(sc.Satellites()[4]->mass(), 4.0);

  EXPECT_EQ(sc.satellite(StatesMatrix(7000e3, 8000e3))->id(), 6);
  EXPECT_EQ(sc.Satellites()[5]->propagator_type(), kPropagatorInitialState);

  // Ephemeris из таблиц положений/скоростей (objects.jl:179-192).
  SatelliteScenario sc_eph(DateTime(2024, 1, 1), DateTime(2024, 1, 2), Seconds(60));
  const std::vector<DateTime> times = {
      DateTime(2024, 1, 1),
      DateTime(2024, 1, 1, 0, 10),
      DateTime(2024, 1, 1, 0, 20),
      DateTime(2024, 1, 1, 0, 30)};
  Table position(times, {"X", "Y", "Z"},
                 {{7000e3, 6900e3, 6800e3, 6700e3},
                  {0.0, 100e3, 200e3, 300e3},
                  {0.0, 0.0, 0.0, 0.0}});
  Table velocity(times, {"Vx", "Vy", "Vz"},
                 {{0.0, 100.0, 200.0, 300.0},
                  {7500.0, 7500.0, 7500.0, 7500.0},
                  {0.0, 0.0, 0.0, 0.0}});
  Ephemeris::Options eph_options;
  eph_options.coord_frame = "inertial";
  eph_options.initial_time = DateTime(2024, 1, 1);
  eph_options.position_table = position;
  eph_options.velocity_table = velocity;
  const Ephemeris eph(eph_options, CipTables::Empty());
  EXPECT_EQ(sc_eph.satellite(eph)->id(), 1);
  EXPECT_EQ(sc_eph.Satellites()[0]->propagator_type(), kPropagatorEphemeris);

  // Эпоха вне окна сценария -> ошибка (objects.jl:195).
  SatelliteScenario sc_bad(DateTime(2024, 1, 1), DateTime(2024, 1, 2), Seconds(60));
  SGP4::Options bad_options;
  bad_options.epoch = DateTime(2023, 12, 31);
  EXPECT_THROW(sc_bad.satellite(SGP4(bad_options)), ScenarioError);
  EXPECT_EQ(sc_bad.Satellites().size(), 0u);
}

// ---------------------------------------------------------------------------
// satellite(sc, position table; CoordinateFrame/Epoch) (objects.jl:200-271).
// ---------------------------------------------------------------------------
TEST(ScenarioSatellite, FromPositionTable) {
  const std::vector<DateTime> times = {
      DateTime(2024, 1, 1),
      DateTime(2024, 1, 1, 0, 10),
      DateTime(2024, 1, 1, 0, 20),
      DateTime(2024, 1, 1, 0, 30),
      DateTime(2024, 1, 1, 0, 40),
      DateTime(2024, 1, 1, 0, 50),
      DateTime(2024, 1, 1, 0, 60),
      DateTime(2024, 1, 1, 0, 70),
      DateTime(2024, 1, 1, 0, 80),
      DateTime(2024, 1, 1, 0, 90),
      DateTime(2024, 1, 1, 0, 100),
      DateTime(2024, 1, 1, 0, 110),
      DateTime(2024, 1, 1, 0, 120)};
  Table position(times, {"X", "Y", "Z"},
                 {{2.1444e7, 2.14445e7, 2.1445e7, 2.14455e7, 2.1446e7, 2.14465e7,
                   2.1447e7, 2.14475e7, 2.1448e7, 2.14485e7, 2.1449e7, 2.14495e7,
                   2.145e7},
                  {5.0e6, 4.999e6, 4.998e6, 4.997e6, 4.996e6, 4.995e6, 4.994e6,
                   4.993e6, 4.992e6, 4.991e6, 4.99e6, 4.989e6, 4.988e6},
                  {-1.0e6, -9.998e5, -9.996e5, -9.994e5, -9.992e5, -9.99e5, -9.988e5,
                   -9.986e5, -9.984e5, -9.982e5, -9.98e5, -9.978e5, -9.976e5}});
  Table velocity(times, {"Vx", "Vy", "Vz"},
                 {{1000.0, 1000.0, 1000.0, 1000.0, 1000.0, 1000.0, 1000.0, 1000.0,
                   1000.0, 1000.0, 1000.0, 1000.0, 1000.0},
                  {-2000.0, -2000.0, -2000.0, -2000.0, -2000.0, -2000.0, -2000.0,
                   -2000.0, -2000.0, -2000.0, -2000.0, -2000.0, -2000.0},
                  {3000.0, 3000.0, 3000.0, 3000.0, 3000.0, 3000.0, 3000.0, 3000.0,
                   3000.0, 3000.0, 3000.0, 3000.0, 3000.0}});

  SatelliteScenario sc(DateTime(2024, 1, 1), DateTime(2024, 1, 2), Seconds(60));
  const std::shared_ptr<Satellite> sat = sc.satelliteFromTable(position);
  ASSERT_NE(sat, nullptr);
  EXPECT_EQ(sat->propagator_type(), kPropagatorEphemeris);
  sc.Simulate();
  const SatelliteScenario::AssetStates st = sc.States(sat->id());
  // Полное окно сценария: 24 ч / 60 с = 1441 точка (эфемериды экстраполируются
  // за пределы таблицы, как Julia states() по TimeHistory).
  EXPECT_EQ(st.position.cols(), 1441u);
  EXPECT_NEAR(st.position.at(0, 0), 2.1444e7, 1.0);
  EXPECT_NEAR(st.position.at(1, 0), 5.0e6, 1.0);
  EXPECT_NEAR(st.position.at(2, 0), -1.0e6, 1.0);

  // Скорости из таблицы.
  sc = SatelliteScenario(DateTime(2024, 1, 1), DateTime(2024, 1, 2), Seconds(60));
  const std::shared_ptr<Satellite> sat_vel = sc.satelliteFromTable(position, velocity);
  sc.Simulate();
  const SatelliteScenario::AssetStates vel_states = sc.States(sat_vel->id());
  EXPECT_NEAR(vel_states.velocity.at(0, 0), 1000.0, 1e-6);
  EXPECT_NEAR(vel_states.velocity.at(1, 0), -2000.0, 1e-6);
  EXPECT_NEAR(vel_states.velocity.at(2, 0), 3000.0, 1e-6);

  // Географическая таблица (objects.jl:249-253): lat/lon/alt в градусах/метрах.
  Table geo(times, {"X", "Y", "Z"},
            {{55.75, 55.75, 55.75, 55.75, 55.75, 55.75, 55.75, 55.75, 55.75,
              55.75, 55.75, 55.75, 55.75},
             {37.62, 37.62, 37.62, 37.62, 37.62, 37.62, 37.62, 37.62, 37.62, 37.62,
              37.62, 37.62, 37.62},
             {400e3, 400e3, 400e3, 400e3, 400e3, 400e3, 400e3, 400e3, 400e3, 400e3,
              400e3, 400e3, 400e3}});
  sc = SatelliteScenario(DateTime(2024, 1, 1), DateTime(2024, 1, 2), Seconds(60));
  SatelliteOptions geo_options;
  geo_options.coordinate_frame = "geographic";
  const std::shared_ptr<Satellite> sat_geo = sc.satelliteFromTable(geo, geo_options);
  sc.Simulate();
  const SatelliteScenario::AssetStates geo_states = sc.States(sat_geo->id(), "geographic");
  EXPECT_NEAR(geo_states.position.at(0, 0), 55.75, 1e-6);
  EXPECT_NEAR(geo_states.position.at(1, 0), 37.62, 1e-6);
  EXPECT_NEAR(geo_states.position.at(2, 0), 400e3, 1.0);

  // ECEF-таблица (objects.jl:255-258).
  sc = SatelliteScenario(DateTime(2024, 1, 1), DateTime(2024, 1, 2), Seconds(60));
  SatelliteOptions ecef_options;
  ecef_options.coordinate_frame = "ecef";
  const std::shared_ptr<Satellite> sat_ecef = sc.satelliteFromTable(position, ecef_options);
  sc.Simulate();
  const SatelliteScenario::AssetStates ecef_states = sc.States(sat_ecef->id(), "ecef");
  EXPECT_NEAR(ecef_states.position.at(0, 0), 2.1444e7, 1.0);

  // Epoch опция (objects.jl:260-263).
  sc = SatelliteScenario(DateTime(2024, 1, 1), DateTime(2024, 1, 2), Seconds(60));
  SatelliteOptions epoch_options;
  epoch_options.epoch = DateTime(2024, 1, 1, 0, 10);
  sc.satelliteFromTable(position, epoch_options);
  ASSERT_NE(sc.Satellites()[0]->propagator_ephemeris(), nullptr);
  EXPECT_TRUE(sc.Satellites()[0]->propagator_ephemeris()->initial_time() ==
              DateTime(2024, 1, 1, 0, 10));

  // Валидация (objects.jl:265-270): неверный фрейм, слишком короткая таблица.
  SatelliteOptions mars_options;
  mars_options.coordinate_frame = "mars";
  EXPECT_THROW(sc.satelliteFromTable(position, mars_options), ScenarioError);
  // Julia: pos[1:1, :] (1 строка) -> ошибка «at least 2 rows».
  Table short_table(std::vector<DateTime>{DateTime(2024, 1, 1)}, {"X", "Y", "Z"},
                    {{1.0}, {2.0}, {3.0}});
  EXPECT_THROW(sc.satelliteFromTable(short_table), ScenarioError);
  Table bad_columns(times, {"A", "B"}, {{1.0, 2.0}, {3.0, 4.0}});
  EXPECT_THROW(sc.satelliteFromTable(bad_columns), ScenarioError);
}

// ---------------------------------------------------------------------------
// satellite(sc, timeseries) (objects.jl:273-306).
// ---------------------------------------------------------------------------
TEST(ScenarioSatellite, FromTimeseries) {
  const std::vector<DateTime> times = {
      DateTime(2024, 1, 1),
      DateTime(2024, 1, 1, 0, 10),
      DateTime(2024, 1, 1, 0, 20),
      DateTime(2024, 1, 1, 0, 30),
      DateTime(2024, 1, 1, 0, 40),
      DateTime(2024, 1, 1, 0, 50),
      DateTime(2024, 1, 1, 0, 60),
      DateTime(2024, 1, 1, 0, 70),
      DateTime(2024, 1, 1, 0, 80),
      DateTime(2024, 1, 1, 0, 90),
      DateTime(2024, 1, 1, 0, 100),
      DateTime(2024, 1, 1, 0, 110),
      DateTime(2024, 1, 1, 0, 120)};
  Table position(times, {"X", "Y", "Z"},
                 {{7.0e6, 7.001e6, 7.002e6, 7.003e6, 7.004e6, 7.005e6, 7.006e6,
                   7.007e6, 7.008e6, 7.009e6, 7.01e6, 7.011e6, 7.012e6},
                  {0.0, 2e3, 4e3, 6e3, 8e3, 10e3, 12e3, 14e3, 16e3, 18e3, 20e3,
                   22e3, 24e3},
                  {0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0}});
  Table velocity(times, {"Vx", "Vy", "Vz"},
                 {{0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0},
                  {7500.0, 7500.0, 7500.0, 7500.0, 7500.0, 7500.0, 7500.0, 7500.0,
                   7500.0, 7500.0, 7500.0, 7500.0, 7500.0},
                  {0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0}});
  TimeSeries pos_series;
  pos_series.time = times;
  pos_series.data = Matrix(position.nrow(), 3);
  const std::vector<double> pos_x = position.Column("X");
  const std::vector<double> pos_y = position.Column("Y");
  const std::vector<double> pos_z = position.Column("Z");
  for (std::size_t row = 0; row < position.nrow(); ++row) {
    pos_series.data.at(row, 0) = pos_x[row];
    pos_series.data.at(row, 1) = pos_y[row];
    pos_series.data.at(row, 2) = pos_z[row];
  }
  TimeSeries vel_series;
  vel_series.time = times;
  vel_series.data = Matrix(velocity.nrow(), 3);
  const std::vector<double> vel_vx = velocity.Column("Vx");
  const std::vector<double> vel_vy = velocity.Column("Vy");
  const std::vector<double> vel_vz = velocity.Column("Vz");
  for (std::size_t row = 0; row < velocity.nrow(); ++row) {
    vel_series.data.at(row, 0) = vel_vx[row];
    vel_series.data.at(row, 1) = vel_vy[row];
    vel_series.data.at(row, 2) = vel_vz[row];
  }

  SatelliteScenario sc(DateTime(2024, 1, 1), DateTime(2024, 1, 2), Seconds(60));
  const std::shared_ptr<Satellite> sat = sc.satelliteFromTimeSeries(pos_series);
  ASSERT_NE(sat, nullptr);
  EXPECT_EQ(sat->propagator_type(), kPropagatorEphemeris);
  sc.Simulate();
  const SatelliteScenario::AssetStates st = sc.States(sat->id());
  EXPECT_NEAR(st.position.at(0, 0), 7.0e6, 1.0);
  EXPECT_NEAR(st.position.at(1, 0), 0.0, 1e-9);

  sc = SatelliteScenario(DateTime(2024, 1, 1), DateTime(2024, 1, 2), Seconds(60));
  const std::shared_ptr<Satellite> sat_vel =
      sc.satelliteFromTimeSeries(pos_series, vel_series);
  sc.Simulate();
  const SatelliteScenario::AssetStates vel_states = sc.States(sat_vel->id());
  EXPECT_NEAR(vel_states.velocity.at(1, 0), 7500.0, 1e-6);
}

// ---------------------------------------------------------------------------
// Визуальные свойства: Name/MarkerColor/MarkerSize/... (objects.jl:346-389).
// ---------------------------------------------------------------------------
TEST(ScenarioSatellite, DisplayProperties) {
  SatelliteScenario sc(DateTime(2024, 1, 1), DateTime(2024, 1, 2), Seconds(60));

  SatelliteOptions options;
  options.name = "Satellite 1";
  options.marker_color = RgbOf(0.059, 1.0, 1.0);
  options.marker_size = 6.0;
  options.show_label = true;
  options.label_font_color = RgbOf(1.0, 1.0, 1.0);
  options.label_font_size = 15.0;
  options.visual_3d_model = "";
  options.visual_3d_model_scale = 1.0;
  const std::shared_ptr<Satellite> sat =
      sc.satellite(8000e3, 0.0, 53.0, 0.0, 0.0, 0.0, options);

  EXPECT_EQ(sat->name(), "Satellite 1");
  EXPECT_EQ(sat->id(), 1);
  EXPECT_EQ(sat->propagator_type(), kPropagatorTBK);
  EXPECT_NEAR(sat->marker_color()[0], 0.059, 1e-9);
  EXPECT_NEAR(sat->marker_color()[1], 1.0, 1e-9);
  EXPECT_NEAR(sat->marker_color()[2], 1.0, 1e-9);
  EXPECT_DOUBLE_EQ(sat->marker_size(), 6.0);
  EXPECT_TRUE(sat->show_label());
  EXPECT_NEAR(sat->label_font_color()[0], 1.0, 1e-9);
  EXPECT_DOUBLE_EQ(sat->label_font_size(), 15.0);
  EXPECT_EQ(sat->visual_3d_model(), "");
  EXPECT_DOUBLE_EQ(sat->visual_3d_model_scale(), 1.0);
}

// ---------------------------------------------------------------------------
// Цвета: строковые имена/HEX (objects.jl:391-437).
// ---------------------------------------------------------------------------
TEST(ScenarioSatellite, ColorParsing) {
  SatelliteScenario sc(DateTime(2024, 1, 1), DateTime(2024, 1, 2), Seconds(60));
  const std::shared_ptr<Satellite> sat = sc.satellite(8000e3);

  struct Case {
    const char* name;
    double r, g, b;
  };
  const Case cases[] = {
      {"r", 1.0, 0.0, 0.0},       {"red", 1.0, 0.0, 0.0},
      {"g", 0.0, 1.0, 0.0},       {"green", 0.0, 1.0, 0.0},
      {"b", 0.0, 0.0, 1.0},       {"blue", 0.0, 0.0, 1.0},
      {"c", 0.0, 1.0, 1.0},       {"cyan", 0.0, 1.0, 1.0},
      {"m", 1.0, 0.0, 1.0},       {"magenta", 1.0, 0.0, 1.0},
      {"y", 1.0, 1.0, 0.0},       {"yellow", 1.0, 1.0, 0.0},
      {"k", 0.0, 0.0, 0.0},       {"black", 0.0, 0.0, 0.0},
      {"w", 1.0, 1.0, 1.0},       {"white", 1.0, 1.0, 1.0},
      {"#FF0000", 1.0, 0.0, 0.0},
      {"#F80", 1.0, 0.5333333333333333, 0.0},
      {"#0072BD", 0.0, 0.447058823529412, 0.741176470588235},
  };
  for (const Case& item : cases) {
    sat->set_marker_color(item.name);
    EXPECT_NEAR(sat->marker_color()[0], item.r, 1e-9) << item.name;
    EXPECT_NEAR(sat->marker_color()[1], item.g, 1e-9) << item.name;
    EXPECT_NEAR(sat->marker_color()[2], item.b, 1e-9) << item.name;
    sat->set_label_font_color(item.name);
    EXPECT_NEAR(sat->label_font_color()[0], item.r, 1e-9) << item.name;
  }

  // Векторный цвет (objects.jl:433-436).
  sc = SatelliteScenario(DateTime(2024, 1, 1), DateTime(2024, 1, 2), Seconds(60));
  SatelliteOptions vec_options;
  vec_options.marker_color = RgbOf(1.0, 0.0, 0.0);
  vec_options.label_font_color = RgbOf(0.0, 1.0, 0.0);
  const std::shared_ptr<Satellite> sat_vec =
      sc.satellite(8000e3, 0.0, 53.0, 0.0, 0.0, 0.0, vec_options);
  EXPECT_NEAR(sat_vec->marker_color()[0], 1.0, 1e-9);
  EXPECT_NEAR(sat_vec->label_font_color()[1], 1.0, 1e-9);
}

// ---------------------------------------------------------------------------
// Валидация визуальных опций (objects.jl:439-498).
// ---------------------------------------------------------------------------
TEST(ScenarioSatellite, DisplayValidation) {
  SatelliteScenario sc(DateTime(2024, 1, 1), DateTime(2024, 1, 2), Seconds(60));
  const std::shared_ptr<Satellite> sat = sc.satellite(8000e3);

  {
    SatelliteOptions bad_scale;
    bad_scale.visual_3d_model_scale = -1.0;
    EXPECT_THROW_MESSAGE(sc.satellite(8000e3, 0.0, 53.0, 0.0, 0.0, 0.0, bad_scale),
                         "`Visual3DModelScale` must be positive");
  }
  EXPECT_THROW_MESSAGE(sat->set_visual_3d_model_scale(-2.0),
                       "`Visual3DModelScale` must be positive");

  {
    // Отклонение: Julia проверяет длину MarkerColor/LabelFontColor (2 элемента);
    // C++ Rgb фиксирован (3) -> проверка длины не переносится. Проверяем
    // эквивалентную валидацию диапазона [0, 1] (objects.jl:461-466).
    SatelliteOptions bad_range;
    bad_range.marker_color = RgbOf(1.5, 0.0, 0.0);
    EXPECT_THROW_MESSAGE(sc.satellite(8000e3, 0.0, 53.0, 0.0, 0.0, 0.0, bad_range),
                         "must be between 0 and 1");
  }

  {
    EXPECT_THROW_MESSAGE(sat->set_marker_color("#12345"), "Invalid HEX color format");
  }
  EXPECT_THROW_MESSAGE(sat->set_marker_color("#1234"), "Invalid HEX color format");

  EXPECT_THROW_MESSAGE(sat->set_visual_3d_model("bad.xyz"),
                       "Unable to add file bad.xyz as a `Visual3DModel`");
  sat->set_visual_3d_model("");
  EXPECT_EQ(sat->visual_3d_model(), "");

  // Julia `_satellite_range`: "$name = $value must be in [$low, $high]" —
  // значение форматируется как в Julia (31.0), границы как в тесте Julia.
  EXPECT_THROW_MESSAGE(sat->set_marker_size(31.0), "`MarkerSize` = 31.0 must be in");
  EXPECT_THROW_MESSAGE(sat->set_label_font_size(5.0), "`LabelFontSize` = 5.0 must be in");

  sat->set_show_label(false);
  EXPECT_FALSE(sat->show_label());
  sat->set_marker_size(15.0);
  EXPECT_DOUBLE_EQ(sat->marker_size(), 15.0);
  sat->set_label_font_size(20.0);
  EXPECT_DOUBLE_EQ(sat->label_font_size(), 20.0);

  sat->mutable_coordinate_axes()->SetScale(2.0);
  EXPECT_DOUBLE_EQ(sat->coordinate_axes().scale(), 2.0);
}

// ---------------------------------------------------------------------------
// Broadcast display-опций (objects.jl:500-565).
// ---------------------------------------------------------------------------
TEST(ScenarioSatellite, DisplayBroadcasting) {
  SatelliteScenario sc(DateTime(2024, 1, 1), DateTime(2024, 1, 2), Seconds(60));

  SatelliteOptions single_options;
  single_options.name = "MySat";
  const std::shared_ptr<Satellite> single =
      sc.satellite(8000e3, 0.0, 53.0, 0.0, 0.0, 0.0, single_options);
  EXPECT_EQ(single->name(), "MySat");
  EXPECT_DOUBLE_EQ(single->marker_size(), 10.0);

  // Массив имён/размеров (objects.jl:524-532).
  SatelliteOptions names_options;
  names_options.name = "Sat A";  // одно имя -> broadcast на все (objects.jl:538)
  std::vector<std::shared_ptr<Satellite>> sats =
      sc.satellites({7000e3, 7500e3}, 0.001, 53.0, 40.0, 20.0, 10.0, names_options);
  EXPECT_EQ(sats.size(), 2u);
  EXPECT_EQ(sats[0]->id(), 2);
  EXPECT_EQ(sats[1]->id(), 3);
  EXPECT_EQ(sats[0]->name(), "Sat A");
  EXPECT_EQ(sats[1]->name(), "Sat A");

  // Имена по умолчанию: "Satellite $(ID)".
  const std::vector<std::shared_ptr<Satellite>> named =
      sc.satellites({7000e3, 7000e3, 7000e3}, 0.001, 53.0, 40.0, 20.0, 10.0);
  EXPECT_EQ(named[0]->name(), "Satellite 4");
  EXPECT_EQ(named[1]->name(), "Satellite 5");
  EXPECT_EQ(named[2]->name(), "Satellite 6");

  // Broadcast ShowLabel (objects.jl:550-556).
  SatelliteOptions broadcast_options;
  broadcast_options.show_label = false;
  const std::vector<std::shared_ptr<Satellite>> broadcast =
      sc.satellites({7000e3, 7500e3}, 0.001, 53.0, 40.0, 20.0, 10.0,
                    broadcast_options);
  for (const std::shared_ptr<Satellite>& item : broadcast) {
    EXPECT_FALSE(item->show_label());
  }
}

}  // namespace scenario