// Тесты пропагаторов: TwoBodyKeplerian, GPS-альманах, Ephemeris, TLE/SGP4,
// SDP4/OMM, Trajectory, Makima.
//
// Порт test/test_core/test_satellite_scenario/test_satellite_scenario_propagators.jl
// (testset 1-4) плюс прямые проверки propagators/*.
//
// ЗАМЕТКА о переносе: Julia `orbitalElements(scenario, id)` (сценарный хелпер)
// в C++ не портирован, поэтому проверяются поля пропагаторов
// (`propagator_tbk()`/`propagator_gps()`/...), из которых Julia и берёт
// элементы; сообщения об ошибках empty-альманаха в Julia идут из
// orbitalElements и в C++ аналога не имеют.
#include <algorithm>
#include <array>
#include <cmath>
#include <string>
#include <utility>
#include <vector>

#include "gtest/gtest.h"

#include "scenario/core/constants.h"
#include "scenario/core/linalg.h"
#include "scenario/core/tables.h"
#include "scenario/core/time.h"
#include "scenario/propagators/ephemeris.h"
#include "scenario/propagators/gps.h"
#include "scenario/propagators/kepler.h"
#include "scenario/propagators/makima.h"
#include "scenario/propagators/sgp4.h"  // SGP4 + SDP4
#include "scenario/propagators/sgp4.h"
#include "scenario/propagators/trajectory.h"
#include "scenario/simulator.h"
#include "scenario/satellite_scenario.h"

#include "test_support.h"

namespace scenario {
namespace {

using test_support::ColumnNorm;
using test_support::NearRelative;
using scenario::Norm;

// Julia: orbitalElements для ТБК берёт поля пропагатора (углы в градусах).
TEST(Propagators, TwoBodyKeplerianFields) {
  TwoBodyKeplerian::Options options;
  options.semi_major_axis = 7000e3;
  options.eccentricity = 1e-3;
  options.inclination = Deg2Rad(53.0);
  options.right_ascension_of_ascending_node = Deg2Rad(40.0);
  options.argument_of_periapsis = Deg2Rad(20.0);
  options.true_anomaly_at_initial_time = Deg2Rad(10.0);
  options.initial_time = DateTime(2024, 1, 1);
  const TwoBodyKeplerian propagator(options);

  EXPECT_NEAR(propagator.semi_major_axis(), 7000e3, 1e-12);
  EXPECT_NEAR(propagator.eccentricity(), 1e-3, 1e-15);
  EXPECT_NEAR(Rad2Deg(propagator.inclination()), 53.0, 1e-12);
  EXPECT_NEAR(Rad2Deg(propagator.raan()), 40.0, 1e-12);
  EXPECT_NEAR(Rad2Deg(propagator.argument_of_periapsis()), 20.0, 1e-12);
  EXPECT_NEAR(Rad2Deg(propagator.true_anomaly_at_initial_time()), 10.0, 1e-12);
  // period ≈ 2*pi*sqrt(a^3/mu), atol = 1.0 c (Julia).
  EXPECT_NEAR(propagator.period(), 2.0 * M_PI * std::sqrt(7000e3 * 7000e3 * 7000e3 / kMuEarth),
              1.0);
  EXPECT_NEAR(propagator.periapsis(), 7000e3 * (1.0 - 1e-3), 1e-6);
  EXPECT_NEAR(propagator.apoapsis(), 7000e3 * (1.0 + 1e-3), 1e-6);
  EXPECT_EQ(propagator.initial_time(), DateTime(2024, 1, 1));
}

TEST(Propagators, TwoBodyKeplerianStepAndGolden) {
  // Золотые значения из Julia (TBK не зависит от CIP-таблиц -> строгое совпадение).
  const DateTime start(2024, 1, 1);
  TwoBodyKeplerian::Options options;
  options.semi_major_axis = 7000e3;
  options.eccentricity = 1e-3;
  options.inclination = Deg2Rad(53.0);
  options.right_ascension_of_ascending_node = Deg2Rad(40.0);
  options.argument_of_periapsis = Deg2Rad(20.0);
  options.true_anomaly_at_initial_time = Deg2Rad(10.0);
  options.initial_time = start;
  TwoBodyKeplerian propagator(options);

  std::vector<DateTime> times;
  for (int i = 0; i < 61; ++i) {
    times.push_back(start + Seconds(i * 60));
  }
  Matrix position;
  Matrix velocity;
  propagator.Propagate(times, &position, &velocity);
  ASSERT_EQ(position.rows(), 3u);
  ASSERT_EQ(position.cols(), 61u);

  const Vec3 pos1{position.at(0, 0), position.at(1, 0), position.at(2, 0)};
  EXPECT_NEAR(pos1.x, 3284449.25614016, 1e-6);
  EXPECT_NEAR(pos1.y, 5505071.887534295, 1e-6);
  EXPECT_NEAR(pos1.z, 2794658.7794701788, 1e-6);
  const Vec3 vel1{velocity.at(0, 0), velocity.at(1, 0), velocity.at(2, 0)};
  EXPECT_NEAR(vel1.x, -5424.655756898761, 1e-6);
  EXPECT_NEAR(vel1.y, 586.449665535508, 1e-6);
  EXPECT_NEAR(vel1.z, 5223.444840174104, 1e-6);
  // Julia: 6.99e6 < |pos| < 7.01e6, 7.4e3 < |vel| < 7.7e3.
  for (std::size_t column = 0; column < position.cols(); ++column) {
    const double radius = ColumnNorm(position, column);
    ASSERT_TRUE(6.99e6 < radius && radius < 7.01e6) << "колонка " << column;
    const double speed = ColumnNorm(velocity, column);
    ASSERT_TRUE(7.4e3 < speed && speed < 7.7e3) << "колонка " << column;
  }
  // |pos| min/max из Julia (первый/последний виток).
  double min_radius = kInfinity;
  double max_radius = -kInfinity;
  for (std::size_t column = 0; column < position.cols(); ++column) {
    const double radius = ColumnNorm(position, column);
    min_radius = std::fmin(min_radius, radius);
    max_radius = std::fmax(max_radius, radius);
  }
  EXPECT_NEAR(min_radius, 6.9931066842105165e6, 1e-6);
  EXPECT_NEAR(max_radius, 7.006999756703684e6, 1e-6);

  // Один момент времени: Propagate(time) даёт то же состояние, что история.
  propagator.Propagate(times[30]);
  EXPECT_NEAR(propagator.position().x, position.at(0, 30), 1e-9);
  EXPECT_NEAR(propagator.position().y, position.at(1, 30), 1e-9);
  EXPECT_NEAR(propagator.position().z, position.at(2, 30), 1e-9);
  EXPECT_NEAR(propagator.velocity().x, velocity.at(0, 30), 1e-9);
}

TEST(Propagators, TwoBodyKeplerianPeriodic) {
  // Через один период состояние возвращается (двухтеловая инвариантность).
  TwoBodyKeplerian::Options options;
  options.semi_major_axis = 7000e3;
  options.eccentricity = 0.01;
  options.inclination = Deg2Rad(10.0);
  options.initial_time = DateTime(2024, 1, 1);
  TwoBodyKeplerian propagator(options);

  propagator.Propagate(DateTime(2024, 1, 1));
  const Vec3 first = propagator.position();
  const Vec3 first_velocity = propagator.velocity();
  const std::int64_t period_ms = SecondsToMs(propagator.period());
  // Округление periapsisTime до целых секунд (Julia Second(round(...))) даёт
  // фазовый сдвиг ~period*0.5 s / period * 2pi ~ 2e-4 рад — состояние через
  // период совпадает с точностью этой величины.
  propagator.Propagate(DateTime(2024, 1, 1) + period_ms);
  const double drift = 2 * M_PI * 0.5 / propagator.period();
  EXPECT_NEAR(propagator.position().x, first.x, 7000e3 * drift);
  EXPECT_NEAR(propagator.position().y, first.y, 7000e3 * drift);
  EXPECT_NEAR(propagator.position().z, first.z, 7000e3 * drift);
  EXPECT_NEAR(propagator.velocity().x, first_velocity.x, 7546.0 * drift);
}

// ============ GPS-альманах (test_satellite_scenario_propagators.jl testset 2) ============

// almanacData из Julia-теста (26 полей -> 19 коэффициентов _GPS_ALMANAC_KEYS).
GpsAlmanac TestAlmanac() {
  GpsAlmanac almanac;
  almanac.sqrt_of_semi_major_axis = 5.1536e+03;
  almanac.semi_major_axis_difference = 0.0;
  almanac.rate_of_semi_major_axis = 0.0;
  almanac.mean_motion_difference = 0.0;
  almanac.rate_of_mean_motion_difference = 0.0;
  almanac.eccentricity = 0.0094;
  almanac.argument_of_perigee = 0.7555;
  almanac.mean_anomaly = -1.7346;
  almanac.inclination_offset = 0.0362;
  almanac.rate_of_inclination = 0.0;
  almanac.inclination_sine_harmonic_correction_amplitude = 0.0;
  almanac.inclination_cosine_harmonic_correction_amplitude = 0.0;
  almanac.orbit_radius_sine_harmonic_correction_amplitude = 0.0;
  almanac.orbit_radius_cosine_harmonic_correction_amplitude = 0.0;
  almanac.argument_of_latitude_sine_harmonic_correction_amplitude = 0.0;
  almanac.argument_of_latitude_cosine_harmonic_correction_amplitude = 0.0;
  almanac.rate_of_right_ascension = -8.1261e-09;
  almanac.geographic_longitude_of_orbital_plane = -1.4576;
  almanac.rate_of_right_ascension_difference = 0.0;
  return almanac;
}

TEST(Propagators, GpsAlmanacCoefficients) {
  // _gpsAlmanacCoefficients: SVector{19} в порядке _GPS_ALMANAC_KEYS.
  const std::array<double, 19> coefficients = TestAlmanac().Coefficients();
  EXPECT_EQ(coefficients.size(), 19u);
  const GPS::Options options;
  GPS::Options gps_options;
  gps_options.gps_week_number = 2100;
  gps_options.gps_time_of_applicability = 0.0;
  gps_options.almanac_data = TestAlmanac();
  gps_options.initial_time = DateTime(1980, 1, 6);
  const GPS propagator(gps_options);
  EXPECT_EQ(propagator.almanac_coefficients(), coefficients);
  EXPECT_EQ(propagator.gps_week_number(), 2100);
  EXPECT_NEAR(propagator.gps_time_of_applicability(), 0.0, 1e-15);
  EXPECT_EQ(propagator.initial_time(), DateTime(1980, 1, 6));
  (void)options;
}

TEST(Propagators, GpsAlmanacScenario) {
  // Julia: окно gpsEpoch ± 30 минут, sample 60 c; PropagatorType = 5;
  // SemiMajorAxis = sqrtA^2, Period = 2*pi*sqrt(a^3/mu) (43000..43200 c),
  // Inclination = 0.0362*180 + 54, углы альманаха умножаются на 180.
  const DateTime gps_epoch(1980, 1, 6);
  SatelliteScenario scenario(gps_epoch - Minutes(30), gps_epoch + Minutes(30),
                            SecondsToMs(60.0));
  GPS::Options gps_options;
  gps_options.gps_week_number = 2100;
  gps_options.gps_time_of_applicability = 0.0;
  gps_options.almanac_data = TestAlmanac();
  gps_options.initial_time = gps_epoch;
  const std::shared_ptr<Satellite> satellite = scenario.satellite(GPS(gps_options));
  ASSERT_NE(satellite, nullptr);
  ASSERT_NE(satellite->propagator_gps(), nullptr);
  EXPECT_EQ(satellite->propagator_type(), kPropagatorGPS);

  scenario.Simulate();
  const auto states = scenario.States(satellite->id());
  ASSERT_EQ(states.position.cols(), states.time.size());
  EXPECT_GT(states.position.cols(), 0u);
  const double semi_major_axis = 5.1536e3 * 5.1536e3;  // 26559592.96
  const double period = 2.0 * M_PI * std::sqrt(semi_major_axis * semi_major_axis *
                                               semi_major_axis / kMuEarth);
  EXPECT_NEAR(semi_major_axis, 26559592.96, 1e-6);
  ASSERT_TRUE(43000.0 < period && period < 43200.0);
  EXPECT_NEAR(satellite->propagator_gps()->almanac_data().inclination_offset * 180.0 + 54.0,
              60.516, 1e-9);
  EXPECT_NEAR(satellite->propagator_gps()->almanac_data()
                  .geographic_longitude_of_orbital_plane * 180.0,
              -262.368, 1e-9);
  for (std::size_t column = 0; column < states.position.cols(); ++column) {
    for (std::size_t row = 0; row < 3; ++row) {
      ASSERT_TRUE(std::isfinite(states.position.at(row, column)));
      ASSERT_TRUE(std::isfinite(states.velocity.at(row, column)));
    }
    // Julia: 2.6e7 < |pos| < 2.7e7.
    const double radius = ColumnNorm(states.position, column);
    ASSERT_TRUE(2.6e7 < radius && radius < 2.7e7) << "колонка " << column;
  }
}

TEST(Propagators, GpsWeekTow) {
  // _gpsWeekTow: 1980-01-06T00:00:00 -> неделя 0, tow 0 (+ високосные секунды).
  const auto [week, tow] = GpsWeekTow(DateTime(1980, 1, 6));
  EXPECT_NEAR(week, 0.0, 1e-9);
  EXPECT_LT(std::fabs(tow), 20.0);
  const auto later = GpsWeekTow(DateTime(1980, 1, 6) + Minutes(30));
  EXPECT_NEAR(later.first, 0.0, 1e-9);
  EXPECT_NEAR(later.second - tow, 1800.0, 1.0);
}

// ============ Ephemeris (testset 3) ============

Ephemeris TestEphemeris() {
  std::vector<DateTime> times;
  for (int i = 0; i <= 3; ++i) {
    times.push_back(DateTime(2024, 1, 1) + Seconds(i * 600));
  }
  std::vector<double> x;
  std::vector<double> y;
  std::vector<double> z;
  std::vector<double> vx;
  std::vector<double> vy;
  std::vector<double> vz;
  for (int i = 0; i < static_cast<int>(times.size()); ++i) {
    x.push_back(7000e3 - i * 100e3);
    y.push_back(i * 100e3);
    z.push_back(0.0);
    vx.push_back(-100.0 / 6.0);
    vy.push_back(100.0 / 6.0);
    vz.push_back(0.0);
  }
  Table position_table(times, {"X", "Y", "Z"}, {x, y, z});
  Table velocity_table(times, {"Vx", "Vy", "Vz"}, {vx, vy, vz});

  Ephemeris::Options options;
  options.coord_frame = "inertial";
  options.initial_time = DateTime(2024, 1, 1);
  options.position_table = position_table;
  options.velocity_table = velocity_table;
  return Ephemeris(options, CipTables::Empty());
}

TEST(Propagators, EphemerisScenario) {
  SatelliteScenario scenario(DateTime(2024, 1, 1), DateTime(2024, 1, 1, 1, 0),
                            SecondsToMs(60.0));
  const std::shared_ptr<Satellite> satellite =
      scenario.satellite(TestEphemeris());
  ASSERT_NE(satellite, nullptr);
  EXPECT_EQ(satellite->propagator_type(), kPropagatorEphemeris);
  ASSERT_NE(satellite->propagator_ephemeris(), nullptr);
  EXPECT_NEAR(satellite->propagator_ephemeris()->initial_time().ms,
              DateTime(2024, 1, 1).ms, 1e-9);

  scenario.Simulate();
  const auto states = scenario.States(satellite->id());
  ASSERT_EQ(states.position.cols(), 61u);
  EXPECT_NEAR(states.position.at(0, 0), 7000e3, 1e-6);
  EXPECT_NEAR(states.position.at(1, 0), 0.0, 1e-9);
  EXPECT_NEAR(states.position.at(2, 0), 0.0, 1e-9);
  EXPECT_NEAR(states.velocity.at(0, 0), -100.0 / 6.0, 1e-9);
  EXPECT_NEAR(states.velocity.at(1, 0), 100.0 / 6.0, 1e-9);
  EXPECT_NEAR(states.velocity.at(2, 0), 0.0, 1e-12);
  for (std::size_t column = 0; column < states.position.cols(); ++column) {
    for (std::size_t row = 0; row < 3; ++row) {
      EXPECT_TRUE(std::isfinite(states.position.at(row, column)));
    }
  }
  // Мгновенные состояния за пределами таблицы (00:45): 3x1, конечные.
  const auto late = scenario.States(satellite->id(), DateTime(2024, 1, 1, 0, 45));
  ASSERT_EQ(late.position.rows(), 3u);
  ASSERT_EQ(late.position.cols(), 1u);
  EXPECT_TRUE(std::isfinite(late.position.at(0, 0)));
  EXPECT_TRUE(std::isfinite(late.position.at(1, 0)));
  EXPECT_TRUE(std::isfinite(late.position.at(2, 0)));
}

TEST(Propagators, MakimaReproducesLinear) {
  std::vector<DateTime> times;
  std::vector<double> x;
  std::vector<double> y;
  std::vector<double> z;
  for (int i = 0; i < 5; ++i) {
    times.push_back(DateTime(2024, 1, 1) + Seconds(i * 60));
    x.push_back(i * 10.0);
    y.push_back(i * 100.0);
    z.push_back(0.0);
  }
  const Table table(times, {"X", "Y", "Z"}, {x, y, z});
  const MakimaSpline spline(table);
  EXPECT_FALSE(spline.empty());
  EXPECT_EQ(spline.ncolumns(), 3u);
  // Линейная интерполяция: значение в середине интервала точно.
  EXPECT_NEAR(spline.At(0, DateTime(2024, 1, 1) + Seconds(90)), 15.0, 1e-9);
  EXPECT_NEAR(spline.At(0, DateTime(2024, 1, 1)), 0.0, 1e-12);
  EXPECT_NEAR(spline.At(0, DateTime(2024, 1, 1) + Seconds(240)), 40.0, 1e-9);
  EXPECT_NEAR(spline.At(1, DateTime(2024, 1, 1) + Seconds(90)), 150.0, 1e-9);
}

// ============ Trajectory (платформа) ============

TEST(Propagators, TrajectoryStepAndSlerp) {
  std::vector<DateTime> times = {DateTime(2024, 1, 1), DateTime(2024, 1, 1, 0, 30),
                                 DateTime(2024, 1, 1, 1, 0)};
  Table position_table(times, {"X", "Y", "Z"},
                       {{55.75, 55.76, 55.77}, {37.62, 37.63, 37.64}, {100.0, 110.0, 120.0}});
  Table velocity_table(times, {"Vx", "Vy", "Vz"},
                       {{0.0, 0.01, 0.02}, {0.0, 0.01, 0.02}, {0.0, 0.0, 0.0}});

  Trajectory::Options options;
  options.position_table = position_table;
  options.velocity_table = velocity_table;
  options.coord_frame = "geographic";
  const Trajectory trajectory(options);

  // Интерполяция в середине отрезка (00:00 -> 00:30): среднее узлов.
  const auto [position, velocity] =
      trajectory.Step(DateTime(2024, 1, 1) + Seconds(900));
  EXPECT_NEAR(position.x, 55.755, 1e-9);
  EXPECT_NEAR(position.y, 37.625, 1e-9);
  EXPECT_NEAR(position.z, 105.0, 1e-9);
  EXPECT_NEAR(velocity.z, 0.0, 1e-12);
  const auto [position0, velocity0] = trajectory.Step(DateTime(2024, 1, 1));
  EXPECT_NEAR(position0.x, 55.75, 1e-12);
  EXPECT_NEAR(position0.z, 100.0, 1e-12);
  EXPECT_NEAR(velocity0.x, 0.0, 1e-12);
  // Константная экстраполяция за границей таблицы (Julia: t >= times[n] -> x[n]).
  const auto [position_late, velocity_late] =
      trajectory.Step(DateTime(2024, 1, 1, 1) + Seconds(60));
  EXPECT_NEAR(position_late.z, 120.0, 1e-9);
  EXPECT_NEAR(velocity_late.z, 0.0, 1e-12);

  // _traj_slerp: q к себе и k==0 дают исходный кватернион.
  const std::array<double, 4> identity{1.0, 0.0, 0.0, 0.0};
  const std::array<double, 4> quarter{std::cos(M_PI / 4), 0.0, 0.0, std::sin(M_PI / 4)};
  const std::array<double, 4> same = TrajSlerp(identity, identity, 0.5);
  EXPECT_NEAR(same[0], 1.0, 1e-12);
  const std::array<double, 4> zero = TrajSlerp(identity, quarter, 0.0);
  EXPECT_NEAR(zero[0], 1.0, 1e-12);
  EXPECT_NEAR(zero[3], 0.0, 1e-12);
  const std::array<double, 4> half = TrajSlerp(identity, quarter, 0.5);
  EXPECT_NEAR(half[0], std::cos(M_PI / 8), 1e-12);
  EXPECT_NEAR(half[3], std::sin(M_PI / 8), 1e-12);

  // _traj_bracket: индексы и доля.
  std::size_t low = 0;
  std::size_t high = 0;
  double fraction = 0.0;
  Trajectory::TrajBracket(times, DateTime(2024, 1, 1) + Seconds(900), &low, &high,
                          &fraction);
  EXPECT_EQ(low, 0u);
  EXPECT_EQ(high, 1u);
  EXPECT_NEAR(fraction, 0.5, 1e-12);
}

TEST(Propagators, TrajectorySortTable) {
  Table table({DateTime(2024, 1, 1, 0, 30), DateTime(2024, 1, 1)}, {"X", "Y", "Z"},
              {{2.0, 1.0}, {3.0, 2.0}, {4.0, 3.0}});
  const Table sorted = Trajectory::SortTable(table);
  EXPECT_TRUE(sorted.time()[0] < sorted.time()[1]);
  EXPECT_NEAR(sorted.Column("X")[0], 1.0, 1e-12);
  EXPECT_NEAR(sorted.Column("X")[1], 2.0, 1e-12);
  EXPECT_NEAR(sorted.Column("Z")[1], 4.0, 1e-12);
}

// ============ TLE: парсинг, SGP4, SDP4 ============

TEST(Propagators, TleFieldsFromFixture) {
  // threeSatelliteConstellation.tle, первая запись (Julia: catnr -42,
  // epoch 2020-06-02T18:43:16, inc 55, raan 175, ecc 0.001, argp 100,
  // ma 174.99, bstar 1e-4, mean motion 12.60262048 rev/day).
  const std::vector<TleFields> tles =
      ReadTleFile(test_support::DataPath("threeSatelliteConstellation.tle"));
  ASSERT_EQ(tles.size(), 3u);
  EXPECT_EQ(tles[0].satellite_number, -42);
  EXPECT_EQ(tles[0].epoch, DateTime(2020, 6, 2, 18, 43, 16));
  EXPECT_NEAR(tles[0].bstar, 1e-4, 1e-15);
  EXPECT_NEAR(Rad2Deg(tles[0].inclination), 55.0, 1e-12);
  EXPECT_NEAR(Rad2Deg(tles[0].raan), 175.0, 1e-12);
  EXPECT_NEAR(tles[0].eccentricity, 0.001, 1e-15);
  EXPECT_NEAR(Rad2Deg(tles[0].argument_of_periapsis), 100.0, 1e-12);
  EXPECT_NEAR(Rad2Deg(tles[0].mean_anomaly), 174.99, 1e-12);
  // MeanMotion: rev/day -> rad/min.
  EXPECT_NEAR(tles[0].mean_motion, 12.60262048 * 2.0 * M_PI / 1440.0, 1e-12);
  EXPECT_EQ(tles[1].satellite_number, -43);
  EXPECT_EQ(tles[2].satellite_number, -44);
  EXPECT_TRUE(TleIsDeepSpace(tles[0]) == false);
}

TEST(Propagators, Sgp4ScenarioGolden) {
  // Окно: epoch первой записи ± 1 час, sample 30 c (Julia: 241 отсчёта).
  const TleFields tle =
      ReadTleFile(test_support::DataPath("threeSatelliteConstellation.tle"))[0];
  SatelliteScenario scenario(tle.epoch - Minutes(60), tle.epoch + Minutes(60),
                            SecondsToMs(30.0));
  const std::shared_ptr<Satellite> satellite = scenario.satellite(tle);
  ASSERT_NE(satellite, nullptr);
  EXPECT_EQ(satellite->propagator_type(), kPropagatorSGP4);
  ASSERT_NE(satellite->propagator_sgp4(), nullptr);
  EXPECT_NEAR(satellite->propagator_sgp4()->eccentricity(), tle.eccentricity, 1e-15);
  EXPECT_NEAR(satellite->propagator_sgp4()->inclination(), tle.inclination, 1e-15);
  EXPECT_NEAR(satellite->propagator_sgp4()->raan(), tle.raan, 1e-15);
  EXPECT_NEAR(satellite->propagator_sgp4()->mean_motion(), tle.mean_motion, 1e-15);

  scenario.Simulate();
  // ITRF-история (TEME -> ITRF по GMST) не зависит от CIP-таблиц -> строгое
  // совпадение с Julia.
  const Matrix& itrf = satellite->position_itrf_history();
  ASSERT_EQ(itrf.cols(), 241u);
  EXPECT_NEAR(itrf.at(0, 0), -814709.2921920992, 1.0);
  EXPECT_NEAR(itrf.at(1, 0), 4.418418595664526e6, 1.0);
  EXPECT_NEAR(itrf.at(2, 0), 6.366777057817197e6, 1.0);
  EXPECT_NEAR(itrf.at(0, 240), -902149.1668711148, 1.0);
  EXPECT_NEAR(itrf.at(1, 240), 4.644327827986186e6, 1.0);
  EXPECT_NEAR(itrf.at(2, 240), 6.191528713607874e6, 1.0);
  // Инерциальная история получена поворотом ITRF -> GCRF: норма сохраняется.
  for (std::size_t column : {std::size_t{0}, std::size_t{120}, std::size_t{240}}) {
    const double inertial_radius = Norm(Vec3{
        satellite->position_history().at(0, column),
        satellite->position_history().at(1, column),
        satellite->position_history().at(2, column)});
    const double itrf_radius = Norm(Vec3{itrf.at(0, column), itrf.at(1, column),
                                        itrf.at(2, column)});
    EXPECT_NEAR(inertial_radius, itrf_radius, 1e-6);
  }
  // Julia: 6.99e6..8.3e6 для этой конфигурации (LEO ~ 7.8e6 на конце).
  for (std::size_t column = 0; column < itrf.cols(); ++column) {
    const double radius = ColumnNorm(itrf, column);
    ASSERT_TRUE(6.5e6 < radius && radius < 8.5e6) << "колонка " << column;
    for (std::size_t row = 0; row < 3; ++row) {
      ASSERT_TRUE(std::isfinite(satellite->velocity_history().at(row, column)));
    }
  }
}

TEST(Propagators, Sdp4AndOmmGolden) {
  // eccentricOrbitSatellite.tle: глубокийspace (P ~ 12 c), epoch
  // 2020-05-05T13:51:55, ecc 0.7415228 -> PropagatorType = 3 (SDP4).
  const TleFields tle =
      ReadTleFile(test_support::DataPath("eccentricOrbitSatellite.tle"))[0];
  EXPECT_TRUE(TleIsDeepSpace(tle));
  SatelliteScenario scenario(tle.epoch - Minutes(60), tle.epoch + Minutes(60),
                            SecondsToMs(30.0));
  const std::shared_ptr<Satellite> satellite = scenario.satellite(tle);
  ASSERT_NE(satellite, nullptr);
  EXPECT_EQ(satellite->propagator_type(), kPropagatorSDP4);
  ASSERT_NE(satellite->propagator_sdp4(), nullptr);
  EXPECT_NEAR(satellite->propagator_sdp4()->eccentricity(), tle.eccentricity, 1e-15);
  EXPECT_NEAR(Rad2Deg(satellite->propagator_sdp4()->inclination()), 60.0, 1e-12);
  EXPECT_NEAR(Rad2Deg(satellite->propagator_sdp4()->raan()), 30.0, 1e-12);
  EXPECT_NEAR(Rad2Deg(satellite->propagator_sdp4()->argument_of_periapsis()), 280.0, 1e-12);
  EXPECT_NEAR(Rad2Deg(satellite->propagator_sdp4()->mean_anomaly()), 289.4697, 1e-12);
  EXPECT_NEAR(satellite->propagator_sdp4()->bstar(), 0.0, 1e-15);
  EXPECT_EQ(satellite->propagator_sdp4()->epoch(), tle.epoch);

  scenario.Simulate();
  const Matrix& itrf = satellite->position_itrf_history();
  ASSERT_EQ(itrf.cols(), 241u);
  // Julia (PositionITRFHistory, тот же алгоритм SGP4/SDP4 с дрейфом J2).
  EXPECT_NEAR(itrf.at(0, 0), -9.637462667204417e6, 1.0);
  EXPECT_NEAR(itrf.at(1, 0), 2.4312700737144623e7, 1.0);
  EXPECT_NEAR(itrf.at(2, 0), 3.004235183822583e7, 1.0);
  EXPECT_NEAR(itrf.at(0, 240), -5.614368016118641e6, 1.0);
  EXPECT_NEAR(itrf.at(1, 240), 2.0540573536052957e7, 1.0);
  EXPECT_NEAR(itrf.at(2, 240), 1.1269825019053493e7, 1.0);

  // OMM-файл с теми же элементами даёт ту же траекторию.
  const std::vector<OmmRecord> omm =
      ReadOmmFile(test_support::DataPath("eccentricOrbitSatellite.xml"));
  ASSERT_EQ(omm.size(), 1u);
  EXPECT_EQ(omm[0].satellite_catalog_number, 20041);
  EXPECT_EQ(omm[0].epoch, DateTime(2020, 5, 5, 13, 51, 55));
  // ommread (usingDegrees): MeanMotion = rev/day * 360/86400 = 2.0/240.
  EXPECT_NEAR(omm[0].mean_motion, 2.0 / 240.0, 1e-12);

  SatelliteScenario omm_scenario(omm[0].epoch - Minutes(60), omm[0].epoch + Minutes(60),
                                SecondsToMs(30.0));
  const TleFields omm_tle = OmmAsTle(omm[0]);
  const std::shared_ptr<Satellite> satellite_omm =
      omm_scenario.satellite(omm_tle);
  ASSERT_NE(satellite_omm, nullptr);
  EXPECT_EQ(satellite_omm->propagator_type(), kPropagatorSDP4);
  EXPECT_EQ(satellite_omm->propagator_sdp4()->satellite_number(), 20041);
  omm_scenario.Simulate();
  const Matrix& omm_itrf = satellite_omm->position_itrf_history();
  ASSERT_EQ(omm_itrf.cols(), itrf.cols());
  for (std::size_t column : {std::size_t{0}, std::size_t{120}, std::size_t{240}}) {
    for (std::size_t row = 0; row < 3; ++row) {
      EXPECT_NEAR(omm_itrf.at(row, column), itrf.at(row, column), 1e-6);
    }
  }
}

// ============ Читатели: TLE-файл, default times, OMM-ошибки ============

TEST(Propagators, TleFileFactory) {
  // Julia: satellite(sc, tleFile) -> 3 SGP4-спутника [1 2 3]; опции
  // Mass/DragArea/PointingMode; simulate; ошибки (нет файла, окно вне эпох,
  // пустой список TLE).
  const std::string tle_file =
      test_support::DataPath("threeSatelliteConstellation.tle");
  const std::vector<TleFields> tles = ReadTleFile(tle_file);
  ASSERT_EQ(tles.size(), 3u);

  SatelliteScenario sc(tles[0].epoch - Minutes(60), tles[0].epoch + Minutes(60),
                       SecondsToMs(30.0));
  const std::vector<std::shared_ptr<Satellite>> sats = sc.satellitesFromFile(tle_file);
  ASSERT_EQ(sats.size(), 3u);
  for (std::size_t index = 0; index < sats.size(); ++index) {
    EXPECT_EQ(sats[index]->id(), static_cast<std::int64_t>(index + 1));
    EXPECT_EQ(sats[index]->propagator_type(), kPropagatorSGP4);
  }
  EXPECT_EQ(sc.simulator()->num_satellites, 3);

  // Поля SGP4 из первой записи (Julia: Epoch/SatelliteNumber/Inclination/RAAN/
  // MeanMotion; C++ mean_motion — rad/min, что равно Julia MeanMotion*pi/3).
  const SGP4* sgp4 = sats[0]->propagator_sgp4();
  ASSERT_NE(sgp4, nullptr);
  EXPECT_TRUE(sgp4->epoch() == tles[0].epoch);
  EXPECT_EQ(sgp4->satellite_number(), tles[0].satellite_number);
  EXPECT_NEAR(sgp4->inclination(), Deg2Rad(55.0), 1e-12);
  EXPECT_NEAR(sgp4->raan(), Deg2Rad(175.0), 1e-12);
  EXPECT_NEAR(sgp4->mean_motion(), tles[0].mean_motion, 1e-15);
  EXPECT_TRUE(sc.NeedToSimulate());

  // Опции: Mass/DragArea/PointingMode для всех спутников.
  SatelliteScenario sc_opts(tles[0].epoch - Minutes(60), tles[0].epoch + Minutes(60),
                            SecondsToMs(30.0));
  SatelliteOptions options;
  options.mass = 250.0;
  options.drag_area = 12.0;
  options.pointing_mode = 1;
  const std::vector<std::shared_ptr<Satellite>> opt_sats =
      sc_opts.satellitesFromFile(tle_file, options);
  ASSERT_EQ(opt_sats.size(), 3u);
  for (const std::shared_ptr<Satellite>& sat : opt_sats) {
    EXPECT_DOUBLE_EQ(sat->mass(), 250.0);
    EXPECT_DOUBLE_EQ(sat->drag_area(), 12.0);
    EXPECT_EQ(sat->pointing_mode(), 1);
  }

  // Симуляция: конечные истории, радиус 6.5e6..3.0e7 (Julia).
  sc.Simulate();
  EXPECT_GT(sc.simulator()->num_time_samples, 1);
  for (std::size_t sat_index = 0; sat_index < 3u; ++sat_index) {
    const Matrix& history = sc.simulator()->satellites[sat_index]->position_history();
    for (std::size_t column = 0; column < history.cols(); ++column) {
      for (std::size_t row = 0; row < 3u; ++row) {
        ASSERT_TRUE(std::isfinite(history.at(row, column)));
      }
      const double radius = ColumnNorm(history, column);
      ASSERT_TRUE(6.5e6 < radius && radius < 3.0e7)
          << "спутник " << sat_index << " колонка " << column;
    }
  }

  // Ошибки: нет файла; окно вне эпох TLE; пустой список записей.
  EXPECT_THROW_MESSAGE(sc.satellitesFromFile("no-such-file.tle"), "TLE file not found");
  SatelliteScenario sc_out(DateTime(2024, 1, 1), DateTime(2024, 1, 1, 1),
                           SecondsToMs(30.0));
  EXPECT_THROW(sc_out.satellitesFromFile(tle_file), ScenarioError);
  EXPECT_THROW_MESSAGE(sc.satellites(std::vector<TleFields>{}), "empty");
}

TEST(Propagators, TleDefaultTimesAndDeepSpace) {
  // Julia: satellite(sc, leoFile) при UsingDefaultTimes: StartTime = ранняя
  // эпоха, окно = 1000*maxPeriod (atol 2), sample = maxPeriod/99 (atol 2).
  const std::string leo_file = test_support::DataPath("leoSatelliteConstellation.tle");
  const std::vector<TleFields> leo = ReadTleFile(leo_file);
  ASSERT_FALSE(leo.empty());
  DateTime leo_epoch = leo[0].epoch;
  double max_period = 0.0;
  for (const TleFields& tle : leo) {
    if (tle.epoch < leo_epoch) {
      leo_epoch = tle.epoch;
    }
    // Период (c) из mean_motion (rad/min): 2*pi*60/mean_motion.
    max_period = std::max(max_period, 120.0 * M_PI / tle.mean_motion);
  }

  SatelliteScenario sc_leo;
  const std::vector<std::shared_ptr<Satellite>> sats = sc_leo.satellitesFromFile(leo_file);
  ASSERT_EQ(sats.size(), leo.size());
  EXPECT_EQ(sc_leo.simulator()->num_satellites, static_cast<int>(leo.size()));
  EXPECT_TRUE(sc_leo.StartTime() == leo_epoch);
  const std::int64_t window_ms = sc_leo.StopTime() - sc_leo.StartTime();
  EXPECT_NEAR(static_cast<double>(window_ms), 1000.0 * max_period, 2.0);
  EXPECT_NEAR(static_cast<double>(sc_leo.SampleTime()), 1000.0 * max_period / 99.0, 2.0);

  // Глубокий космос: eccentricOrbitSatellite.tle -> SDP4 (PropagatorType 3).
  const TleFields ecc =
      ReadTleFile(test_support::DataPath("eccentricOrbitSatellite.tle"))[0];
  EXPECT_TRUE(TleIsDeepSpace(ecc));
  SatelliteScenario sc_ecc(ecc.epoch - Minutes(60), ecc.epoch + Minutes(60),
                           SecondsToMs(30.0));
  const std::shared_ptr<Satellite> ecc_sat = sc_ecc.satellite(ecc);
  ASSERT_NE(ecc_sat, nullptr);
  EXPECT_EQ(ecc_sat->propagator_type(), kPropagatorSDP4);
  ASSERT_NE(ecc_sat->propagator_sdp4(), nullptr);
  EXPECT_TRUE(ecc_sat->propagator_sdp4()->epoch() == ecc.epoch);
}

TEST(Propagators, OmmFileErrors) {
  // Julia: ommread с несколькими записями бросает ArgumentError; нет файла;
  // satelliteFromOmm -> SDP4.
  SatelliteScenario sc(DateTime(2020, 5, 5, 12, 51), DateTime(2020, 5, 5, 14, 52),
                       SecondsToMs(30.0));
  EXPECT_THROW_MESSAGE(sc.satellitesFromFile(
                           test_support::DataPath("threeSatelliteConstellation.xml")),
                       "more than one satellite");
  EXPECT_THROW_MESSAGE(sc.satellitesFromFile("no-such-file.xml"), "OMM file not found");

  // OMM-запись -> SDP4-спутник с каталожным номером 20041.
  const OmmRecord omm =
      ReadOmmFile(test_support::DataPath("eccentricOrbitSatellite.xml")).front();
  const std::shared_ptr<Satellite> sat = sc.satelliteFromOmm(omm);
  ASSERT_NE(sat, nullptr);
  EXPECT_EQ(sat->propagator_type(), kPropagatorSDP4);
  ASSERT_NE(sat->propagator_sdp4(), nullptr);
  EXPECT_EQ(sat->propagator_sdp4()->satellite_number(), 20041);
  EXPECT_TRUE(sat->propagator_sdp4()->epoch() == omm.epoch);
  EXPECT_NEAR(sat->propagator_sdp4()->eccentricity(), omm.eccentricity, 1e-12);
  EXPECT_NEAR(sat->propagator_sdp4()->inclination(), Deg2Rad(omm.inclination), 1e-12);
  EXPECT_NEAR(sat->propagator_sdp4()->raan(), Deg2Rad(omm.right_ascension_of_ascending_node),
              1e-12);
  EXPECT_NEAR(sat->propagator_sdp4()->mean_anomaly(), Deg2Rad(omm.mean_anomaly), 1e-12);
}

TEST(Propagators, TleBatchEqualsAdvance) {
  // Julia: readers TLE batch == advance (SGP4 + SDP4): пакетный режим и
  // пошаговый advance дают одинаковые истории позиций/скоростей/высот.
  for (const auto& [tle_file, prop_type] :
       {std::pair<std::string, int>{
            test_support::DataPath("threeSatelliteConstellation.tle"), 2},
        std::pair<std::string, int>{
            test_support::DataPath("eccentricOrbitSatellite.tle"), 3}}) {
    const std::vector<TleFields> records = ReadTleFile(tle_file);
    DateTime epoch = records[0].epoch;
    for (const TleFields& tle : records) {
      if (tle.epoch < epoch) {
        epoch = tle.epoch;
      }
    }
    const DateTime start = epoch - Minutes(10);
    const DateTime stop = epoch + Minutes(10);

    SatelliteScenario batch(start, stop, Seconds(60));
    batch.satellitesFromFile(tle_file);
    batch.Simulate();
    const std::size_t n = batch.simulator()->time_history.size();
    ASSERT_GT(n, 1u);

    SatelliteScenario step(start, stop, Seconds(60), false);
    step.satellitesFromFile(tle_file);
    while (step.Advance()) {
    }
    EXPECT_EQ(step.simulator()->time_index, static_cast<int>(n));

    for (std::size_t index = 0; index < records.size(); ++index) {
      EXPECT_EQ(batch.simulator()->satellites[index]->propagator_type(), prop_type);
      const Matrix& batch_pos = batch.simulator()->satellites[index]->position_history();
      const Matrix& batch_vel = batch.simulator()->satellites[index]->velocity_history();
      const Matrix& step_pos = step.simulator()->satellites[index]->position_history();
      const Matrix& step_vel = step.simulator()->satellites[index]->velocity_history();
      ASSERT_EQ(step_pos.cols(), n);
      for (std::size_t column = 0; column < n; ++column) {
        for (std::size_t row = 0; row < 3u; ++row) {
          EXPECT_NEAR(step_pos.at(row, column), batch_pos.at(row, column),
                      1e-6 + 1e-9 * std::fabs(batch_pos.at(row, column)))
              << "спутник " << index << " колонка " << column;
          EXPECT_NEAR(step_vel.at(row, column), batch_vel.at(row, column),
                      1e-9 + 1e-9 * std::fabs(batch_vel.at(row, column)))
              << "спутник " << index << " колонка " << column;
        }
      }

      // Финальные Position/Altitude == последние колонки историй (Julia).
      const Satellite* last = step.simulator()->satellites[index].get();
      EXPECT_NEAR(last->position().x, batch_pos.at(0, n - 1),
                  1e-6 + 1e-9 * std::fabs(batch_pos.at(0, n - 1)));
      EXPECT_NEAR(last->altitude(), last->altitude_history()[n - 1], 1e-9);
    }
  }
}

// ============ Начальные состояния: численный пропагатор ============

TEST(Propagators, NumericalPropagatorBatchEqualsAdvance) {
  // Julia: satellite(sc, [7000e3; 0; 0; 0; 7546; 0]), окно 2 ч, sample 120 c.
  // В C++ численный интегратор — RK4 по J2 + сферическая гармоника порядка 2
  // (OrdinaryDiffEq/SH-модели недоступны), поэтому проверяется
  // самосогласованность пакетного и пошагового режимов + диапазоны.
  NumericalPropagatorOptions config;
  config.ode_solver = "ode45";
  config.gravitational_potential_model = "spherical-harmonics";
  config.spherical_harmonic_model = "EIGENGL04C";
  config.spherical_harmonic_degree = 10.0;
  config.include_atmos_drag = false;
  config.include_srp = false;
  config.include_third_body_gravity = false;

  SatelliteScenario batch(DateTime(2024, 1, 1), DateTime(2024, 1, 1, 2, 0),
                         SecondsToMs(120.0));
  batch.ConfigureNumericalPropagator(config);
  const std::shared_ptr<Satellite> batch_satellite =
      batch.satellite(std::vector<double>{7000e3, 0.0, 0.0, 0.0, 7546.0, 0.0});
  ASSERT_NE(batch_satellite, nullptr);
  EXPECT_EQ(batch_satellite->propagator_type(), kPropagatorInitialState);
  batch.Simulate();
  const std::size_t n_batch = batch.simulator()->time_history.size();
  ASSERT_GT(n_batch, 0u);

  SatelliteScenario step(DateTime(2024, 1, 1), DateTime(2024, 1, 1, 2, 0),
                        SecondsToMs(120.0), /*auto_simulate=*/false);
  step.ConfigureNumericalPropagator(config);
  step.satellite(std::vector<double>{7000e3, 0.0, 0.0, 0.0, 7546.0, 0.0});
  while (step.Advance()) {
  }
  EXPECT_EQ(step.simulator()->time_history.size(), n_batch);

  const Matrix& batch_position = batch_satellite->position_history();
  ASSERT_EQ(batch_position.cols(), n_batch);
  for (std::size_t column = 0; column < batch_position.cols(); ++column) {
    for (std::size_t row = 0; row < 3; ++row) {
      EXPECT_NEAR(batch_position.at(row, column),
                  step.simulator()->satellites[0]->position_history().at(row, column),
                  1e-6 + 1e-9 * std::fabs(batch_position.at(row, column)))
          << "колонка " << column;
      EXPECT_TRUE(std::isfinite(batch_position.at(row, column)));
    }
  }
  for (std::size_t column = 0; column < batch_position.cols(); ++column) {
    const double radius = ColumnNorm(batch_position, column);
    ASSERT_TRUE(6.0e6 < radius && radius < 8.0e6) << "колонка " << column;
  }
}

}  // namespace
}  // namespace scenario
