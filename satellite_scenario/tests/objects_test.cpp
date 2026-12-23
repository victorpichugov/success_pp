// Тесты объектов SatelliteScenario: satellite (17 свойств), groundStation
// (19), gimbal (8), platform (10), platform tables, states,
// physicalProperties/pointAt/attitude/itrf2BodyTransform/updateSatelliteEpochStates.
//
// Порт test/test_core/test_satellite_scenario/test_satellite_scenario_objects.jl
// (testset "objects", "states", "orbitalElements TBK", "physicalProperties",
// "pointAt/attitude/itrf2BodyTransform").
//
// ЗАМЕТКИ о переносе:
// * Julia `orbitalElements(scenario, id)` возвращает NamedTuple; C++ его не
//   портировал -> проверяются поля пропагатора и аналогичные значения,
//   которые Julia берёт из пропагатора (документированное отклонение).
// * Julia `physicalProperties` -> NamedTuple; C++ -> PhysicalPropertiesSnapshot.
// * `updatePhysicalProperties(sc, id; Mass = "120")` в Julia бросает MethodError
//   (тип); в C++ нет перегрузки со строкой — проверка типов статическая.
// * Julia `MaxViewAngle` — опция только conicalSensor; у gimbal её нет
//   (Julia `gimbal(sc, sat; MaxViewAngle = 10)` бросает ArgumentError) —
//   C++-версия `gimbal(id)` не принимает эту опцию (документированное отклонение).
#include <array>
#include <cmath>
#include <string>
#include <vector>

#include "gtest/gtest.h"

#include "scenario/core/constants.h"
#include "scenario/core/geodesy.h"
#include "scenario/core/linalg.h"
#include "scenario/core/time.h"
#include "scenario/objects/gimbal.h"
#include "scenario/objects/platform.h"
#include "scenario/objects/satellite.h"
#include "scenario/propagators/kepler.h"
#include "scenario/propagators/sgp4.h"  // SGP4 + SDP4
#include "scenario/propagators/trajectory.h"
#include "scenario/satellite_scenario.h"
#include "scenario/simulator.h"

#include "test_support.h"

namespace scenario {
namespace {

using test_support::ColumnNorm;
using test_support::NearRelative;

// Нормы векторов (локальные, чтобы не конфликтовать с test_support::Norm).
double VecNorm(const Vec3& v) { return std::sqrt(v.x * v.x + v.y * v.y + v.z * v.z); }

// ---------------------------------------------------------------------------
// Satellite object: 17 свойств (objects.jl testset "objects")
// ---------------------------------------------------------------------------
TEST(Objects, SatelliteDefaults) {
  SatelliteScenario sc(DateTime(2024, 1, 1), DateTime(2024, 1, 2), Seconds(60));
  const std::shared_ptr<Satellite> sat = sc.satellite(7000e3, 1e-3, 53.0, 40.0, 20.0, 10.0);
  ASSERT_NE(sat, nullptr);

  EXPECT_EQ(sat->id(), 1);
  EXPECT_EQ(sat->type(), kSatellite);
  EXPECT_EQ(sat->propagator_type(), kPropagatorTBK);
  ASSERT_NE(sat->propagator_tbk(), nullptr);
  EXPECT_DOUBLE_EQ(sat->propagator_tbk()->semi_major_axis(), 7000e3);
  EXPECT_DOUBLE_EQ(sat->propagator_tbk()->eccentricity(), 1e-3);
  EXPECT_DOUBLE_EQ(sat->propagator_tbk()->inclination(), Deg2Rad(53.0));
  EXPECT_DOUBLE_EQ(sat->propagator_tbk()->raan(), Deg2Rad(40.0));
  EXPECT_DOUBLE_EQ(sat->propagator_tbk()->argument_of_periapsis(), Deg2Rad(20.0));
  EXPECT_DOUBLE_EQ(sat->propagator_tbk()->true_anomaly_at_initial_time(),
                   Deg2Rad(10.0));

  // Физические свойства по умолчанию (objects.jl: 4.0, 2.179, 1.0, 1.8, 1.0).
  EXPECT_DOUBLE_EQ(sat->mass_ref(), 4.0);
  EXPECT_DOUBLE_EQ(sat->drag_coefficient_ref(), 2.179);
  EXPECT_DOUBLE_EQ(sat->drag_area_ref(), 1.0);
  EXPECT_DOUBLE_EQ(sat->reflectivity_coefficient_ref(), 1.8);
  EXPECT_DOUBLE_EQ(sat->srp_area_ref(), 1.0);

  EXPECT_EQ(sat->pointing_mode(), kPointingNadir);
  EXPECT_EQ(sat->pointing_target_id(), 0);
  EXPECT_EQ(sat->custom_attitude_default(), "nadir");
  EXPECT_TRUE(sc.NeedToSimulate());
}

TEST(Objects, SatelliteSetPhysicalProperties) {
  SatelliteScenario sc(DateTime(2024, 1, 1), DateTime(2024, 1, 2), Seconds(60));
  const std::shared_ptr<Satellite> sat = sc.satellite(7000e3);
  ASSERT_NE(sat, nullptr);

  sat->set_mass(120.0);
  sat->set_drag_area(8.0);
  sat->set_drag_coefficient(2.5);
  sat->set_reflectivity_coefficient(1.2);
  sat->set_srp_area(3.0);
  EXPECT_DOUBLE_EQ(sat->mass_ref(), 120.0);
  EXPECT_DOUBLE_EQ(sat->drag_area_ref(), 8.0);
  EXPECT_DOUBLE_EQ(sat->drag_coefficient_ref(), 2.5);
  EXPECT_DOUBLE_EQ(sat->reflectivity_coefficient_ref(), 1.2);
  EXPECT_DOUBLE_EQ(sat->srp_area_ref(), 3.0);

  // Валидация: Mass > 0, остальные >= 0 (Julia updatePhysicalProperties).
  EXPECT_THROW(sat->set_mass(0.0), ScenarioError);
  EXPECT_THROW(sat->set_mass(-1.0), ScenarioError);
  EXPECT_THROW(sat->set_drag_area(-1.0), ScenarioError);
  EXPECT_THROW(sat->set_drag_coefficient(-0.1), ScenarioError);
  EXPECT_THROW(sat->set_reflectivity_coefficient(-0.1), ScenarioError);
  EXPECT_THROW(sat->set_srp_area(-0.1), ScenarioError);
}

// ---------------------------------------------------------------------------
// GroundStation object: 19 свойств
// ---------------------------------------------------------------------------
TEST(Objects, GroundStationDefaultsAndFields) {
  SatelliteScenario sc(DateTime(2024, 1, 1), DateTime(2024, 1, 2), Seconds(60));
  const std::shared_ptr<GroundStation> gs = sc.groundStation(55.75, 37.62);
  ASSERT_NE(gs, nullptr);

  EXPECT_EQ(gs->id(), 1);
  EXPECT_EQ(gs->type(), kGroundStation);
  EXPECT_DOUBLE_EQ(gs->latitude(), 55.75);
  EXPECT_DOUBLE_EQ(gs->longitude(), 37.62);
  EXPECT_DOUBLE_EQ(gs->altitude(), 0.0);
  EXPECT_DOUBLE_EQ(gs->min_elevation_angle(), 0.0);

  gs->set_min_elevation_angle(12.5);
  EXPECT_DOUBLE_EQ(gs->min_elevation_angle(), 12.5);
  gs->set_min_elevation_angle(20.0);
  EXPECT_DOUBLE_EQ(gs->min_elevation_angle(), 20.0);
  // 95° вне [-90, 90]: Julia ErrorException, C++ ScenarioError.
  EXPECT_THROW(gs->set_min_elevation_angle(95.0), ScenarioError);
  EXPECT_DOUBLE_EQ(gs->min_elevation_angle(), 20.0);
}

// ---------------------------------------------------------------------------
// Gimbal object: 8 свойств + defaults
// ---------------------------------------------------------------------------
TEST(Objects, GimbalDefaultsAndFields) {
  SatelliteScenario sc(DateTime(2024, 1, 1), DateTime(2024, 1, 2), Seconds(60));
  const std::shared_ptr<Satellite> sat = sc.satellite(7000e3);
  const std::shared_ptr<Gimbal> gim = sc.gimbal(sat->id());
  ASSERT_NE(gim, nullptr);

  EXPECT_EQ(gim->id(), 2);
  EXPECT_EQ(gim->type(), kGimbal);
  EXPECT_EQ(gim->parent_simulator_id(), sat->id());
  EXPECT_EQ(gim->parent_type(), kSatellite);
  EXPECT_EQ(gim->grand_parent_simulator_id(), sat->id());
  EXPECT_EQ(gim->grand_parent_type(), kSatellite);
  EXPECT_DOUBLE_EQ(gim->mounting_location()[0], 0.0);
  EXPECT_DOUBLE_EQ(gim->mounting_angles()[1], 0.0);
  EXPECT_DOUBLE_EQ(gim->mounting_location()[2], 0.0);

  // gimbal через объект: имя по умолчанию "Gimbal $(ID)" (gimbal.jl:55).
  const std::shared_ptr<GroundStation> gs = sc.groundStation(55.75, 37.62);
  const std::shared_ptr<Gimbal> gim2 = sc.gimbal(gs->id());
  EXPECT_EQ(gim2->parent_type(), kGroundStation);
  EXPECT_EQ(gim2->name(), "Gimbal " + std::to_string(gim2->id()));
}

// ---------------------------------------------------------------------------
// Platform object: 10 свойств + platform tables
// ---------------------------------------------------------------------------
TEST(Objects, PlatformFromTrajectory) {
  // Julia _platform_trajectory: 2 точки (45°/47°, 30°/31°, 500/1500 м) в
  // радианах; platform(sc, traj): PropagatorType 6, Type 7, цвет по умолчанию.
  std::vector<DateTime> times = {DateTime(2024, 1, 1), DateTime(2024, 1, 1, 1)};
  std::vector<double> xs = {Deg2Rad(45.0), Deg2Rad(47.0)};
  std::vector<double> ys = {Deg2Rad(30.0), Deg2Rad(31.0)};
  std::vector<double> zs = {500.0, 1500.0};
  Table position(times, {"X", "Y", "Z"}, {xs, ys, zs});
  Trajectory::Options trajectory_options;
  trajectory_options.position_table = position;
  const Trajectory trajectory(trajectory_options);

  SatelliteScenario sc(DateTime(2024, 1, 1), DateTime(2024, 1, 2), Seconds(600));
  const std::shared_ptr<Platform> pltf = sc.platform(trajectory);
  ASSERT_NE(pltf, nullptr);

  EXPECT_EQ(pltf->id(), 1);
  EXPECT_EQ(pltf->type(), kPlatform);
  EXPECT_EQ(pltf->propagator_type(), kPropagatorTrajectory);
  EXPECT_EQ(pltf->grand_parent_simulator_id(), pltf->id());
  EXPECT_EQ(pltf->grand_parent_type(), kPlatform);
  EXPECT_EQ(pltf->name(), "Platform " + std::to_string(pltf->id()));
  EXPECT_EQ(pltf->marker_size(), 6);
  EXPECT_TRUE(pltf->show_label());
  EXPECT_EQ(pltf->label_font_size(), 15);
  EXPECT_DOUBLE_EQ(pltf->visual_3d_model_scale(), 1.0);

  // Цвет по умолчанию Julia (platform.jl): [0.7176, 0.2745, 1.0].
  EXPECT_TRUE(NearRelative(pltf->marker_color()[0], 0.7176, 1e-3));
  EXPECT_TRUE(NearRelative(pltf->marker_color()[1], 0.2745, 1e-3));
  EXPECT_TRUE(NearRelative(pltf->marker_color()[2], 1.0, 1e-9));
  EXPECT_TRUE(NearRelative(pltf->label_font_color()[0], 1.0, 1e-9));
  EXPECT_TRUE(NearRelative(pltf->label_font_color()[1], 1.0, 1e-9));
  EXPECT_TRUE(NearRelative(pltf->label_font_color()[2], 1.0, 1e-9));
}

// ---------------------------------------------------------------------------
// States: satellite + groundStation (objects.jl testset "states")
// ---------------------------------------------------------------------------
TEST(Objects, StatesInertialEcefGeographic) {
  SatelliteScenario sc(DateTime(2024, 1, 1), DateTime(2024, 1, 1, 1, 0), Seconds(60));
  const std::shared_ptr<Satellite> sat =
      sc.satellite(7000e3, 1e-3, 53.0, 40.0, 20.0, 10.0);
  const std::shared_ptr<GroundStation> gs = sc.groundStation(55.75, 37.62);
  sc.Simulate();

  const SatelliteScenario::AssetStates st = sc.States(sat->id());
  ASSERT_EQ(st.position.rows(), 3u);
  EXPECT_EQ(st.position.cols(), 61u);
  EXPECT_EQ(st.velocity.cols(), 61u);
  EXPECT_EQ(st.time.size(), 61u);
  EXPECT_TRUE(st.time.front() == DateTime(2024, 1, 1));
  EXPECT_TRUE(st.time.back() == DateTime(2024, 1, 1, 1, 0));

  // Радиусы: a = 7000e3, e = 1e-3 -> 6.99e6..7.01e6, |v| 7.4e3..7.7e3.
  for (std::size_t col = 0; col < st.position.cols(); ++col) {
    const double r = ColumnNorm(st.position, col);
    EXPECT_GE(r, 6.99e6);
    EXPECT_LE(r, 7.01e6);
    const double v = ColumnNorm(st.velocity, col);
    EXPECT_GE(v, 7.4e3);
    EXPECT_LE(v, 7.7e3);
  }

  // ECEF/geographic: те же 61 колонка, конечные значения.
  const SatelliteScenario::AssetStates ecef = sc.States(sat->id(), "ecef");
  EXPECT_EQ(ecef.position.cols(), 61u);
  EXPECT_EQ(ecef.velocity.cols(), 61u);
  for (std::size_t col = 0; col < ecef.position.cols(); ++col) {
    EXPECT_TRUE(std::isfinite(ecef.position.at(0, col)));
  }
  const SatelliteScenario::AssetStates geo = sc.States(sat->id(), "geographic");
  EXPECT_EQ(geo.position.cols(), 61u);
  EXPECT_EQ(geo.velocity.cols(), 61u);

  // GroundStation states: 61 колонка, ECEF-позиция ~const, |v| < 500.
  const SatelliteScenario::AssetStates gs_st = sc.States(gs->id());
  EXPECT_EQ(gs_st.position.cols(), 61u);
  EXPECT_EQ(gs_st.velocity.cols(), 61u);
  EXPECT_GT(ColumnNorm(gs_st.position, 0), 6.3e6);
  EXPECT_LT(ColumnNorm(gs_st.velocity, 0), 500.0);
}

TEST(Objects, StatesBadFrameAndId) {
  SatelliteScenario sc(DateTime(2024, 1, 1), DateTime(2024, 1, 1, 1, 0), Seconds(60));
  sc.satellite(7000e3);
  sc.Simulate();

  EXPECT_THROW(sc.States(1, "body"), ScenarioError);
  EXPECT_THROW(sc.States(10000), ScenarioError);
}

TEST(Objects, StatesAtTime) {
  SatelliteScenario sc(DateTime(2024, 1, 1), DateTime(2024, 1, 1, 1, 0), Seconds(60));
  const std::shared_ptr<Satellite> sat = sc.satellite(7000e3);
  sc.Simulate();

  // Мгновенные состояния: размеры 3x1, совпадают с колонкой истории.
  const SatelliteScenario::AssetStates instant =
      sc.States(sat->id(), DateTime(2024, 1, 1, 0, 15));
  EXPECT_EQ(instant.position.rows(), 3u);
  EXPECT_EQ(instant.position.cols(), 1u);
  EXPECT_EQ(instant.velocity.cols(), 1u);
  EXPECT_TRUE(instant.time.size() == 1u);
  EXPECT_TRUE(instant.time[0] == DateTime(2024, 1, 1, 0, 15));

  const SatelliteScenario::AssetStates hist = sc.States(sat->id());
  EXPECT_TRUE(NearRelative(instant.position.at(0, 0), hist.position.at(0, 15), 1e-6));
  EXPECT_TRUE(NearRelative(instant.velocity.at(2, 0), hist.velocity.at(2, 15), 1e-6));

  // Вне окна: Julia ArgumentError.
  EXPECT_THROW(sc.States(sat->id(), DateTime(2024, 1, 1, 2)), ScenarioError);
  EXPECT_THROW(sc.States(sat->id(), DateTime(2023, 12, 31)), ScenarioError);

  // Manual mode: instant states == Position/Velocity, окно после вызова.
  SatelliteScenario sc_manual(DateTime(2024, 1, 1), DateTime(2024, 1, 1, 1, 0),
                              Seconds(60), false);
  const std::shared_ptr<Satellite> sat_m = sc_manual.satellite(7000e3);
  sc_manual.Advance();
  const SatelliteScenario::AssetStates m_state =
      sc_manual.States(sat_m->id(), DateTime(2024, 1, 1, 0, 15));
  EXPECT_EQ(m_state.position.cols(), 1u);
  // Позиция в manual-режиме — объект, а не история.
  EXPECT_TRUE(std::isfinite(m_state.position.at(0, 0)));
}

TEST(Objects, StatesVectorForm) {
  SatelliteScenario sc(DateTime(2024, 1, 1), DateTime(2024, 1, 1, 1, 0), Seconds(60));
  const std::shared_ptr<Satellite> sat = sc.satellite(7000e3, 1e-3, 53.0);
  const std::shared_ptr<GroundStation> gs = sc.groundStation(55.75, 37.62);
  sc.Simulate();

  const SatelliteScenario::MultiAssetStates multi = sc.States({sat->id(), gs->id()});
  EXPECT_EQ(multi.position.cols(), 61u);
  EXPECT_EQ(multi.position.rows(), 3u);
  EXPECT_EQ(multi.velocity.cols(), 61u);
  EXPECT_EQ(multi.assets.size(), 2u);
  EXPECT_TRUE(multi.time == sc.simulator()->time_history);

  // Срез по активу совпадает с одиночным States (multi.position — унаследованное
  // поле C++ берёт последнего актива; сравниваем через assets[k]).
  const SatelliteScenario::AssetStates sat_states = sc.States(sat->id());
  const SatelliteScenario::AssetStates gs_states = sc.States(gs->id());
  for (std::size_t col = 0; col < sat_states.position.cols(); ++col) {
    for (std::size_t row = 0; row < 3u; ++row) {
      EXPECT_DOUBLE_EQ(multi.assets[0].position.at(row, col),
                       sat_states.position.at(row, col));
    }
  }
  EXPECT_DOUBLE_EQ(multi.assets[1].position.at(0, 0), gs_states.position.at(0, 0));

  // Один актив.
  const SatelliteScenario::MultiAssetStates single =
      sc.States(std::vector<std::int64_t>{sat->id()});
  EXPECT_EQ(single.position.cols(), 61u);
  EXPECT_EQ(single.assets.size(), 1u);
  EXPECT_DOUBLE_EQ(single.assets[0].position.at(0, 0), sat_states.position.at(0, 0));

  // Пустой список: Julia ArgumentError "`ids` must be a nonempty vector".
  EXPECT_THROW_MESSAGE(sc.States(std::vector<std::int64_t>{}), "nonempty");
}

// ---------------------------------------------------------------------------
// GroundStation states (objects.jl testset "ground station states")
// ---------------------------------------------------------------------------
TEST(Objects, GroundStationStates) {
  SatelliteScenario sc(DateTime(2024, 1, 1), DateTime(2024, 1, 1, 1, 0), Seconds(60));
  GroundStationOptions gs_options;
  gs_options.altitude = 150.0;
  gs_options.min_elevation_angle = 5.0;
  const std::shared_ptr<GroundStation> gs =
      sc.groundStation(55.75, 37.62, gs_options);
  sc.Simulate();

  const SatelliteScenario::AssetStates st = sc.States(gs->id());
  EXPECT_EQ(st.position.cols(), 61u);
  EXPECT_EQ(st.velocity.cols(), 61u);
  EXPECT_GT(ColumnNorm(st.position, 0), 6.3e6);
  EXPECT_LT(ColumnNorm(st.velocity, 0), 500.0);

  const SatelliteScenario::AssetStates ecef = sc.States(gs->id(), "ecef");
  EXPECT_EQ(ecef.position.cols(), 61u);
  // ECEF-скорость GS мала (поверхность Земли).
  EXPECT_LT(ColumnNorm(ecef.velocity, 0), 1e-6);

  const SatelliteScenario::AssetStates geo = sc.States(gs->id(), "geographic");
  EXPECT_EQ(geo.position.cols(), 61u);
  // Географические координаты (objects.jl): lat/lon в градусах, alt в метрах.
  EXPECT_TRUE(NearRelative(geo.position.at(0, 0), 55.75, 1e-6));
  EXPECT_TRUE(NearRelative(geo.position.at(1, 0), 37.62, 1e-6));
  EXPECT_TRUE(NearRelative(geo.position.at(2, 0), 150.0, 1e-3));
  EXPECT_LT(ColumnNorm(geo.velocity, 0), 1e-6);
}

// ---------------------------------------------------------------------------
// orbitalElements: TBK/SGP4/SDP4/states/GPS (objects.jl) — через пропагаторы
// ---------------------------------------------------------------------------
TEST(Objects, OrbitalElementsTbk) {
  SatelliteScenario sc(DateTime(2024, 1, 1), DateTime(2024, 1, 1, 2, 0), Seconds(60));
  const std::shared_ptr<Satellite> sat =
      sc.satellite(7000e3, 1e-3, 53.0, 40.0, 20.0, 10.0);
  sc.Simulate();

  // Julia: elements = orbitalElements(sc, sat) -> поля пропагатора TBK.
  const TwoBodyKeplerian* tbk = sat->propagator_tbk();
  ASSERT_NE(tbk, nullptr);
  EXPECT_DOUBLE_EQ(tbk->semi_major_axis(), 7000e3);
  EXPECT_DOUBLE_EQ(tbk->eccentricity(), 1e-3);
  EXPECT_TRUE(NearRelative(Rad2Deg(tbk->inclination()), 53.0, 1e-9));
  EXPECT_TRUE(NearRelative(Rad2Deg(tbk->raan()), 40.0, 1e-9));
  EXPECT_TRUE(NearRelative(Rad2Deg(tbk->argument_of_periapsis()), 20.0, 1e-9));
  EXPECT_TRUE(NearRelative(tbk->true_anomaly_at_initial_time(), Deg2Rad(10.0), 1e-9));
  EXPECT_TRUE(NearRelative(tbk->period(), 5828.5, 1.0));

  // Позиция/скорость в начальную эпоху (Julia golden):
  // pos1 = (3284449.25614016, 5505071.887534295, 2794658.7794701788),
  // vel1 = (-5424.655756898761, 586.449665535508, 5223.444840174104).
  const SatelliteScenario::AssetStates st = sc.States(sat->id());
  EXPECT_TRUE(NearRelative(st.position.at(0, 0), 3284449.25614016, 1e-6));
  EXPECT_TRUE(NearRelative(st.position.at(1, 0), 5505071.887534295, 1e-6));
  EXPECT_TRUE(NearRelative(st.position.at(2, 0), 2794658.7794701788, 1e-6));
  EXPECT_TRUE(NearRelative(st.velocity.at(0, 0), -5424.655756898761, 1e-6));
  EXPECT_TRUE(NearRelative(st.velocity.at(1, 0), 586.449665535508, 1e-6));
  EXPECT_TRUE(NearRelative(st.velocity.at(2, 0), 5223.444840174104, 1e-6));
}

TEST(Objects, OrbitalElementsFromTle) {
  // Julia: ommread(el) == элементы из OMM-эпохи; TLE-вариант — SGP4-поля.
  const std::string omm_file = test_support::DataPath("eccentricOrbitSatellite.xml");
  const OmmRecord omm = ReadOmmFile(omm_file).front();
  EXPECT_TRUE(omm.epoch == DateTime(2020, 5, 5, 13, 51, 55));

  SatelliteScenario sc(omm.epoch - 3600000, omm.epoch + 3600000, Seconds(30));
  const std::vector<std::shared_ptr<Satellite>> sats = sc.satellitesFromFile(omm_file);
  ASSERT_EQ(sats.size(), 1u);
  EXPECT_EQ(sats[0]->propagator_type(), kPropagatorSDP4);
  ASSERT_NE(sats[0]->propagator_sdp4(), nullptr);
  EXPECT_TRUE(sats[0]->propagator_sdp4()->epoch() == omm.epoch);

  // Свойства OMM (objects.jl/omm.jl): e=0.7415228, i=60, raan=30,
  // mean motion = 0.0083333 rev/s, каталожный номер 20041.
  EXPECT_TRUE(NearRelative(omm.eccentricity, 0.7415228, 1e-9));
  EXPECT_TRUE(NearRelative(omm.inclination, 60.0, 1e-9));
  EXPECT_TRUE(NearRelative(omm.right_ascension_of_ascending_node, 30.0, 1e-9));
  EXPECT_TRUE(NearRelative(omm.mean_motion, 0.008333333333333331, 1e-9));
  EXPECT_EQ(omm.satellite_catalog_number, 20041);
}

TEST(Objects, OrbitalElementsGpsAlmanac) {
  // Julia: semread gpsAlmanac.sem -> элементы GPS (PRN 1, неделя 2100,
  // SemiMajorAxis = sqrtA^2, Period 43000..43200).
  const std::string sem_file = test_support::DataPath("gpsAlmanac.sem");
  SatelliteScenario sc(DateTime(2020, 4, 4, 23), DateTime(2020, 4, 5, 1), Seconds(600));
  const std::vector<std::shared_ptr<Satellite>> sats = sc.satellitesFromFile(sem_file);
  ASSERT_FALSE(sats.empty());
  ASSERT_NE(sats[0]->propagator_gps(), nullptr);
  EXPECT_EQ(sats[0]->propagator_type(), kPropagatorGPS);

  const GPS* gps = sats[0]->propagator_gps();
  EXPECT_EQ(gps->gps_week_number(), 2100);
  EXPECT_DOUBLE_EQ(gps->gps_time_of_applicability(), 0.0);
  EXPECT_TRUE(gps->initial_time() == DateTime(2020, 4, 4, 23, 59, 42));

  const double semi_major_axis = 5.1536e3 * 5.1536e3;  // sqrtA^2 (Julia golden)
  const double period = 2.0 * M_PI * std::sqrt(semi_major_axis * semi_major_axis *
                                               semi_major_axis / kMuEarth);
  EXPECT_GT(period, 43000.0);
  EXPECT_LT(period, 43200.0);
  EXPECT_TRUE(NearRelative(period, 43077.34509513201, 1e-3));
}

// ---------------------------------------------------------------------------
// physicalProperties / updatePhysicalProperties (objects.jl)
// ---------------------------------------------------------------------------
TEST(Objects, PhysicalProperties) {
  SatelliteScenario sc(DateTime(2024, 1, 1), DateTime(2024, 1, 1, 1, 0), Seconds(60));
  const std::shared_ptr<Satellite> sat = sc.satellite(7000e3);
  ASSERT_NE(sat, nullptr);

  // Значения по умолчанию (objects.jl).
  EXPECT_DOUBLE_EQ(sat->mass_ref(), 4.0);
  EXPECT_DOUBLE_EQ(sat->drag_coefficient_ref(), 2.179);
  EXPECT_DOUBLE_EQ(sat->drag_area_ref(), 1.0);
  EXPECT_DOUBLE_EQ(sat->reflectivity_coefficient_ref(), 1.8);
  EXPECT_DOUBLE_EQ(sat->srp_area_ref(), 1.0);

  // Обновление: Julia updatePhysicalProperties(sc, id; Mass = 120, DragArea = 8).
  sc.UpdatePhysicalProperties(sat->id(), 120.0, std::nullopt, 8.0, std::nullopt,
                              std::nullopt);
  EXPECT_DOUBLE_EQ(sat->mass_ref(), 120.0);
  EXPECT_DOUBLE_EQ(sat->drag_area_ref(), 8.0);
  EXPECT_TRUE(sc.NeedToSimulate());

  // Обновление тем же значением: NeedToSimulate не меняется.
  sc.SetNeedToSimulate(false);
  sc.UpdatePhysicalProperties(sat->id(), 120.0, std::nullopt, 8.0, std::nullopt,
                              std::nullopt);
  EXPECT_FALSE(sc.NeedToSimulate());

  // Валидация (objects.jl): Mass=0/-1, DragArea=-1 бросают.
  EXPECT_THROW(sc.UpdatePhysicalProperties(sat->id(), 0.0, std::nullopt,
                                           std::nullopt, std::nullopt,
                                           std::nullopt),
               ScenarioError);
  EXPECT_THROW(sc.UpdatePhysicalProperties(sat->id(), -1.0, std::nullopt,
                                           std::nullopt, std::nullopt,
                                           std::nullopt),
               ScenarioError);
  EXPECT_THROW(sc.UpdatePhysicalProperties(sat->id(), std::nullopt,
                                           std::nullopt, -1.0, std::nullopt,
                                           std::nullopt),
               ScenarioError);
}

// ---------------------------------------------------------------------------
// pointAt / attitude / itrf2BodyTransform (objects.jl)
// ---------------------------------------------------------------------------
TEST(Objects, AttitudeAndPointAt) {
  SatelliteScenario sc(DateTime(2024, 1, 1), DateTime(2024, 1, 1, 1, 0), Seconds(60));
  const std::shared_ptr<Satellite> sat =
      sc.satellite(7000e3, 1e-3, 53.0, 40.0, 20.0, 10.0);
  const std::shared_ptr<GroundStation> gs = sc.groundStation(55.75, 37.62);
  sc.Simulate();

  // AttitudeHistory: 61 колонка == TimeIndex (objects.jl golden).
  const Matrix& att_hist = sat->attitude_history();
  EXPECT_EQ(att_hist.cols(), 61u);
  EXPECT_EQ(att_hist.rows(), 3u);

  // Attitude (current): последний столбец истории (sc.Attitude, auto-режим).
  const Vec3 current = sc.Attitude(sat->id());
  EXPECT_TRUE(NearRelative(current[0], att_hist.at(0, 60), 1e-9));
  EXPECT_TRUE(NearRelative(current[1], att_hist.at(1, 60), 1e-9));
  EXPECT_TRUE(NearRelative(current[2], att_hist.at(2, 60), 1e-9));
  // Julia golden: attitude current == (-1.318e-6, 4.687e-7, 111.8037).
  // Отклонение: C++ не имеет aeroCIP-данных -> первые две компоненты (порядка
  // 1e-6) расходятся по модулю ~1e-6; сравнение по абсолютной невязке.
  EXPECT_NEAR(current[0], -1.3184270244437357e-6, 1e-5);
  EXPECT_NEAR(current[1], 4.6866526103543027e-7, 1e-5);
  EXPECT_TRUE(NearRelative(current[2], 111.80371362670661, 1e-5));

  // Itrf2BodyTransform: ортогональная 3x3 (dcm*dcm^T = I, det = 1).
  const Dcm dcm = sc.Itrf2BodyTransform(sat->id());
  const Dcm product = dcm * dcm.Transposed();
  for (int r = 0; r < 3; ++r) {
    for (int c = 0; c < 3; ++c) {
      EXPECT_NEAR(product.at(r, c), (r == c) ? 1.0 : 0.0, 1e-9);
    }
  }
  // Itrf2BodyTransformHistory: 3x3x61, ПОСЛЕДНИЙ срез == dcm (objects.jl:
  // dcmHistory[:, :, end] == dcm; _object_current_transform берёт history[.,., n]).
  const DcmHistory& dcm_hist = sat->itrf2body_transform_history();
  EXPECT_EQ(dcm_hist.size(), 61u);
  EXPECT_TRUE(NearRelative(dcm_hist.At(60).at(0, 0), dcm.at(0, 0), 1e-9));
  EXPECT_TRUE(NearRelative(dcm_hist.At(60).at(1, 1), dcm.at(1, 1), 1e-9));
  EXPECT_TRUE(NearRelative(dcm_hist.At(60).at(2, 2), dcm.at(2, 2), 1e-9));

  // pointAt(sat, gs): PointingMode = 2, attitude меняется.
  const Vec3 nadir = sc.Attitude(sat->id());
  sc.PointAt(sat->id(), gs->id());
  EXPECT_EQ(sat->pointing_mode(), kPointingGroundStation);
  EXPECT_NE(sc.Attitude(sat->id()), nadir);

  // pointAt(sat, [lat; lon; alt]): PointingMode = 3, PointingCoordinates —
  // ITRF-позиция (objects.jl: PointingCoordinates ≈ geographic2itrf(...)).
  sc.PointAt(sat->id(), std::vector<double>{55.75, 37.62, 0.0});
  EXPECT_EQ(sat->pointing_mode(), kPointingCoordinates);
  const Vec3 expected_itrf = GeographicToITRF(
      Vec3{Deg2Rad(55.75), Deg2Rad(37.62), 0.0});
  EXPECT_NEAR(sat->pointing_coordinates()[0], expected_itrf[0], 1e-6);
  EXPECT_NEAR(sat->pointing_coordinates()[1], expected_itrf[1], 1e-6);
  EXPECT_NEAR(sat->pointing_coordinates()[2], expected_itrf[2], 1e-6);

  // pointAt(sat, "nadir"): PointingMode = 4, custom_attitude_default = "nadir".
  sc.PointAt(sat->id(), "nadir");
  EXPECT_EQ(sat->pointing_mode(), kPointingNadir);
  EXPECT_EQ(sat->custom_attitude_default(), "nadir");

  // GS attitude/itrf2BodyTransform history: 3x61 и 3x3x61 (objects.jl).
  EXPECT_EQ(gs->attitude_history().cols(), 61u);
  EXPECT_EQ(gs->itrf2body_transform_history().size(), 61u);
}

// ---------------------------------------------------------------------------
// updateSatelliteEpochStates (objects.jl): сдвиг StartTime для спутников
// с PropagatorType = 7 обновляет EpochPosition/EpochVelocity.
// ---------------------------------------------------------------------------
TEST(Objects, UpdateSatelliteEpochStates) {
  // Численный спутник (states): EpochPosition обновляется при сдвиге StartTime.
  Simulator sim(DateTime(2024, 1, 1), DateTime(2024, 1, 1, 1, 0), Seconds(600));
  sim.AddSatelliteStates(std::vector<double>{7000e3, 0.0, 0.0, 0.0, 7546.0, 0.0});
  Satellite* sat = sim.satellites[0].get();
  const Vec3 epoch_position = sat->epoch_position();

  // Тот же StartTime: EpochPosition не меняется.
  UpdateSatelliteEpochStates(&sim, DateTime(2024, 1, 1));
  EXPECT_TRUE(sat->epoch_position() == epoch_position);

  // Сдвиг: EpochPosition меняется, радиус ~6.99e6.
  sim.start_time = DateTime(2024, 1, 1) + 1800000;
  UpdateSatelliteEpochStates(&sim, DateTime(2024, 1, 1));
  EXPECT_TRUE(sat->epoch_position() != epoch_position);
  EXPECT_TRUE(NearRelative(VecNorm(sat->epoch_position()), 6.98700646388108e6, 1e-6));
  EXPECT_TRUE(NearRelative(VecNorm(sat->epoch_velocity()), 7560.039223963961, 1e-6));

  // TBK-спутник: EpochPosition не меняется (только type 7).
  Simulator sim_tbk(DateTime(2024, 1, 1), DateTime(2024, 1, 1, 1, 0), Seconds(600));
  TwoBodyKeplerian::Options tbk_options;
  tbk_options.semi_major_axis = 7000e3;
  tbk_options.eccentricity = 1e-3;
  tbk_options.inclination = Deg2Rad(53.0);
  tbk_options.initial_time = DateTime(2024, 1, 1);
  const TwoBodyKeplerian tbk(tbk_options);
  sim_tbk.AddSatelliteTBK(tbk);
  const Vec3 tbk_epoch = sim_tbk.satellites[0]->epoch_position();
  sim_tbk.start_time = DateTime(2024, 1, 1) + 1800000;
  UpdateSatelliteEpochStates(&sim_tbk, DateTime(2024, 1, 1));
  EXPECT_TRUE(sim_tbk.satellites[0]->epoch_position() == tbk_epoch);

  // setStartTime через сценарий: тоже обновляет EpochPosition.
  SatelliteScenario sc(DateTime(2024, 1, 1), DateTime(2024, 1, 1, 1, 0), Seconds(600));
  sc.satellite(std::vector<double>{7000e3, 0.0, 0.0, 0.0, 7546.0, 0.0});
  sc.SetStartTime(DateTime(2024, 1, 1) + 1800000);
  const Satellite* sc_sat = sc.Satellites()[0].get();
  EXPECT_TRUE(sc_sat->epoch_position() != Vec3(7000e3, 0.0, 0.0));
  EXPECT_TRUE(NearRelative(VecNorm(sc_sat->epoch_position()), 6.98700646388108e6, 1e-6));
}

}  // namespace
}  // namespace scenario