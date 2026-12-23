// Тесты фабрик groundStation/physicalProperties/walkerDelta/walkerStar +
// защита фабрик и default-times — перенос
// test/test_core/test_satellite_scenario/test_satellite_scenario_combinations.jl.
//
// Отклонения (документированы в Julia-тестах и в шапках C++):
// - Julia `physicalProperties` возвращает NamedTuple; C++ —
//   PhysicalPropertiesSnapshot (те же 5 полей).
// - Julia walker kwargs (RAAN/ArgumentOfLatitude) -> позиционные параметры
//   C++ WalkerDelta/WalkerStar.
// - Julia Name-опция walker'ов не поддерживается (Name = "w") — в C++ опций
//   нет; проверка опущена (только в Julia-тестах).
// - Julia Hours/Days/Minute -> C++ арифметика int64 мс (time.h).
#include <cmath>
#include <limits>
#include <string>
#include <vector>

#include "gtest/gtest.h"

#include "scenario/core/constants.h"
#include "scenario/core/linalg.h"
#include "scenario/core/time.h"
#include "scenario/objects/ground_station.h"
#include "scenario/objects/options.h"
#include "scenario/objects/satellite.h"
#include "scenario/satellite_scenario.h"
#include "test_support.h"

namespace scenario {
namespace {

using test_support::NearRelative;
using test_support::RgbOf;

// Час/сутки в миллисекундах (аналоги Julia Hour/Day).
constexpr std::int64_t kHourMs = 3600000;
constexpr std::int64_t kDayMs = 86400000;

// SatelliteOptions с эпохой (Julia Epoch-опция фабрик satellite).
SatelliteOptions WithEpochOption(const DateTime& epoch) {
  SatelliteOptions options;
  options.epoch = epoch;
  return options;
}

// ---------------------------------------------------------------------------
// groundStation factory (combinations.jl:11-58).
// ---------------------------------------------------------------------------
TEST(ScenarioGroundStation, Factory) {
  SatelliteScenario sc(DateTime(2024, 1, 1), DateTime(2024, 1, 1, 1, 0), Seconds(60));
  GroundStationOptions options;
  options.altitude = 150.0;
  options.min_elevation_angle = 5.0;
  const std::shared_ptr<GroundStation> gs = sc.groundStation(55.75, 37.62, options);
  ASSERT_NE(gs, nullptr);
  EXPECT_EQ(gs->id(), 1);
  EXPECT_EQ(sc.GroundStations()[0].get(), gs.get());
  EXPECT_DOUBLE_EQ(gs->latitude(), 55.75);
  EXPECT_DOUBLE_EQ(gs->longitude(), 37.62);
  EXPECT_DOUBLE_EQ(gs->altitude(), 150.0);
  EXPECT_DOUBLE_EQ(gs->min_elevation_angle(), 5.0);
  EXPECT_TRUE(sc.NeedToSimulate());

  // Значения по умолчанию (objects.jl: 42.3001, -71.3504, 0, 0) — Julia
  // groundStation(sc) без координат; C++-перегрузка groundStation(options).
  SatelliteScenario sc_def(DateTime(2024, 1, 1), DateTime(2024, 1, 1, 1, 0),
                           Seconds(60));
  sc_def.groundStation();
  const std::shared_ptr<GroundStation> gs_def = sc_def.GroundStations()[0];
  EXPECT_DOUBLE_EQ(gs_def->latitude(), 42.3001);
  EXPECT_DOUBLE_EQ(gs_def->longitude(), -71.3504);
  EXPECT_DOUBLE_EQ(gs_def->altitude(), 0.0);
  EXPECT_DOUBLE_EQ(gs_def->min_elevation_angle(), 0.0);

  // Валидация координат (groundStation.jl:19-27).
  EXPECT_THROW(sc.groundStation(95.0, 37.62), ScenarioError);
  EXPECT_THROW(sc.groundStation(55.75, 200.0), ScenarioError);
  GroundStationOptions bad_altitude;
  bad_altitude.altitude = std::numeric_limits<double>::quiet_NaN();
  EXPECT_THROW(sc.groundStation(55.75, 37.62, bad_altitude), ScenarioError);
  GroundStationOptions bad_elevation;
  bad_elevation.min_elevation_angle = 120.0;
  EXPECT_THROW(sc.groundStation(55.75, 37.62, bad_elevation), ScenarioError);

  // Визуальные опции (objects.jl:26-35).
  GroundStationOptions visual;
  visual.name = "gs";
  visual.marker_color = RgbOf(0.0, 0.5, 1.0);
  visual.marker_size = 12.0;
  visual.show_label = false;
  visual.label_font_color = RgbOf(1.0, 0.0, 0.0);
  visual.label_font_size = 20.0;
  const std::shared_ptr<GroundStation> gs_visual =
      sc.groundStation(55.75, 37.62, visual);
  EXPECT_EQ(gs_visual->name(), "gs");
  EXPECT_NEAR(gs_visual->marker_color()[0], 0.0, 1e-12);
  EXPECT_NEAR(gs_visual->marker_color()[1], 0.5, 1e-12);
  EXPECT_NEAR(gs_visual->marker_color()[2], 1.0, 1e-12);
  EXPECT_DOUBLE_EQ(gs_visual->marker_size(), 12.0);
  EXPECT_FALSE(gs_visual->show_label());
  EXPECT_NEAR(gs_visual->label_font_color()[0], 1.0, 1e-12);
  EXPECT_DOUBLE_EQ(gs_visual->label_font_size(), 20.0);
  EXPECT_TRUE(gs_visual->coordinate_axes().visibility_mode() == "auto");
}

// ---------------------------------------------------------------------------
// physicalProperties / updatePhysicalProperties (combinations.jl:60-104).
// ---------------------------------------------------------------------------
TEST(ScenarioGroundStation, PhysicalProperties) {
  SatelliteScenario sc(DateTime(2024, 1, 1), DateTime(2024, 1, 1, 1, 0), Seconds(60));
  SatelliteOptions options;
  options.mass = 50.0;
  options.drag_area = 2.0;
  const std::shared_ptr<Satellite> sat =
      sc.satellite(7000e3, 1e-3, 53.0, 40.0, 20.0, 10.0, options);

  const SatelliteScenario::PhysicalPropertiesSnapshot props =
      sc.PhysicalProperties(sat->id());
  EXPECT_DOUBLE_EQ(props.mass, 50.0);
  EXPECT_DOUBLE_EQ(props.drag_coefficient, 2.179);
  EXPECT_DOUBLE_EQ(props.drag_area, 2.0);
  EXPECT_DOUBLE_EQ(props.reflectivity_coefficient, 1.8);
  EXPECT_DOUBLE_EQ(props.srp_area, 1.0);

  sc.SetNeedToSimulate(false);
  EXPECT_FALSE(sc.NeedToSimulate());

  const SatelliteScenario::PhysicalPropertiesSnapshot updated =
      sc.UpdatePhysicalProperties(sat->id(), 100.0, std::nullopt, std::nullopt,
                                  std::nullopt, std::nullopt);
  EXPECT_DOUBLE_EQ(updated.mass, 100.0);
  EXPECT_DOUBLE_EQ(updated.drag_area, 2.0);
  EXPECT_TRUE(sc.NeedToSimulate());

  sc.SetNeedToSimulate(false);
  sc.UpdatePhysicalProperties(sat->id(), 100.0, std::nullopt, std::nullopt,
                              std::nullopt, std::nullopt);
  EXPECT_FALSE(sc.NeedToSimulate());

  // Валидация: Mass < 0, неизвестное свойство, тип.
  EXPECT_THROW(sc.UpdatePhysicalProperties(sat->id(), -1.0, std::nullopt,
                                           std::nullopt, std::nullopt,
                                           std::nullopt),
               ScenarioError);

  // Только спутники (objects.jl:401-404).
  const std::shared_ptr<GroundStation> gs = sc.groundStation(55.75, 37.62);
  EXPECT_THROW(sc.PhysicalProperties(gs->id()), ScenarioError);
  EXPECT_THROW(sc.UpdatePhysicalProperties(gs->id(), 1.0, std::nullopt,
                                           std::nullopt, std::nullopt,
                                           std::nullopt),
               ScenarioError);
}

// ---------------------------------------------------------------------------
// walkerDelta (combinations.jl:106-157).
// ---------------------------------------------------------------------------
TEST(ScenarioGroundStation, WalkerDelta) {
  SatelliteScenario sc(DateTime(2024, 1, 1), DateTime(2024, 1, 1, 1, 0), Seconds(60));
  const std::vector<std::shared_ptr<Satellite>> ids = sc.WalkerDelta(7000e3, 53.0, 12, 3, 1);
  EXPECT_EQ(ids.size(), 12u);
  EXPECT_EQ(sc.Satellites().size(), 12u);

  std::vector<double> raan;
  std::vector<double> nu;
  std::vector<double> inc;
  for (const std::shared_ptr<Satellite>& sat : sc.Satellites()) {
    raan.push_back(Rad2Deg(sat->propagator_tbk()->raan()));
    nu.push_back(Rad2Deg(sat->propagator_tbk()->true_anomaly_at_initial_time()));
    inc.push_back(Rad2Deg(sat->propagator_tbk()->inclination()));
  }
  for (int i = 0; i < 12; ++i) {
    const int plane = i / 4;
    EXPECT_TRUE(NearRelative(raan[i], 120.0 * plane, 1e-9));
    EXPECT_TRUE(NearRelative(inc[i], 53.0, 1e-9));
    EXPECT_DOUBLE_EQ(sc.Satellites()[i]->propagator_tbk()->semi_major_axis(), 7000e3);
    EXPECT_DOUBLE_EQ(sc.Satellites()[i]->propagator_tbk()->eccentricity(), 0.0);
  }
  EXPECT_NEAR(nu[0], 0.0, 1e-9);
  EXPECT_NEAR(nu[1], 90.0, 1e-9);
  EXPECT_NEAR(nu[2], 180.0, 1e-9);
  EXPECT_NEAR(nu[3], 270.0, 1e-9);
  EXPECT_NEAR(nu[4], 30.0, 1e-9);
  EXPECT_NEAR(nu[8], 60.0, 1e-9);

  // Смещение RAAN/ArgumentOfLatitude (combinations.jl:147-152).
  const std::vector<std::shared_ptr<Satellite>> ids_off =
      sc.WalkerDelta(7000e3, 45.0, 4, 2, 1, 10.0, 5.0);
  EXPECT_EQ(ids_off.size(), 4u);
  const std::vector<double> raan_off = {
      Rad2Deg(sc.Satellites()[12]->propagator_tbk()->raan()),
      Rad2Deg(sc.Satellites()[13]->propagator_tbk()->raan()),
      Rad2Deg(sc.Satellites()[14]->propagator_tbk()->raan()),
      Rad2Deg(sc.Satellites()[15]->propagator_tbk()->raan())};
  EXPECT_NEAR(raan_off[0], 10.0, 1e-9);
  EXPECT_NEAR(raan_off[1], 10.0, 1e-9);
  EXPECT_NEAR(raan_off[2], 190.0, 1e-9);
  EXPECT_NEAR(raan_off[3], 190.0, 1e-9);
  EXPECT_NEAR(Rad2Deg(sc.Satellites()[12]->propagator_tbk()->true_anomaly_at_initial_time()),
              5.0, 1e-9);

  // Валидация (combinations.jl:154-157).
  EXPECT_THROW(sc.WalkerDelta(7000e3, 53.0, 12, 5, 1), ScenarioError);  // T % P != 0
  EXPECT_THROW(sc.WalkerDelta(7000e3, 53.0, 12, 3, 3), ScenarioError);  // F >= P
  EXPECT_THROW(sc.WalkerDelta(7000e3, 53.0, 12, 0, 1), ScenarioError);  // P = 0
  EXPECT_THROW(sc.WalkerDelta(7000e3, 53.0, 0, 1, 0), ScenarioError);   // T = 0
  EXPECT_THROW(sc.WalkerDelta(6000e3, 53.0, 12, 3, 1), ScenarioError);  // r < R_E
  EXPECT_THROW(sc.WalkerDelta(std::numeric_limits<double>::quiet_NaN(), 53.0, 12, 3, 1),
               ScenarioError);
  EXPECT_THROW(sc.WalkerDelta(7000e3, std::numeric_limits<double>::quiet_NaN(), 12, 3, 1),
               ScenarioError);
}

// ---------------------------------------------------------------------------
// walkerStar (combinations.jl:159-207). raanSpread = 180 (см. Julia).
// ---------------------------------------------------------------------------
TEST(ScenarioGroundStation, WalkerStar) {
  SatelliteScenario sc(DateTime(2024, 1, 1), DateTime(2024, 1, 1, 1, 0), Seconds(60));
  const std::vector<std::shared_ptr<Satellite>> ids = sc.WalkerStar(7000e3, 53.0, 12, 3, 1);
  EXPECT_EQ(ids.size(), 12u);
  EXPECT_EQ(sc.Satellites().size(), 12u);

  for (int i = 0; i < 12; ++i) {
    const int plane = i / 4;
    EXPECT_TRUE(NearRelative(Rad2Deg(sc.Satellites()[i]->propagator_tbk()->raan()),
                             60.0 * plane, 1e-9));
    EXPECT_TRUE(NearRelative(Rad2Deg(sc.Satellites()[i]->propagator_tbk()->inclination()),
                             53.0, 1e-9));
  }

  const std::vector<std::shared_ptr<Satellite>> ids_off =
      sc.WalkerStar(7000e3, 45.0, 4, 2, 1, 10.0, 5.0);
  EXPECT_EQ(ids_off.size(), 4u);
  EXPECT_NEAR(Rad2Deg(sc.Satellites()[12]->propagator_tbk()->raan()), 10.0, 1e-9);
  EXPECT_NEAR(Rad2Deg(sc.Satellites()[13]->propagator_tbk()->raan()), 10.0, 1e-9);
  EXPECT_NEAR(Rad2Deg(sc.Satellites()[14]->propagator_tbk()->raan()), 100.0, 1e-9);
  EXPECT_NEAR(Rad2Deg(sc.Satellites()[15]->propagator_tbk()->raan()), 100.0, 1e-9);

  EXPECT_THROW(sc.WalkerStar(7000e3, 53.0, 12, 5, 1), ScenarioError);
  EXPECT_THROW(sc.WalkerStar(7000e3, 53.0, 12, 3, 3), ScenarioError);
  EXPECT_THROW(sc.WalkerStar(7000e3, 53.0, 12, 0, 1), ScenarioError);
  EXPECT_THROW(sc.WalkerStar(7000e3, 53.0, 0, 1, 0), ScenarioError);
  EXPECT_THROW(sc.WalkerStar(6000e3, 53.0, 12, 3, 1), ScenarioError);
}

// ---------------------------------------------------------------------------
// Защита фабрик во время симуляции + default times (combinations.jl:209-282).
// ---------------------------------------------------------------------------
TEST(ScenarioGroundStation, FactoryGuardsAndDefaultTimes) {
  SatelliteScenario sc(DateTime(2024, 1, 1), DateTime(2024, 1, 1, 1, 0), Seconds(120),
                       false);
  sc.satellite(7000e3, 1e-3, 53.0, 40.0, 20.0, 10.0);
  GroundStationOptions gs_options;
  gs_options.altitude = 150.0;
  gs_options.min_elevation_angle = 5.0;
  sc.groundStation(55.75, 37.62, gs_options);
  sc.Advance();
  EXPECT_EQ(sc.SimulationStatus(), ScenarioSimulationStatus::kInProgress);

  // Добавление во время симуляции запрещено.
  EXPECT_THROW(sc.satellite(8000e3), ScenarioError);
  EXPECT_THROW(sc.groundStation(55.75, 37.62), ScenarioError);
  EXPECT_THROW(sc.WalkerDelta(7000e3, 53.0, 4, 2, 1), ScenarioError);
  EXPECT_THROW(sc.UpdatePhysicalProperties(1, 10.0, std::nullopt, std::nullopt,
                                           std::nullopt, std::nullopt),
               ScenarioError);

  sc.Restart();
  EXPECT_NE(sc.satellite(7000e3), nullptr);

  // Default times: эпоха -> окно 1000*периода, sample = период/99.
  SatelliteScenario sc_def;
  EXPECT_TRUE(sc_def.UsingDefaultTimes());
  EXPECT_FALSE(sc_def.EarliestProvidedEpoch().has_value());
  EXPECT_TRUE(sc_def.StartTime() == sc_def.StopTime());

  const DateTime epoch = sc_def.StartTime() - 2 * kHourMs;
  const double period7000 = 2.0 * M_PI * std::sqrt(7000.0e3 * 7000.0e3 * 7000.0e3 /
                                                   kMuEarth);
  sc_def.satellite(7000e3, 0.0, 53.0, 0.0, 0.0, 0.0, WithEpochOption(epoch));
  EXPECT_TRUE(sc_def.StartTime() == epoch);
  EXPECT_TRUE(sc_def.EarliestProvidedEpoch() == epoch);
  EXPECT_TRUE(sc_def.UsingDefaultTimes());
  // Julia: Dates.value(StopTime - epoch) ≈ 1000*period, SampleTime ≈ 1000*period/99
  // (атol 1000 мс). C++ SampleTime — мс.
  const std::int64_t stop_delta_ms = sc_def.StopTime() - epoch;
  EXPECT_NEAR(static_cast<double>(stop_delta_ms), 1000.0 * period7000, 1000.0);
  EXPECT_NEAR(static_cast<double>(sc_def.SampleTime()), 1000.0 * period7000 / 99.0,
              1000.0);

  // Явное окно: Epoch внутри/вне окна.
  const DateTime start0 = DateTime(2024, 1, 1);
  SatelliteScenario sc_explicit(start0, start0 + kDayMs, Seconds(60));
  sc_explicit.satellite(7000e3, 0.0, 53.0, 0.0, 0.0, 0.0,
                        WithEpochOption(start0 + kHourMs));
  EXPECT_TRUE(sc_explicit.StartTime() == start0);
  EXPECT_TRUE(sc_explicit.StopTime() == start0 + kDayMs);
  EXPECT_EQ(sc_explicit.SampleTime(), Seconds(60));
  EXPECT_FALSE(sc_explicit.EarliestProvidedEpoch().has_value());
  EXPECT_THROW(sc_explicit.satellite(7000e3, 0.0, 53.0, 0.0, 0.0, 0.0,
                                     WithEpochOption(start0 - 2 * kHourMs)),
               ScenarioError);
  EXPECT_THROW(sc_explicit.satellite(7000e3, 0.0, 53.0, 0.0, 0.0, 0.0,
                                     WithEpochOption(start0 + 2 * kDayMs)),
               ScenarioError);

  // setStartTime: UsingDefaultTimes -> false.
  sc_def.SetStartTime(epoch);
  EXPECT_FALSE(sc_def.UsingDefaultTimes());
  EXPECT_TRUE(sc_def.StartTime() == epoch);
  EXPECT_THROW(sc_def.satellite(9000e3, 0.0, 53.0, 0.0, 0.0, 0.0,
                                WithEpochOption(epoch - kHourMs)),
               ScenarioError);
}

// ---------------------------------------------------------------------------
// Фабрика + пакетная симуляция (combinations.jl:284-326).
// ---------------------------------------------------------------------------
TEST(ScenarioGroundStation, FactoryScenarioSimulation) {
  SatelliteScenario sc_batch(DateTime(2024, 1, 1), DateTime(2024, 1, 1, 1, 0),
                             Seconds(120));
  sc_batch.satellite(7000e3, 1e-3, 53.0, 40.0, 20.0, 10.0);
  GroundStationOptions gs_options;
  gs_options.altitude = 150.0;
  gs_options.min_elevation_angle = 5.0;
  sc_batch.groundStation(55.75, 37.62, gs_options);
  sc_batch.Simulate();
  const std::size_t n = sc_batch.simulator()->num_time_samples;
  EXPECT_GT(n, 1u);

  EXPECT_EQ(sc_batch.simulator()->num_satellites, 1);
  EXPECT_EQ(sc_batch.simulator()->num_ground_stations, 1);
  EXPECT_EQ(sc_batch.Satellites()[0]->position_history().cols(), n);
  EXPECT_NEAR(test_support::ColumnNorm(sc_batch.Satellites()[0]->position_history(),
                                       n - 1),
              7000e3, 7000e3 * 5e-3);

  SatelliteScenario sc_step(DateTime(2024, 1, 1), DateTime(2024, 1, 1, 1, 0),
                            Seconds(120), false);
  sc_step.satellite(7000e3, 1e-3, 53.0, 40.0, 20.0, 10.0);
  sc_step.groundStation(55.75, 37.62, gs_options);
  while (sc_step.Advance()) {
  }
  EXPECT_EQ(sc_step.simulator()->time_index, n);
  EXPECT_EQ(sc_step.Satellites()[0]->position_history().cols(), n);
  EXPECT_EQ(sc_step.GroundStations()[0]->position_history().cols(), n);
}

}  // namespace
}  // namespace scenario