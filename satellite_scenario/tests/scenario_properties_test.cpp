// Тесты свойств и конфигурации сценария: SimulationStatus/SimulationTime,
// NeedToSimulate/AutoSimulate, centralBodyOptions, validateAtmosFlags,
// numericalPropagator (+валидация) — тестсеты "properties"/"centralBodyOptions"/
// "validateAtmosFlags"/"numericalPropagator" из
// test/test_core/test_satellite_scenario/test_satellite_scenario.jl.
//
// ЗАМЕТКИ о переносе:
// * Julia MethodError на строковые аргументы centralBodyOptions/
//   numericalPropagator (переполнение сигнатур) в C++ выражается несовпадением
//   перегрузки: проверяется броском ScenarioError там, где C++ валидирует
//   тип-адаптер, и игнорируется для невалидных типов (компилятор отбирает
//   перегрузку; в Julia это MethodError — статическая проверка не нужна).
// * Julia `AutoSimulate(sc, true) === sc` (возврат сценария) — в C++ void.
// * `sc.Simulator.NeedToSimulate = false` в Julia — поле; C++ — геттер.
// * `options2 === sc.NumericalPropagatorOptions` — в C++ возвращается
//   константная ссылка на хранящееся значение; сравнение по значению.
// * Julia centralBodyOptions валидирует путь EOP-файла только для Earth +
//   UseEarthOrientationParameters; C++ PathCheck = файл существует.
#include <string>
#include <vector>

#include "gtest/gtest.h"

#include "scenario/core/time.h"
#include "scenario/simulator.h"
#include "scenario/satellite_scenario.h"

#include "test_support.h"

namespace scenario {
namespace {

// ---------------------------------------------------------------------------
// testset "test SatelliteScenario properties"
// ---------------------------------------------------------------------------
TEST(ScenarioProperties, ManualMode) {
  SatelliteScenario sc(DateTime(2024, 1, 1), DateTime(2024, 1, 2), Seconds(60), false);

  EXPECT_EQ(sc.SimulationStatus(), ScenarioSimulationStatus::kNotStarted);
  EXPECT_TRUE(sc.SimulationTime() == sc.StartTime());
}

TEST(ScenarioProperties, AutoModeThrows) {
  const SatelliteScenario sc_auto(DateTime(2024, 1, 1), DateTime(2024, 1, 2),
                                  Seconds(60));
  EXPECT_THROW(sc_auto.SimulationStatus(), ScenarioError);
  EXPECT_THROW(sc_auto.SimulationTime(), ScenarioError);
}

TEST(ScenarioProperties, NeedToSimulateAndAutoSimulate) {
  SatelliteScenario sc(DateTime(2024, 1, 1), DateTime(2024, 1, 2), Seconds(60), false);
  sc.SetNeedToSimulate(false);
  EXPECT_FALSE(sc.NeedToSimulate());
  EXPECT_FALSE(sc.simulator()->need_to_simulate);
  sc.SetNeedToSimulate(true);
  EXPECT_TRUE(sc.NeedToSimulate());

  sc.Advance();
  EXPECT_EQ(sc.SimulationStatus(), ScenarioSimulationStatus::kInProgress);

  // AutoSimulate(sc, true): сброс состояния ( Julia: SimulationStatus 0,
  // _SimulationTime == StartTime).
  sc.SetAutoSimulate(true);
  EXPECT_EQ(sc.simulator()->simulation_mode, kModeAuto);
  EXPECT_EQ(sc.simulator()->simulation_status, kStatusNotStarted);
  EXPECT_TRUE(sc.SimulationTimeValue() == DateTime(2024, 1, 1));

  sc.SetAutoSimulate(false);
  EXPECT_EQ(sc.simulator()->simulation_mode, kModeManual);
}

// ---------------------------------------------------------------------------
// testset "test SatelliteScenario centralBodyOptions"
// ---------------------------------------------------------------------------
TEST(ScenarioProperties, CentralBodyOptionsDefaults) {
  SatelliteScenario sc(DateTime(2024, 1, 1), DateTime(2024, 1, 2), Seconds(60));
  const CentralBodyOptions* opts = sc.central_body_options_obj();
  EXPECT_EQ(opts->central_body(), "Earth");
  EXPECT_FALSE(opts->use_earth_orientation_parameters());
  EXPECT_EQ(opts->earth_orientation_parameter_file(), "aeroiersdata.jld2");
  EXPECT_FALSE(sc.simulator()->use_earth_orientation_parameters);
}

TEST(ScenarioProperties, CentralBodyOptionsSetters) {
  SatelliteScenario sc(DateTime(2024, 1, 1), DateTime(2024, 1, 2), Seconds(60));
  // Файл EOP из fixtures (Julia: src/core/aeroiersdata.jld2).
  const std::string eop_file = test_support::DataPath("aeroiersdata.jld2");

  // UseEarthOrientationParameters = false: файл не проверяется.
  const CentralBodyOptions& cbo2 = sc.ConfigureCentralBodyOptions(false, "123");
  EXPECT_FALSE(cbo2.use_earth_orientation_parameters());
  EXPECT_EQ(cbo2.earth_orientation_parameter_file(), "123");
  EXPECT_EQ(sc.simulator()->earth_orientation_parameter_file, "123");
  EXPECT_FALSE(sc.simulator()->use_earth_orientation_parameters);

  // Только файл (useEOP остаётся false).
  sc.ConfigureCentralBodyOptions(false, "123");
  EXPECT_FALSE(sc.central_body_options_obj()->use_earth_orientation_parameters());

  // useEOP = true + существующий файл — OK (C++ path_check = файл существует).
  const CentralBodyOptions& cbo1 = sc.ConfigureCentralBodyOptions(true, eop_file);
  EXPECT_TRUE(cbo1.use_earth_orientation_parameters());
  EXPECT_EQ(cbo1.earth_orientation_parameter_file(), eop_file);
  EXPECT_TRUE(sc.simulator()->use_earth_orientation_parameters);
  EXPECT_EQ(sc.simulator()->earth_orientation_parameter_file, eop_file);

  // Валидация: UseEarthOrientationParameters = true с несуществующим файлом
  // бросает (Julia ArgumentError); состояние не меняется.
  EXPECT_THROW(sc.ConfigureCentralBodyOptions(true, "/nonexistent/aeroiersdata.jld2"),
               ScenarioError);
  EXPECT_TRUE(sc.central_body_options_obj()->use_earth_orientation_parameters());
  EXPECT_EQ(sc.central_body_options_obj()->earth_orientation_parameter_file(),
            eop_file);
}

TEST(ScenarioProperties, CentralBodyOptionsDuringRun) {
  SatelliteScenario sc(DateTime(2024, 1, 1), DateTime(2024, 1, 2), Seconds(60), false);
  sc.Advance();
  EXPECT_THROW(sc.ConfigureCentralBodyOptions(true), ScenarioError);
  EXPECT_FALSE(sc.central_body_options_obj()->use_earth_orientation_parameters());

  sc.Restart();
  const std::string eop_file = test_support::DataPath("aeroiersdata.jld2");
  sc.ConfigureCentralBodyOptions(true, eop_file);
  EXPECT_TRUE(sc.central_body_options_obj()->use_earth_orientation_parameters());
}

// ---------------------------------------------------------------------------
// testset "test SatelliteScenario validateAtmosFlags"
// ---------------------------------------------------------------------------
TEST(ScenarioProperties, ValidateAtmosFlagsOk) {
  SatelliteScenario::ValidateAtmosFlags(std::vector<int>(23, 1));
  SatelliteScenario::ValidateAtmosFlags(std::vector<int>(23, 0));
  std::vector<int> flags = std::vector<int>(23, 1);
  flags[8] = -1;  // индекс 9 (1-based) — anomalous oxygen допускает -1
  SatelliteScenario::ValidateAtmosFlags(flags);
}

TEST(ScenarioProperties, ValidateAtmosFlagsThrows) {
  std::vector<int> flags = std::vector<int>(23, 1);
  flags[8] = 2;
  EXPECT_THROW_MESSAGE(SatelliteScenario::ValidateAtmosFlags(flags), "index 9");

  flags = std::vector<int>(23, 1);
  flags[0] = -1;
  EXPECT_THROW_MESSAGE(SatelliteScenario::ValidateAtmosFlags(flags), "index 1");

  flags = std::vector<int>(23, 1);
  flags[4] = 2;
  EXPECT_THROW_MESSAGE(SatelliteScenario::ValidateAtmosFlags(flags), "index 5");

  EXPECT_THROW(SatelliteScenario::ValidateAtmosFlags(std::vector<int>(22, 1)),
               ScenarioError);
  EXPECT_THROW(SatelliteScenario::ValidateAtmosFlags(std::vector<int>(24, 1)),
               ScenarioError);
}

// ---------------------------------------------------------------------------
// testset "test SatelliteScenario numericalPropagator"
// ---------------------------------------------------------------------------
TEST(ScenarioProperties, NumericalPropagatorDefaults) {
  SatelliteScenario sc(DateTime(2024, 1, 1), DateTime(2024, 1, 1, 2, 0),
                       Seconds(120), false);
  EXPECT_FALSE(sc.numerical_propagator_options().has_value());

  const NumericalPropagatorOptions& options = sc.ConfigureNumericalPropagator();
  ASSERT_TRUE(sc.numerical_propagator_options().has_value());
  EXPECT_EQ(&options, &*sc.numerical_propagator_options());
  EXPECT_EQ(options.ode_solver, "ode45");
  EXPECT_EQ(options.gravitational_potential_model, "spherical-harmonics");
  EXPECT_EQ(options.spherical_harmonic_model, "EGM2008");
  EXPECT_EQ(options.planetary_ephemeris_model, "de405");
  EXPECT_EQ(options.eclipse_model, "dual-cone");
  EXPECT_EQ(options.atmos_flags, std::vector<int>(23, 1));
  EXPECT_EQ(options.magnetic_index.size(), 7u);

  const NumericalPropagatorConfig& prop = sc.simulator()->numerical_propagator;
  EXPECT_EQ(prop.ode_solver, "ode45");
  EXPECT_EQ(prop.gravitational_potential_model, "SphericalHarmonics");
  EXPECT_EQ(prop.spherical_harmonic_model, "EGM2008");
  EXPECT_EQ(prop.planetary_ephemeris_model, "DE405");
  EXPECT_EQ(prop.eclipse_model, "DualCone");
  EXPECT_FALSE(prop.include_atmos_drag);
  EXPECT_FALSE(prop.include_srp);
  EXPECT_FALSE(prop.include_third_body_gravity);
  EXPECT_TRUE(prop.environment_data_start_time == DateTime(2024, 1, 1));
  EXPECT_TRUE(prop.environment_data_end_time == DateTime(2024, 1, 1, 2, 0));

  // Повторный вызов без параметров — то же значение (сброс к дефолтам).
  sc.ConfigureNumericalPropagator();
  EXPECT_TRUE(sc.numerical_propagator_options()->ode_solver == "ode45");
}

TEST(ScenarioProperties, NumericalPropagatorWithOptions) {
  SatelliteScenario sc(DateTime(2024, 1, 1), DateTime(2024, 1, 1, 2, 0),
                       Seconds(120), false);
  sc.ConfigureNumericalPropagator();

  NumericalPropagatorOptions options2;
  options2.ode_solver = "ode113";
  options2.include_atmos_drag = true;
  options2.include_srp = true;
  options2.include_third_body_gravity = true;
  options2.third_body_gravity_source = {"Sun", "Moon"};
  options2.eclipse_model = "cylindrical";
  options2.include_lunar_eclipse = true;
  options2.planetary_ephemeris_model = "de421";
  options2.spherical_harmonic_degree = 21;
  options2.atmos_flags = std::vector<int>(23, 1);
  const NumericalPropagatorOptions& applied = sc.ConfigureNumericalPropagator(options2);
  EXPECT_EQ(applied.ode_solver, "ode113");
  EXPECT_TRUE(applied.include_atmos_drag);
  EXPECT_TRUE(applied.include_srp);
  EXPECT_TRUE(sc.numerical_propagator_options().has_value());

  const NumericalPropagatorConfig& prop = sc.simulator()->numerical_propagator;
  EXPECT_EQ(prop.ode_solver, "ode113");
  EXPECT_TRUE(prop.include_atmos_drag);
  EXPECT_TRUE(prop.include_srp);
  EXPECT_TRUE(prop.include_third_body_gravity);
  EXPECT_EQ(prop.eclipse_model, "Cylindrical");
  EXPECT_TRUE(prop.include_lunar_eclipse);
  EXPECT_EQ(prop.planetary_ephemeris_model, "DE421");
  EXPECT_EQ(prop.spherical_harmonic_degree, 21.0);
  EXPECT_TRUE(sc.simulator()->need_to_simulate);

  // options3: повторный вызов без параметров — сброс к дефолтам (Julia
  // numericalPropagator(sc) без kwargs).
  const NumericalPropagatorOptions& options3 = sc.ConfigureNumericalPropagator();
  EXPECT_NE(&options3, &options2);
  EXPECT_EQ(options3.ode_solver, "ode45");
  EXPECT_FALSE(options3.include_srp);
  EXPECT_FALSE(options3.include_third_body_gravity);
  EXPECT_FALSE(prop.include_srp);
  EXPECT_EQ(prop.eclipse_model, "DualCone");
}

TEST(ScenarioProperties, NumericalPropagatorValidation) {
  SatelliteScenario sc(DateTime(2024, 1, 1), DateTime(2024, 1, 1, 2, 0),
                       Seconds(120), false);

  NumericalPropagatorOptions bad_solver;
  bad_solver.ode_solver = "not-a-solver";
  EXPECT_THROW(sc.ConfigureNumericalPropagator(bad_solver), ScenarioError);
  EXPECT_FALSE(sc.numerical_propagator_options().has_value());

  NumericalPropagatorOptions bad_flags;
  bad_flags.atmos_flags = std::vector<int>(23, 1);
  bad_flags.atmos_flags[0] = 5;
  EXPECT_THROW(sc.ConfigureNumericalPropagator(bad_flags), ScenarioError);
  EXPECT_EQ(sc.simulator()->numerical_propagator.atmos_flags[1], 1);

  sc.ConfigureNumericalPropagator();
  sc.Advance();
  EXPECT_EQ(sc.SimulationStatus(), ScenarioSimulationStatus::kInProgress);
  NumericalPropagatorOptions during_run;
  during_run.ode_solver = "ode23";
  EXPECT_THROW(sc.ConfigureNumericalPropagator(during_run), ScenarioError);
  EXPECT_EQ(sc.numerical_propagator_options()->ode_solver, "ode45");

  sc.Restart();
  NumericalPropagatorOptions after_restart;
  after_restart.ode_solver = "ode23";
  sc.ConfigureNumericalPropagator(after_restart);
  EXPECT_EQ(sc.simulator()->numerical_propagator.ode_solver, "ode23");
}

}  // namespace
}  // namespace scenario