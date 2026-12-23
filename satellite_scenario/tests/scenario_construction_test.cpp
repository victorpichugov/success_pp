// Тесты конструкторов SatelliteScenario: значения по умолчанию, конструктор с
// временем, валидация аргументов — тестсеты "constructor"/"properties" (часть)
// из test/test_core/test_satellite_scenario/test_satellite_scenario.jl.
//
// ЗАМЕТКИ о переносе:
// * Julia MethodError на строковые аргументы конструктора в C++ выражается
//   несовпадением перегрузки (статическая проверка не нужна).
// * Julia SatelliteScenario(dt, dt, 60.5) -> Millisecond(60500); C++ —
//   SecondsToMs(60.5).
// * validateScenarioStartTime/StopTime — только проверка типа (DateTime) в
//   Julia; C++-валидаторы — no-op (документированное отклонение).
#include <vector>

#include "gtest/gtest.h"

#include "scenario/core/time.h"
#include "scenario/simulator.h"
#include "scenario/satellite_scenario.h"

#include "test_support.h"

namespace scenario {
namespace {

// ---------------------------------------------------------------------------
// testset "test SatelliteScenario constructor"
// ---------------------------------------------------------------------------
TEST(ScenarioConstruction, Defaults) {
  const SatelliteScenario sc;
  EXPECT_TRUE(sc.StartTime() == sc.StopTime());
  EXPECT_EQ(sc.SampleTime(), Seconds(60));
  EXPECT_TRUE(sc.UsingDefaultTimes());
  EXPECT_EQ(sc.simulator().simulation_mode, kModeAuto);
  EXPECT_FALSE(sc.EarliestProvidedEpoch().has_value());
  EXPECT_FALSE(sc.numerical_propagator_options().has_value());
  EXPECT_TRUE(sc.NeedToSimulate());
  EXPECT_TRUE(sc.Satellites().empty());
  EXPECT_TRUE(sc.GroundStations().empty());
  EXPECT_TRUE(sc.Platforms().empty());
}

TEST(ScenarioConstruction, WithTimes) {
  const SatelliteScenario sc(DateTime(2024, 1, 1), DateTime(2024, 1, 2), Seconds(30));
  EXPECT_TRUE(sc.StartTime() == DateTime(2024, 1, 1));
  EXPECT_TRUE(sc.StopTime() == DateTime(2024, 1, 2));
  EXPECT_EQ(sc.SampleTime(), Seconds(30));
  EXPECT_FALSE(sc.UsingDefaultTimes());
  EXPECT_TRUE(sc.SimulationTimeValue() == DateTime(2024, 1, 1));

  // Контракт C++: sample_time_ms в миллисекундах.
  const SatelliteScenario sc_int(DateTime(2024, 1, 1), DateTime(2024, 1, 2), Seconds(60));
  EXPECT_EQ(sc_int.SampleTime(), Seconds(60));

  // Julia: SatelliteScenario(dt, dt, 60.5) -> Millisecond(60500)
  // (seconds(60.5) -> round-ms); C++ — SecondsToMs.
  const SatelliteScenario sc_float(DateTime(2024, 1, 1), DateTime(2024, 1, 2),
                                   SecondsToMs(60.5));
  EXPECT_EQ(sc_float.SampleTime(), 60500);

  const SatelliteScenario sc_manual(DateTime(2024, 1, 1), DateTime(2024, 1, 2),
                                    Minutes(5), false);
  EXPECT_EQ(sc_manual.SampleTime(), Minutes(5));
  EXPECT_EQ(sc_manual.simulator().simulation_mode, kModeManual);
}

TEST(ScenarioConstruction, InvalidArguments) {
  // Julia MethodError (строковые аргументы) -> в C++ не существует перегрузки
  // с Double-строками: проверяем только валидаторы времени.
  EXPECT_THROW(SatelliteScenario(DateTime(2024, 1, 1), DateTime(2024, 1, 2), -60000),
               ScenarioError);
  EXPECT_THROW(SatelliteScenario(DateTime(2024, 1, 1), DateTime(2024, 1, 2), 0),
               ScenarioError);

  // validateScenarioStartTime/StopTime — только проверка типа (DateTime),
  // в C++ тип гарантирован сигнатурой: вызовы ничего не бросают.
  ValidateScenarioStartTime(DateTime(2024, 1, 1));
  ValidateScenarioStopTime(DateTime(2024, 1, 2));
  ValidateScenarioSampleTimeMs(Seconds(60));

  EXPECT_THROW(ValidateScenarioSampleTimeMs(0), ScenarioError);
  EXPECT_THROW(ValidateScenarioSampleTimeMs(-60), ScenarioError);
}

}  // namespace
}  // namespace scenario