// Тесты жизненного цикла симуляции: advance/restart/reset, batch == advance,
// delete — тестсеты "advance/restart/reset"/"batch == advance"/"delete" из
// test/test_core/test_satellite_scenario/test_satellite_scenario.jl.
//
// ЗАМЕТКИ о переносе:
// * Julia за пределами StopTime advance бросает ошибку (симуляция завершена);
//   C++ так же (ScenarioError).
// * Julia `sc.Simulator.TimeIndex` 1-based; C++ time_index — так же.
// * Julia _SimulationTime после завершения: overshoot до последнего шага +
//   sample; C++ — так же.
#include "gtest/gtest.h"

#include "scenario/core/time.h"
#include "scenario/simulator.h"
#include "scenario/satellite_scenario.h"

#include "test_support.h"

namespace scenario {
namespace {

// ---------------------------------------------------------------------------
// testset "test SatelliteScenario advance/restart/reset"
// ---------------------------------------------------------------------------
TEST(ScenarioAdvance, RestartReset) {
  SatelliteScenario sc(DateTime(2024, 1, 1), DateTime(2024, 1, 2), Seconds(60), false);
  EXPECT_EQ(sc.SimulationStatus(), ScenarioSimulationStatus::kNotStarted);

  EXPECT_TRUE(sc.Advance());
  EXPECT_EQ(sc.SimulationStatus(), ScenarioSimulationStatus::kInProgress);
  EXPECT_EQ(sc.simulator()->time_index, 1);
  EXPECT_TRUE(sc.SimulationTime() == DateTime(2024, 1, 1));

  while (sc.Advance()) {
  }
  EXPECT_EQ(sc.SimulationStatus(), ScenarioSimulationStatus::kCompleted);
  EXPECT_EQ(sc.simulator()->time_index, 1441);
  EXPECT_TRUE(sc.simulator()->time_history.back() == DateTime(2024, 1, 2));
  // _SimulationTime: overshoot до последнего шага + sample.
  EXPECT_TRUE(sc.SimulationTimeValue() == DateTime(2024, 1, 2) + Seconds(60));

  EXPECT_THROW(sc.Advance(), ScenarioError);

  sc.Restart();
  EXPECT_EQ(sc.SimulationStatus(), ScenarioSimulationStatus::kNotStarted);
  EXPECT_EQ(sc.simulator()->time_index, 0);
  EXPECT_TRUE(sc.SimulationTimeValue() == DateTime(2024, 1, 1));
  EXPECT_TRUE(sc.NeedToSimulate());
  EXPECT_TRUE(sc.Advance());

  sc.Advance();
  sc.Reset();
  EXPECT_EQ(sc.simulator()->simulation_status, kStatusNotStarted);
  EXPECT_EQ(sc.simulator()->time_index, 0);
  EXPECT_TRUE(sc.simulator()->time == sc.StartTime());
}

TEST(ScenarioAdvance, AutoModeThrows) {
  SatelliteScenario sc_auto(DateTime(2024, 1, 1), DateTime(2024, 1, 2), Seconds(60));
  EXPECT_THROW(sc_auto.Advance(), ScenarioError);
  EXPECT_THROW(sc_auto.Restart(), ScenarioError);
}

// ---------------------------------------------------------------------------
// testset "test SatelliteScenario batch == advance"
// ---------------------------------------------------------------------------
TEST(ScenarioAdvance, BatchEqualsAdvance) {
  SatelliteScenario sc_batch(DateTime(2024, 1, 1), DateTime(2024, 1, 2), Seconds(60));
  sc_batch.Simulate();

  SatelliteScenario sc_step(DateTime(2024, 1, 1), DateTime(2024, 1, 2), Seconds(60),
                            false);
  while (sc_step.Advance()) {
  }

  EXPECT_EQ(sc_step.simulator()->time_index, sc_batch.simulator()->num_time_samples);
  EXPECT_EQ(sc_step.simulator()->time_history, sc_batch.simulator()->time_history);
  EXPECT_EQ(sc_step.SimulationStatus(), ScenarioSimulationStatus::kCompleted);
  EXPECT_THROW(sc_batch.SimulationStatus(), ScenarioError);
}

// ---------------------------------------------------------------------------
// testset "test SatelliteScenario delete"
// ---------------------------------------------------------------------------
TEST(ScenarioAdvance, Delete) {
  SatelliteScenario sc(DateTime(2024, 1, 1), DateTime(2024, 1, 2), Seconds(60), false);
  sc.Advance();
  sc.Delete();
  EXPECT_FALSE(sc.NeedToSimulate());
}

}  // namespace
}  // namespace scenario