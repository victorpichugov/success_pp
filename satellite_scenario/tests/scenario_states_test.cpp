// Тесты состояний объектов (states): история, мгновенные состояния, векторная
// форма — перенос testsets "Satellite object states", "states at a time",
// "states vector form" из
// test/test_core/test_satellite_scenario/test_satellite_scenario_objects.jl.
//
// Отклонения от Julia:
// * Julia states возвращает один 3D-массив (3 x N x M) для векторной формы;
//   C++ MultiAssetStates хранит 2D-матрицы (3 x N, последний актив — унаследованное
//   поле position/velocity) + per-asset assets[k] (сравнение через assets[k]).
// * Julia `states(sc, id)` в manual-режиме возвращает Position/Velocity (не
//   историю); C++ так же (ObjectsInstantState), проверка сохранена.
// * AssetStateFrames — Julia-константа; C++ перечисляет фреймы в сообщении
//   об ошибке (ValidateStateFrame).
#include <cmath>
#include <vector>

#include "gtest/gtest.h"

#include "scenario/core/linalg.h"
#include "scenario/core/time.h"
#include "scenario/objects/ground_station.h"
#include "scenario/objects/satellite.h"
#include "scenario/satellite_scenario.h"
#include "test_support.h"

namespace scenario {
namespace {

using test_support::ColumnNorm;
using test_support::NearRelative;

// ---------------------------------------------------------------------------
// states(sc, sat): история в inertial/ecef/geographic (objects.jl:13-63).
// ---------------------------------------------------------------------------
TEST(ScenarioStates, History) {
  SatelliteScenario sc(DateTime(2024, 1, 1), DateTime(2024, 1, 1, 1, 0), Seconds(60));
  sc.satellite(7000e3, 1e-3, 53.0, 40.0, 20.0, 10.0);
  sc.groundStation(55.75, 37.62);
  sc.Simulate();

  const SatelliteScenario::AssetStates st = sc.States(1);
  const int n = sc.simulator()->time_index;
  EXPECT_EQ(n, 61);
  EXPECT_EQ(static_cast<int>(st.position.cols()), n);
  EXPECT_EQ(st.position.rows(), 3u);
  EXPECT_EQ(st.velocity.rows(), 3u);
  EXPECT_EQ(st.velocity.cols(), st.position.cols());
  EXPECT_TRUE(st.time == sc.simulator()->time_history);

  Satellite* sat_obj = sc.simulator()->satellites[0].get();
  for (int col = 0; col < n; ++col) {
    const std::size_t index = static_cast<std::size_t>(col);
    // Орбита в пределах 6.99e6..7.01e6 м, скорость 7.4e3..7.7e3 м/с.
    EXPECT_GT(ColumnNorm(st.position, index), 6.99e6);
    EXPECT_LT(ColumnNorm(st.position, index), 7.01e6);
    EXPECT_GT(ColumnNorm(st.velocity, index), 7.4e3);
    EXPECT_LT(ColumnNorm(st.velocity, index), 7.7e3);

    // Истории объекта == состояниям.
    EXPECT_DOUBLE_EQ(st.position.at(0, index), sat_obj->position_history().at(0, index));
    EXPECT_DOUBLE_EQ(st.position.at(2, index), sat_obj->position_history().at(2, index));
    EXPECT_DOUBLE_EQ(st.velocity.at(1, index), sat_obj->velocity_history().at(1, index));
  }

  // ECEF: истории ITRF, нормы положений сохраняются.
  const SatelliteScenario::AssetStates ecef = sc.States(1, "ecef");
  EXPECT_EQ(ecef.position.cols(), st.position.cols());
  for (std::size_t index = 0; index < ecef.position.cols(); ++index) {
    EXPECT_TRUE(NearRelative(ColumnNorm(ecef.position, index),
                             ColumnNorm(st.position, index), 1e-9));
    EXPECT_DOUBLE_EQ(ecef.position.at(0, index),
                     sat_obj->position_itrf_history().at(0, index));
    EXPECT_DOUBLE_EQ(ecef.velocity.at(2, index),
                     sat_obj->velocity_itrf_history().at(2, index));
  }

  // Geographic: lat/lon в градусах, alt в метрах; нормы скоростей сохранены.
  const SatelliteScenario::AssetStates geo = sc.States(1, "geographic");
  EXPECT_EQ(geo.position.cols(), st.position.cols());
  for (std::size_t index = 0; index < geo.position.cols(); ++index) {
    EXPECT_DOUBLE_EQ(geo.position.at(0, index), sat_obj->latitude_history()[index]);
    EXPECT_DOUBLE_EQ(geo.position.at(1, index), sat_obj->longitude_history()[index]);
    EXPECT_DOUBLE_EQ(geo.position.at(2, index), sat_obj->altitude_history()[index]);
    EXPECT_GE(geo.position.at(0, index), -90.0);
    EXPECT_LE(geo.position.at(0, index), 90.0);
    EXPECT_TRUE(NearRelative(ColumnNorm(geo.velocity, index),
                             ColumnNorm(ecef.velocity, index), 1e-6));
  }

  // Неверный фрейм: сообщение перечисляет фреймы.
  EXPECT_THROW_MESSAGE(sc.States(1, "body"), "inertial");
}

// ---------------------------------------------------------------------------
// states(sc, sat, time): мгновенные состояния (objects.jl:65-119).
// ---------------------------------------------------------------------------
TEST(ScenarioStates, AtTime) {
  SatelliteScenario sc(DateTime(2024, 1, 1), DateTime(2024, 1, 1, 1, 0), Seconds(60));
  sc.satellite(7000e3, 1e-3, 53.0, 40.0, 20.0, 10.0);
  sc.Simulate();

  const SatelliteScenario::AssetStates hist = sc.States(1);
  const DateTime mid = DateTime(2024, 1, 1, 0, 30);
  const SatelliteScenario::AssetStates instant = sc.States(1, mid);
  EXPECT_EQ(instant.position.rows(), 3u);
  EXPECT_EQ(instant.position.cols(), 1u);
  EXPECT_EQ(instant.velocity.cols(), 1u);
  EXPECT_TRUE(instant.time.size() == 1u);
  EXPECT_TRUE(instant.time[0] == mid);

  // Колонка истории: (mid - start)/60s + 1 = 31.
  const std::size_t column = 30;
  for (std::size_t row = 0; row < 3u; ++row) {
    EXPECT_TRUE(NearRelative(instant.position.at(row, 0), hist.position.at(row, column),
                             1e-12));
    EXPECT_TRUE(NearRelative(instant.velocity.at(row, 0), hist.velocity.at(row, column),
                             1e-12));
  }

  // Первый момент.
  const SatelliteScenario::AssetStates first = sc.States(1, DateTime(2024, 1, 1));
  EXPECT_TRUE(first.time[0] == DateTime(2024, 1, 1));
  EXPECT_DOUBLE_EQ(first.position.at(0, 0), hist.position.at(0, 0));

  // Вне окна: Julia ArgumentError.
  EXPECT_THROW(sc.States(1, DateTime(2024, 1, 1, 1, 0) + 1000), ScenarioError);
  EXPECT_THROW(sc.States(1, DateTime(2024, 1, 1) - 1000), ScenarioError);

  // Manual mode: instant states == Position/Velocity; Time/TimeIndex
  // восстанавливаются после мгновенного вызова.
  SatelliteScenario sc_manual(DateTime(2024, 1, 1), DateTime(2024, 1, 1, 1, 0),
                              Seconds(60), false);
  sc_manual.satellite(7000e3, 0.0, 53.0);
  sc_manual.Advance();
  const DateTime time_before = sc_manual.simulator()->time;
  const int index_before = sc_manual.simulator()->time_index;
  const SatelliteScenario::AssetStates m_state =
      sc_manual.States(1, DateTime(2024, 1, 1, 0, 20));
  EXPECT_EQ(m_state.position.cols(), 1u);
  EXPECT_TRUE(sc_manual.simulator()->time == time_before);
  EXPECT_EQ(sc_manual.simulator()->time_index, index_before);

  const SatelliteScenario::AssetStates m_hist = sc_manual.States(1);
  EXPECT_EQ(m_hist.position.cols(), 1u);
  EXPECT_TRUE(m_hist.time.size() == 1u);
  EXPECT_TRUE(m_hist.time[0] == sc_manual.simulator()->time);
  EXPECT_DOUBLE_EQ(m_hist.position.at(0, 0),
                   sc_manual.simulator()->satellites[0]->position().x);

  // Пустой сценарий (до симуляции): матрицы 3 x 0.
  SatelliteScenario sc_empty(DateTime(2024, 1, 1), DateTime(2024, 1, 1, 1, 0),
                             Seconds(60), false);
  sc_empty.satellite(7000e3);
  const SatelliteScenario::AssetStates empty = sc_empty.States(1);
  EXPECT_EQ(empty.position.rows(), 3u);
  EXPECT_EQ(empty.position.cols(), 0u);
  EXPECT_EQ(empty.velocity.cols(), 0u);
  EXPECT_TRUE(empty.time.empty());
}

// ---------------------------------------------------------------------------
// states(sc, [ids]): векторная форма (objects.jl:121-154).
// ---------------------------------------------------------------------------
TEST(ScenarioStates, VectorForm) {
  SatelliteScenario sc(DateTime(2024, 1, 1), DateTime(2024, 1, 1, 1, 0), Seconds(60));
  const std::shared_ptr<Satellite> sat = sc.satellite(7000e3, 0.0, 53.0);
  const std::shared_ptr<GroundStation> gs = sc.groundStation(55.75, 37.62);
  sc.Simulate();

  const SatelliteScenario::MultiAssetStates multi = sc.States({sat->id(), gs->id()});
  EXPECT_EQ(multi.position.rows(), 3u);
  EXPECT_EQ(multi.position.cols(), 61u);
  EXPECT_EQ(multi.velocity.cols(), 61u);
  EXPECT_EQ(multi.assets.size(), 2u);
  EXPECT_EQ(multi.assets[0].position.cols(), 61u);
  EXPECT_EQ(multi.assets[1].position.cols(), 61u);
  EXPECT_TRUE(multi.time == sc.simulator()->time_history);

  // Срез по активу == одиночный States (C++-отклонение: multi.position —
  // унаследованное поле последнего актива; сравниваем через assets[k]).
  const SatelliteScenario::AssetStates sat_states = sc.States(sat->id());
  const SatelliteScenario::AssetStates gs_states = sc.States(gs->id());
  for (std::size_t col = 0; col < sat_states.position.cols(); ++col) {
    for (std::size_t row = 0; row < 3u; ++row) {
      EXPECT_DOUBLE_EQ(multi.assets[0].position.at(row, col),
                       sat_states.position.at(row, col));
      EXPECT_DOUBLE_EQ(multi.assets[0].velocity.at(row, col),
                       sat_states.velocity.at(row, col));
    }
  }
  for (std::size_t col = 0; col < gs_states.position.cols(); ++col) {
    for (std::size_t row = 0; row < 3u; ++row) {
      EXPECT_DOUBLE_EQ(multi.assets[1].position.at(row, col),
                       gs_states.position.at(row, col));
    }
  }

  // Один актив.
  const SatelliteScenario::MultiAssetStates single =
      sc.States(std::vector<std::int64_t>{sat->id()});
  EXPECT_EQ(single.assets.size(), 1u);
  EXPECT_EQ(single.position.cols(), 61u);
  EXPECT_DOUBLE_EQ(single.assets[0].position.at(0, 0), sat_states.position.at(0, 0));

  // Пустой список ids: Julia ArgumentError "`ids` must be a nonempty vector".
  EXPECT_THROW_MESSAGE(sc.States(std::vector<std::int64_t>{}), "nonempty");

  // Несуществующий id: Julia ArgumentError.
  EXPECT_THROW(sc.States(10000), ScenarioError);
}

}  // namespace
}  // namespace scenario