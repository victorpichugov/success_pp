// Перенос src/core/propagators/ephemeris.jl (Ephemeris).
//
// Координатные рамки входа: "inertial" (без преобразования), "ecef"
// (ITRF->GCRF), "geographic" (lat/lon/alt -> ITRF -> GCRF, скорость NED ->
// ITRF). Преобразования используют CipTables (см. core/transform.h).
#ifndef SCENARIO_PROPAGATORS_EPHEMERIS_H_
#define SCENARIO_PROPAGATORS_EPHEMERIS_H_

#include <memory>
#include <optional>
#include <string>
#include <vector>

#include "scenario/core/tables.h"
#include "scenario/core/time.h"
#include "scenario/core/transform.h"
#include "scenario/propagators/makima.h"

namespace scenario {

class Ephemeris {
 public:
  struct Options {
    std::string coord_frame;
    DateTime initial_time;
    Table position_table;
    std::optional<Table> velocity_table;
  };

  Ephemeris() = default;
  Ephemeris(const Options& options, const CipTables& cip_tables);

  // step!(eph, t): PCHIP/Makima-интерполяция в момент t.
  void Step(const DateTime& time);
  // step(eph, times): истории 3 x n.
  void Step(const std::vector<DateTime>& times, Matrix* position_history,
            Matrix* velocity_history);

  const DateTime& initial_time() const { return initial_time_; }
  const DateTime& start_time() const { return start_time_; }
  const DateTime& stop_time() const { return stop_time_; }
  const Vec3& position() const { return position_; }
  const Vec3& velocity() const { return velocity_; }
  const DateTime& time() const { return time_; }
  const std::vector<double>& initial_position() const { return initial_position_; }
  const std::vector<double>& initial_velocity() const { return initial_velocity_; }

 private:
  DateTime initial_time_;
  std::vector<double> initial_position_;
  std::vector<double> initial_velocity_;
  Vec3 position_;
  Vec3 velocity_;
  DateTime time_;
  DateTime start_time_;
  DateTime stop_time_;
  Table position_time_table_;
  Table velocity_time_table_;
  MakimaSpline interp_position_;
  MakimaSpline interp_velocity_;
};

// transformEphemeris: перенос координат таблицы в инерциальную рамку.
Table TransformEphemeris(const std::string& coord_frame, const Table& position,
                         const CipTables& cip_tables);
std::pair<Table, Table> TransformEphemeris(const std::string& coord_frame,
                                           const Table& position, const Table& velocity,
                                           const CipTables& cip_tables);

}  // namespace scenario

#endif  // SCENARIO_PROPAGATORS_EPHEMERIS_H_
