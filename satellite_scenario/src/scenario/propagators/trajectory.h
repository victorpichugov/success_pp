// Перенос src/core/propagators/trajectory.jl (Trajectory) — пропагатор
// платформы: piecewise-linear позиция/скорость + slerp отношения.
#ifndef SCENARIO_PROPAGATORS_TRAJECTORY_H_
#define SCENARIO_PROPAGATORS_TRAJECTORY_H_

#include <array>
#include <optional>
#include <string>
#include <vector>

#include "scenario/core/tables.h"
#include "scenario/core/time.h"

namespace scenario {

// TrajSeries: Time + x/y/z с линейной интерполяцией и константной
// экстраполяцией (_traj_series_fill!).
class TrajSeries {
 public:
  TrajSeries() = default;
  TrajSeries(const std::vector<DateTime>& times, const std::vector<double>& x,
             const std::vector<double>& y, const std::vector<double>& z)
      : times_(times), x_(x), y_(y), z_(z) {}

  static TrajSeries FromTable(const Table& table, const std::string& col_x,
                              const std::string& col_y, const std::string& col_z);

  Vec3 At(const DateTime& t) const;
  const std::vector<DateTime>& times() const { return times_; }
  std::size_t size() const { return times_.size(); }

 private:
  std::vector<DateTime> times_;
  std::vector<double> x_;
  std::vector<double> y_;
  std::vector<double> z_;
};

class Trajectory {
 public:
  struct Options {
    Table time_table;
    Table position_table;
    std::optional<Table> velocity_table;
    std::optional<Table> attitude_table;
    std::string coord_frame = "inertial";
  };

  Trajectory() = default;
  explicit Trajectory(const Options& options);

  // step(traj, t)
  std::pair<Vec3, Vec3> Step(const DateTime& t) const;
  void Step(const std::vector<DateTime>& times, Matrix* position_history,
            Matrix* velocity_history) const;

  // _traj_attitude_at: (qw, qx, qy, qz), slerp между узлами AttitudeTable.
  std::array<double, 4> AttitudeAt(const DateTime& t) const;

  // _traj_bracket: индекзы [lo, hi] (0-based) и доля frac для момента t.
  static void TrajBracket(const std::vector<DateTime>& times, const DateTime& t,
                          std::size_t* lo, std::size_t* hi, double* frac);

  // _traj_sort_table: сортировка таблицы по колонке Time (стабильно).
  static Table SortTable(const Table& table);

  const Table& position_table() const { return position_table_; }
  const std::optional<Table>& velocity_table() const { return velocity_table_; }
  const std::optional<Table>& attitude_table() const { return attitude_table_; }
  const std::string& coord_frame() const { return coord_frame_; }

 private:
  Table time_table_;
  Table position_table_;
  std::optional<Table> velocity_table_;
  std::optional<Table> attitude_table_;
  std::string coord_frame_ = "inertial";
  TrajSeries position_series_;
  TrajSeries velocity_series_;
};

// _traj_slerp (кватернины a=[w,x,y,z]).
std::array<double, 4> TrajSlerp(const std::array<double, 4>& a,
                                const std::array<double, 4>& b, double t);

}  // namespace scenario

#endif  // SCENARIO_PROPAGATORS_TRAJECTORY_H_
