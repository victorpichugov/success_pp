// Перенос trajectory.jl: TrajSeries (_traj_series_fill!), _traj_sort_table,
// _traj_bracket, Trajectory, _traj_attitude_at, _traj_slerp, step.
#include "scenario/propagators/trajectory.h"

#include <algorithm>
#include <cmath>

#include "scenario/core/linalg.h"

namespace scenario {
namespace {

constexpr double kTrajIdentityQuat[4] = {1.0, 0.0, 0.0, 0.0};

}  // namespace

TrajSeries TrajSeries::FromTable(const Table& table, const std::string& col_x,
                                 const std::string& col_y, const std::string& col_z) {
  // TrajSeries(table::DataFrame, col1, col2, col3): пустая таблица без Time ->
  // пустая серия.
  if (table.nrow() == 0) {
    return TrajSeries();
  }
  return TrajSeries(table.time(), table.Column(col_x), table.Column(col_y),
                    table.Column(col_z));
}

Vec3 TrajSeries::At(const DateTime& t) const {
  // _traj_series_fill!
  const std::size_t n = times_.size();
  if (n == 0) {
    return Vec3{0.0, 0.0, 0.0};
  }
  if (t <= times_[0]) {
    return Vec3{x_[0], y_[0], z_[0]};
  }
  if (t >= times_[n - 1]) {
    return Vec3{x_[n - 1], y_[n - 1], z_[n - 1]};
  }
  const std::size_t k = static_cast<std::size_t>(
      std::upper_bound(times_.begin(), times_.end(), t) - times_.begin()) -
      1;
  const std::int64_t dt_ms = times_[k + 1] - times_[k];
  const double frac =
      dt_ms == 0 ? 0.0 : static_cast<double>(t - times_[k]) / static_cast<double>(dt_ms);
  return Vec3{x_[k] + frac * (x_[k + 1] - x_[k]), y_[k] + frac * (y_[k + 1] - y_[k]),
              z_[k] + frac * (z_[k + 1] - z_[k])};
}

Table Trajectory::SortTable(const Table& table) {
  // _traj_sort_table
  if (table.nrow() == 0) {
    return table;
  }
  const std::vector<DateTime>& times = table.time();
  if (std::is_sorted(times.begin(), times.end())) {
    return table;
  }
  std::vector<std::size_t> order(times.size());
  for (std::size_t i = 0; i < times.size(); ++i) {
    order[i] = i;
  }
  std::stable_sort(order.begin(), order.end(),
                   [&](std::size_t lhs, std::size_t rhs) { return times[lhs] < times[rhs]; });

  Table sorted;
  sorted.time().reserve(times.size());
  for (const std::size_t index : order) {
    sorted.time().push_back(times[index]);
  }
  for (std::size_t c = 0; c < table.columns().size(); ++c) {
    std::vector<double> column;
    column.reserve(times.size());
    for (const std::size_t index : order) {
      column.push_back(table.columns()[c][index]);
    }
    sorted.AppendColumn(table.column_names()[c], column);
  }
  return sorted;
}

Trajectory::Trajectory(const Options& options) {
  // Trajectory(; TimeTable, PositionTable, VelocityTable, AttitudeTable, CoordFrame)
  time_table_ = SortTable(options.time_table);
  position_table_ = SortTable(options.position_table);
  if (options.velocity_table.has_value()) {
    velocity_table_ = SortTable(*options.velocity_table);
  }
  if (options.attitude_table.has_value()) {
    attitude_table_ = SortTable(*options.attitude_table);
  }
  coord_frame_ = options.coord_frame;

  position_series_ = TrajSeries::FromTable(position_table_, "X", "Y", "Z");
  if (velocity_table_.has_value()) {
    velocity_series_ = TrajSeries::FromTable(*velocity_table_, "Vx", "Vy", "Vz");
  }
}

std::pair<Vec3, Vec3> Trajectory::Step(const DateTime& t) const {
  // _traj_states_at
  return std::make_pair(position_series_.At(t), velocity_series_.At(t));
}

void Trajectory::Step(const std::vector<DateTime>& times, Matrix* position_history,
                      Matrix* velocity_history) const {
  // step(traj, times::AbstractVector{DateTime})
  position_history->Resize(3, times.size());
  velocity_history->Resize(3, times.size());
  for (std::size_t i = 0; i < times.size(); ++i) {
    const std::pair<Vec3, Vec3> states = Step(times[i]);
    position_history->SetColumn(i, states.first);
    velocity_history->SetColumn(i, states.second);
  }
}

void Trajectory::TrajBracket(const std::vector<DateTime>& times, const DateTime& t,
                             std::size_t* lo, std::size_t* hi, double* frac) {
  // _traj_bracket (Julia: 1-based; здесь 0-based, пустой случай -> lo = hi = 0)
  const std::size_t n = times.size();
  if (n == 0) {
    *lo = 0;
    *hi = 0;
    *frac = 0.0;
    return;
  }
  if (t <= times[0]) {
    *lo = 0;
    *hi = 0;
    *frac = 0.0;
    return;
  }
  if (t >= times[n - 1]) {
    *lo = n - 1;
    *hi = n - 1;
    *frac = 0.0;
    return;
  }
  const std::size_t k = static_cast<std::size_t>(
      std::upper_bound(times.begin(), times.end(), t) - times.begin()) -
      1;
  const std::int64_t dt_ms = times[k + 1] - times[k];
  *frac =
      dt_ms == 0 ? 0.0 : static_cast<double>(t - times[k]) / static_cast<double>(dt_ms);
  *lo = k;
  *hi = k + 1;
}

std::array<double, 4> Trajectory::AttitudeAt(const DateTime& t) const {
  // _traj_attitude_at
  if (!attitude_table_.has_value() || attitude_table_->nrow() == 0) {
    return {kTrajIdentityQuat[0], kTrajIdentityQuat[1], kTrajIdentityQuat[2],
            kTrajIdentityQuat[3]};
  }
  const Table& table = *attitude_table_;
  std::size_t lo = 0;
  std::size_t hi = 0;
  double frac = 0.0;
  TrajBracket(table.time(), t, &lo, &hi, &frac);

  const auto quat_row = [&table](std::size_t row) {
    return std::array<double, 4>{table.Column("qw")[row], table.Column("qx")[row],
                                 table.Column("qy")[row], table.Column("qz")[row]};
  };

  if (lo == hi) {
    return quat_row(lo);
  }
  return TrajSlerp(quat_row(lo), quat_row(hi), frac);
}

std::array<double, 4> TrajSlerp(const std::array<double, 4>& a,
                                const std::array<double, 4>& b, double t) {
  // _traj_slerp
  const double aw = a[0];
  const double ax = a[1];
  const double ay = a[2];
  const double az = a[3];
  double bx = b[0];
  double by = b[1];
  double bz = b[2];
  double bw = b[3];

  double dot_ab = aw * bx + ax * by + ay * bz + az * bw;
  if (dot_ab < 0) {
    bx = -bx;
    by = -by;
    bz = -bz;
    bw = -bw;
    dot_ab = -(aw * bx + ax * by + ay * bz + az * bw);
  }

  if (dot_ab > 0.9995) {
    return std::array<double, 4>{aw + t * (bx - aw), ax + t * (by - ax),
                                 ay + t * (bz - ay), az + t * (bw - az)};
  }

  const double theta = std::acos(std::min(1.0, dot_ab));
  const double s = std::sin(theta);
  const double wa = std::sin((1.0 - t) * theta) / s;
  const double wb = std::sin(t * theta) / s;
  return std::array<double, 4>{wa * aw + wb * bx, wa * ax + wb * by, wa * ay + wb * bz,
                               wa * az + wb * bw};
}

}  // namespace scenario
