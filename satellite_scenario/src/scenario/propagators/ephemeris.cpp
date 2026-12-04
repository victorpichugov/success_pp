// Перенос Ephemeris из ephemeris.jl: конструктор (transformEphemeris +
// MakimaSpline), extract/interpolateEphemeris, transformEphemeris, step!/step.
#include "scenario/propagators/ephemeris.h"

#include <algorithm>
#include <cmath>
#include <string>
#include <vector>

#include "scenario/core/constants.h"
#include "scenario/core/geodesy.h"
#include "scenario/core/linalg.h"
#include "scenario/core/validation.h"

namespace scenario {
namespace {

// Координатные колонки таблицы (Julia: [c for c in names(df) if c != "Time"]).
std::vector<std::string> CoordColumns(const Table& table) {
  std::vector<std::string> columns;
  for (const std::string& name : table.column_names()) {
    if (name != "Time") {
      columns.push_back(name);
    }
  }
  return columns;
}

// extract(df, times): интерполяция всех координальных колонок в моменты times.
Table ExtractTable(const Table& source, const std::vector<DateTime>& times) {
  const MakimaSpline spline(source);
  const std::vector<std::string> columns = CoordColumns(source);

  Table result;
  result.time() = times;
  for (const std::string& name : columns) {
    result.AppendColumn(name, std::vector<double>(times.size(), 0.0));
  }
  if (times.empty() || columns.empty()) {
    return result;
  }

  for (std::size_t i = 0; i < times.size(); ++i) {
    const std::vector<double> values = spline.Fill(times[i]);
    for (std::size_t j = 0; j < columns.size() && j < values.size(); ++j) {
      result.columns()[static_cast<std::size_t>(j)][i] = values[j];
    }
  }
  return result;
}

}  // namespace

Table TransformEphemeris(const std::string& coord_frame, const Table& position,
                         const CipTables& cip_tables) {
  return TransformEphemeris(coord_frame, position, Table(), cip_tables).first;
}

std::pair<Table, Table> TransformEphemeris(const std::string& coord_frame,
                                           const Table& position, const Table& velocity,
                                           const CipTables& cip_tables) {
  // transformEphemeris(coordFrame, posIn, velIn)
  if (coord_frame == "inertial") {
    return std::make_pair(position, velocity);
  }

  const std::size_t n = position.nrow();
  const bool calc_vel = !velocity.empty();

  std::vector<double> new_x(n);
  std::vector<double> new_y(n);
  std::vector<double> new_z(n);
  std::vector<double> new_vx;
  std::vector<double> new_vy;
  std::vector<double> new_vz;
  if (calc_vel) {
    new_vx.assign(n, 0.0);
    new_vy.assign(n, 0.0);
    new_vz.assign(n, 0.0);
  }

  const Vec3 omega(0.0, 0.0, kEarthAngularVelocity);
  const std::vector<DateTime>& times = position.time();

  for (std::size_t idx = 0; idx < n; ++idx) {
    const DateTime t = times[idx];
    // Julia: itrf2gcrfTransform(t) с leapSeconds = 0.0 по умолчанию.
    const RotationTriple triple = ItrfToGCRFTransform(t, 0.0, cip_tables);

    Vec3 itrf_pos;
    Vec3 itrf_vel;
    if (coord_frame == "geographic") {
      const Vec3 geodetic{Deg2Rad(position.Column("X")[idx]),
                          Deg2Rad(position.Column("Y")[idx]),
                          position.Column("Z")[idx]};
      itrf_pos = GeographicToITRF(geodetic);
      if (calc_vel) {
        const Dcm ned2itrf = ITRFToNEDTransform(geodetic).Transposed();
        itrf_vel = ned2itrf *
                   Vec3{velocity.Column("Vx")[idx], velocity.Column("Vy")[idx],
                        velocity.Column("Vz")[idx]};
      }
    } else {
      itrf_pos = Vec3{position.Column("X")[idx], position.Column("Y")[idx],
                      position.Column("Z")[idx]};
      if (calc_vel) {
        itrf_vel = Vec3{velocity.Column("Vx")[idx], velocity.Column("Vy")[idx],
                        velocity.Column("Vz")[idx]};
      }
    }

    const Vec3 omega_itrf = triple.itrf2tirf.Transposed() * omega;
    const Vec3 new_pos = triple.itrf2gcrf * itrf_pos;
    new_x[idx] = new_pos[0];
    new_y[idx] = new_pos[1];
    new_z[idx] = new_pos[2];

    if (calc_vel) {
      const Vec3 new_vel = triple.itrf2gcrf * (itrf_vel + Cross(omega_itrf, itrf_pos));
      new_vx[idx] = new_vel[0];
      new_vy[idx] = new_vel[1];
      new_vz[idx] = new_vel[2];
    }
  }

  Table new_pos_table(times, {"X", "Y", "Z"}, {new_x, new_y, new_z});
  if (!calc_vel) {
    return std::make_pair(new_pos_table, Table());
  }
  Table new_vel_table(velocity.time(), {"Vx", "Vy", "Vz"}, {new_vx, new_vy, new_vz});
  return std::make_pair(new_pos_table, new_vel_table);
}

Ephemeris::Ephemeris(const Options& options, const CipTables& cip_tables) {
  // Ephemeris(; coordFrame, initialTime, positionTable, velocityTable)
  initial_time_ = options.initial_time;

  Table position_table = options.position_table;
  std::optional<Table> velocity_table = options.velocity_table;

  if (velocity_table.has_value()) {
    const Table& vel = *velocity_table;
    const std::size_t n_pos = position_table.nrow();
    const std::size_t n_vel = vel.nrow();
    if (n_pos == 0 || n_vel == 0) {
      throw ScenarioError(
          "Временные диапазоны positionTable и velocityTable не пересекаются");
    }
    const DateTime pos_first = position_table.time().front();
    const DateTime pos_last = position_table.time().back();
    const DateTime vel_first = vel.time().front();
    const DateTime vel_last = vel.time().back();
    if (!(vel_first <= pos_last && vel_last >= pos_first)) {
      throw ScenarioError(
          "Временные диапазоны positionTable и velocityTable не пересекаются");
    }
    velocity_table = ExtractTable(vel, position_table.time());

    const std::pair<Table, Table> transformed =
        TransformEphemeris(options.coord_frame, position_table, *velocity_table,
                           cip_tables);
    position_table = transformed.first;
    velocity_table = transformed.second;
  } else {
    position_table = TransformEphemeris(options.coord_frame, position_table, cip_tables);

    // velocityTable == nothing: скорость = diff(позиция)/dt на times[2:end].
    const std::vector<DateTime>& times = position_table.time();
    const std::size_t n = times.size();
    std::vector<DateTime> velocity_times(times.begin() + (n > 0 ? 1 : 0), times.end());
    std::vector<double> dx(n > 0 ? n - 1 : 0);
    std::vector<double> dy(n > 0 ? n - 1 : 0);
    std::vector<double> dz(n > 0 ? n - 1 : 0);
    const std::vector<double>& x = position_table.Column("X");
    const std::vector<double>& y = position_table.Column("Y");
    const std::vector<double>& z = position_table.Column("Z");
    for (std::size_t i = 1; i < n; ++i) {
      const double dt = static_cast<double>(times[i] - times[i - 1]) / 1000.0;
      dx[i - 1] = (x[i] - x[i - 1]) / dt;
      dy[i - 1] = (y[i] - y[i - 1]) / dt;
      dz[i - 1] = (z[i] - z[i - 1]) / dt;
    }
    velocity_table = Table(velocity_times, {"Vx", "Vy", "Vz"}, {dx, dy, dz});
  }

  start_time_ = position_table.time().front();
  stop_time_ = position_table.time().back();
  position_time_table_ = position_table;
  velocity_time_table_ = *velocity_table;

  interp_position_ = MakimaSpline(position_time_table_);
  interp_velocity_ = MakimaSpline(velocity_time_table_);

  initial_position_ = interp_position_.Fill(initial_time_);
  initial_velocity_ = interp_velocity_.Fill(initial_time_);
  position_ = Vec3{initial_position_[0], initial_position_[1], initial_position_[2]};
  velocity_ = Vec3{initial_velocity_[0], initial_velocity_[1], initial_velocity_[2]};
  time_ = initial_time_;
}

void Ephemeris::Step(const DateTime& time) {
  // step!(eph, t): _makimaFill! в Position/Velocity
  const std::vector<double> position = interp_position_.Fill(time);
  const std::vector<double> velocity = interp_velocity_.Fill(time);
  if (position.size() >= 3) {
    position_ = Vec3{position[0], position[1], position[2]};
  }
  if (velocity.size() >= 3) {
    velocity_ = Vec3{velocity[0], velocity[1], velocity[2]};
  }
  time_ = time;
}

void Ephemeris::Step(const std::vector<DateTime>& times, Matrix* position_history,
                     Matrix* velocity_history) {
  // step!(eph, times::AbstractVector{DateTime})
  position_history->Resize(3, times.size());
  velocity_history->Resize(3, times.size());
  for (std::size_t i = 0; i < times.size(); ++i) {
    Step(times[i]);
    position_history->SetColumn(i, position_);
    velocity_history->SetColumn(i, velocity_);
  }
}

}  // namespace scenario
