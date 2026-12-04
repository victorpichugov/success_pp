// Перенос so_gimbal.jl: конструктор Gimbal, pointAt (объект / координаты /
// режим / таблица / TimeSeries), _check_steering_angles.
#include "scenario/objects/gimbal.h"

#include <algorithm>
#include <cctype>
#include <cmath>
#include <string>
#include <vector>

#include "scenario/core/format.h"
#include "scenario/core/geodesy.h"
#include "scenario/core/linalg.h"
#include "scenario/core/validation.h"
#include "scenario/objects/satellite.h"

namespace scenario {
namespace {

// so_gimbal.jl: _GIMBAL_MSG
const char* const kGimbalMsg = "pointAt: ";

std::string LowerCase(const std::string& text) {
  std::string result = text;
  for (char& symbol : result) {
    symbol = static_cast<char>(std::tolower(static_cast<unsigned char>(symbol)));
  }
  return result;
}

// Сортировка строк CustomAngles по времени (Julia: perm = sortperm(times)).
Table SortSteeringTable(const std::vector<DateTime>& times,
                        const std::vector<double>& azimuth,
                        const std::vector<double>& elevation) {
  std::vector<std::size_t> order(times.size());
  for (std::size_t i = 0; i < order.size(); ++i) {
    order[i] = i;
  }
  std::stable_sort(order.begin(), order.end(),
                   [&times](std::size_t lhs, std::size_t rhs) {
                     return times[lhs] < times[rhs];
                   });

  std::vector<DateTime> sorted_times;
  std::vector<double> sorted_azimuth;
  std::vector<double> sorted_elevation;
  sorted_times.reserve(times.size());
  sorted_azimuth.reserve(azimuth.size());
  sorted_elevation.reserve(elevation.size());
  for (const std::size_t index : order) {
    sorted_times.push_back(times[index]);
    sorted_azimuth.push_back(azimuth[index]);
    sorted_elevation.push_back(elevation[index]);
  }
  return Table(sorted_times, {"Azimuth", "Elevation"}, {sorted_azimuth, sorted_elevation});
}

}  // namespace

void CheckSteeringAngles(const std::vector<double>& azimuth,
                         const std::vector<double>& elevation) {
  // _check_steering_angles (so_gimbal.jl)
  for (const double value : azimuth) {
    if (!std::isfinite(value)) {
      throw ScenarioError(std::string(kGimbalMsg) +
                          "steering angles must be finite (degrees).");
    }
  }
  for (const double value : elevation) {
    if (!std::isfinite(value)) {
      throw ScenarioError(std::string(kGimbalMsg) +
                          "steering angles must be finite (degrees).");
    }
  }
  for (const double value : azimuth) {
    if (!(value >= -360.0 && value <= 360.0)) {
      throw ScenarioError(
          std::string(kGimbalMsg) + "steering azimuth must be in [-360, 360] degrees.");
    }
  }
  for (const double value : elevation) {
    if (!(value >= -90.0 && value <= 90.0)) {
      throw ScenarioError(
          std::string(kGimbalMsg) + "steering elevation must be in [-90, 90] degrees.");
    }
  }
}

Gimbal::~Gimbal() = default;
Gimbal::Gimbal(Gimbal&&) noexcept = default;
Gimbal& Gimbal::operator=(Gimbal&&) noexcept = default;
Gimbal::Gimbal(const Gimbal&) = default;
Gimbal& Gimbal::operator=(const Gimbal&) = default;

Gimbal::Gimbal(const Options& options)
    : id_(options.id),
      type_(options.type),
      parent_simulator_id_(options.parent_simulator_id),
      parent_type_(options.parent_type),
      grand_parent_simulator_id_(options.grand_parent_simulator_id),
      grand_parent_type_(options.grand_parent_type),
      name_(options.name),
      coordinate_axes_(options.coordinate_axes),
      pointing_mode_(options.pointing_mode),
      pointing_target_id_(options.pointing_target_id),
      pointing_target_(options.pointing_target) {
  states_.position_history = options.position_history;
  states_.position_itrf_history = options.position_itrf_history;
  states_.velocity_history = options.velocity_history;
  states_.velocity_itrf_history = options.velocity_itrf_history;
  states_.attitude_history = options.attitude_history;
}

void Gimbal::PointAtObject(std::int64_t target_id, int target_type,
                           std::int64_t self_id) {
  // pointAt(gimbal, target::AerospaceObject)
  if (target_id == self_id) {
    throw ScenarioError(std::string(kGimbalMsg) +
                        "a gimbal cannot point at itself (ID " + std::to_string(self_id) +
                        ").");
  }
  pointing_mode_ = PointingTargetMode(target_type);
  pointing_target_id_ = target_id;
  pointing_target_ = target_id;
}

void Gimbal::PointAtCoordinates(const std::vector<double>& lat_lon_alt) {
  if (lat_lon_alt.size() != 3) {
    throw ScenarioError(std::string(kGimbalMsg) +
                        "`pointAt` coordinates must be a [lat; lon; alt] vector of 3 "
                        "elements, got " +
                        std::to_string(lat_lon_alt.size()) + ".");
  }
  const double latitude = lat_lon_alt[0];
  const double longitude = WrapLongitude180(lat_lon_alt[1]);
  const double altitude = lat_lon_alt[2];

  if (!(latitude >= -90.0 && latitude <= 90.0)) {
    throw ScenarioError(std::string(kGimbalMsg) + "`pointAt` latitude " +
                        FormatJuliaNumber(latitude) +
                        " must be in [-90, 90] degrees.");
  }
  if (!std::isfinite(altitude)) {
    throw ScenarioError(std::string(kGimbalMsg) + "`pointAt` altitude " +
                        FormatJuliaNumber(altitude) + " must be finite (meters).");
  }

  pointing_mode_ = kPointingCoordinates;
  pointing_target_id_ = 0;
  pointing_target_ = 0;
  pointing_coordinates_ =
      GeographicToITRF(Vec3{Deg2Rad(latitude), Deg2Rad(longitude), altitude});
}

void Gimbal::PointAtMode(const std::string& mode) {
  const std::string lowered = LowerCase(mode);
  if (lowered == "none") {
    pointing_mode_ = kPointingNone;
    pointing_target_id_ = 0;
    pointing_target_ = 0;
    custom_angles_ = Table();
    return;
  }
  if (lowered != "nadir") {
    throw ScenarioError(std::string(kGimbalMsg) + "`pointAt` mode \"" + lowered +
                        "\" is not supported. Use \"none\" or \"nadir\".");
  }
  pointing_mode_ = kPointingNadir;
  pointing_target_id_ = 0;
  pointing_target_ = 0;
  custom_angles_ = Table();
}

void Gimbal::PointAtTable(const Table& table) {
  // Julia: hasproperty(table, :Time). В C++ таблица Table хранит Time отдельно
  // (time()), а column_names() — только колонки значений, поэтому «Time есть»
  // означает непустой вектор времени.
  if (table.time().empty()) {
    throw ScenarioError(std::string(kGimbalMsg) +
                        "steering table must have a `Time` column.");
  }

  std::vector<std::string> names;
  for (const std::string& name : table.column_names()) {
    if (name != "Time") {
      names.push_back(name);
    }
  }
  if (names.size() != 2) {
    throw ScenarioError(std::string(kGimbalMsg) +
                        "steering table must have 2 value columns (azimuth, elevation), "
                        "got " +
                        std::to_string(names.size()) + ".");
  }

  const std::vector<double> azimuth = table.Column(names[0]);
  const std::vector<double> elevation = table.Column(names[1]);
  CheckSteeringAngles(azimuth, elevation);

  custom_angles_ = SortSteeringTable(table.time(), azimuth, elevation);
  pointing_mode_ = kPointingTable;
  pointing_target_id_ = 0;
  pointing_target_ = 0;
}

void Gimbal::PointAtTimeSeries(const TimeSeries& time_series) {
  if (time_series.data.cols() != 2) {
    throw ScenarioError(std::string(kGimbalMsg) +
                        "steering `TimeSeries` must have 2 data columns (azimuth, "
                        "elevation), got " +
                        std::to_string(time_series.data.cols()) + ".");
  }

  std::vector<double> azimuth(time_series.data.rows());
  std::vector<double> elevation(time_series.data.rows());
  for (std::size_t i = 0; i < time_series.data.rows(); ++i) {
    azimuth[i] = time_series.data.at(i, 0);
    elevation[i] = time_series.data.at(i, 1);
  }
  CheckSteeringAngles(azimuth, elevation);

  custom_angles_ = SortSteeringTable(time_series.time, azimuth, elevation);
  pointing_mode_ = kPointingTable;
  pointing_target_id_ = 0;
  pointing_target_ = 0;
}

}  // namespace scenario
