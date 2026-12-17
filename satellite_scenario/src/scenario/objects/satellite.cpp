// Перенос src/core/so_satellite.jl: AttitudeTable, конструктор Satellite,
// pointAt (объект / координаты / режим), _satellite_range / _pointing_coordinate /
// _wrap_longitude / _pointing_target_mode, setters с валидацией из
// setproperty! и updatePhysicalProperties.
#include "scenario/objects/satellite.h"

#include <algorithm>
#include <cmath>
#include <cstdint>
#include <memory>
#include <string>
#include <utility>
#include <vector>

#include "scenario/core/color.h"
#include "scenario/core/constants.h"
#include "scenario/core/format.h"
#include "scenario/core/geodesy.h"
#include "scenario/core/linalg.h"
#include "scenario/core/tables.h"
#include "scenario/core/time.h"
#include "scenario/core/validation.h"
#include "scenario/objects/assets.h"
#include "scenario/objects/options.h"
#include "scenario/objects/visual_model.h"
#include "scenario/propagators/ephemeris.h"
#include "scenario/propagators/gps.h"
#include "scenario/propagators/kepler.h"
#include "scenario/propagators/sgp4.h"

namespace scenario {
namespace {

// _SSC_MSG (so_satellite_scenario.jl) — префикс сообщений pointAt.
const char* const kSscMsg = "satelliteScenario: ";

// so_satellite.jl: наборы опций кастомной ориентации.
const std::vector<std::string> kAttitudeCoordinateFrames = {"inertial", "ecef", "ned"};
const std::vector<std::string> kAttitudeExtrapolationMethods = {"nadir", "fixed"};
const std::vector<std::string> kAttitudeFormats = {"quaternion", "euler"};

bool Contains(const std::vector<std::string>& values, const std::string& value) {
  return std::find(values.begin(), values.end(), value) != values.end();
}

// _attitude_columns(Format)
std::size_t AttitudeColumns(const std::string& format) {
  if (format == "euler") {
    return 3;
  }
  if (format == "quaternion") {
    return 4;
  }
  throw ScenarioError(std::string(kSscMsg) + "`Format` = \"" + format +
                      "\" is not supported. Use \"quaternion\" or \"euler\".");
}

// _pointing_coordinate (so_satellite.jl): low/high в сообщении печатаются как в
// Julia, бесконечности — "-inf"/"inf".
double PointingCoordinate(const std::string& name, double value, double low, double high) {
  if (!(low < high)) {
    throw ScenarioError(std::string(kSscMsg) + "invalid range for `" + name +
                        "`: low (" + FormatJuliaNumber(low) + ") must be less than high (" +
                        FormatJuliaNumber(high) + ").");
  }
  const std::string low_text = std::isinf(low) && low < 0.0 ? "-inf" : FormatJuliaNumber(low);
  const std::string high_text = std::isinf(high) ? "inf" : FormatJuliaNumber(high);
  if (!(std::isfinite(value) && low <= value && value <= high)) {
    throw ScenarioError(std::string(kSscMsg) + "`pointAt` " + name + " " +
                        FormatJuliaNumber(value) + " must be in [" + low_text + ", " +
                        high_text + "].");
  }
  return value;
}

}  // namespace

// === AttitudeTable (so_satellite.jl) ===

AttitudeTable::AttitudeTable(const std::vector<DateTime>& row_times, const Matrix& variables,
                             const std::vector<std::string>& variable_names) {
  const std::size_t n = row_times.size();
  if (n == 0) {
    throw ScenarioError("AttitudeTable: custom attitude table is empty.");
  }
  if (variables.rows() != n) {
    throw ScenarioError("AttitudeTable: table has " + std::to_string(variables.rows()) +
                        " rows, expected " + std::to_string(n) + " to match `Time`.");
  }
  CheckAllFinite("AttitudeTable", variables);

  // names = isempty(variableNames) ? String["q$i" for i in axes(variables, 2)] : ...
  if (variable_names.empty()) {
    for (std::size_t column = 0; column < variables.cols(); ++column) {
      variable_names_.push_back("q" + std::to_string(column + 1));
    }
  } else {
    variable_names_ = variable_names;
  }

  // perm = sortperm(rowTimes): сортировка строк по времени (устойчивая).
  std::vector<std::size_t> permutation(n);
  for (std::size_t i = 0; i < n; ++i) {
    permutation[i] = i;
  }
  std::stable_sort(permutation.begin(), permutation.end(),
                   [&row_times](std::size_t lhs, std::size_t rhs) {
                     return row_times[lhs] < row_times[rhs];
                   });

  row_times_.reserve(n);
  variables_.Resize(n, variables.cols());
  for (std::size_t row = 0; row < n; ++row) {
    const std::size_t source = permutation[row];
    row_times_.push_back(row_times[source]);
    for (std::size_t column = 0; column < variables.cols(); ++column) {
      variables_.at(row, column) = variables.at(source, column);
    }
  }
}

// === Конструктор Satellite ===

// Julia: Satellite() — тот же конструктор, что и со значениями kwargs
// по умолчанию (time = DateTime(2020, 9, 4), все пять пропагаторов).
Satellite::Satellite() : Satellite(Options{}) {}

Satellite::Satellite(const Options& options) {
  // Julia: отсутствующие пропагаторы заполняются значениями по умолчанию
  // (tbk/sgp4/sdp4/eph/gps); в C++ это пять shared_ptr, активный — один.
  TwoBodyKeplerian::Options tbk_options;
  tbk_options.semi_major_axis = 6778137.0;
  tbk_options.eccentricity = 0.001;
  tbk_options.inclination = Deg2Rad(97.6);
  tbk_options.right_ascension_of_ascending_node = 0.0;
  tbk_options.argument_of_periapsis = 0.0;
  tbk_options.true_anomaly_at_initial_time = 0.0;
  tbk_options.initial_time = options.time;
  propagator_tbk_ = std::make_shared<TwoBodyKeplerian>(tbk_options);

  propagator_sgp4_ = std::make_shared<SGP4>();
  propagator_sdp4_ = std::make_shared<SDP4>();

  const std::vector<DateTime> times{options.time, options.time + Seconds(60)};
  Ephemeris::Options ephemeris_options;
  ephemeris_options.coord_frame = "ECEF";
  ephemeris_options.initial_time = options.time;
  ephemeris_options.position_table =
      Table(times, {"X", "Y", "Z"}, {{7.0e6, 7.0e6}, {0.0, 0.0}, {0.0, 0.0}});
  ephemeris_options.velocity_table =
      Table(times, {"Vx", "Vy", "Vz"}, {{0.0, 0.0}, {0.0, 0.0}, {0.0, 0.0}});
  propagator_ephemeris_ =
      std::make_shared<Ephemeris>(ephemeris_options, CipTables::Empty());

  GPS::Options gps_options;
  gps_options.initial_time = options.time;
  propagator_gps_ = std::make_shared<GPS>(gps_options);

  id_ = options.id;
  type_ = options.type;
  grand_parent_simulator_id_ = options.grand_parent_simulator_id;
  grand_parent_type_ = options.grand_parent_type;

  propagator_type_ = options.propagator_type;

  pointing_mode_ = options.pointing_mode;
  pointing_target_id_ = options.pointing_target_id;
  pointing_coordinates_ = options.pointing_coordinates;
  custom_attitude_default_ = options.custom_attitude_default;
  custom_attitude_coord_frame_ = options.custom_attitude_coord_frame;
  custom_attitude_format_ = options.custom_attitude_format;
  epoch_position_ = options.epoch_position;
  epoch_velocity_ = options.epoch_velocity;

  mass_ = options.mass;
  drag_coefficient_ = options.drag_coefficient;
  drag_area_ = options.drag_area;
  reflectivity_coefficient_ = options.reflectivity_coefficient;
  srp_area_ = options.srp_area;

  position_history_ = options.position_history;
  position_itrf_history_ = options.position_itrf_history;
  velocity_history_ = options.velocity_history;
  velocity_itrf_history_ = options.velocity_itrf_history;
  attitude_history_ = options.attitude_history;

  name_ = options.name;
  coordinate_axes_ = options.coordinate_axes;

  // Порядок и тексты проверок — как в Julia (constructor).
  marker_color_ = CheckColor("MarkerColor", options.marker_color);
  CheckSatelliteRange("MarkerSize", options.marker_size, kJuliaEps, 30.0,
                      FormatJuliaNumber(kJuliaEps), "30");
  label_font_color_ = CheckColor("LabelFontColor", options.label_font_color);
  CheckSatelliteRange("LabelFontSize", options.label_font_size, 6.0, 30.0, "6", "30");
  visual_3d_model_ = CheckVisual3DModel(options.visual_3d_model);
  if (!(options.visual_3d_model_scale > 0.0)) {
    throw ScenarioError("`Visual3DModelScale` must be positive");
  }
  visual_3d_model_scale_ = options.visual_3d_model_scale;
}

// === Пропагаторы ===

void Satellite::SetPropagatorTBK(const TwoBodyKeplerian& propagator) {
  propagator_tbk_ = std::make_shared<TwoBodyKeplerian>(propagator);
  propagator_type_ = kPropagatorTBK;
}

void Satellite::SetPropagatorSGP4(const SGP4& propagator) {
  propagator_sgp4_ = std::make_shared<SGP4>(propagator);
  propagator_type_ = kPropagatorSGP4;
}

void Satellite::SetPropagatorSDP4(const SDP4& propagator) {
  propagator_sdp4_ = std::make_shared<SDP4>(propagator);
  propagator_type_ = kPropagatorSDP4;
}

void Satellite::SetPropagatorEphemeris(const Ephemeris& propagator) {
  propagator_ephemeris_ = std::make_shared<Ephemeris>(propagator);
  propagator_type_ = kPropagatorEphemeris;
}

void Satellite::SetPropagatorGPS(const GPS& propagator) {
  propagator_gps_ = std::make_shared<GPS>(propagator);
  propagator_type_ = kPropagatorGPS;
}

// === Физические свойства (updatePhysicalProperties) ===
//
// Julia проверяет значения в updatePhysicalProperties(sat; kwargs...):
// конечность, Mass > 0 ("(PhysicalProperties.p.m:4)"), остальные >= 0.

namespace {

void CheckPhysicalProperty(const std::string& name, double value, bool is_mass) {
  if (!std::isfinite(value)) {
    throw ScenarioError("`" + name + "` = " + FormatJuliaNumber(value) +
                        " must be finite.");
  }
  if (is_mass) {
    if (!(value > 0.0)) {
      throw ScenarioError("`Mass` = " + FormatJuliaNumber(value) +
                          " must be positive (PhysicalProperties.p.m:4).");
    }
  } else if (!(value >= 0.0)) {
    throw ScenarioError("`" + name + "` = " + FormatJuliaNumber(value) +
                        " must be nonnegative.");
  }
}

}  // namespace

void Satellite::set_mass(double value) {
  CheckPhysicalProperty("Mass", value, true);
  mass_ = value;
}

void Satellite::set_drag_coefficient(double value) {
  CheckPhysicalProperty("DragCoefficient", value, false);
  drag_coefficient_ = value;
}

void Satellite::set_drag_area(double value) {
  CheckPhysicalProperty("DragArea", value, false);
  drag_area_ = value;
}

void Satellite::set_reflectivity_coefficient(double value) {
  CheckPhysicalProperty("ReflectivityCoefficient", value, false);
  reflectivity_coefficient_ = value;
}

void Satellite::set_srp_area(double value) {
  CheckPhysicalProperty("SRPArea", value, false);
  srp_area_ = value;
}

// === Визуальные опции (Base.setproperty!) ===

void Satellite::set_marker_color(const Rgb& color) {
  marker_color_ = CheckColor("MarkerColor", color);
}

void Satellite::set_marker_color(const std::string& color) {
  marker_color_ = CheckColor("MarkerColor", color);
}

void Satellite::set_marker_size(double value) {
  CheckSatelliteRange("MarkerSize", value, kJuliaEps, 30.0, FormatJuliaNumber(kJuliaEps),
                      "30");
  marker_size_ = value;
}

void Satellite::set_label_font_color(const Rgb& color) {
  label_font_color_ = CheckColor("LabelFontColor", color);
}

void Satellite::set_label_font_color(const std::string& color) {
  label_font_color_ = CheckColor("LabelFontColor", color);
}

void Satellite::set_label_font_size(double value) {
  CheckSatelliteRange("LabelFontSize", value, 6.0, 30.0, "6", "30");
  label_font_size_ = value;
}

void Satellite::set_visual_3d_model(const std::string& model) {
  visual_3d_model_ = CheckVisual3DModel(model);
}

void Satellite::set_visual_3d_model_scale(double value) {
  if (!(value > 0.0)) {
    throw ScenarioError("`Visual3DModelScale` must be positive");
  }
  visual_3d_model_scale_ = value;
}

// === pointAt ===

int PointingTargetMode(int target_type) {
  // _pointing_target_mode: Satellite -> 1, GroundStation -> 2, Platform -> 7.
  switch (target_type) {
    case kSatellite:
      return kPointingSatellite;
    case kGroundStation:
      return kPointingGroundStation;
    case kPlatform:
      return kPointingPlatform;
    default:
      throw ScenarioError(
          std::string(kSscMsg) + "`pointAt` target of type `Type = " +
          std::to_string(target_type) +
          "` is not supported. Use a satellite, platform, or ground station object.");
  }
}

void Satellite::PointAtObject(std::int64_t target_id, int target_type) {
  const int mode = PointingTargetMode(target_type);
  if (target_id == id_) {
    throw ScenarioError(std::string(kSscMsg) +
                        "a satellite cannot point at itself (ID " + std::to_string(id_) +
                        ").");
  }
  pointing_mode_ = mode;
  pointing_target_id_ = target_id;
}

void Satellite::PointAtCoordinates(const std::vector<double>& lat_lon_alt) {
  if (lat_lon_alt.size() != 3) {
    throw ScenarioError(std::string(kSscMsg) +
                        "`pointAt` coordinates must be a [lat; lon; alt] vector of 3 "
                        "elements, got " +
                        std::to_string(lat_lon_alt.size()) + ".");
  }
  const double latitude = PointingCoordinate("latitude", lat_lon_alt[0], -90.0, 90.0);
  const double longitude = WrapLongitude180(lat_lon_alt[1]);
  const double altitude = PointingCoordinate("altitude", lat_lon_alt[2], -kInfinity, kInfinity);

  pointing_mode_ = kPointingCoordinates;
  pointing_target_id_ = 0;
  pointing_coordinates_ = GeographicToITRF(
      Vec3{Deg2Rad(latitude), Deg2Rad(longitude), altitude});
}

void Satellite::PointAtMode(const std::string& mode) {
  if (mode != "nadir") {
    throw ScenarioError(std::string(kSscMsg) + "`pointAt` mode \"" + mode +
                        "\" is not supported. Use \"nadir\".");
  }
  pointing_mode_ = kPointingNadir;
  pointing_target_id_ = 0;
  // Julia: sat.CustomAttitude = DataFrame() + сброс CustomAttitudeDefault/
  // CoordFrame/Format.
  custom_attitude_ = Table();
  custom_attitude_default_ = "nadir";
  custom_attitude_coord_frame_ = "inertial";
  custom_attitude_format_ = "quaternion";
}

// pointAt(sat, table; CoordinateFrame, ExtrapolationMethod, Format):
// _attitude_options + _attitude_columns + _attitude_variables + AttitudeTable.
void Satellite::SetCustomAttitudeTable(const Table& table,
                                       const std::string& coordinate_frame,
                                       const std::string& extrapolation_method,
                                       const std::string& format) {
  if (!Contains(kAttitudeCoordinateFrames, coordinate_frame)) {
    throw ScenarioError(std::string(kSscMsg) + "`CoordinateFrame` = \"" +
                        coordinate_frame +
                        "\" is not supported. Use \"inertial\", \"ecef\", or \"ned\".");
  }
  if (!Contains(kAttitudeExtrapolationMethods, extrapolation_method)) {
    throw ScenarioError(std::string(kSscMsg) + "`ExtrapolationMethod` = \"" +
                        extrapolation_method +
                        "\" is not supported. Use \"nadir\" or \"fixed\".");
  }
  if (!Contains(kAttitudeFormats, format)) {
    throw ScenarioError(std::string(kSscMsg) + "`Format` = \"" + format +
                        "\" is not supported. Use \"quaternion\" or \"euler\".");
  }

  // В C++ Table время хранится в time(), а не в колонках (см. core/tables.h).
  if (table.time().empty()) {
    throw ScenarioError(std::string(kSscMsg) +
                        "custom attitude table must have a `Time` column.");
  }

  std::vector<std::string> names;
  for (const std::string& name : table.column_names()) {
    if (name != "Time") {
      names.push_back(name);
    }
  }

  const std::size_t expected_columns = AttitudeColumns(format);
  if (names.size() != expected_columns) {
    throw ScenarioError(std::string(kSscMsg) + "custom attitude table with `Format` = \"" +
                        format + "\" must have " + std::to_string(expected_columns) +
                        " value columns, got " + std::to_string(names.size()) + ".");
  }

  // variables = reduce(hcat, [Float64.(table[!, name]) for name in names])
  std::vector<std::vector<double>> variables;
  for (const std::string& name : names) {
    variables.push_back(table.Column(name));
  }
  // _attitude_variables: euler -> добавляется нулевая колонка (4-я компонента),
  // имена при этом остаются имена таблицы (как в Julia).
  if (format == "euler") {
    variables.push_back(std::vector<double>(table.nrow(), 0.0));
  }

  Matrix matrix(table.nrow(), variables.size());
  for (std::size_t column = 0; column < variables.size(); ++column) {
    for (std::size_t row = 0; row < table.nrow(); ++row) {
      matrix.at(row, column) = variables[column][row];
    }
  }

  // AttitudeTable(...): проверки пустоты/размеров/конечности + сортировка по Time.
  const AttitudeTable attitude_table(table.time(), matrix, names);

  // Julia хранит CustomAttitude как AttitudeTable (VariableNames длины 3 при
  // euler и Variables из 4 колонок). В C++ это Table, где имена колонок
  // обязательны: недостающие имена дополняются «qN» (как в AttitudeTable).
  std::vector<std::string> column_names = attitude_table.variable_names();
  for (std::size_t column = column_names.size(); column < matrix.cols(); ++column) {
    column_names.push_back("q" + std::to_string(column + 1));
  }

  custom_attitude_ = Table(attitude_table.row_times(), column_names,
                           std::vector<std::vector<double>>());
  for (std::size_t column = 0; column < column_names.size(); ++column) {
    std::vector<double> values(attitude_table.size());
    for (std::size_t row = 0; row < attitude_table.size(); ++row) {
      values[row] = attitude_table.variables().at(row, column);
    }
    custom_attitude_.AppendColumn(column_names[column], values);
  }

  // Julia: sat.PointingMode = 5 (режим «кастомная ориентация»).
  pointing_mode_ = kPointingNone;
  pointing_target_id_ = 0;
  custom_attitude_coord_frame_ = coordinate_frame;
  custom_attitude_default_ = extrapolation_method;
  custom_attitude_format_ = format;
}

}  // namespace scenario
