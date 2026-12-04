// Перенос so_coordinateaxes.jl, so_centrabodyoptions.jl, so_physicalproperties.jl,
// so_eclipsetype.jl и path_check из utils/utils.jl.
//
// Сообщения об ошибках повторяют тексты макросов src/utils/validation_macro/*
// (для скалярных значений — режим «число») и тексты throw(ArgumentError(...)).
#include "scenario/objects/options.h"

#include <cctype>
#include <filesystem>
#include <string>
#include <utility>

#include "scenario/core/constants.h"

namespace scenario {
namespace {

// Набор VisibilityMode из so_coordinateaxes.jl.
bool IsVisibilityMode(const std::string& mode) {
  return mode == "auto" || mode == "inherit" || mode == "manual";
}

// CentralBodyNames из so_centrabodyoptions.jl.
bool IsCentralBodyName(const std::string& name) {
  static const char* const kNames[] = {"Earth",  "Sun",     "Moon",    "Mercury",
                                       "Venus",  "Mars",    "Jupiter", "Saturn",
                                       "Uranus", "Neptune"};
  for (const char* candidate : kNames) {
    if (name == candidate) {
      return true;
    }
  }
  return false;
}

}  // namespace

// === CoordinateAxes (so_coordinateaxes.jl) ===

CoordinateAxes::CoordinateAxes(double scale, const std::string& visibility_mode) {
  CheckPositive("Scale", scale);
  if (!IsVisibilityMode(visibility_mode)) {
    throw ScenarioError(
        "`VisibilityMode` must be a member of this set: 'auto', 'inherit', 'manual'");
  }
  scale_ = scale;
  visibility_mode_ = visibility_mode;
}

void CoordinateAxes::SetScale(double scale) {
  CheckPositive("Scale", scale);
  scale_ = scale;
}

void CoordinateAxes::SetVisibilityMode(const std::string& visibility_mode) {
  if (!IsVisibilityMode(visibility_mode)) {
    throw ScenarioError(
        "`VisibilityMode` must be a member of this set: 'auto', 'inherit', 'manual'");
  }
  visibility_mode_ = visibility_mode;
}

// === CentralBodyOptions (so_centrabodyoptions.jl) ===

CentralBodyOptions::CentralBodyOptions(const Options& options) {
  // Конструктор: путь проверяется только для Earth + UseEarthOrientationParameters.
  if (options.central_body == "Earth" && options.use_earth_orientation_parameters &&
      !PathCheck(options.earth_orientation_parameter_file)) {
    throw ScenarioError(
        "Unable to load Earth orientation parameter data because the specified Earth "
        "orientation parameter file " +
        options.earth_orientation_parameter_file +
        " was not found. Ensure that the file is on the Engee search path");
  }
  central_body_ = options.central_body;
  use_earth_orientation_parameters_ = options.use_earth_orientation_parameters;
  earth_orientation_parameter_file_ = options.earth_orientation_parameter_file;
}

void CentralBodyOptions::SetCentralBody(const std::string& central_body) {
  if (!IsCentralBodyName(central_body)) {
    throw ScenarioError("`CentralBody` must be a member of this set: 'Sun', 'Mercury', "
                        "'Venus', 'Earth', 'Moon', 'Mars', 'Jupiter', 'Saturn', "
                        "'Uranus', 'Neptune'");
  }
  if (central_body == "Earth" && use_earth_orientation_parameters_ &&
      !PathCheck(earth_orientation_parameter_file_)) {
    throw ScenarioError(
        "Unable to load Earth orientation parameter data because the specified Earth "
        "orientation parameter file " +
        earth_orientation_parameter_file_ +
        " was not found. Ensure that the file is on the Engee search path");
  }
  central_body_ = central_body;
}

void CentralBodyOptions::SetUseEarthOrientationParameters(bool value) {
  // setproperty! :UseEarthOrientationParameters — только проверка типа, path_check нет.
  use_earth_orientation_parameters_ = value;
}

void CentralBodyOptions::SetEarthOrientationParameterFile(const std::string& file) {
  // Julia: endswith(x, "") — тождественно true, проверка на .jld2 никогда не срабатывает.
  if (central_body_ == "Earth" && use_earth_orientation_parameters_ && !PathCheck(file)) {
    throw ScenarioError(
        "Unable to load Earth orientation parameter data because the specified Earth "
        "orientation parameter file " +
        file +
        " was not found. Ensure that the file is on the Engee search path");
  }
  earth_orientation_parameter_file_ = file;
}

// === PhysicalProperties (so_physicalproperties.jl) ===

PhysicalProperties::PhysicalProperties(const Options& options) {
  CheckPositive("Mass", options.mass);
  CheckNonNegative("DragCoefficient", options.drag_coefficient);
  CheckNonNegative("DragArea", options.drag_area);
  CheckNonNegative("ReflectivityCoefficient", options.reflectivity_coefficient);
  CheckNonNegative("SRPArea", options.srp_area);

  mass_ = options.mass;
  drag_coefficient_ = options.drag_coefficient;
  drag_area_ = options.drag_area;
  reflectivity_coefficient_ = options.reflectivity_coefficient;
  srp_area_ = options.srp_area;
}

void PhysicalProperties::SetMass(double value) {
  CheckPositive("Mass", value);
  mass_ = value;
}

void PhysicalProperties::SetDragCoefficient(double value) {
  CheckNonNegative("DragCoefficient", value);
  drag_coefficient_ = value;
}

void PhysicalProperties::SetDragArea(double value) {
  CheckNonNegative("DragArea", value);
  drag_area_ = value;
}

void PhysicalProperties::SetReflectivityCoefficient(double value) {
  CheckNonNegative("ReflectivityCoefficient", value);
  reflectivity_coefficient_ = value;
}

void PhysicalProperties::SetSRPArea(double value) {
  CheckNonNegative("SRPArea", value);
  srp_area_ = value;
}

// === EclipseType (so_eclipsetype.jl) ===

const char* EclipseTypeName(EclipseType type) {
  switch (type) {
    case EclipseType::kUmbra:
      return "Umbra";
    case EclipseType::kSunLight:
      return "SunLight";
    case EclipseType::kPenumbra:
      return "Penumbra";
    case EclipseType::kAntumbra:
      return "Antumbra";
  }
  return "Umbra";
}

// === path_check (utils/utils.jl) ===
//
// Julia: path == isfile(path) || isfile(joinpath(pwd(), path)); сравнение строки с
// Bool ложно, поэтому остаётся проверка файла в текущем каталоге. В C++ это
// std::filesystem::exists (путь без каталога разрешается относительно CWD).
bool PathCheck(const std::string& path) {
  std::error_code code;
  return std::filesystem::exists(std::filesystem::path(path), code);
}

}  // namespace scenario
