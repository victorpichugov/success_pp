// Простые объекты-обёртки из src/core: CoordinateAxes, CentralBodyOptions,
// PhysicalProperties, AntennaPatternSample, SimIntervals, EclipseType.
//
// Julia ReadOnly (src/abstract_aerospace/service_structs.jl) отображается в
// C++ как поле с private-хранилищем и публичным геттером: читается пользователем,
// меняется только методом объекта (setGroundStationName! и т.п.).
#ifndef SCENARIO_OBJECTS_OPTIONS_H_
#define SCENARIO_OBJECTS_OPTIONS_H_

#include <string>
#include <vector>

#include "scenario/core/color.h"
#include "scenario/core/linalg.h"
#include "scenario/core/time.h"
#include "scenario/core/validation.h"

namespace scenario {

// so_coordinateaxes.jl
class CoordinateAxes {
 public:
  CoordinateAxes() = default;
  CoordinateAxes(double scale, const std::string& visibility_mode);

  double scale() const { return scale_; }
  const std::string& visibility_mode() const { return visibility_mode_; }
  void SetScale(double scale);
  void SetVisibilityMode(const std::string& visibility_mode);

 private:
  double scale_ = 1.0;
  std::string visibility_mode_ = "auto";
};

// so_centrabodyoptions.jl.
// path_check (src/utils/utils.jl) реализован как проверка существования файла.
class CentralBodyOptions {
 public:
  struct Options {
    std::string central_body = "Earth";
    bool use_earth_orientation_parameters = false;
    std::string earth_orientation_parameter_file = "aeroiersdata.jld2";
  };

  CentralBodyOptions() = default;
  explicit CentralBodyOptions(const Options& options);

  const std::string& central_body() const { return central_body_; }
  bool use_earth_orientation_parameters() const {
    return use_earth_orientation_parameters_;
  }
  const std::string& earth_orientation_parameter_file() const {
    return earth_orientation_parameter_file_;
  }

  void SetCentralBody(const std::string& central_body);
  void SetUseEarthOrientationParameters(bool value);
  void SetEarthOrientationParameterFile(const std::string& file);

 private:
  std::string central_body_ = "Earth";
  bool use_earth_orientation_parameters_ = false;
  std::string earth_orientation_parameter_file_ = "aeroiersdata.jld2";
};

// so_physicalproperties.jl
class PhysicalProperties {
 public:
  struct Options {
    double mass = 4.0;
    double drag_coefficient = 2.179;
    double drag_area = 1.0;
    double reflectivity_coefficient = 1.8;
    double srp_area = 1.0;
  };

  PhysicalProperties() = default;
  explicit PhysicalProperties(const Options& options);

  double mass() const { return mass_; }
  double drag_coefficient() const { return drag_coefficient_; }
  double drag_area() const { return drag_area_; }
  double reflectivity_coefficient() const { return reflectivity_coefficient_; }
  double srp_area() const { return srp_area_; }

  void SetMass(double value);
  void SetDragCoefficient(double value);
  void SetDragArea(double value);
  void SetReflectivityCoefficient(double value);
  void SetSRPArea(double value);

 private:
  double mass_ = 4.0;
  double drag_coefficient_ = 2.179;
  double drag_area_ = 1.0;
  double reflectivity_coefficient_ = 1.8;
  double srp_area_ = 1.0;
};

// so_antennapattern.jl
struct AntennaPatternSample {
  double azimuth = 0.0;
  double elevation = 0.0;
  double gain = 0.0;
};

// so_intervals.jl
struct SimIntervals {
  std::vector<DateTime> start_time;
  std::vector<DateTime> end_time;
};

// so_eclipsetype.jl
enum class EclipseType {
  kUmbra = 0,
  kSunLight = 1,
  kPenumbra = 2,
  kAntumbra = 3,
};

// so_eclipsetype.jl: сопоставление имён перечисления (для тестов/печати).
const char* EclipseTypeName(EclipseType type);

// utils/utils.jl: path_check
bool PathCheck(const std::string& path);

}  // namespace scenario

#endif  // SCENARIO_OBJECTS_OPTIONS_H_
