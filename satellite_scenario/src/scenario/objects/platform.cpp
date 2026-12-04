// Перенос so_platform.jl: конструктор Platform (валидизация цвета/размеров через
// _satellite_color/_satellite_range/_satellite_visual_model), сеттеры.
#include "scenario/objects/platform.h"

#include <algorithm>
#include <cmath>
#include <string>
#include <vector>

#include "scenario/core/color.h"
#include "scenario/core/constants.h"
#include "scenario/core/format.h"
#include "scenario/core/validation.h"
#include "scenario/objects/options.h"
#include "scenario/objects/visual_model.h"

namespace scenario {
namespace {

// so_satellite.jl: _satellite_range; границы печатаются литералами вызова
// (eps() -> "2.220446049250313e-16", 30 -> "30").
void CheckSatelliteRange(const std::string& name, double value, double low, double high,
                         const std::string& low_text, const std::string& high_text) {
  if (!(std::isfinite(value) && low <= value && value <= high)) {
    throw ScenarioError("`" + name + "` = " + FormatJuliaNumber(value) + " must be in [" +
                        low_text + ", " + high_text + "].");
  }
}

}  // namespace

Platform::Platform(const Options& options)
    : id_(options.id),
      type_(options.type),
      grand_parent_simulator_id_(options.grand_parent_simulator_id),
      grand_parent_type_(options.grand_parent_type),
      propagator_type_(options.propagator_type),
      propagator_trajectory_(options.propagator_trajectory
                                 ? options.propagator_trajectory
                                 : std::make_shared<Trajectory>()),
      custom_attitude_default_(options.custom_attitude_default),
      custom_attitude_coord_frame_(options.custom_attitude_coord_frame),
      custom_attitude_format_(options.custom_attitude_format),
      position_history_(options.position_history),
      position_itrf_history_(options.position_itrf_history),
      velocity_history_(options.velocity_history),
      velocity_itrf_history_(options.velocity_itrf_history),
      attitude_history_(options.attitude_history),
      itrf2body_transform_history_(options.itrf2body_transform_history),
      ned2body_transform_history_(options.ned2body_transform_history),
      name_(options.name),
      coordinate_axes_(options.coordinate_axes),
      marker_color_(options.marker_color),
      marker_size_(options.marker_size),
      show_label_(options.show_label),
      label_font_color_(options.label_font_color),
      label_font_size_(options.label_font_size),
      visual_3d_model_(options.visual_3d_model),
      visual_3d_model_scale_(options.visual_3d_model_scale) {
  marker_color_ = CheckColor("MarkerColor", marker_color_);
  CheckSatelliteRange("MarkerSize", marker_size_, kJuliaEps, 30.0,
                      FormatJuliaNumber(kJuliaEps), "30");
  label_font_color_ = CheckColor("LabelFontColor", label_font_color_);
  CheckSatelliteRange("LabelFontSize", label_font_size_, 6.0, 30.0, "6", "30");
  CheckVisual3DModel(visual_3d_model_);
  if (!(visual_3d_model_scale_ > 0)) {
    throw ScenarioError("`Visual3DModelScale` must be positive");
  }
}

void Platform::SetPropagatorTrajectory(const std::shared_ptr<Trajectory>& propagator) {
  propagator_trajectory_ = propagator ? propagator : std::make_shared<Trajectory>();
  propagator_type_ = kPropagatorTrajectory;
}

void Platform::SetCustomAttitude(const std::string& default_mode,
                                 const std::string& coordinate_frame,
                                 const std::string& format) {
  static const std::vector<std::string> kFrames = {"inertial", "ecef", "ned"};
  static const std::vector<std::string> kMethods = {"nadir", "fixed"};
  static const std::vector<std::string> kFormats = {"quaternion", "euler"};

  const auto contains = [](const std::vector<std::string>& values,
                           const std::string& value) {
    return std::find(values.begin(), values.end(), value) != values.end();
  };

  if (!contains(kFrames, coordinate_frame)) {
    throw ScenarioError(
        "satelliteScenario: custom attitude `CoordinateFrame` must be one of: inertial, "
        "ecef, ned. Received: " +
        coordinate_frame);
  }
  if (!contains(kMethods, default_mode)) {
    throw ScenarioError(
        "satelliteScenario: custom attitude `ExtrapolationMethod` must be one of: "
        "nadir, fixed. Received: " +
        default_mode);
  }
  if (!contains(kFormats, format)) {
    throw ScenarioError(
        "satelliteScenario: custom attitude `Format` must be one of: quaternion, euler. "
        "Received: " +
        format);
  }
  custom_attitude_default_ = default_mode;
  custom_attitude_coord_frame_ = coordinate_frame;
  custom_attitude_format_ = format;
}

void Platform::set_marker_color(const Rgb& color) {
  marker_color_ = CheckColor("MarkerColor", color);
}

void Platform::set_marker_color(const std::string& color) {
  marker_color_ = CheckColor("MarkerColor", color);
}

void Platform::set_marker_size(double value) {
  CheckSatelliteRange("MarkerSize", value, kJuliaEps, 30.0, FormatJuliaNumber(kJuliaEps),
                      "30");
  marker_size_ = value;
}

void Platform::set_label_font_color(const Rgb& color) {
  label_font_color_ = CheckColor("LabelFontColor", color);
}

void Platform::set_label_font_color(const std::string& color) {
  label_font_color_ = CheckColor("LabelFontColor", color);
}

void Platform::set_label_font_size(double value) {
  CheckSatelliteRange("LabelFontSize", value, 6.0, 30.0, "6", "30");
  label_font_size_ = value;
}

void Platform::set_visual_3d_model(const std::string& model) {
  CheckVisual3DModel(model);
  visual_3d_model_ = model;
}

void Platform::set_visual_3d_model_scale(double value) {
  if (!(value > 0)) {
    throw ScenarioError("`Visual3DModelScale` must be positive");
  }
  visual_3d_model_scale_ = value;
}

}  // namespace scenario
