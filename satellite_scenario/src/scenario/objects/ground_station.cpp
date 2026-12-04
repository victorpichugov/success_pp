// Перенос so_groundstation.jl: конструктор GroundStation (валидации @positive /
// @between / @increasing), сеттеры из setproperty!, updateMask!.
#include "scenario/objects/ground_station.h"

#include <cmath>
#include <string>
#include <vector>

#include "scenario/core/color.h"
#include "scenario/core/constants.h"
#include "scenario/core/format.h"
#include "scenario/core/validation.h"

#include "scenario/objects/gimbal.h"

namespace scenario {
namespace {

// so_groundstation.jl: тексты границ в @between печатаются литералами вызова.
const char* const kLowMinus90 = "-90";
const char* const kHigh90 = "90";
const char* const kLow0 = "0";
const char* const kHigh360 = "360";
const char* const kLow6 = "6";
const char* const kHigh30 = "30";

std::string EpsText() { return FormatJuliaNumber(kJuliaEps); }

// Julia: length(MaskElevationAngle) для скала == 1.
std::size_t MaskAngleLength(const GroundStation::MaskAngle& mask) {
  const std::vector<double>* vector = std::get_if<std::vector<double>>(&mask);
  return vector != nullptr ? vector->size() : 1;
}

// collect(Float64, LinRange(0, 360, n + 1))
std::vector<double> LinRange0360(std::size_t count) {
  std::vector<double> result;
  if (count == 0) {
    return result;
  }
  if (count == 1) {
    result.push_back(0.0);
    return result;
  }
  for (std::size_t i = 0; i < count; ++i) {
    result.push_back(360.0 * static_cast<double>(i) / static_cast<double>(count - 1));
  }
  return result;
}

}  // namespace

GroundStation::~GroundStation() = default;
GroundStation::GroundStation(GroundStation&&) noexcept = default;
GroundStation& GroundStation::operator=(GroundStation&&) noexcept = default;
GroundStation::GroundStation(const GroundStation&) = default;
GroundStation& GroundStation::operator=(const GroundStation&) = default;

// Julia: GroundStation() — тот же конструктор, что и с kwargs по умолчанию.
GroundStation::GroundStation() : GroundStation(Options{}) {}

GroundStation::GroundStation(const Options& options)
    : name_(options.name),
      id_(options.id),
      latitude_(options.latitude),
      longitude_(options.longitude),
      altitude_(options.altitude),
      coordinate_axes_(options.coordinate_axes),
      min_elevation_angle_(options.min_elevation_angle),
      mask_elevation_angle_(options.mask_elevation_angle),
      mask_azimuth_edges_(options.mask_azimuth_edges),
      marker_color_(options.marker_color),
      marker_size_(options.marker_size),
      show_label_(options.show_label),
      label_font_color_(options.label_font_color),
      label_font_size_(options.label_font_size) {
  // Маска по умолчанию: MaskAzimuthEdges = LinRange(0, 360, length(MaskElevationAngle)+1)
  if (mask_azimuth_edges_.empty()) {
    mask_azimuth_edges_ = LinRange0360(MaskAngleLength(mask_elevation_angle_) + 1);
  }

  // @positive :ID ID
  if (!(std::isfinite(static_cast<double>(id_)) && id_ > 0)) {
    throw ScenarioError("`ID`: Variable `ID` must be positive. Received: " +
                        std::to_string(id_));
  }
  // @between :Latitude Latitude -90 90
  CheckBetweenScalar("Latitude", latitude_, -90.0, 90.0, kLowMinus90, kHigh90);
  // @between :MinElevationAngle MinElevationAngle -90 90
  CheckBetweenScalar("MinElevationAngle", min_elevation_angle_, -90.0, 90.0, kLowMinus90,
                     kHigh90);
  // @between :MaskElevationAngle MaskElevationAngle -90 90 (скаляр или массив)
  const std::vector<double>* mask_vector = std::get_if<std::vector<double>>(&mask_elevation_angle_);
  if (mask_vector != nullptr) {
    CheckBetweenAll("MaskElevationAngle", *mask_vector, -90.0, 90.0, kLowMinus90, kHigh90);
  } else {
    CheckBetweenScalar("MaskElevationAngle", std::get<double>(mask_elevation_angle_),
                       -90.0, 90.0, kLowMinus90, kHigh90);
  }
  // @between :MaskAzimuthEdges MaskAzimuthEdges 0 360
  CheckBetweenAll("MaskAzimuthEdges", mask_azimuth_edges_, 0.0, 360.0, kLow0, kHigh360);

  // length(MaskAzimuthEdges) == length(MaskElevationAngle) + 1
  if (mask_azimuth_edges_.size() != MaskAngleLength(mask_elevation_angle_) + 1) {
    throw ScenarioError(
        "Length of `MaskAzimuthEdges` must be one more than the length of "
        "`MaskElevationAngle`");
  }

  // _ground_station_color / @between MarkerSize / LabelFontSize / @increasing
  marker_color_ = CheckColor("MarkerColor", marker_color_);
  label_font_color_ = CheckColor("LabelFontColor", label_font_color_);
  CheckBetweenScalar("MarkerSize", marker_size_, kJuliaEps, 30.0, EpsText(), kHigh30);
  CheckBetweenScalar("LabelFontSize", label_font_size_, 6.0, 30.0, kLow6, kHigh30);
  CheckStrictlyIncreasing("MaskAzimuthEdges", mask_azimuth_edges_);

  position_itrf_ = Vec3{0.0, 0.0, 0.0};
}

void GroundStation::set_min_elevation_angle(double value) {
  CheckBetweenScalar("MinElevationAngle", value, -90.0, 90.0, kLowMinus90, kHigh90);
  min_elevation_angle_ = value;
}

void GroundStation::UpdateMask(const MaskAngle& mask_elevation_angle,
                               const std::vector<double>& mask_azimuth_edges) {
  // updateMask! (so_groundstation.jl): @vector + @between + @increasing + длина.
  const std::vector<double>* mask_vector = std::get_if<std::vector<double>>(&mask_elevation_angle);
  if (mask_vector != nullptr) {
    CheckBetweenAll("MaskElevationAngle", *mask_vector, -90.0, 90.0, kLowMinus90,
                    kHigh90);
  } else {
    CheckBetweenScalar("MaskElevationAngle", std::get<double>(mask_elevation_angle),
                       -90.0, 90.0, kLowMinus90, kHigh90);
  }
  CheckBetweenAll("MaskAzimuthEdges", mask_azimuth_edges, 0.0, 360.0, kLow0, kHigh360);
  CheckStrictlyIncreasing("MaskAzimuthEdges", mask_azimuth_edges);
  if (mask_azimuth_edges.size() != MaskAngleLength(mask_elevation_angle) + 1) {
    throw ScenarioError(
        "Length of `MaskAzimuthEdges` must be one more than the length of "
        "`MaskElevationAngle`. Use the `updateMask!` function to set both "
        "`MaskElevationAngle` and `MaskAzimuthEdges`.");
  }
  mask_elevation_angle_ = mask_elevation_angle;
  mask_azimuth_edges_ = mask_azimuth_edges;
}

void GroundStation::set_marker_color(const Rgb& color) {
  marker_color_ = CheckColor("MarkerColor", color);
}

void GroundStation::set_marker_color(const std::string& color) {
  marker_color_ = CheckColor("MarkerColor", color);
}

void GroundStation::set_marker_size(double value) {
  CheckBetweenScalar("MarkerSize", value, kJuliaEps, 30.0, EpsText(), kHigh30);
  marker_size_ = value;
}

void GroundStation::set_label_font_color(const Rgb& color) {
  label_font_color_ = CheckColor("LabelFontColor", color);
}

void GroundStation::set_label_font_color(const std::string& color) {
  label_font_color_ = CheckColor("LabelFontColor", color);
}

void GroundStation::set_label_font_size(double value) {
  CheckBetweenScalar("LabelFontSize", value, 6.0, 30.0, kLow6, kHigh30);
  label_font_size_ = value;
}

}  // namespace scenario
