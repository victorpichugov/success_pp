// Перенос src/core/so_platform.jl (Platform).
#ifndef SCENARIO_OBJECTS_PLATFORM_H_
#define SCENARIO_OBJECTS_PLATFORM_H_

#include <cstdint>
#include <memory>
#include <string>
#include <vector>

#include "scenario/core/color.h"
#include "scenario/core/linalg.h"
#include "scenario/objects/assets.h"
#include "scenario/objects/options.h"
#include "scenario/core/tables.h"
#include "scenario/core/time.h"
#include "scenario/propagators/trajectory.h"

namespace scenario {

// so_platform.jl: списки вложенных активов (ConicalSensors/Gimbals/... —
// ReadOnly{Vector{...}}); Gimbal объявлен в objects/gimbal.h.
class Gimbal;

class Platform {
 public:
  struct Options {
    std::int64_t id = 0;
    int type = kPlatform;
    std::int64_t grand_parent_simulator_id = 0;
    std::int64_t grand_parent_type = kPlatform;
    int propagator_type = kPropagatorTrajectory;
    std::shared_ptr<Trajectory> propagator_trajectory;
    std::string custom_attitude_default = "nadir";
    std::string custom_attitude_coord_frame = "inertial";
    std::string custom_attitude_format = "quaternion";
    Matrix position_history = Matrix::Zeros(3, 0);
    Matrix position_itrf_history = Matrix::Zeros(3, 0);
    Matrix velocity_history = Matrix::Zeros(3, 0);
    Matrix velocity_itrf_history = Matrix::Zeros(3, 0);
    Matrix attitude_history = Matrix::Zeros(3, 0);
    DcmHistory itrf2body_transform_history;
    DcmHistory ned2body_transform_history;
    std::string name = "Platform 1";
    CoordinateAxes coordinate_axes;
    Rgb marker_color{{0.7176, 0.2745, 1.0}};
    double marker_size = 6.0;
    bool show_label = true;
    Rgb label_font_color{{1.0, 1.0, 1.0}};
    double label_font_size = 15.0;
    std::string visual_3d_model;
    double visual_3d_model_scale = 1.0;
  };

  Platform() = default;
  explicit Platform(const Options& options);

  std::int64_t id() const { return id_; }
  void set_id(std::int64_t id) { id_ = id; }
  int type() const { return type_; }
  std::int64_t grand_parent_simulator_id() const { return grand_parent_simulator_id_; }
  std::int64_t grand_parent_type() const { return grand_parent_type_; }
  void set_grand_parent(std::int64_t id, int type) {
    grand_parent_simulator_id_ = id;
    grand_parent_type_ = type;
  }

  int propagator_type() const { return propagator_type_; }
  Trajectory* propagator_trajectory() { return propagator_trajectory_.get(); }
  const Trajectory* propagator_trajectory() const { return propagator_trajectory_.get(); }
  void SetPropagatorTrajectory(const std::shared_ptr<Trajectory>& propagator);

  const Vec3& position() const { return position_; }
  Vec3* mutable_position() { return &position_; }
  const Matrix& position_history() const { return position_history_; }
  Matrix* mutable_position_history() { return &position_history_; }
  const Vec3& position_itrf() const { return position_itrf_; }
  Vec3* mutable_position_itrf() { return &position_itrf_; }
  const Matrix& position_itrf_history() const { return position_itrf_history_; }
  Matrix* mutable_position_itrf_history() { return &position_itrf_history_; }
  const Vec3& velocity() const { return velocity_; }
  Vec3* mutable_velocity() { return &velocity_; }
  const Matrix& velocity_history() const { return velocity_history_; }
  Matrix* mutable_velocity_history() { return &velocity_history_; }
  const Vec3& velocity_itrf() const { return velocity_itrf_; }
  Vec3* mutable_velocity_itrf() { return &velocity_itrf_; }
  const Matrix& velocity_itrf_history() const { return velocity_itrf_history_; }
  Matrix* mutable_velocity_itrf_history() { return &velocity_itrf_history_; }
  double latitude() const { return latitude_; }
  double longitude() const { return longitude_; }
  double altitude() const { return altitude_; }
  void set_latitude(double value) { latitude_ = value; }
  void set_longitude(double value) { longitude_ = value; }
  void set_altitude(double value) { altitude_ = value; }
  const std::vector<double>& latitude_history() const { return latitude_history_; }
  std::vector<double>* mutable_latitude_history() { return &latitude_history_; }
  const std::vector<double>& longitude_history() const { return longitude_history_; }
  std::vector<double>* mutable_longitude_history() { return &longitude_history_; }
  const std::vector<double>& altitude_history() const { return altitude_history_; }
  std::vector<double>* mutable_altitude_history() { return &altitude_history_; }
  const Vec3& attitude() const { return attitude_; }
  Vec3* mutable_attitude() { return &attitude_; }
  const Matrix& attitude_history() const { return attitude_history_; }
  Matrix* mutable_attitude_history() { return &attitude_history_; }
  const Dcm& itrf2body_transform() const { return itrf2body_transform_; }
  Dcm* mutable_itrf2body_transform() { return &itrf2body_transform_; }
  const DcmHistory& itrf2body_transform_history() const {
    return itrf2body_transform_history_;
  }
  DcmHistory* mutable_itrf2body_transform_history() {
    return &itrf2body_transform_history_;
  }
  const Dcm& ned2body_transform() const { return ned2body_transform_; }
  Dcm* mutable_ned2body_transform() { return &ned2body_transform_; }
  const DcmHistory& ned2body_transform_history() const {
    return ned2body_transform_history_;
  }
  DcmHistory* mutable_ned2body_transform_history() {
    return &ned2body_transform_history_;
  }

  const std::string& name() const { return name_; }
  void set_name(const std::string& name) { name_ = name; }  // setPlatformName!
  const CoordinateAxes& coordinate_axes() const { return coordinate_axes_; }
  void set_coordinate_axes(const CoordinateAxes& value) { coordinate_axes_ = value; }
  const Rgb& marker_color() const { return marker_color_; }
  void set_marker_color(const Rgb& color);
  void set_marker_color(const std::string& color);
  double marker_size() const { return marker_size_; }
  void set_marker_size(double value);
  bool show_label() const { return show_label_; }
  void set_show_label(bool value) { show_label_ = value; }
  const Rgb& label_font_color() const { return label_font_color_; }
  void set_label_font_color(const Rgb& color);
  void set_label_font_color(const std::string& color);
  double label_font_size() const { return label_font_size_; }
  void set_label_font_size(double value);
  const std::string& visual_3d_model() const { return visual_3d_model_; }
  void set_visual_3d_model(const std::string& model);
  double visual_3d_model_scale() const { return visual_3d_model_scale_; }
  void set_visual_3d_model_scale(double value);

  // so_platform.jl: ConicalSensors/Gimbals/Transmitters/Receivers/Accesses/
  // Eclipse (ReadOnly{Vector{...}}); mutable-геттеры — для _attach_asset!.
  const std::vector<std::shared_ptr<ConicalSensor>>& conical_sensors() const {
    return conical_sensors_;
  }
  const std::vector<std::shared_ptr<Gimbal>>& gimbals() const { return gimbals_; }
  const std::vector<std::shared_ptr<Transmitter>>& transmitters() const {
    return transmitters_;
  }
  const std::vector<std::shared_ptr<Receiver>>& receivers() const { return receivers_; }
  const std::vector<std::shared_ptr<Access>>& accesses() const { return accesses_; }
  const std::vector<std::shared_ptr<Eclipse>>& eclipse() const { return eclipse_; }

  std::vector<std::shared_ptr<ConicalSensor>>* mutable_conical_sensors() {
    return &conical_sensors_;
  }
  std::vector<std::shared_ptr<Gimbal>>* mutable_gimbals() { return &gimbals_; }
  std::vector<std::shared_ptr<Transmitter>>* mutable_transmitters() { return &transmitters_; }
  std::vector<std::shared_ptr<Receiver>>* mutable_receivers() { return &receivers_; }
  std::vector<std::shared_ptr<Access>>* mutable_accesses() { return &accesses_; }
  std::vector<std::shared_ptr<Eclipse>>* mutable_eclipse() { return &eclipse_; }

  const std::string& custom_attitude_default() const {
    return custom_attitude_default_;
  }
  const std::string& custom_attitude_coord_frame() const {
    return custom_attitude_coord_frame_;
  }
  const std::string& custom_attitude_format() const {
    return custom_attitude_format_;
  }
  void SetCustomAttitude(const std::string& default_mode,
                         const std::string& coordinate_frame,
                         const std::string& format);

 private:
  std::int64_t id_ = 0;
  int type_ = kPlatform;
  std::int64_t grand_parent_simulator_id_ = 0;
  std::int64_t grand_parent_type_ = kPlatform;

  int propagator_type_ = kPropagatorTrajectory;
  std::shared_ptr<Trajectory> propagator_trajectory_;
  Table custom_attitude_;
  std::string custom_attitude_default_ = "nadir";
  std::string custom_attitude_coord_frame_ = "inertial";
  std::string custom_attitude_format_ = "quaternion";

  Vec3 position_;
  Matrix position_history_ = Matrix::Zeros(3, 0);
  Vec3 position_itrf_;
  Matrix position_itrf_history_ = Matrix::Zeros(3, 0);
  Vec3 velocity_;
  Matrix velocity_history_ = Matrix::Zeros(3, 0);
  Vec3 velocity_itrf_;
  Matrix velocity_itrf_history_ = Matrix::Zeros(3, 0);
  double latitude_ = 0.0;
  double longitude_ = 0.0;
  double altitude_ = 0.0;
  std::vector<double> latitude_history_;
  std::vector<double> longitude_history_;
  std::vector<double> altitude_history_;
  Vec3 attitude_;
  Matrix attitude_history_ = Matrix::Zeros(3, 0);
  Dcm itrf2body_transform_ = Dcm::Identity();
  DcmHistory itrf2body_transform_history_;
  Dcm ned2body_transform_ = Dcm::Identity();
  DcmHistory ned2body_transform_history_;

  std::string name_ = "Platform 1";
  CoordinateAxes coordinate_axes_;
  Rgb marker_color_{{0.7176, 0.2745, 1.0}};
  double marker_size_ = 6.0;
  bool show_label_ = true;
  Rgb label_font_color_{{1.0, 1.0, 1.0}};
  double label_font_size_ = 15.0;
  std::string visual_3d_model_;
  double visual_3d_model_scale_ = 1.0;

  std::vector<std::shared_ptr<ConicalSensor>> conical_sensors_;
  std::vector<std::shared_ptr<Gimbal>> gimbals_;
  std::vector<std::shared_ptr<Transmitter>> transmitters_;
  std::vector<std::shared_ptr<Receiver>> receivers_;
  std::vector<std::shared_ptr<Access>> accesses_;
  std::vector<std::shared_ptr<Eclipse>> eclipse_;
};

}  // namespace scenario

#endif  // SCENARIO_OBJECTS_PLATFORM_H_
