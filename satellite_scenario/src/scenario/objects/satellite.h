// Перенос src/core/so_satellite.jl (Satellite, AttitudeTable) и функций
// pointAt / physicalProperties / updatePhysicalProperties / updateSatelliteEpochStates!.
#ifndef SCENARIO_OBJECTS_SATELLITE_H_
#define SCENARIO_OBJECTS_SATELLITE_H_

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
#include "scenario/propagators/ephemeris.h"
#include "scenario/propagators/gps.h"
#include "scenario/propagators/kepler.h"
#include "scenario/propagators/sgp4.h"

namespace scenario {

// so_gimbal.jl: тип объявлен в objects/gimbal.h; здесь нужен только как
// элемент списка Gimbals (so_satellite.jl).
class Gimbal;

// so_satellite.jl: struct AttitudeTable (таблица кастомной ориентации).
class AttitudeTable {
 public:
  AttitudeTable() = default;
  // rowTimes + variables (n x m); сортировка по времени в конструкторе.
  AttitudeTable(const std::vector<DateTime>& row_times, const Matrix& variables,
                const std::vector<std::string>& variable_names = {});

  bool empty() const { return row_times_.empty(); }
  std::size_t size() const { return row_times_.size(); }
  const std::vector<DateTime>& row_times() const { return row_times_; }
  const std::vector<std::string>& variable_names() const { return variable_names_; }
  const Matrix& variables() const { return variables_; }

 private:
  std::vector<DateTime> row_times_;
  std::vector<std::string> variable_names_;
  Matrix variables_;
};

class GroundStation;
class Platform;
class Gimbal;

class Satellite {
 public:
  struct Options {
    DateTime time = DateTime(2020, 9, 4);
    std::int64_t id = 0;
    int type = kSatellite;
    std::int64_t grand_parent_simulator_id = 0;
    std::int64_t grand_parent_type = kSatellite;
    int propagator_type = kPropagatorNone;
    int pointing_mode = kPointingNadir;
    std::int64_t pointing_target_id = 0;
    Vec3 pointing_coordinates;
    Table custom_attitude;
    std::string custom_attitude_default = "nadir";
    std::string custom_attitude_coord_frame = "inertial";
    std::string custom_attitude_format = "quaternion";
    Vec3 epoch_position;
    Vec3 epoch_velocity;
    double mass = 4.0;
    double drag_coefficient = 2.179;
    double drag_area = 1.0;
    double reflectivity_coefficient = 1.8;
    double srp_area = 1.0;
    Matrix position_history = Matrix::Zeros(3, 0);
    Matrix position_itrf_history = Matrix::Zeros(3, 0);
    Matrix velocity_history = Matrix::Zeros(3, 0);
    Matrix velocity_itrf_history = Matrix::Zeros(3, 0);
    Matrix attitude_history = Matrix::Zeros(3, 0);
    std::string name = "Satellite 1";
    CoordinateAxes coordinate_axes;
    Rgb marker_color{{1.0, 0.4118, 0.1608}};
    double marker_size = 10.0;
    bool show_label = true;
    Rgb label_font_color{{1.0, 0.4118, 0.1608}};
    double label_font_size = 15.0;
    std::string visual_3d_model;
    double visual_3d_model_scale = 1.0;
  };

  // Julia: Satellite() — конструктор со значениями kwargs по умолчанию
  // (в том числе все пять пропагаторов), поэтому определён в .cpp.
  Satellite();
  explicit Satellite(const Options& options);

  // Идентификация
  std::int64_t id() const { return id_; }
  void set_id(std::int64_t id) { id_ = id; }
  int type() const { return type_; }
  std::int64_t grand_parent_simulator_id() const { return grand_parent_simulator_id_; }
  std::int64_t grand_parent_type() const { return grand_parent_type_; }
  void set_grand_parent(std::int64_t id, int type) {
    grand_parent_simulator_id_ = id;
    grand_parent_type_ = type;
  }

  // Пропагатор: ровно один активный (PropagatorType), остальные пусты, как в
  // Julia (все пять полей существуют, выбран один).
  int propagator_type() const { return propagator_type_; }
  void set_propagator_type(int type) { propagator_type_ = type; }
  TwoBodyKeplerian* propagator_tbk() { return propagator_tbk_.get(); }
  SGP4* propagator_sgp4() { return propagator_sgp4_.get(); }
  SDP4* propagator_sdp4() { return propagator_sdp4_.get(); }
  Ephemeris* propagator_ephemeris() { return propagator_ephemeris_.get(); }
  GPS* propagator_gps() { return propagator_gps_.get(); }
  void SetPropagatorTBK(const TwoBodyKeplerian& propagator);
  void SetPropagatorSGP4(const SGP4& propagator);
  void SetPropagatorSDP4(const SDP4& propagator);
  void SetPropagatorEphemeris(const Ephemeris& propagator);
  void SetPropagatorGPS(const GPS& propagator);

  // Наведение (pointAt)
  int pointing_mode() const { return pointing_mode_; }
  void set_pointing_mode(int mode) { pointing_mode_ = mode; }
  std::int64_t pointing_target_id() const { return pointing_target_id_; }
  void set_pointing_target_id(std::int64_t id) { pointing_target_id_ = id; }
  const Vec3& pointing_coordinates() const { return pointing_coordinates_; }
  void set_pointing_coordinates(const Vec3& value) { pointing_coordinates_ = value; }

  // Кастомная ориентация (so_satellite.jl: CustomAttitude* / pointAt(table))
  const Table& custom_attitude() const { return custom_attitude_; }
  const std::string& custom_attitude_default() const { return custom_attitude_default_; }
  const std::string& custom_attitude_coord_frame() const {
    return custom_attitude_coord_frame_;
  }
  const std::string& custom_attitude_format() const { return custom_attitude_format_; }
  void SetCustomAttitudeTable(const Table& table, const std::string& coordinate_frame,
                              const std::string& extrapolation_method,
                              const std::string& format);

  const Vec3& epoch_position() const { return epoch_position_; }
  const Vec3& epoch_velocity() const { return epoch_velocity_; }
  void set_epoch_position(const Vec3& value) { epoch_position_ = value; }
  void set_epoch_velocity(const Vec3& value) { epoch_velocity_ = value; }

  // Физические свойства (so_satellite.jl: physicalProperties / setters)
  double mass() const { return mass_; }
  double& mass_ref() { return mass_; }
  double drag_coefficient() const { return drag_coefficient_; }
  double& drag_coefficient_ref() { return drag_coefficient_; }
  double drag_area() const { return drag_area_; }
  double& drag_area_ref() { return drag_area_; }
  double reflectivity_coefficient() const { return reflectivity_coefficient_; }
  double& reflectivity_coefficient_ref() { return reflectivity_coefficient_; }
  double srp_area() const { return srp_area_; }
  double& srp_area_ref() { return srp_area_; }
  void set_mass(double value);
  void set_drag_coefficient(double value);
  void set_drag_area(double value);
  void set_reflectivity_coefficient(double value);
  void set_srp_area(double value);

  // Состояния и истории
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
  double* mutable_latitude() { return &latitude_; }
  double* mutable_longitude() { return &longitude_; }
  double* mutable_altitude() { return &altitude_; }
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

  // Визуальные опции; в Julia Name — ReadOnly (меняется только setGroundStationName!-аналогом).
  const std::string& name() const { return name_; }
  void set_name(const std::string& name) { name_ = name; }
  const CoordinateAxes& coordinate_axes() const { return coordinate_axes_; }
  CoordinateAxes* mutable_coordinate_axes() { return &coordinate_axes_; }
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

  // so_satellite.jl: списки вложенных активов родителя
  // (ConicalSensors/Gimbals/Transmitters/Receivers/Accesses/Eclipse,
  // ReadOnly{Vector{...}}); mutable-геттеры нужны фабрикам сценария
  // (_attach_asset!, p-code PrimaryAssetWrapper.addToParent).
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

  // so_satellite.jl: pointAt
  void PointAtObject(std::int64_t target_id, int target_type);
  void PointAtCoordinates(const std::vector<double>& lat_lon_alt);
  void PointAtMode(const std::string& mode);

 private:
  std::int64_t id_ = 0;
  int type_ = kSatellite;
  std::int64_t grand_parent_simulator_id_ = 0;
  std::int64_t grand_parent_type_ = kSatellite;

  int propagator_type_ = kPropagatorNone;
  std::shared_ptr<TwoBodyKeplerian> propagator_tbk_;
  std::shared_ptr<SGP4> propagator_sgp4_;
  std::shared_ptr<SDP4> propagator_sdp4_;
  std::shared_ptr<Ephemeris> propagator_ephemeris_;
  std::shared_ptr<GPS> propagator_gps_;

  int pointing_mode_ = kPointingNadir;
  std::int64_t pointing_target_id_ = 0;
  Vec3 pointing_coordinates_;
  Table custom_attitude_;
  std::string custom_attitude_default_ = "nadir";
  std::string custom_attitude_coord_frame_ = "inertial";
  std::string custom_attitude_format_ = "quaternion";
  Vec3 epoch_position_;
  Vec3 epoch_velocity_;

  double mass_ = 4.0;
  double drag_coefficient_ = 2.179;
  double drag_area_ = 1.0;
  double reflectivity_coefficient_ = 1.8;
  double srp_area_ = 1.0;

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

  std::string name_ = "Satellite 1";
  CoordinateAxes coordinate_axes_;
  Rgb marker_color_{{1.0, 0.4118, 0.1608}};
  double marker_size_ = 10.0;
  bool show_label_ = true;
  Rgb label_font_color_{{1.0, 0.4118, 0.1608}};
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

// _pointing_target_mode (so_satellite.jl): Satellite -> 1, GroundStation -> 2,
// Platform -> 7; иначе ScenarioError.
int PointingTargetMode(int target_type);

}  // namespace scenario

#endif  // SCENARIO_OBJECTS_SATELLITE_H_
