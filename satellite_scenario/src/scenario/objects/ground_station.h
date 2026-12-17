// Перенос src/core/so_groundstation.jl (GroundStation, updateMask!).
//
// ReadOnly-поля Julia (Name, ID, Latitude, Longitude, Altitude, Accesses,
// Eclipse, ConicalSensors, Gimbals, Transmitters, Receivers) переданы как
// private с публичными геттерами; меняются только методами движка
// (friend class Simulator / set_name / set_id).
//
// Вложенные коллекции (гироблоки, приёмники и т.д.) в Julia — Vector{Gimbal};
// в C++ — std::vector<std::shared_ptr<...>>, так как эти объекты одновременно
// хранятся в Simulator и во владении родителя (shared_ptr — реальное
// разделение владения, как и в исходнике).
#ifndef SCENARIO_OBJECTS_GROUND_STATION_H_
#define SCENARIO_OBJECTS_GROUND_STATION_H_

#include <cstdint>
#include <memory>
#include <string>
#include <variant>
#include <vector>

#include "scenario/core/color.h"
#include "scenario/core/linalg.h"
#include "scenario/objects/assets.h"
#include "scenario/objects/options.h"
#include "scenario/core/time.h"

namespace scenario {

class Gimbal;
class Simulator;

class GroundStation {
 public:
  // MaskElevationAngle: Real или вектор (Julia Union{Real, AbstractArray})
  using MaskAngle = std::variant<double, std::vector<double>>;

  struct Options {
    std::string name = "Ground station 1";
    std::int64_t id = 1;
    double latitude = 42.3001;
    double longitude = -71.3504;
    double altitude = 0.0;
    CoordinateAxes coordinate_axes;
    double min_elevation_angle = 0.0;
    MaskAngle mask_elevation_angle{0.0};
    std::vector<double> mask_azimuth_edges;  // пусто -> LinRange(0, 360, n+1)
    Rgb marker_color{{1.0, 0.0, 0.0}};
    double marker_size = 10.0;
    bool show_label = true;
    Rgb label_font_color{{1.0, 1.0, 1.0}};
    double label_font_size = 15.0;
  };

  // Julia: GroundStation() вызывает конструктор с kwargs, в том числе
  // MaskAzimuthEdges = LinRange(0, 360, length(MaskElevationAngle) + 1);
  // = default этой инициализации не делает, поэтому конструктор в .cpp.
  GroundStation();
  explicit GroundStation(const Options& options);
  // Определена в .cpp: нужны полные типы Gimbal/Transmitter/Receiver.
  ~GroundStation();
  GroundStation(GroundStation&&) noexcept;
  GroundStation& operator=(GroundStation&&) noexcept;
  GroundStation(const GroundStation&);
  GroundStation& operator=(const GroundStation&);

  // ReadOnly-поля
  const std::string& name() const { return name_; }
  std::int64_t id() const { return id_; }
  double latitude() const { return latitude_; }
  double longitude() const { return longitude_; }
  double altitude() const { return altitude_; }
  int type() const { return kGroundStation; }
  std::int64_t grand_parent_simulator_id() const { return grand_parent_simulator_id_; }
  std::int64_t grand_parent_type() const { return grand_parent_type_; }
  const std::vector<std::shared_ptr<Access>>& accesses() const { return accesses_; }
  const std::vector<std::shared_ptr<Eclipse>>& eclipse() const { return eclipse_; }
  const std::vector<std::shared_ptr<ConicalSensor>>& conical_sensors() const {
    return conical_sensors_;
  }
  const std::vector<std::shared_ptr<Gimbal>>& gimbals() const { return gimbals_; }
  const std::vector<std::shared_ptr<Transmitter>>& transmitters() const {
    return transmitters_;
  }
  const std::vector<std::shared_ptr<Receiver>>& receivers() const {
    return receivers_;
  }

  // mutable-геттеры списков — фабрикам сценария (_attach_asset!).
  std::vector<std::shared_ptr<Access>>* mutable_accesses() { return &accesses_; }
  std::vector<std::shared_ptr<Eclipse>>* mutable_eclipse() { return &eclipse_; }
  std::vector<std::shared_ptr<ConicalSensor>>* mutable_conical_sensors() {
    return &conical_sensors_;
  }
  std::vector<std::shared_ptr<Gimbal>>* mutable_gimbals() { return &gimbals_; }
  std::vector<std::shared_ptr<Transmitter>>* mutable_transmitters() { return &transmitters_; }
  std::vector<std::shared_ptr<Receiver>>* mutable_receivers() { return &receivers_; }

  // Открытые поля
  const CoordinateAxes& coordinate_axes() const { return coordinate_axes_; }
  void set_coordinate_axes(const CoordinateAxes& value) { coordinate_axes_ = value; }
  double min_elevation_angle() const { return min_elevation_angle_; }
  void set_min_elevation_angle(double value);
  const MaskAngle& mask_elevation_angle() const { return mask_elevation_angle_; }
  const std::vector<double>& mask_azimuth_edges() const { return mask_azimuth_edges_; }
  // updateMask! (so_groundstation.jl)
  void UpdateMask(const MaskAngle& mask_elevation_angle,
                  const std::vector<double>& mask_azimuth_edges);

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

  // Служебные состояния (в Julia — публичные поля с подчёркиванием: _Position и
  // т.д.; доступ через мутабельные указатели, как у Satellite).
  const Vec3& position() const { return position_; }
  Vec3* mutable_position() { return &position_; }
  const Vec3& position_itrf() const { return position_itrf_; }
  Vec3* mutable_position_itrf() { return &position_itrf_; }
  const Vec3& velocity() const { return velocity_; }
  Vec3* mutable_velocity() { return &velocity_; }
  const Vec3& velocity_itrf() const { return velocity_itrf_; }
  Vec3* mutable_velocity_itrf() { return &velocity_itrf_; }
  const Dcm& itrf2body_transform() const { return itrf2body_transform_; }
  Dcm* mutable_itrf2body_transform() { return &itrf2body_transform_; }
  const Dcm& ned2body_transform() const { return ned2body_transform_; }
  Dcm* mutable_ned2body_transform() { return &ned2body_transform_; }
  const Matrix& position_history() const { return position_history_; }
  Matrix* mutable_position_history() { return &position_history_; }
  const Matrix& velocity_history() const { return velocity_history_; }
  Matrix* mutable_velocity_history() { return &velocity_history_; }
  const Matrix& position_itrf_history() const { return position_itrf_history_; }
  Matrix* mutable_position_itrf_history() { return &position_itrf_history_; }
  const Matrix& velocity_itrf_history() const { return velocity_itrf_history_; }
  Matrix* mutable_velocity_itrf_history() { return &velocity_itrf_history_; }
  const Matrix& attitude_history() const { return attitude_history_; }
  Matrix* mutable_attitude_history() { return &attitude_history_; }
  const DcmHistory& itrf2body_transform_history() const {
    return itrf2body_transform_history_;
  }
  DcmHistory* mutable_itrf2body_transform_history() {
    return &itrf2body_transform_history_;
  }
  const DcmHistory& ned2body_transform_history() const {
    return ned2body_transform_history_;
  }
  DcmHistory* mutable_ned2body_transform_history() {
    return &ned2body_transform_history_;
  }
  const std::vector<double>& latitude_history() const { return latitude_history_; }
  std::vector<double>* mutable_latitude_history() { return &latitude_history_; }
  const std::vector<double>& longitude_history() const { return longitude_history_; }
  std::vector<double>* mutable_longitude_history() { return &longitude_history_; }
  const std::vector<double>& altitude_history() const { return altitude_history_; }
  std::vector<double>* mutable_altitude_history() { return &altitude_history_; }

 private:
  friend class Simulator;
  friend class SatelliteScenario;

  void set_name(const std::string& name) { name_ = name; }  // setGroundStationName!
  void set_id(std::int64_t id) { id_ = id; }
  void set_position(const Vec3& value) { position_ = value; }
  void set_position_itrf(const Vec3& value) { position_itrf_ = value; }
  void set_velocity_itrf(const Vec3& value) { velocity_itrf_ = value; }
  void set_itrf2body_transform(const Dcm& value) { itrf2body_transform_ = value; }
  void set_grand_parent(std::int64_t id, int type) {
    grand_parent_simulator_id_ = id;
    grand_parent_type_ = type;
  }
  void set_position_itrf_history(const Matrix& value) { position_itrf_history_ = value; }
  void set_latitude_history(const std::vector<double>& value) { latitude_history_ = value; }
  void set_longitude_history(const std::vector<double>& value) {
    longitude_history_ = value;
  }
  void set_altitude_history(const std::vector<double>& value) { altitude_history_ = value; }

  std::string name_ = "Ground station 1";
  std::int64_t id_ = 1;
  double latitude_ = 42.3001;
  double longitude_ = -71.3504;
  double altitude_ = 0.0;
  CoordinateAxes coordinate_axes_;
  double min_elevation_angle_ = 0.0;
  MaskAngle mask_elevation_angle_{0.0};
  std::vector<double> mask_azimuth_edges_;
  std::vector<std::shared_ptr<Access>> accesses_;
  std::vector<std::shared_ptr<Eclipse>> eclipse_;
  std::vector<std::shared_ptr<ConicalSensor>> conical_sensors_;
  std::vector<std::shared_ptr<Gimbal>> gimbals_;
  std::vector<std::shared_ptr<Transmitter>> transmitters_;
  std::vector<std::shared_ptr<Receiver>> receivers_;
  Rgb marker_color_{{1.0, 0.0, 0.0}};
  double marker_size_ = 10.0;
  bool show_label_ = true;
  Rgb label_font_color_{{1.0, 1.0, 1.0}};
  double label_font_size_ = 15.0;

  std::int64_t type_ = kGroundStation;
  std::int64_t grand_parent_simulator_id_ = 0;
  std::int64_t grand_parent_type_ = kGroundStation;
  Vec3 position_;
  Vec3 position_itrf_;
  Vec3 velocity_;
  Vec3 velocity_itrf_;
  Dcm itrf2body_transform_ = Dcm::Identity();
  Dcm ned2body_transform_ = Dcm::Identity();
  Matrix position_history_ = Matrix::Zeros(3, 0);
  Matrix velocity_history_ = Matrix::Zeros(3, 0);
  Matrix position_itrf_history_ = Matrix::Zeros(3, 0);
  Matrix velocity_itrf_history_ = Matrix::Zeros(3, 0);
  Matrix attitude_history_ = Matrix::Zeros(3, 0);
  DcmHistory itrf2body_transform_history_;
  DcmHistory ned2body_transform_history_;
  std::vector<double> latitude_history_;
  std::vector<double> longitude_history_;
  std::vector<double> altitude_history_;
};

}  // namespace scenario

#endif  // SCENARIO_OBJECTS_GROUND_STATION_H_
