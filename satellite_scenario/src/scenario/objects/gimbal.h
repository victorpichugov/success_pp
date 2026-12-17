// Перенос src/core/so_gimbal.jl (Gimbal, pointAt).
#ifndef SCENARIO_OBJECTS_GIMBAL_H_
#define SCENARIO_OBJECTS_GIMBAL_H_

#include <cstdint>
#include <memory>
#include <string>
#include <vector>

#include "scenario/core/linalg.h"
#include "scenario/objects/assets.h"
#include "scenario/objects/options.h"
#include "scenario/core/tables.h"
#include "scenario/core/time.h"

namespace scenario {

class Gimbal {
 public:
  struct Options {
    std::int64_t id = 0;
    int type = kGimbal;
    std::int64_t parent_simulator_id = 0;
    std::int64_t parent_type = 0;
    std::int64_t grand_parent_simulator_id = 0;
    std::int64_t grand_parent_type = 0;
    int pointing_mode = kPointingNone;
    std::int64_t pointing_target_id = 0;
    std::int64_t pointing_target = 0;
    Matrix position_history = Matrix::Zeros(3, 0);
    Matrix position_itrf_history = Matrix::Zeros(3, 0);
    Matrix velocity_history = Matrix::Zeros(3, 0);
    Matrix velocity_itrf_history = Matrix::Zeros(3, 0);
    Matrix attitude_history = Matrix::Zeros(3, 0);
    std::string name = "Gimbal 1";
    CoordinateAxes coordinate_axes;
  };

  Gimbal() = default;
  explicit Gimbal(const Options& options);
  ~Gimbal();
  Gimbal(Gimbal&&) noexcept;
  Gimbal& operator=(Gimbal&&) noexcept;
  Gimbal(const Gimbal&);
  Gimbal& operator=(const Gimbal&);

  std::int64_t id() const { return id_; }
  void set_id(std::int64_t id) { id_ = id; }
  int type() const { return type_; }
  std::int64_t parent_simulator_id() const { return parent_simulator_id_; }
  std::int64_t parent_type() const { return parent_type_; }
  std::int64_t grand_parent_simulator_id() const { return grand_parent_simulator_id_; }
  std::int64_t grand_parent_type() const { return grand_parent_type_; }
  void SetParentLinks(std::int64_t parent_id, std::int64_t parent_type,
                      std::int64_t grand_parent_id, std::int64_t grand_parent_type) {
    parent_simulator_id_ = parent_id;
    parent_type_ = parent_type;
    grand_parent_simulator_id_ = grand_parent_id;
    grand_parent_type_ = grand_parent_type;
  }

  const std::string& name() const { return name_; }
  void set_name(const std::string& name) { name_ = name; }  // setGimbalName!
  const CoordinateAxes& coordinate_axes() const { return coordinate_axes_; }

  const Vec3& mounting_location() const { return mounting_location_; }
  void set_mounting_location(const Vec3& value) { mounting_location_ = value; }
  const Vec3& mounting_angles() const { return mounting_angles_; }
  void set_mounting_angles(const Vec3& value) { mounting_angles_ = value; }

  const std::vector<std::shared_ptr<ConicalSensor>>& conical_sensors() const {
    return conical_sensors_;
  }
  const std::vector<std::shared_ptr<Transmitter>>& transmitters() const {
    return transmitters_;
  }
  const std::vector<std::shared_ptr<Receiver>>& receivers() const {
    return receivers_;
  }

  // mutable-геттеры списков — фабрикам сценария (_attach_asset!).
  std::vector<std::shared_ptr<ConicalSensor>>* mutable_conical_sensors() {
    return &conical_sensors_;
  }
  std::vector<std::shared_ptr<Transmitter>>* mutable_transmitters() { return &transmitters_; }
  std::vector<std::shared_ptr<Receiver>>* mutable_receivers() { return &receivers_; }

  int pointing_mode() const { return pointing_mode_; }
  void set_pointing_mode(int mode) { pointing_mode_ = mode; }
  std::int64_t pointing_target_id() const { return pointing_target_id_; }
  void set_pointing_target_id(std::int64_t id) { pointing_target_id_ = id; }
  std::int64_t pointing_target() const { return pointing_target_; }
  void set_pointing_target(std::int64_t value) { pointing_target_ = value; }
  const Vec3& pointing_coordinates() const { return pointing_coordinates_; }
  const Table& custom_angles() const { return custom_angles_; }

  double gimbal_azimuth() const { return gimbal_azimuth_; }
  double gimbal_elevation() const { return gimbal_elevation_; }
  double* mutable_gimbal_azimuth() { return &gimbal_azimuth_; }
  double* mutable_gimbal_elevation() { return &gimbal_elevation_; }
  const std::vector<double>& gimbal_azimuth_history() const {
    return gimbal_azimuth_history_;
  }
  std::vector<double>* mutable_gimbal_azimuth_history() {
    return &gimbal_azimuth_history_;
  }
  const std::vector<double>& gimbal_elevation_history() const {
    return gimbal_elevation_history_;
  }
  std::vector<double>* mutable_gimbal_elevation_history() {
    return &gimbal_elevation_history_;
  }

  MountedStates& states() { return states_; }
  const MountedStates& states() const { return states_; }

  // so_gimbal.jl: pointAt.
  void PointAtObject(std::int64_t target_id, int target_type, std::int64_t self_id);
  void PointAtCoordinates(const std::vector<double>& lat_lon_alt);
  void PointAtMode(const std::string& mode);
  void PointAtTable(const Table& table);
  void PointAtTimeSeries(const TimeSeries& time_series);

 private:
  std::int64_t id_ = 0;
  int type_ = kGimbal;
  std::int64_t parent_simulator_id_ = 0;
  std::int64_t parent_type_ = 0;
  std::int64_t grand_parent_simulator_id_ = 0;
  std::int64_t grand_parent_type_ = 0;

  Vec3 mounting_location_;
  Vec3 mounting_angles_;
  std::vector<std::shared_ptr<ConicalSensor>> conical_sensors_;
  std::vector<std::shared_ptr<Transmitter>> transmitters_;
  std::vector<std::shared_ptr<Receiver>> receivers_;
  std::string name_ = "Gimbal 1";
  CoordinateAxes coordinate_axes_;

  int pointing_mode_ = kPointingNone;
  std::int64_t pointing_target_id_ = 0;
  std::int64_t pointing_target_ = 0;
  Vec3 pointing_coordinates_;
  Table custom_angles_;
  double gimbal_azimuth_ = 0.0;
  std::vector<double> gimbal_azimuth_history_;
  double gimbal_elevation_ = 0.0;
  std::vector<double> gimbal_elevation_history_;

  MountedStates states_;
};

// _check_steering_angles (so_gimbal.jl)
void CheckSteeringAngles(const std::vector<double>& azimuth,
                         const std::vector<double>& elevation);

}  // namespace scenario

#endif  // SCENARIO_OBJECTS_GIMBAL_H_
