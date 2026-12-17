// Перенос «монтируемых» и служебных объектов симулятора:
// ConicalSensor (so_conicalsensor.jl), Transmitter (so_transmitter.jl),
// Receiver (so_receiver.jl), Access (so_access.jl), Link (so_link.jl),
// FieldOfView (so_fieldofview.jl), Eclipse (so_eclipse.jl),
// так же so_accessstates.jl (структуры состояний доступа).
//
// Общие наборы полей Position*/Velocity*/Attitude*/Transform* соответствуют
// Julia-полям; истории — матрицы 3 x n (Matrix) и 3 x 3 x n (DcmHistory).
#ifndef SCENARIO_OBJECTS_ASSETS_H_
#define SCENARIO_OBJECTS_ASSETS_H_

#include <cstdint>
#include <memory>
#include <optional>
#include <string>
#include <vector>

#include "scenario/core/linalg.h"
#include "scenario/objects/options.h"
#include "scenario/core/tables.h"
#include "scenario/core/time.h"
#include "scenario/propagators/trajectory.h"

namespace scenario {

// Коды типов объектов (so_Simulator.jl / so_*.jl: Type = 1..7)
enum ObjectType {
  kSatellite = 1,
  kGroundStation = 2,
  kConicalSensor = 3,
  kGimbal = 4,
  kTransmitter = 5,
  kReceiver = 6,
  kPlatform = 7,
};

// Коды пропагаторов (so_satellite.jl: PropagatorType)
enum PropagatorType {
  kPropagatorNone = 0,
  kPropagatorTBK = 1,
  kPropagatorSGP4 = 2,
  kPropagatorSDP4 = 3,
  kPropagatorEphemeris = 4,
  kPropagatorGPS = 5,
  kPropagatorTrajectory = 6,
  kPropagatorInitialState = 7,
};

// Режимы наведения (so_satellite.jl: pointAt / _pointing_target_mode)
enum PointingMode {
  kPointingSatellite = 1,
  kPointingGroundStation = 2,
  kPointingCoordinates = 3,
  kPointingNadir = 4,
  kPointingNone = 5,
  kPointingTable = 6,
  kPointingPlatform = 7,
};

// Базовая структура «состояния» монтируемого объекта: позиции/скорости/
// отношения + истории (одинаковый набор полей у ConicalSensor, Transmitter,
// Receiver, Gimbal).
struct MountedStates {
  Vec3 position;
  Matrix position_history = Matrix::Zeros(3, 0);
  Vec3 position_itrf;
  Matrix position_itrf_history = Matrix::Zeros(3, 0);
  Vec3 velocity;
  Matrix velocity_history = Matrix::Zeros(3, 0);
  Vec3 velocity_itrf;
  Matrix velocity_itrf_history = Matrix::Zeros(3, 0);
  double latitude = 0.0;
  double longitude = 0.0;
  double altitude = 0.0;
  std::vector<double> latitude_history;
  std::vector<double> longitude_history;
  std::vector<double> altitude_history;
  Vec3 attitude;
  Matrix attitude_history = Matrix::Zeros(3, 0);
  Dcm itrf2body_transform = Dcm::Identity();
  DcmHistory itrf2body_transform_history;
  // so_gimbal.jl: Ned2BodyTransform(+History) есть только у гироблоков.
  Dcm ned2body_transform = Dcm::Identity();
  DcmHistory ned2body_transform_history;
  // so_transmitter.jl / so_receiver.jl: PointingDirection = [az; el], история 2 x n.
  Vec3 pointing_direction;
  Matrix pointing_direction_history = Matrix::Zeros(2, 0);
};

// so_conicalsensor.jl
class ConicalSensor {
 public:
  struct Options {
    std::int64_t id = 0;
    double max_view_angle = 60.0;
    Matrix position_history = Matrix::Zeros(3, 0);
    Matrix position_itrf_history = Matrix::Zeros(3, 0);
    Matrix velocity_history = Matrix::Zeros(3, 0);
    Matrix velocity_itrf_history = Matrix::Zeros(3, 0);
    Matrix attitude_history = Matrix::Zeros(3, 0);
    DcmHistory itrf2body_transform_history;
  };

  ConicalSensor() = default;
  explicit ConicalSensor(const Options& options);

  std::int64_t id() const { return id_; }
  void set_id(std::int64_t id) { id_ = id; }
  double type() const { return kConicalSensor; }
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

  const Vec3& mounting_location() const { return mounting_location_; }
  const Vec3& mounting_angles() const { return mounting_angles_; }
  void set_mounting_location(const Vec3& value) { mounting_location_ = value; }
  void set_mounting_angles(const Vec3& value) { mounting_angles_ = value; }
  double max_view_angle() const { return max_view_angle_; }
  void set_max_view_angle(double value) { max_view_angle_ = value; }

  MountedStates& states() { return states_; }
  const MountedStates& states() const { return states_; }

 private:
  std::int64_t id_ = 0;
  std::int64_t parent_simulator_id_ = 0;
  std::int64_t parent_type_ = 0;
  std::int64_t grand_parent_simulator_id_ = 0;
  std::int64_t grand_parent_type_ = 0;
  Vec3 mounting_location_;
  Vec3 mounting_angles_;
  double max_view_angle_ = 60.0;
  MountedStates states_;
};

// Общая часть Transmitter/Receiver (поля антенны и наведения).
struct AntennaBlock {
  std::vector<AntennaPatternSample> antenna_pattern;
  int antenna_pattern_resolution = 5;
  std::vector<double> antenna_pattern_frequency;
  double dish_diameter = 1.0;
  double aperture_efficiency = 0.65;
  int antenna_type = 0;
  // Antenna::Any в Julia: паттерн передаётся как таблица (Taper = вес ФАР).
  std::optional<Table> antenna;
  double phased_array_weights = 1.0;
  double phased_array_weights_default = 1.0;
  Vec3 pointing_coordinates;
  int pointing_mode = kPointingNone;
  std::int64_t pointing_target_id = 0;
  Vec3 pointing_direction;  // SVector{2}
  Matrix pointing_direction_history = Matrix::Zeros(2, 0);
};

// so_transmitter.jl
class Transmitter {
 public:
  struct Options {
    std::int64_t id = 0;
    double frequency = 1.4e10;
    double bit_rate = 10.0;
    double power = 0.0;
    double system_loss = 0.0;
    int antenna_type = 0;
    int antenna_pattern_resolution = 5;
    std::optional<Table> antenna;
  };

  Transmitter() = default;
  explicit Transmitter(const Options& options);

  std::int64_t id() const { return id_; }
  void set_id(std::int64_t id) { id_ = id; }
  double type() const { return kTransmitter; }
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

  double frequency() const { return frequency_; }
  double bit_rate() const { return bit_rate_; }
  double power() const { return power_; }
  double system_loss() const { return system_loss_; }
  void set_frequency(double value) { frequency_ = value; }
  void set_bit_rate(double value) { bit_rate_ = value; }
  void set_power(double value) { power_ = value; }
  void set_system_loss(double value) { system_loss_ = value; }

  const Vec3& mounting_location() const { return mounting_location_; }
  void set_mounting_location(const Vec3& value) { mounting_location_ = value; }
  const Vec3& mounting_angles() const { return mounting_angles_; }
  void set_mounting_angles(const Vec3& value) { mounting_angles_ = value; }

  AntennaBlock& antenna_block() { return antenna_block_; }
  const AntennaBlock& antenna_block() const { return antenna_block_; }
  MountedStates& states() { return states_; }
  const MountedStates& states() const { return states_; }

 private:
  std::int64_t id_ = 0;
  std::int64_t parent_simulator_id_ = 0;
  std::int64_t parent_type_ = 0;
  std::int64_t grand_parent_simulator_id_ = 0;
  std::int64_t grand_parent_type_ = 0;
  double frequency_ = 1.4e10;
  double bit_rate_ = 10.0;
  double power_ = 0.0;
  double system_loss_ = 0.0;
  Vec3 mounting_location_;
  Vec3 mounting_angles_;
  AntennaBlock antenna_block_;
  MountedStates states_;
};

// so_receiver.jl
class Receiver {
 public:
  struct Options {
    std::int64_t id = 0;
    double gain_to_noise_temperature_ratio = 1.0;
    double required_eb_no = 10.0;
    double system_loss = 0.0;
    double pre_receiver_loss = 3.0;
    int antenna_type = 0;
    int antenna_pattern_resolution = 5;
    std::optional<Table> antenna;
  };

  Receiver() = default;
  explicit Receiver(const Options& options);

  std::int64_t id() const { return id_; }
  void set_id(std::int64_t id) { id_ = id; }
  double type() const { return kReceiver; }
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

  double gain_to_noise_temperature_ratio() const {
    return gain_to_noise_temperature_ratio_;
  }
  double required_eb_no() const { return required_eb_no_; }
  double system_loss() const { return system_loss_; }
  double pre_receiver_loss() const { return pre_receiver_loss_; }

  const Vec3& mounting_location() const { return mounting_location_; }
  void set_mounting_location(const Vec3& value) { mounting_location_ = value; }
  const Vec3& mounting_angles() const { return mounting_angles_; }
  void set_mounting_angles(const Vec3& value) { mounting_angles_ = value; }

  AntennaBlock& antenna_block() { return antenna_block_; }
  const AntennaBlock& antenna_block() const { return antenna_block_; }
  MountedStates& states() { return states_; }
  const MountedStates& states() const { return states_; }

 private:
  std::int64_t id_ = 0;
  std::int64_t parent_simulator_id_ = 0;
  std::int64_t parent_type_ = 0;
  std::int64_t grand_parent_simulator_id_ = 0;
  std::int64_t grand_parent_type_ = 0;
  double gain_to_noise_temperature_ratio_ = 1.0;
  double required_eb_no_ = 10.0;
  double system_loss_ = 0.0;
  double pre_receiver_loss_ = 3.0;
  Vec3 mounting_location_;
  Vec3 mounting_angles_;
  AntennaBlock antenna_block_;
  MountedStates states_;
};

// so_access.jl
class Access {
 public:
  struct Options {
    std::int64_t id = 0;
    std::vector<std::int64_t> sequence{0, 0};
    std::vector<std::int64_t> node_type{0, 0};
    bool status = true;
    int num_intervals = 0;
  };

  Access() = default;
  explicit Access(const Options& options);

  std::int64_t id() const { return id_; }
  void set_id(std::int64_t id) { id_ = id; }
  const std::vector<std::int64_t>& sequence() const { return sequence_; }
  const std::vector<std::int64_t>& node_type() const { return node_type_; }
  bool status() const { return status_; }
  void set_status(bool value) { status_ = value; }
  const std::vector<bool>& status_history() const { return status_history_; }
  std::vector<bool>& status_history() { return status_history_; }
  int num_intervals() const { return num_intervals_; }
  void set_num_intervals(int value) { num_intervals_ = value; }
  const SimIntervals& intervals() const { return intervals_; }
  SimIntervals& intervals() { return intervals_; }

 private:
  std::int64_t id_ = 0;
  std::vector<std::int64_t> sequence_{0, 0};
  std::vector<std::int64_t> node_type_{0, 0};
  bool status_ = true;
  std::vector<bool> status_history_;
  int num_intervals_ = 0;
  SimIntervals intervals_;
};

// so_link.jl
class Link {
 public:
  struct Options {
    std::int64_t id = 0;
    std::vector<std::int64_t> sequence{0, 0};
    std::vector<std::int64_t> node_type{0, 0};
    bool status = true;
    int num_intervals = 0;
  };

  Link() = default;
  explicit Link(const Options& options);

  std::int64_t id() const { return id_; }
  void set_id(std::int64_t id) { id_ = id; }
  const std::vector<std::int64_t>& sequence() const { return sequence_; }
  const std::vector<std::int64_t>& node_type() const { return node_type_; }
  bool status() const { return status_; }
  void set_status(bool value) { status_ = value; }
  std::vector<bool>& status_history() { return status_history_; }
  int num_intervals() const { return num_intervals_; }
  void set_num_intervals(int value) { num_intervals_ = value; }
  SimIntervals& intervals() { return intervals_; }
  const SimIntervals& intervals() const { return intervals_; }

  double eb_no = 0.0;
  std::vector<double> eb_no_history;
  double tx_eirp = 0.0;
  std::vector<double> tx_eirp_history;
  double received_isotropic_power = 0.0;
  std::vector<double> received_isotropic_power_history;
  double power_at_receiver_input = 0.0;
  std::vector<double> power_at_receiver_input_history;

 private:
  std::int64_t id_ = 0;
  std::vector<std::int64_t> sequence_{0, 0};
  std::vector<std::int64_t> node_type_{0, 0};
  bool status_ = true;
  std::vector<bool> status_history_;
  int num_intervals_ = 0;
  SimIntervals intervals_;
};

// so_fieldofview.jl
class FieldOfView {
 public:
  struct Options {
    std::int64_t id = 0;
    std::int64_t source_id = 0;
    bool status = false;
    bool previous_status = false;
    int num_contour_points = 40;
    int num_intervals = 0;
  };

  FieldOfView() = default;
  explicit FieldOfView(const Options& options);

  std::int64_t id() const { return id_; }
  void set_id(std::int64_t id) { id_ = id; }
  std::int64_t source_id() const { return source_id_; }
  bool status() const { return status_; }
  void set_status(bool value) { status_ = value; }
  std::vector<bool>& status_history() { return status_history_; }
  bool previous_status() const { return previous_status_; }
  void set_previous_status(bool value) { previous_status_ = value; }
  int num_contour_points() const { return num_contour_points_; }
  Matrix& contour() { return contour_; }
  const Matrix& contour() const { return contour_; }
  // ContourHistory: контур по каждой выборке (numContourPoints x 3).
  std::vector<Matrix>& contour_history() { return contour_history_; }
  const std::vector<Matrix>& contour_history() const { return contour_history_; }
  int num_intervals() const { return num_intervals_; }
  void set_num_intervals(int value) { num_intervals_ = value; }
  SimIntervals& intervals() { return intervals_; }

 private:
  std::int64_t id_ = 0;
  std::int64_t source_id_ = 0;
  bool status_ = false;
  std::vector<bool> status_history_;
  bool previous_status_ = false;
  int num_contour_points_ = 40;
  Matrix contour_;
  std::vector<Matrix> contour_history_;
  int num_intervals_ = 0;
  SimIntervals intervals_;
};

// so_eclipse.jl
class Eclipse {
 public:
  struct Options {
    std::int64_t id = 0;
    std::int64_t source_id = 0;
    int source_type = kSatellite;
    int eclipse_model = 0;
    bool include_lunar_eclipse = false;
    double earth_status = 0.0;
    double lunar_status = 0.0;
    EclipseType earth_eclipse_type = EclipseType::kUmbra;
    EclipseType lunar_eclipse_type = EclipseType::kUmbra;
    double previous_status = 0.0;
    int num_intervals = 0;
  };

  Eclipse() = default;
  explicit Eclipse(const Options& options);

  std::int64_t id() const { return id_; }
  void set_id(std::int64_t id) { id_ = id; }
  std::int64_t source_id() const { return source_id_; }
  int source_type() const { return source_type_; }
  int eclipse_model() const { return eclipse_model_; }
  bool include_lunar_eclipse() const { return include_lunar_eclipse_; }

  double earth_status() const { return earth_status_; }
  void set_earth_status(double value) { earth_status_ = value; }
  std::vector<double>& earth_status_history() { return earth_status_history_; }
  double lunar_status() const { return lunar_status_; }
  void set_lunar_status(double value) { lunar_status_ = value; }
  std::vector<double>& lunar_status_history() { return lunar_status_history_; }
  EclipseType earth_eclipse_type() const { return earth_eclipse_type_; }
  void set_earth_eclipse_type(EclipseType value) { earth_eclipse_type_ = value; }
  std::vector<EclipseType>& earth_eclipse_type_history() {
    return earth_eclipse_type_history_;
  }
  EclipseType lunar_eclipse_type() const { return lunar_eclipse_type_; }
  void set_lunar_eclipse_type(EclipseType value) { lunar_eclipse_type_ = value; }
  std::vector<EclipseType>& lunar_eclipse_type_history() {
    return lunar_eclipse_type_history_;
  }
  double previous_status() const { return previous_status_; }
  void set_previous_status(double value) { previous_status_ = value; }
  int num_intervals() const { return num_intervals_; }
  void set_num_intervals(int value) { num_intervals_ = value; }
  SimIntervals& intervals() { return intervals_; }

 private:
  std::int64_t id_ = 0;
  std::int64_t source_id_ = 0;
  int source_type_ = kSatellite;
  int eclipse_model_ = 0;
  bool include_lunar_eclipse_ = false;
  double earth_status_ = 0.0;
  std::vector<double> earth_status_history_;
  double lunar_status_ = 0.0;
  std::vector<double> lunar_status_history_;
  EclipseType earth_eclipse_type_ = EclipseType::kUmbra;
  std::vector<EclipseType> earth_eclipse_type_history_;
  EclipseType lunar_eclipse_type_ = EclipseType::kUmbra;
  std::vector<EclipseType> lunar_eclipse_type_history_;
  double previous_status_ = 0.0;
  int num_intervals_ = 0;
  SimIntervals intervals_;
};

// so_accessstates.jl: структуры состояний доступа (сателлит/ГС/платформа).
struct SatelliteAccessState {
  std::int64_t id = 0;
  Vec3 position_itrf;
  Vec3 velocity_itrf;
  double latitude = 0.0;
  double longitude = 0.0;
  double altitude = 0.0;
  std::vector<double> elevation;
  std::vector<double> range;
  std::vector<bool> status;
};

struct GroundStationAccessState {
  std::int64_t id = 0;
  Vec3 position_itrf;
  double latitude = 0.0;
  double longitude = 0.0;
  double altitude = 0.0;
};

struct PlatformAccessState {
  std::int64_t id = 0;
  Vec3 position_itrf;
  Vec3 velocity_itrf;
  double latitude = 0.0;
  double longitude = 0.0;
  double altitude = 0.0;
};

}  // namespace scenario

#endif  // SCENARIO_OBJECTS_ASSETS_H_
