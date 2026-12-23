// Перенос src/core/satellite_scenario/so_satellite_scenario.jl
// (mutable struct SatelliteScenario <: AerospaceObject) — системный объект
// верхнего уровня: сценарий + Simulator + фабрики объектов.
//
// Julia kwargs отображены в структуры Options со значениями по умолчанию,
// совпадающими с именованными аргументами исходника; неизвестные опции в
// Julia дают MethodError, в C++ — контроль на этапе компиляции.
//
// delegation getproperty (StartTime/StopTime/SampleTime/Satellites/...)
// передана методами-проксями к Simulator.
#ifndef SCENARIO_SATELLITE_SCENARIO_H_
#define SCENARIO_SATELLITE_SCENARIO_H_

#include <cstdint>
#include <functional>
#include <memory>
#include <optional>
#include <string>
#include <vector>

#include "scenario/core/color.h"
#include "scenario/core/linalg.h"
#include "scenario/objects/assets.h"
#include "scenario/objects/gimbal.h"
#include "scenario/objects/ground_station.h"
#include "scenario/objects/platform.h"
#include "scenario/objects/satellite.h"
#include "scenario/core/tables.h"
#include "scenario/core/time.h"
#include "scenario/core/transform.h"
#include "scenario/propagators/ephemeris.h"
#include "scenario/propagators/gps.h"
#include "scenario/propagators/kepler.h"
#include "scenario/propagators/sgp4.h"
#include "scenario/propagators/trajectory.h"
#include "scenario/simulator.h"

namespace scenario {

// Aliases для длинных имён (снижение предупреждений风格-литера Yandex C++ Style)
using NameOpt = std::optional<std::string>;
using Name = std::string;

// so_satellite_scenario.jl: SimulationStatus(scenario) — символ Julia.
enum class ScenarioSimulationStatus {
  kNotStarted,
  kInProgress,
  kCompleted,
};
const char* ScenarioSimulationStatusName(ScenarioSimulationStatus status);

// NumericalPropagatorOptions (so_numericalpropagatoroptions.jl) — то, что
// возвращает numericalPropagator(scenario; ...).
struct NumericalPropagatorOptions {
  std::string ode_solver = "ode45";
  std::string gravitational_potential_model = "spherical-harmonics";
  std::string spherical_harmonic_model = "EGM2008";
  double spherical_harmonic_degree = 120;
  bool include_atmos_drag = false;
  bool use_space_weather_data_file = false;
  std::string space_weather_data_file = "aeroSpaceWeatherData.jld2";
  std::string f107_extrap_method = "none-clip";
  double f107_extrap_value = 150;
  double f107_average = 150;
  double f107_daily = 150;
  std::string magnetic_index_extrap_method = "none-clip";
  double magnetic_index_extrap_value = 4;
  std::vector<double> magnetic_index{7, 4, 4, 4, 4, 4, 4};
  bool include_anomalous_oxygen = true;
  std::vector<int> atmos_flags = std::vector<int>(23, 1);
  bool include_third_body_gravity = false;
  std::vector<std::string> third_body_gravity_source{"Sun", "Moon"};
  bool include_srp = false;
  double solar_flux_pressure = 4.5344321e-6;
  std::string eclipse_model = "dual-cone";
  bool include_lunar_eclipse = false;
  std::string planetary_ephemeris_model = "de405";
  CentralBodyOptions central_body_options;
};

// _SSC_DEFAULT_* опции фабрик спутников.
struct SatelliteOptions {
  double mass = 4.0;
  double drag_coefficient = 2.179;
  double drag_area = 1.0;
  double reflectivity_coefficient = 1.8;
  double srp_area = 1.0;
  int pointing_mode = kPointingNadir;
  std::int64_t pointing_target_id = 0;
  NameOpt name;
  std::optional<CoordinateAxes> coordinate_axes;
  std::optional<Rgb> marker_color;
  std::optional<double> marker_size;
  std::optional<bool> show_label;
  std::optional<Rgb> label_font_color;
  std::optional<double> label_font_size;
  std::optional<std::string> visual_3d_model;
  std::optional<double> visual_3d_model_scale;
  // CoordinateFrame для эфемеридных входов: inertial | geographic | ecef.
  std::string coordinate_frame = "inertial";
  std::optional<DateTime> epoch;
};

struct GroundStationOptions {
  double altitude = 0.0;
  double min_elevation_angle = 0.0;
  NameOpt name;
  std::optional<CoordinateAxes> coordinate_axes;
  std::optional<Rgb> marker_color;
  std::optional<double> marker_size;
  std::optional<bool> show_label;
  std::optional<Rgb> label_font_color;
  std::optional<double> label_font_size;
};

struct GimbalOptions {
  Vec3 mounting_location;
  Vec3 mounting_angles;
  NameOpt name;
};

// so_satellite_scenario.jl: _CONICAL_SENSOR_OPTIONS (значения по умолчанию —
// p-code conicalSensor: MaxViewAngle = 30 градусов).
struct ConicalSensorOptions {
  Vec3 mounting_location;
  Vec3 mounting_angles;
  double max_view_angle = 30.0;
};

// _TRANSMITTER_OPTIONS: Frequency = 14e9, BitRate = 10, Power = 17,
// SystemLoss = 5, Antenna = nothing, AntennaType = 1, AntennaPatternResolution = 1.
struct TransmitterScenarioOptions {
  Vec3 mounting_location;
  Vec3 mounting_angles;
  double frequency = 14e9;
  double bit_rate = 10.0;
  double power = 17.0;
  double system_loss = 5.0;
  std::optional<Table> antenna;
  int antenna_type = 1;
  int antenna_pattern_resolution = 1;
};

// _RECEIVER_OPTIONS: GainToNoiseTemperatureRatio = 3, RequiredEbNo = 10,
// SystemLoss = 5, PreReceiverLoss = 3, Antenna = nothing, AntennaType = 1,
// AntennaPatternResolution = 1.
struct ReceiverScenarioOptions {
  Vec3 mounting_location;
  Vec3 mounting_angles;
  double gain_to_noise_temperature_ratio = 3.0;
  double required_eb_no = 10.0;
  double system_loss = 5.0;
  double pre_receiver_loss = 3.0;
  std::optional<Table> antenna;
  int antenna_type = 1;
  int antenna_pattern_resolution = 1;
};

// _ECLIPSE_OPTIONS: EclipseModel = "dual-cone" | "cylindrical",
// IncludeLunarEclipse = false.
struct EclipseScenarioOptions {
  std::string eclipse_model = "dual-cone";
  bool include_lunar_eclipse = false;
};

struct PlatformOptions {
  std::optional<DateTime> start_time;
  NameOpt name;
  std::optional<CoordinateAxes> coordinate_axes;
  std::optional<Rgb> marker_color;
  std::optional<double> marker_size;
  std::optional<bool> show_label;
  std::optional<Rgb> label_font_color;
  std::optional<double> label_font_size;
  std::optional<std::string> visual_3d_model;
  std::optional<double> visual_3d_model_scale;
  std::optional<Table> attitude;
};

// Родитель гироблока: объект-наследник (Satellite/GroundStation/Gimbal/Platform)
// по ссылке или его ID (_gimbal_parent).
// type = 0 означает «определить по SimID» (_node_type / _gimbal_parent).
struct MountedObjectRef {
  std::int64_t id = 0;
  int type = 0;  // ObjectType

  MountedObjectRef() = default;
  MountedObjectRef(std::int64_t object_id, int object_type = 0)
      : id(object_id), type(object_type) {}
};

// so_satellite_scenario.jl: _asset_ref — ссылка на актив для фабрик вложенных
// активов (conicalSensor/transmitter/receiver/access/link/eclipse/fieldOfView):
// объект, SimID (type = 0 -> _node_type) или пара (id, type).
using AssetRef = MountedObjectRef;

// so_satellite_scenario.jl: _asset_node_type — ссылка на объект актива.
MountedObjectRef AssetRefOf(const Satellite& object);
MountedObjectRef AssetRefOf(const GroundStation& object);
MountedObjectRef AssetRefOf(const ConicalSensor& object);
MountedObjectRef AssetRefOf(const Gimbal& object);
MountedObjectRef AssetRefOf(const Transmitter& object);
MountedObjectRef AssetRefOf(const Receiver& object);
MountedObjectRef AssetRefOf(const Platform& object);

// so_satellite_scenario.jl: OMM -> TLE (_omm_as_tle).
struct OmmRecord {
  Name name;
  std::int64_t satellite_catalog_number = 0;
  DateTime epoch;
  double bstar = 0.0;
  double right_ascension_of_ascending_node = 0.0;
  double eccentricity = 0.0;
  double inclination = 0.0;
  double argument_of_periapsis = 0.0;
  double mean_anomaly = 0.0;
  double mean_motion = 0.0;  // rev/day
};

class SatelliteScenario {
 public:
  // SatelliteScenario() = (now, now, Second(60)) + UsingDefaultTimes = true.
  SatelliteScenario();
  explicit SatelliteScenario(bool auto_simulate);
  SatelliteScenario(const DateTime& start_time, const DateTime& stop_time,
                    std::int64_t sample_time_ms, bool auto_simulate = true,
                    bool using_default_times = false);

  // === Делегирование свойств в Simulator (Base.getproperty) ===
  const DateTime& StartTime() const { return simulator_->start_time; }
  const DateTime& StopTime() const { return simulator_->stop_time; }
  std::int64_t SampleTime() const { return simulator_->sample_time; }
  bool AutoSimulate() const { return simulator_->simulation_mode != kModeManual; }
  const std::vector<std::shared_ptr<Satellite>>& Satellites() const {
    return simulator_->satellites;
  }
  const std::vector<std::shared_ptr<GroundStation>>& GroundStations() const {
    return simulator_->ground_stations;
  }
  const std::vector<std::shared_ptr<Platform>>& Platforms() const {
    return simulator_->platforms;
  }
  bool AutoShow() const { return auto_show_; }
  void set_auto_show(bool value) { auto_show_ = value; }
  bool UsingDefaultTimes() const { return using_default_times_; }

  Simulator* simulator() { return simulator_.get(); }
  const Simulator& simulator() const { return *simulator_; }

  CentralBodyOptions* central_body_options_obj() { return &central_body_options_; }
  const CentralBodyOptions& central_body_options_obj() const {
    return central_body_options_;
  }
  const std::optional<NumericalPropagatorOptions>& numerical_propagator_options() const {
    return numerical_propagator_options_;
  }
  bool NeedToSimulate() const { return need_to_simulate_; }
  const std::optional<DateTime>& EarliestProvidedEpoch() const {
    return earliest_provided_epoch_;
  }
  const DateTime& SimulationTimeValue() const { return simulation_time_; }
  bool SatellitesAddedBefore() const { return satellites_added_before_; }
  bool PlatformsAddedBefore() const { return platforms_added_before_; }
  bool GroundStationsAddedBefore() const { return ground_stations_added_before_; }

  // === SimulationTime / SimulationStatus (только manual mode) ===
  DateTime SimulationTime() const;
  ScenarioSimulationStatus SimulationStatus() const;

  // === AutoSimulate(scenario, tf) / NeedToSimulate(scenario, tf) ===
  void SetAutoSimulate(bool value);
  void SetNeedToSimulate(bool value);

  // === setStartTime / setStopTime / setSampleTime ===
  void SetStartTime(const DateTime& start_time);
  void SetStopTime(const DateTime& stop_time);
  void SetSampleTime(std::int64_t sample_time_ms);

  // === reset / restart / advance / delete ===
  void Reset();
  void Restart();
  bool Advance();
  void Delete();

  // === centralBodyOptions(scenario; ...) ===
  CentralBodyOptions ConfigureCentralBodyOptions(
      bool use_earth_orientation_parameters = false,
      const std::string& earth_orientation_parameter_file = "aeroiersdata.jld2");

  // === numericalPropagator(scenario; ...) ===
  const NumericalPropagatorOptions& ConfigureNumericalPropagator(
      const NumericalPropagatorOptions& options);
  const NumericalPropagatorOptions& ConfigureNumericalPropagator();

  // validateAtmosFlags (so_satellite_scenario.jl)
  static void ValidateAtmosFlags(const std::vector<int>& atmos_flags);

  // === satellite(...) : фабрики спутников ===
  // satellite(scenario; SemiMajorAxis = 7000e3, ...) — один ТБК-спутник.
  std::shared_ptr<Satellite> satellite(
      double semi_major_axis = 7000e3, double eccentricity = 0.0,
      double inclination = 0.0, double right_ascension_of_ascending_node = 0.0,
      double argument_of_periapsis = 0.0, double true_anomaly_at_epoch = 0.0,
      const SatelliteOptions& options = {});
  // Массив кеплеровых элементов (broadcast скалярных параметров).
  std::vector<std::shared_ptr<Satellite>> satellites(
      const std::vector<double>& semi_major_axis,
      const std::vector<double>& eccentricity, const std::vector<double>& inclination,
      const std::vector<double>& raan, const std::vector<double>& argument_of_periapsis,
      const std::vector<double>& true_anomaly_at_epoch,
      const SatelliteOptions& options = {});
  std::vector<std::shared_ptr<Satellite>> satellites(
      const std::vector<double>& semi_major_axis, double eccentricity,
      double inclination, double raan, double argument_of_periapsis,
      double true_anomaly_at_epoch, const SatelliteOptions& options = {});

  std::shared_ptr<Satellite> satellite(const TwoBodyKeplerian& propagator,
                                       const SatelliteOptions& options = {});
  std::shared_ptr<Satellite> satellite(const SGP4& propagator,
                                       const SatelliteOptions& options = {});
  std::shared_ptr<Satellite> satellite(const SDP4& propagator,
                                       const SatelliteOptions& options = {});
  std::shared_ptr<Satellite> satellite(const Ephemeris& propagator,
                                       const SatelliteOptions& options = {});
  std::shared_ptr<Satellite> satellite(const GPS& propagator,
                                       const SatelliteOptions& options = {});

  // Начальные состояния: [pos; vel] (6) либо матрица 3x2.
  std::shared_ptr<Satellite> satellite(const std::vector<double>& states,
                                       const SatelliteOptions& options = {});
  std::shared_ptr<Satellite> satellite(const Matrix& states,
                                       const SatelliteOptions& options = {});

  // TLE / OMM.
  std::shared_ptr<Satellite> satellite(const TleFields& tle,
                                       const SatelliteOptions& options = {});
  std::vector<std::shared_ptr<Satellite>> satellites(
      const std::vector<TleFields>& tles, const SatelliteOptions& options = {});
  std::shared_ptr<Satellite> satelliteFromOmm(const OmmRecord& omm,
                                              const SatelliteOptions& options = {});

  // Эфемериды по таблице/временному ряду.
  std::shared_ptr<Satellite> satelliteFromTable(const Table& position_table,
                                                const SatelliteOptions& options = {});
  std::shared_ptr<Satellite> satelliteFromTable(const Table& position_table,
                                                const Table& velocity_table,
                                                const SatelliteOptions& options = {});
  std::shared_ptr<Satellite> satelliteFromTimeSeries(const TimeSeries& position_series,
                                                     const SatelliteOptions& options = {});
  std::shared_ptr<Satellite> satelliteFromTimeSeries(
      const TimeSeries& position_series, const TimeSeries& velocity_series,
      const SatelliteOptions& options = {});

  // Файлы: almanac (.sem/.txt/.almanac), OMM (.xml/.omm), RINEX (.20n/...),
  // иначе TLE. Возвращает все добавленные спутники.
  std::vector<std::shared_ptr<Satellite>> satellitesFromFile(
      const std::string& file, const SatelliteOptions& options = {});

  // GPS-альманах из файла .sem (CausalNavigation.semread в C++ читается
  // штатным парсером scenario::ReadSemAlmanac).
  std::vector<std::shared_ptr<Satellite>> satellitesFromAlmanac(
      const std::string& file, const SatelliteOptions& options = {});

  // === groundStation(...) ===
  std::shared_ptr<GroundStation> groundStation(
      double latitude, double longitude, const GroundStationOptions& options = {});
  // groundStation(scenario) / groundStation(scenario; Altitude = ...) — Julia
  // kwargs-фабрика: координаты по умолчанию 42.3001, -71.3504
  // (groundStation.jl:5-6).
  std::shared_ptr<GroundStation> groundStation(const GroundStationOptions& options = {});
  std::vector<std::shared_ptr<GroundStation>> groundStations(
      const std::vector<double>& latitude, const std::vector<double>& longitude,
      const std::vector<double>& altitude,
      const std::vector<double>& min_elevation_angle,
      const GroundStationOptions& options = {});

  // === gimbal(scenario, parent; ...) ===
  std::shared_ptr<Gimbal> gimbal(std::int64_t parent_id,
                                       const GimbalOptions& options = {});
  std::shared_ptr<Gimbal> gimbal(const MountedObjectRef& parent,
                                       const GimbalOptions& options = {});

  // === Вложенные активы (so_satellite_scenario.jl, p-code conicalSensor/
  // transmitter/receiver): parent — объект, SimID (тип определяется по
  // SimID, _node_type) или пара (id, type). ===
  std::shared_ptr<ConicalSensor> conicalSensor(
      std::int64_t parent_id, const ConicalSensorOptions& options = {});
  std::shared_ptr<ConicalSensor> conicalSensor(
      const AssetRef& parent, const ConicalSensorOptions& options = {});

  std::shared_ptr<Transmitter> transmitter(
      std::int64_t parent_id, const TransmitterScenarioOptions& options = {});
  std::shared_ptr<Transmitter> transmitter(
      const AssetRef& parent, const TransmitterScenarioOptions& options = {});

  std::shared_ptr<Receiver> receiver(std::int64_t parent_id,
                                     const ReceiverScenarioOptions& options = {});
  std::shared_ptr<Receiver> receiver(const AssetRef& parent,
                                     const ReceiverScenarioOptions& options = {});

  // === Анализы: access / link / eclipse / fieldOfView ===
  // access: узлы — типы 1, 2, 3, 7; link: первый узел — передатчик (5),
  // последний — приёмник (6), промежуточные — 5 или 6.
  std::shared_ptr<Access> access(const std::vector<AssetRef>& refs);
  std::shared_ptr<Link> link(const std::vector<AssetRef>& refs);
  std::shared_ptr<Eclipse> eclipse(std::int64_t source_id,
                                   const EclipseScenarioOptions& options = {});
  std::shared_ptr<Eclipse> eclipse(const AssetRef& source,
                                   const EclipseScenarioOptions& options = {});
  std::shared_ptr<FieldOfView> fieldOfView(std::int64_t sensor_id);
  std::shared_ptr<FieldOfView> fieldOfView(const AssetRef& source);

  // Списки анализов сценария (Accesses/AccessMap, Links/LinkMap).
  const std::vector<std::shared_ptr<Access>>& Accesses() const { return accesses_; }
  const std::vector<std::shared_ptr<Link>>& Links() const { return links_; }
  const std::vector<std::vector<std::int64_t>>& access_map() const {
    return access_map_;
  }
  const std::vector<std::vector<std::int64_t>>& link_map() const { return link_map_; }

  // === platform(...) ===
  std::shared_ptr<Platform> platform(const Trajectory& trajectory,
                                           const PlatformOptions& options = {});
  std::vector<std::shared_ptr<Platform>> platforms(
      const std::vector<std::shared_ptr<Trajectory>>& trajectories,
      const PlatformOptions& options = {});
  std::shared_ptr<Platform> platformFromTable(const Table& position_table,
                                              const PlatformOptions& options = {});
  std::shared_ptr<Platform> platformFromTable(const Table& position_table,
                                              const Table& velocity_table,
                                              const PlatformOptions& options = {});
  // Группы координат в positionTable (широта/долгота в градусах) -> платформы;
  // velocity/attitude — таблицы-компаньоны (_platform_companion_tables).
  std::vector<std::shared_ptr<Platform>> platformsFromTable(
      const Table& position_table, const std::optional<Table>& velocity_table,
      const std::optional<Table>& attitude_table, const PlatformOptions& options = {});

  // === walkerDelta / walkerStar ===
  std::vector<std::shared_ptr<Satellite>> WalkerDelta(double r, double i, int T, int P,
                                                      double F, double raan = 0.0,
                                                      double argument_of_latitude = 0.0);
  std::vector<std::shared_ptr<Satellite>> WalkerStar(double r, double i, int T, int P,
                                                     double F, double raan = 0.0,
                                                     double argument_of_latitude = 0.0);

  // === simulate!(scenario.Simulator) — пакетный режим ===
  void Simulate();

  // === states(scenario, assetId[, time]; CoordinateFrame = ...) ===
  // (objectStateHistory.jl: _object_state_history! / _object_instant_state)
  struct AssetStates {
    Matrix position;   // 3 x n
    Matrix velocity;   // 3 x n
    std::vector<DateTime> time;
  };
  AssetStates States(std::int64_t asset_id,
                     const std::string& coordinate_frame = "inertial") const;
  AssetStates States(std::int64_t asset_id, const DateTime& time,
                     const std::string& coordinate_frame = "inertial") const;

  // === states(scenario, [id1, id2, ...]; CoordinateFrame) (so_satellite.jl:
  // states(obj, refs::AbstractVector)) — позиции/скорости 3 x n x m. ===
  struct MultiAssetStates {
    // position/velocity[r, c, k] — 3D-выдача (Julia Array{Float64,3} 3 x n x m).
    Matrix position;   // 3 x n
    Matrix velocity;   // 3 x n
    // Копии pos/vel каждого актива в порядке ids (для проверок как в Julia).
    std::vector<AssetStates> assets;
    std::vector<DateTime> time;
  };
  MultiAssetStates States(const std::vector<std::int64_t>& ids,
                          const std::string& coordinate_frame = "inertial") const;

  // === physicalProperties / updatePhysicalProperties (so_satellite.jl) ===
  // physicalProperties(scenario, id) — снимок Mass/DragCoefficient/DragArea/
  // ReflectivityCoefficient/SRPArea; updatePhysicalProperties — с валидацией и
  // MarkNeedToSimulate (только при изменении значений).
  struct PhysicalPropertiesSnapshot {
    double mass = 4.0;
    double drag_coefficient = 2.179;
    double drag_area = 1.0;
    double reflectivity_coefficient = 1.8;
    double srp_area = 1.0;
  };
  PhysicalPropertiesSnapshot PhysicalProperties(std::int64_t asset_id) const;
  PhysicalPropertiesSnapshot UpdatePhysicalProperties(
      std::int64_t asset_id, std::optional<double> mass,
      std::optional<double> drag_coefficient, std::optional<double> drag_area,
      std::optional<double> reflectivity_coefficient, std::optional<double> srp_area);

  // === pointAt (so_satellite.jl: _point_at / pointAt(sat, ...)) ===
  // Возвращает ID спутника (Julia: _object_by_id(sim, id) === sat).
  std::int64_t PointAt(std::int64_t asset_id, std::int64_t target_id);
  void PointAt(std::int64_t asset_id, const std::vector<double>& lat_lon_alt);
  void PointAt(std::int64_t asset_id, const std::string& mode);

  // === attitude / attitudeHistory / itrf2BodyTransform / itrf2BodyTransformHistory
  // (so_satellite.jl, objectStateHistory.jl: _object_attitude_history /
  // _object_current_attitude / _object_transform_history / _object_current_transform)
  Vec3 Attitude(std::int64_t asset_id) const;
  Matrix AttitudeHistory(std::int64_t asset_id) const;
  Dcm Itrf2BodyTransform(std::int64_t asset_id) const;
  std::vector<Dcm> Itrf2BodyTransformHistory(std::int64_t asset_id) const;

  // Доступ к таблицам CIP (нужен эфемеридным фабрикам).
  void SetCipTables(const CipTables& cip_tables);

 private:
  void CheckTimeSettable(const std::string& name) const;
  void CheckScenarioEditable(const std::string& name) const;
  void MarkNeedToSimulate();
  void EnsureMemoized() const;
  void AdoptDefaultTimes(const DateTime& epoch);
  void CheckTimeInSimWindow(const DateTime& epoch, const std::string& name) const;
  void UpdateEnvironmentData(const DateTime& old_start_time,
                             const DateTime& old_stop_time, bool old_using_default_times,
                             bool old_need_to_simulate);
  void ExtendDefaultWindow(double period_seconds, double sample_seconds);
  // Перегрузки _extend_default_window! по типу пропагатора (period/sample —
  // как в Julia: TBK/SGP4/SDP4 — период/99, эфемериды/Trajectory — секунды).
  void ExtendDefaultWindow(const TwoBodyKeplerian& propagator);
  void ExtendDefaultWindowTle(double mean_motion_rad_min);
  void ExtendDefaultWindowEphemeris(const DateTime& stop_time);
  void ExtendDefaultWindowTrajectory(const Table& position_table);
  void ApplySatelliteVisuals(Satellite* satellite, int index, int n,
                             const SatelliteOptions& options);
  // _add_satellite!: adder создаёт спутник в Simulator (addSatellite!),
  // window — параметры пропагатора для _extend_default_window!
  // (период считается после _adopt_default_times!, как в Julia).
  struct SatelliteWindow {
    enum class Kind { kTwoBody, kTle, kEphemeris, kInfinite };
    Kind kind = Kind::kInfinite;
    double semi_major_axis = 0.0;
    double mean_motion_rad_min = 0.0;
    DateTime ephemeris_stop_time;

    static SatelliteWindow TwoBody(double semi_major_axis) {
      SatelliteWindow window;
      window.kind = Kind::kTwoBody;
      window.semi_major_axis = semi_major_axis;
      return window;
    }
    static SatelliteWindow Tle(double mean_motion_rad_min) {
      SatelliteWindow window;
      window.kind = Kind::kTle;
      window.mean_motion_rad_min = mean_motion_rad_min;
      return window;
    }
    static SatelliteWindow Ephemeris(const DateTime& stop_time) {
      SatelliteWindow window;
      window.kind = Kind::kEphemeris;
      window.ephemeris_stop_time = stop_time;
      return window;
    }
    static SatelliteWindow Infinite() { return SatelliteWindow{}; }
  };
  std::shared_ptr<Satellite> AddSatellite(const std::function<std::int64_t()>& adder,
                                          const SatelliteWindow& window,
                                          const SatelliteOptions& options,
                                          const DateTime& epoch, int index, int n);
  void ApplySatellitePhysicalProperties(Satellite* satellite,
                                        const SatelliteOptions& options) const;
  // groundStation: порядок визуальных опций _GROUND_STATION_VISUAL_OPTIONS.
  void ApplyGroundStationVisuals(GroundStation* ground_station,
                                 const GroundStationOptions& options) const;
  // _walker_constellation: общая часть walkerDelta/walkerStar.
  std::vector<std::shared_ptr<Satellite>> WalkerConstellation(double r, double i, int T,
                                                              int P, double F,
                                                              double raan_spread,
                                                              double raan,
                                                              double argument_of_latitude);
  void ApplyPlatformVisuals(Platform* platform, int index, int n,
                            const PlatformOptions& options, const std::string& name);
  std::shared_ptr<Platform> AddPlatform(std::shared_ptr<Trajectory> trajectory,
                                        const PlatformOptions& options,
                                        const DateTime& epoch, int index, int n,
                                        const std::string& name);

  std::shared_ptr<Simulator> simulator_;
  NumericalPropagatorOptions* numerical_propagator_options_ptr_ = nullptr;
  std::optional<NumericalPropagatorOptions> numerical_propagator_options_;
  CentralBodyOptions central_body_options_;

  std::vector<std::shared_ptr<Access>> accesses_;
  std::vector<std::vector<std::int64_t>> access_map_;
  std::vector<std::shared_ptr<Link>> links_;
  std::vector<std::vector<std::int64_t>> link_map_;

  bool using_default_times_ = false;
  std::optional<DateTime> earliest_provided_epoch_;
  bool auto_show_ = true;

  bool need_to_simulate_ = true;
  bool satellites_added_before_ = false;
  bool platforms_added_before_ = false;
  bool ground_stations_added_before_ = false;
  DateTime simulation_time_;
};

// === Вспомогательные типы/функции модуля сценария ===

TleFields OmmAsTle(const OmmRecord& omm);
TleFields ParseTleLine(const std::string& line1, const std::string& line2);
std::vector<TleFields> ReadTleFile(const std::string& file);
std::vector<OmmRecord> ReadOmmFile(const std::string& file);

// GPS-альманах (.sem/.txt): строки записей (CausalNavigation.semread).
// field_values — 14 полей записи в порядке _SSC_SEM_ALMANAC_FIELDS
// (PRNNumber, SVN, AverageURANumber, ...); almanac — поля, переданные
// пропагатору GPS (_gps_almanac_from_sem + _SSC_ALMANAC_ZERO_FIELDS).
struct SemAlmanacRecord {
  DateTime time;
  int gps_week_number = 0;
  double gps_time_of_applicability = 0.0;
  GpsAlmanac almanac;
  std::vector<double> field_values;
};
std::vector<SemAlmanacRecord> ReadSemAlmanac(const std::string& file);

// validateScenarioStartTime/StopTime/SampleTime, scenarioSampleTime,
// _simulation_status_symbol
void ValidateScenarioStartTime(const DateTime& start_time);
void ValidateScenarioStopTime(const DateTime& stop_time);
void ValidateScenarioSampleTimeMs(std::int64_t sample_time_ms);
ScenarioSimulationStatus SimulationStatusSymbol(int status);

// _tle_is_deep_space: MeanMotion[rev/day]*240 < 1440/225
bool TleIsDeepSpace(const TleFields& tle);

// _check_ground_station_coordinates
void CheckGroundStationCoordinates(double latitude, double longitude, double altitude,
                                   double min_elevation_angle);

// _gimbal_parent: проверка допустимого типа родителя.
int GimbalParentType(int parent_type);

}  // namespace scenario

#endif  // SCENARIO_SATELLITE_SCENARIO_H_
