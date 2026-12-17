// Перенос src/core/simulator/so_Simulator.jl (mutable struct Simulator) и
// реестра объектов (addSatellite!, addGroundStation!, addPlatform!, addGimbal!,
// addConicalSensor!, addTransmitter!, addReceiver!, addAccess!, addLink!,
// addFieldOfView!, addEclipse!, memoizeSimID!, resolveParentLinks!).
//
// Численный пропагатор (OrdinaryDiffEq + атмосферные модели Julia) в C++
// недоступен: спутники с PropagatorType = 7 (начальные состояние) propagate()
// численным интегратором RK4 по сферическим гармоникам порядка 2 + J2;
// NumericalPropagator передан как конфигурация (NumericalPropagatorStub).
//
// Истории состояний (simulate!/advance!/resetStateHistory!/updateStateHistory!)
// перенесены в simulator_histories.cpp; геометрия доступа — access.cpp.
#ifndef SCENARIO_SIMULATOR_H_
#define SCENARIO_SIMULATOR_H_

#include <cstdint>
#include <map>
#include <memory>
#include <string>
#include <unordered_map>
#include <vector>

#include "scenario/core/linalg.h"
#include "scenario/objects/assets.h"
#include "scenario/objects/gimbal.h"
#include "scenario/objects/ground_station.h"
#include "scenario/objects/platform.h"
#include "scenario/objects/satellite.h"
#include "scenario/core/time.h"
#include "scenario/core/transform.h"

namespace scenario {

// so_Simulator.jl: SimulationMode / SimulationStatus (Int64)
enum SimulationMode { kModeManual = 1, kModeAuto = 2 };
enum SimulationStatus { kStatusNotStarted = 0, kStatusInProgress = 1, kStatusCompleted = 2 };

// so_numericalpropagator.jl: конфигурация численного пропагатора (в C++ —
// только параметры, без ODE-библиотеки OrdinaryDiffEq).
struct NumericalPropagatorConfig {
  std::string ode_solver = "ode45";
  std::string gravitational_potential_model = "SphericalHarmonics";
  std::string spherical_harmonic_model = "EGM2008";
  double spherical_harmonic_degree = 120;
  bool include_atmos_drag = false;
  bool include_third_body_gravity = false;
  std::vector<std::string> third_body_gravity_source{"Sun", "Moon"};
  bool include_srp = false;
  double solar_flux_pressure = 4.5344321e-6;
  std::string eclipse_model = "DualCone";
  bool include_lunar_eclipse = false;
  std::string planetary_ephemeris_model = "DE405";
  std::string space_weather_data_file = "aeroSpaceWeatherData.jld2";
  std::vector<double> magnetic_index{7, 4, 4, 4, 4, 4, 4};
  std::vector<int> atmos_flags = std::vector<int>(23, 1);
  DateTime environment_data_start_time;
  DateTime environment_data_end_time;
};

// so_Simulator.jl: EarthOrientationParameterData (JLD2-файл в C++ не читается;
// массивы остаются пустыми, EOP не применяется).
struct EarthOrientationParameterData {
  std::vector<double> mjd;
  std::vector<double> ut1utc;
  Matrix pm;
  Matrix dxy;
};

class Simulator {
 public:
  Simulator();
  Simulator(const DateTime& start_time, const DateTime& stop_time,
            std::int64_t sample_time_ms);

  // so_Simulator.jl: addSimObjectID!
  std::int64_t AddSimObjectID();

  // === Реестр объектов (so_Simulator.jl) ===
  std::int64_t AddSatelliteTBK(const TwoBodyKeplerian& propagator);
  std::int64_t AddSatelliteSGP4(const SGP4& propagator);
  std::int64_t AddSatelliteSDP4(const SDP4& propagator);
  std::int64_t AddSatelliteEphemeris(const Ephemeris& propagator);
  std::int64_t AddSatelliteGPS(const GPS& propagator);
  // addSatellite!(sim, states::AbstractVector{<:Real}) — [pos; vel], 6.
  std::int64_t AddSatelliteStates(const std::vector<double>& states);
  // addSatellite!(sim, states::AbstractMatrix{<:Real}) — матрица 3x2.
  std::int64_t AddSatelliteStates(const Matrix& states);

  std::int64_t AddPlatform(const std::shared_ptr<Trajectory>& propagator);
  std::int64_t AddGroundStation(double lat_deg, double lon_deg, double alt_m,
                                double min_elevation_angle_deg);
  std::int64_t AddConicalSensor(const Vec3& mounting_location, const Vec3& mounting_angles,
                                double max_view_angle, std::int64_t parent_sim_id,
                                int parent_type);
  std::int64_t AddGimbal(const Vec3& mounting_location, const Vec3& mounting_angles,
                         std::int64_t parent_sim_id, int parent_type);
  std::int64_t AddTransmitter(const Vec3& mounting_location, const Vec3& mounting_angles,
                              std::int64_t parent_sim_id, int parent_type, double frequency,
                              double bit_rate, double power, double system_loss,
                              int antenna_type = 1, int antenna_pattern_resolution = 1,
                              const std::optional<Table>& antenna = std::nullopt);
  std::int64_t AddReceiver(const Vec3& mounting_location, const Vec3& mounting_angles,
                           std::int64_t parent_sim_id, int parent_type, double required_eb_no,
                           double gain_to_noise_temperature_ratio, double system_loss,
                           double pre_receiver_loss, int antenna_type = 1,
                           int antenna_pattern_resolution = 1,
                           const std::optional<Table>& antenna = std::nullopt);
  std::int64_t AddAccess(const std::vector<std::int64_t>& sequence,
                         const std::vector<std::int64_t>& node_type);
  std::int64_t AddLink(const std::vector<std::int64_t>& sequence,
                       const std::vector<std::int64_t>& node_type);
  std::int64_t AddFieldOfView(std::int64_t source_id);
  std::int64_t AddEclipse(std::int64_t source_id, int source_type = kSatellite,
                          int eclipse_model = 0, bool include_lunar_eclipse = false);

  // so_simulator/sim_helpers.jl: memoizeSimID! / resolveParentLinks!
  void MemoizeSimID();
  void ResolveParentLinks();

  // so_Simulator.jl: _find_object_index / _parent_collection / _resolve_parent_link
  int FindSatelliteIndex(std::int64_t id) const;
  int FindGroundStationIndex(std::int64_t id) const;
  int FindPlatformIndex(std::int64_t id) const;
  int FindGimbalIndex(std::int64_t id) const;
  int FindConicalSensorIndex(std::int64_t id) const;
  int FindTransmitterIndex(std::int64_t id) const;
  int FindReceiverIndex(std::int64_t id) const;
  // _resolve_parent_link: бросает ScenarioError при неизвестном типе/родителе.
  struct ParentLinks {
    std::int64_t parent_sim_id = 0;
    int parent_type = 0;
    int grand_parent_type = 0;
    std::int64_t grand_parent_sim_id = 0;
  };
  ParentLinks ResolveParentLink(std::int64_t parent_sim_id, int parent_type);

  // === Расписание времени (simulate.jl / resetStateHistory.jl) ===
  // Формирует TimeHistory/NumTimeSamples: floor((stop-start)/sample)+1;
  // simulate! дополнительно добавляет StopTime, если он не попал в сетку.
  void BuildTimeHistory(bool append_stop_time);

  // === Истории состояний (simulate.jl, resetStateHistory.jl, advance.jl) ===
  void Simulate();
  void Advance(const DateTime& time);
  void ResetStateHistory();
  void UpdateStateHistory(bool do_not_add_new_sample = false);
  // advanceForManualSim!: пересчёт мгновенных состояний в TimeIndex.
  void AdvanceForManualSim();

  // === Доступ к полям (Julia: public fields) ===
  DateTime start_time;
  DateTime stop_time;
  std::int64_t sample_time = 0;  // Millisecond
  DateTime time;

  std::vector<std::int64_t> sim_id_memo{0, 0};
  bool need_to_memoize_sim_id = true;
  std::int64_t sim_object_id = 0;
  bool need_to_simulate = true;
  int simulation_status = kStatusNotStarted;
  int simulation_mode = kModeManual;
  bool update_taper = false;

  std::vector<std::shared_ptr<Satellite>> satellites;
  int num_satellites = 0;
  std::vector<std::shared_ptr<GroundStation>> ground_stations;
  int num_ground_stations = 0;
  std::vector<std::shared_ptr<Platform>> platforms;
  int num_platforms = 0;
  std::vector<std::shared_ptr<ConicalSensor>> conical_sensors;
  int num_conical_sensors = 0;
  std::vector<std::shared_ptr<Gimbal>> gimbals;
  int num_gimbals = 0;
  std::vector<std::shared_ptr<Transmitter>> transmitters;
  int num_transmitters = 0;
  std::vector<std::shared_ptr<Receiver>> receivers;
  int num_receivers = 0;
  std::vector<std::shared_ptr<Access>> accesses;
  int num_accesses = 0;
  std::vector<std::shared_ptr<FieldOfView>> fields_of_view;
  int num_fields_of_view = 0;
  std::vector<std::shared_ptr<Link>> links;
  int num_links = 0;
  std::vector<std::shared_ptr<Eclipse>> eclipses;
  int num_eclipses = 0;

  std::unordered_map<std::int64_t, int> id_index_satellites;
  std::unordered_map<std::int64_t, int> id_index_ground_stations;
  std::unordered_map<std::int64_t, int> id_index_platforms;
  std::unordered_map<std::int64_t, int> id_index_gimbals;

  Dcm itrf2gcrf_transform = Dcm::Identity();
  DcmHistory itrf2gcrf_transform_history;
  Dcm itrf2tirf_transform = Dcm::Identity();
  DcmHistory itrf2tirf_transform_history;
  Dcm tirf2gcrf_transform = Dcm::Identity();
  DcmHistory tirf2gcrf_transform_history;

  Vec3 sun_position;
  Matrix sun_position_history = Matrix::Zeros(3, 0);
  Vec3 moon_position;
  Matrix moon_position_history = Matrix::Zeros(3, 0);

  NumericalPropagatorConfig numerical_propagator;

  int time_index = 0;
  int num_time_samples = 0;
  std::string central_body = "Earth";
  bool use_earth_orientation_parameters = false;
  std::string earth_orientation_parameter_file = "aeroiersdata.mat";
  EarthOrientationParameterData earth_orientation_parameter_data;

  std::string version = "R2025b";
  std::vector<DateTime> time_history;
  double datetime_comparison_tolerance = 1e-9;

  // Таблицы CIP (aeroCIP2006.jld2). Пусто => модель без прецессии-нутации.
  CipTables cip_tables = CipTables::Empty();

 private:
  // _add_satellite_template! / _register_object!
  std::shared_ptr<Satellite> AddSatelliteTemplate();
  std::shared_ptr<Satellite> AddSatelliteStatesInternal(const Vec3& pos, const Vec3& vel);
  template <typename Collection>
  void RegisterObject(Collection* collection, int* counter);

  // calculateSatelliteTranslationalStateHistory! (аналитические пропагаторы)
  void AdvanceAnalyticalSatellites(const DateTime& time, const Vec3& omega_itrf);
  // advance.jl: _advance_numerical_propagators! — RK4 (см. комментарий в шапке).
  void AdvanceNumericalSatellites(const DateTime& time, const DateTime& previous_time,
                                  const Vec3& omega_itrf);
  void AdvanceGroundStations(const Vec3& omega_itrf);
  void AdvancePlatforms(const DateTime& time, const Vec3& omega_itrf);
  void CalculateSatelliteTranslationalStateHistory();
  void CalculatePlatformTranslationalStateHistory();
  void CalculateGroundStationStateHistory();

  // Мгновенные состояния (calculate*States.jl), вызовы из advance.jl.
  void CalculateSatelliteRotationalStates();
  void CalculatePlatformRotationalStates();
  void CalculateGimbalStates();
  void CalculateConicalSensorStates();
  void CalculateTransmitterStates();
  void CalculateReceiverStates();
  void CalculateAccessStates();
  void CalculateFieldOfViewStates();
  void CalculateLinkStates();

  // Истории вращений и монтируемых объектов (simulate.jl).
  void ComputeSatelliteRotationalHistories();
  void ComputePlatformRotationalHistories();
  void ComputeGimbalHistories();
  void ComputeConicalSensorHistories();
  void ComputeTransmitterHistories();
  void ComputeReceiverHistories();
  void ComputeRotationalStateHistories();

  // Истории доступа/трасс/FOV/затмений.
  void CalculateAccessStateHistory();
  void CalculateLinkStateHistory();
  void CalculateFieldOfViewStateHistory();
  void CalculateEclipseStateHistory();
  void ResetRotationalHistories();

  // advanceForManualSim.jl: _load_eclipse_states! (истории затмений = 0).
  void LoadEclipseStates(std::size_t index);

 public:
  // Кэш численного пропагатора (PropagatorType = 7): состояние на момент
  // numerical_cache_time[i] для satellites[i]. В Julia состояние живёт в
  // объекте NumericalPropagator.
  std::vector<DateTime> numerical_cache_time;
  std::vector<Vec3> numerical_cache_position;
  std::vector<Vec3> numerical_cache_velocity;

 private:
};

// so_satellite.jl: updateSatelliteEpochStates! — пересчёт начальных состояний
// при смене StartTime (setStartTime/setStopTime в SatelliteScenario).
void UpdateSatelliteEpochStates(Simulator* simulator, const DateTime& old_start_time);

}  // namespace scenario

#endif  // SCENARIO_SIMULATOR_H_
