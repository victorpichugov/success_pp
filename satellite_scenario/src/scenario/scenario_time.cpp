// Перенос временной части src/core/satellite_scenario/so_satellite_scenario.jl:
// validateScenarioStartTime/StopTime/SampleTime, scenarioSampleTime,
// _simulation_status_symbol, конструкторы SatelliteScenario, SimulationTime,
// SimulationStatus, AutoSimulate/NeedToSimulate, setStartTime/setStopTime/
// setSampleTime, _check_time_settable, _check_sim_editable!,
// _update_environment_data, reset/restart/advance/delete,
// centralBodyOptions, numericalPropagator, validateAtmosFlags,
// _adopt_default_times!, _extend_default_window!, _check_time_in_sim_window,
// _set_sample_time_seconds!.
//
// ЗАМЕТКИ о переносе (совпадают с шапкой simulator.h):
// * Dates.Period -> int64_t миллисекунд; Seconds(60) -> Seconds(60) из time.h.
// * _update_environment_data в Julia грузит планетные эфемериды (DE405) и
//   данные космической погоды (JLD2). Файлы в C++ недоступны, загрузка —
//   no-op; ветка восстановления окна (catch) срабатывает только при
//   последующей загрузке данных, здесь она не используется.
// * Julia numericalPropagator(...) принимает ODESet; в C++ перенесён только
//   набор опций NumericalPropagatorOptions (файл simulator.h).
#include "scenario/satellite_scenario.h"

#include <algorithm>
#include <cmath>
#include <string>
#include <vector>

#include "scenario/core/constants.h"
#include "scenario/core/format.h"
#include "scenario/core/validation.h"

namespace scenario {
namespace {

// _SSC_MSG (so_satellite_scenario.jl).
const char* const kSscMsg = "satelliteScenario: ";

// so_numericalpropagatoroptions.jl: мапперы имён моделей (сценарный ->
// внутренний регистр NumericalPropagator).
std::string MapGravitationalPotentialModel(const std::string& name) {
  if (name == "spherical-harmonics") {
    return "SphericalHarmonics";
  }
  if (name == "point-mass") {
    return "PointMass";
  }
  if (name == "oblate-ellipsoid") {
    return "OblateEllipsoid";
  }
  return name;
}

std::string MapEclipseModel(const std::string& name) {
  if (name == "dual-cone") {
    return "DualCone";
  }
  if (name == "cylindrical") {
    return "Cylindrical";
  }
  return name;
}

std::string MapPlanetaryEphemerisModel(const std::string& name) {
  if (name == "de405") {
    return "DE405";
  }
  if (name == "de421") {
    return "DE421";
  }
  if (name == "de423") {
    return "DE423";
  }
  if (name == "de430") {
    return "DE430";
  }
  if (name == "de432t") {
    return "DE432t";
  }
  return name;
}

// _SSC_DEFAULT_* (so_satellite_scenario.jl). _SSC_MU = kSscMu (constants.h).
constexpr double kDefaultNumSamples = 100.0;
constexpr double kDefaultTrajSampleSeconds = 60.0;

}  // namespace

// _simulation_status_symbol (so_satellite_scenario.jl): 0 -> :NotStarted,
// 1 -> :InProgress, иначе :Completed.
ScenarioSimulationStatus SimulationStatusSymbol(int status) {
  if (status == kStatusNotStarted) {
    return ScenarioSimulationStatus::kNotStarted;
  }
  return status == kStatusInProgress ? ScenarioSimulationStatus::kInProgress
                                     : ScenarioSimulationStatus::kCompleted;
}

const char* ScenarioSimulationStatusName(ScenarioSimulationStatus status) {
  if (status == ScenarioSimulationStatus::kNotStarted) {
    return "NotStarted";
  }
  return status == ScenarioSimulationStatus::kInProgress ? "InProgress" : "Completed";
}

// validateScenarioStartTime: в Julia метод применим только к DateTime;
// в C++ тип проверяется компилятором, проверка сохраняется для симметрии.
void ValidateScenarioStartTime(const DateTime& start_time) {
  (void)start_time;
}

void ValidateScenarioStopTime(const DateTime& stop_time) {
  (void)stop_time;
}

// validateScenarioSampleTime (so_satellite_scenario.jl): положительная
// конечная величина (Period > 0 либо Real > 0).
void ValidateScenarioSampleTimeMs(std::int64_t sample_time_ms) {
  if (!(sample_time_ms > 0)) {
    throw ScenarioError(std::string(kSscMsg) +
                        "SampleTime must be a positive, finite scalar number of seconds "
                        "or a Dates.Period.");
  }
}

// === Конструкторы: SatelliteScenario(startTime, stopTime, sampleTime) ===
SatelliteScenario::SatelliteScenario(const DateTime& start_time, const DateTime& stop_time,
                                     std::int64_t sample_time_ms, bool auto_simulate,
                                     bool using_default_times)
    : simulator_(std::make_shared<Simulator>(start_time, stop_time, sample_time_ms)),
      using_default_times_(using_default_times),
      simulation_time_(start_time) {
  ValidateScenarioStartTime(start_time);
  ValidateScenarioStopTime(stop_time);
  ValidateScenarioSampleTimeMs(sample_time_ms);
  // sim.SimulationMode = AutoSimulate ? 2 : 1
  simulator_->simulation_mode = auto_simulate ? kModeAuto : kModeManual;
}

// SatelliteScenario(; AutoSimulate = true): t0 = now(), UsingDefaultTimes = true.
SatelliteScenario::SatelliteScenario() : SatelliteScenario(DateTime::Now(), DateTime::Now(),
                                                           Seconds(60), true, true) {}

SatelliteScenario::SatelliteScenario(bool auto_simulate)
    : SatelliteScenario(DateTime::Now(), DateTime::Now(), Seconds(60), auto_simulate, true) {}

// === SimulationTime / SimulationStatus: только ручной режим ===
DateTime SatelliteScenario::SimulationTime() const {
  if (simulator_->simulation_mode != kModeManual) {
    throw ScenarioError(std::string(kSscMsg) +
                        "SimulationTime is available only when AutoSimulate = false "
                        "(manual mode).");
  }
  return simulator_->time;
}

ScenarioSimulationStatus SatelliteScenario::SimulationStatus() const {
  if (simulator_->simulation_mode != kModeManual) {
    throw ScenarioError(std::string(kSscMsg) +
                        "SimulationStatus is available only when AutoSimulate = false "
                        "(manual mode).");
  }
  return SimulationStatusSymbol(simulator_->simulation_status);
}

// AutoSimulate(scenario, tf) (so_satellite_scenario.jl).
void SatelliteScenario::SetAutoSimulate(bool value) {
  const bool current = simulator_->simulation_mode != kModeManual;
  if (value == current) {
    return;
  }
  Reset();
  simulator_->simulation_mode = value ? kModeAuto : kModeManual;
}

// NeedToSimulate(scenario, tf).
void SatelliteScenario::SetNeedToSimulate(bool value) {
  simulator_->need_to_simulate = value;
  need_to_simulate_ = value;
}

// _check_time_settable: нельзя менять время при запущенной симуляции.
void SatelliteScenario::CheckTimeSettable(const std::string& name) const {
  if (simulator_->simulation_mode == kModeManual && simulator_->simulation_status != 0) {
    throw ScenarioError(std::string(kSscMsg) + "Unable to set " + name +
                        " because the simulation is in progress. "
                        "Call restart(scenario) first.");
  }
}

// _check_sim_editable! / _check_scenario_editable: активы нельзя добавлять,
// когда симуляция в процессе.
void SatelliteScenario::CheckScenarioEditable(const std::string& name) const {
  if (simulator_->simulation_mode == kModeManual && simulator_->simulation_status != 0) {
    throw ScenarioError(std::string(kSscMsg) + "Unable to add " + name +
                        " because the simulation is in progress. "
                        "Call restart(scenario) first.");
  }
}

// _mark_need_to_simulate!
void SatelliteScenario::MarkNeedToSimulate() {
  simulator_->need_to_simulate = true;
  need_to_simulate_ = true;
}

// _ensure_memoized!
void SatelliteScenario::EnsureMemoized() const {
  simulator_->MemoizeSimID();
}

// === setStartTime ===
void SatelliteScenario::SetStartTime(const DateTime& start_time) {
  CheckTimeSettable("StartTime");

  Simulator* sim = simulator_.get();
  const DateTime old_start_time = sim->start_time;
  const bool old_using_default_times = using_default_times_;
  const bool old_need_to_simulate = sim->need_to_simulate;

  sim->start_time = start_time;
  using_default_times_ = false;
  simulation_time_ = start_time;

  if (old_start_time != start_time) {
    sim->need_to_simulate = true;
    need_to_simulate_ = true;
    if (sim->start_time > sim->stop_time) {
      sim->stop_time = sim->start_time;
    }
    UpdateEnvironmentData(old_start_time, sim->stop_time, old_using_default_times,
                          old_need_to_simulate);
    UpdateSatelliteEpochStates(sim, old_start_time);
  }
}

// === setStopTime ===
void SatelliteScenario::SetStopTime(const DateTime& stop_time) {
  CheckTimeSettable("StopTime");

  Simulator* sim = simulator_.get();
  const DateTime old_stop_time = sim->stop_time;
  const bool old_using_default_times = using_default_times_;
  const bool old_need_to_simulate = sim->need_to_simulate;

  sim->stop_time = stop_time;
  using_default_times_ = false;

  if (old_stop_time != stop_time) {
    sim->need_to_simulate = true;
    need_to_simulate_ = true;
    if (sim->stop_time < sim->start_time) {
      using_default_times_ = old_using_default_times;
      const DateTime old_start_time = sim->start_time;
      sim->start_time = sim->stop_time;
      simulation_time_ = sim->start_time;
      UpdateSatelliteEpochStates(sim, old_start_time);
      UpdateEnvironmentData(old_start_time, old_stop_time, old_using_default_times,
                            old_need_to_simulate);
    } else {
      UpdateEnvironmentData(sim->start_time, old_stop_time, old_using_default_times,
                            old_need_to_simulate);
    }
  }
}

// === setSampleTime(scenario, sampleTime::Union{Real, Dates.Period}) ===
void SatelliteScenario::SetSampleTime(std::int64_t sample_time_ms) {
  CheckTimeSettable("SampleTime");
  ValidateScenarioSampleTimeMs(sample_time_ms);

  Simulator* sim = simulator_.get();
  const std::int64_t old_sample_time = sim->sample_time;

  sim->sample_time = sample_time_ms;
  using_default_times_ = false;

  if (old_sample_time != sample_time_ms) {
    sim->need_to_simulate = true;
    need_to_simulate_ = true;
  }
}

// _update_environment_data: загрузка планетных эфемерид/космической погоды.
// В C++ данные (JLD2, DE405) недоступны — функция ничего не делает; см. шапку.
void SatelliteScenario::UpdateEnvironmentData(const DateTime& old_start_time,
                                              const DateTime& old_stop_time,
                                              bool old_using_default_times,
                                              bool old_need_to_simulate) {
  (void)old_start_time;
  (void)old_stop_time;
  (void)old_using_default_times;
  (void)old_need_to_simulate;
  // Julia: loadPlanetaryEphemerisData! / loadSpaceWeatherData! + откат окна
  // при ошибке загрузки.
}

// === reset / restart / advance / delete ===
void SatelliteScenario::Reset() {
  Simulator* sim = simulator_.get();
  sim->need_to_simulate = true;
  need_to_simulate_ = true;
  sim->simulation_status = kStatusNotStarted;
  EnsureMemoized();
  sim->Advance(sim->start_time);
  sim->time_index = 0;
  simulation_time_ = sim->start_time;
}

void SatelliteScenario::Restart() {
  if (simulator_->simulation_mode != kModeManual) {
    throw ScenarioError(std::string(kSscMsg) +
                        "restart is available only when AutoSimulate = false (manual mode).");
  }
  Reset();
}

// advance(scenario): первый вызов — resetStateHistory! + StartTime,
// далее _SimulationTime + SampleTime.
bool SatelliteScenario::Advance() {
  Simulator* sim = simulator_.get();

  if (sim->simulation_mode != kModeManual) {
    throw ScenarioError(std::string(kSscMsg) +
                        "advance is available only when AutoSimulate = false (manual mode).");
  }

  const int simulation_status = sim->simulation_status;
  if (simulation_status == kStatusCompleted) {
    throw ScenarioError(std::string(kSscMsg) +
                        "The simulation has completed. Call restart(scenario) before "
                        "advancing again.");
  }

  const bool is_first_call = simulation_status == kStatusNotStarted;
  DateTime time;
  bool is_running;

  if (is_first_call) {
    sim->ResetStateHistory();
    time = sim->start_time;
    sim->simulation_status = kStatusInProgress;
  } else {
    time = simulation_time_ + sim->sample_time;
  }

  if (time > sim->stop_time + 1) {  // Millisecond(1)
    is_running = false;
    sim->simulation_status = kStatusCompleted;
  } else {
    sim->time = time;
    sim->UpdateStateHistory();
    is_running = true;
  }

  simulation_time_ = time;
  return is_running;
}

// delete(scenario)
void SatelliteScenario::Delete() { need_to_simulate_ = false; }

// === centralBodyOptions(scenario; ...) ===
CentralBodyOptions SatelliteScenario::ConfigureCentralBodyOptions(
    bool use_earth_orientation_parameters,
    const std::string& earth_orientation_parameter_file) {
  CheckTimeSettable("CentralBodyOptions");

  // Julia: CentralBodyOptions(...) — конструктор с валидацией (path_check в
  // файле опций); в C++ —CentralBodyOptions::Options.
  const CentralBodyOptions validated(CentralBodyOptions::Options{
      central_body_options_.central_body(), use_earth_orientation_parameters,
      earth_orientation_parameter_file});

  central_body_options_ = validated;

  Simulator* sim = simulator_.get();
  sim->use_earth_orientation_parameters = validated.use_earth_orientation_parameters();
  sim->earth_orientation_parameter_file = validated.earth_orientation_parameter_file();
  return central_body_options_;
}

// validateAtmosFlags (so_satellite_scenario.jl)
void SatelliteScenario::ValidateAtmosFlags(const std::vector<int>& atmos_flags) {
  if (atmos_flags.size() != 23) {
    throw ScenarioError(std::string(kSscMsg) + "`AtmosFlags` must have 23 elements.");
  }
  for (std::size_t idx = 0; idx < atmos_flags.size(); ++idx) {
    const int lo = (idx + 1 == 9) ? -1 : 0;
    const int value = atmos_flags[idx];
    if (value < lo || value > 1) {
      throw ScenarioError(std::string(kSscMsg) + "Invalid AtmosFlags value at index " +
                          std::to_string(idx + 1) + ": " + std::to_string(value) +
                          ". Expected an integer in [" + std::to_string(lo) + ", 1].");
    }
  }
}

// === numericalPropagator(scenario; ...) ===
const NumericalPropagatorOptions& SatelliteScenario::ConfigureNumericalPropagator(
    const NumericalPropagatorOptions& options) {
  CheckTimeSettable("NumericalPropagatorOptions");

  ValidateAtmosFlags(options.atmos_flags);

  // so_numericalpropagatoroptions.jl: ODESolver in _ODESolvers.
  static const std::vector<std::string> kOdeSolvers = {
      "ode45", "ode23", "ode78", "ode89", "ode113",
      "ode15s", "ode23s", "ode23t", "ode23tb"};
  if (std::find(kOdeSolvers.begin(), kOdeSolvers.end(), options.ode_solver) ==
      kOdeSolvers.end()) {
    std::string joined;
    for (const std::string& solver : kOdeSolvers) {
      if (!joined.empty()) {
        joined += ", ";
      }
      joined += solver;
    }
    throw ScenarioError(std::string(kSscMsg) +
                        "`ODESolver` must be one of: " + joined);
  }

  numerical_propagator_options_ = options;
  // Julia: updateNumericalPropagatorOptions!(options, sim.NumericalPropagator,
  // StartTime, StopTime) — перенос конфигурации в NumericalPropagatorConfig.
  // Имена моделей маппятся так же, как в Julia
  // (so_numericalpropagatoroptions.jl: _GravitationalPotentialModels,
  // _EclipseModels, _PlanetaryEphemerisModels): "spherical-harmonics" ->
  // "SphericalHarmonics", "dual-cone" -> "DualCone", "de405" -> "DE405".
  NumericalPropagatorConfig& config = simulator_->numerical_propagator;
  config.ode_solver = numerical_propagator_options_->ode_solver;
  config.gravitational_potential_model =
      MapGravitationalPotentialModel(numerical_propagator_options_
                                         ->gravitational_potential_model);
  config.spherical_harmonic_model = numerical_propagator_options_->spherical_harmonic_model;
  config.spherical_harmonic_degree = numerical_propagator_options_->spherical_harmonic_degree;
  config.include_atmos_drag = numerical_propagator_options_->include_atmos_drag;
  config.space_weather_data_file = numerical_propagator_options_->space_weather_data_file;
  config.magnetic_index = numerical_propagator_options_->magnetic_index;
  config.atmos_flags = numerical_propagator_options_->atmos_flags;
  config.include_third_body_gravity = numerical_propagator_options_->include_third_body_gravity;
  config.third_body_gravity_source = numerical_propagator_options_->third_body_gravity_source;
  config.include_srp = numerical_propagator_options_->include_srp;
  config.solar_flux_pressure = numerical_propagator_options_->solar_flux_pressure;
  config.eclipse_model = MapEclipseModel(numerical_propagator_options_->eclipse_model);
  config.include_lunar_eclipse = numerical_propagator_options_->include_lunar_eclipse;
  config.planetary_ephemeris_model =
      MapPlanetaryEphemerisModel(numerical_propagator_options_->planetary_ephemeris_model);
  config.environment_data_start_time = simulator_->start_time;
  config.environment_data_end_time = simulator_->stop_time;

  simulator_->need_to_simulate = true;
  need_to_simulate_ = true;
  return *numerical_propagator_options_;
}

const NumericalPropagatorOptions& SatelliteScenario::ConfigureNumericalPropagator() {
  return ConfigureNumericalPropagator(NumericalPropagatorOptions{});
}

// === _adopt_default_times! (so_satellite_scenario.jl) ===
void SatelliteScenario::AdoptDefaultTimes(const DateTime& epoch) {
  if (!using_default_times_) {
    return;
  }

  if (!earliest_provided_epoch_.has_value()) {
    earliest_provided_epoch_ = epoch;
  } else if (epoch >= *earliest_provided_epoch_) {
    return;
  } else {
    earliest_provided_epoch_ = epoch;
  }

  Simulator* sim = simulator_.get();
  const std::int64_t delta = epoch - sim->start_time;
  if (delta == 0) {
    return;
  }

  sim->start_time = epoch;
  sim->stop_time = sim->stop_time + delta;
  simulation_time_ = epoch;
}

// _set_sample_time_seconds!
static void SetSampleTimeSeconds(Simulator* sim, double seconds_value) {
  const double ms = std::round(1000.0 * seconds_value);
  if (ms > 0.0) {
    sim->sample_time = static_cast<std::int64_t>(ms);
  }
}

// _extend_default_window!(scenario, period, sampleSeconds)
void SatelliteScenario::ExtendDefaultWindow(double period_seconds, double sample_seconds) {
  if (!using_default_times_) {
    return;
  }
  if (!std::isfinite(period_seconds)) {
    return;
  }

  Simulator* sim = simulator_.get();
  if (!(period_seconds > static_cast<double>(sim->stop_time - sim->start_time) / 1000.0)) {
    return;
  }

  sim->stop_time =
      sim->start_time + static_cast<std::int64_t>(std::llround(1000.0 * period_seconds));
  SetSampleTimeSeconds(sim, sample_seconds);
}

// Перегрузки _extend_default_window! по типу пропагатора.
void SatelliteScenario::ExtendDefaultWindow(const TwoBodyKeplerian& propagator) {
  const double a = propagator.semi_major_axis();
  const double period = a > 0.0 ? 2.0 * M_PI * std::sqrt(a * a * a / kSscMu) : kInfinity;
  ExtendDefaultWindow(period, period / (kDefaultNumSamples - 1.0));
}

void SatelliteScenario::ExtendDefaultWindowTle(const double mean_motion_rad_min) {
  // _extend_default_window!(scenario, propagator::Union{SGP4, SDP4})
  const double period =
      mean_motion_rad_min > 0.0 ? 2.0 * M_PI * 60.0 / mean_motion_rad_min : kInfinity;
  ExtendDefaultWindow(period, period / (kDefaultNumSamples - 1.0));
}

void SatelliteScenario::ExtendDefaultWindowEphemeris(const DateTime& stop_time) {
  // _extend_default_window!(scenario, propagator::Ephemeris)
  const double period =
      static_cast<double>(stop_time - simulator_->start_time) / 1000.0;
  ExtendDefaultWindow(period, kDefaultTrajSampleSeconds);
}

void SatelliteScenario::ExtendDefaultWindowTrajectory(const Table& position_table) {
  // _extend_default_window!(scenario, propagator::Trajectory)
  const double period = position_table.nrow() == 0
                            ? kInfinity
                            : static_cast<double>(position_table.time().back() -
                                                  simulator_->start_time) /
                                  1000.0;
  ExtendDefaultWindow(period, kDefaultTrajSampleSeconds);
}

// _check_time_in_sim_window
void SatelliteScenario::CheckTimeInSimWindow(const DateTime& epoch,
                                             const std::string& name) const {
  if (using_default_times_) {
    return;
  }

  const Simulator* sim = simulator_.get();
  if (epoch < sim->start_time) {
    throw ScenarioError(std::string(kSscMsg) + name + " (" + epoch.ToString() +
                        ") is before StartTime (" + sim->start_time.ToString() + ").");
  }
  if (epoch > sim->stop_time) {
    throw ScenarioError(std::string(kSscMsg) + name + " (" + epoch.ToString() +
                        ") is after StopTime (" + sim->stop_time.ToString() +
                        "). Call setStopTime to extend the simulation window.");
  }
}

}  // namespace scenario
