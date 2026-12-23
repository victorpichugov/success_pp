// Перенос so_satellite_scenario.jl: ссылки на активы (_node_type, _asset_ref,
// _asset_object_by_ref, _gimbal_parent, _attach_asset!, _check_asset_node_types,
// _register_scenario_analysis!, _attach_analysis_to_nodes!), фабрика
// _add_satellite!/_add_platform!, объекты состояния (objectStateHistory.jl:
// _object_state_history! / _object_instant_state / _object_ned_velocity*),
// simulate!(scenario.Simulator), AeroCIP tables.
//
// ЗАМЕТКИ о переносе (см. также шапку scenario_internal.h):
// * Julia states(scenario, ref) принимает объект, SimID, массив ID и матрицу
//   ID; в C++ перенесены формы states(scenario, id[, time]; CoordinateFrame).
//   Массивы активов добавляются вызовом в цикле.
// * _object_instant_state(sim, obj, nothing) (mгновенное состояние без времени)
//   совпадает с states(id, time = SimulationTimeValue) и не переносится
//   отдельным методом.
#include "scenario/satellite_scenario.h"

#include <cmath>
#include <string>
#include <vector>

#include "scenario/core/constants.h"
#include "scenario/core/format.h"
#include "scenario/core/geodesy.h"
#include "scenario/core/linalg.h"
#include "scenario/core/validation.h"
#include "scenario/scenario_internal.h"

namespace scenario {
namespace {

// _SSC_MSG / _ASSET_MSG (so_satellite_scenario.jl, objectStateHistory.jl).
const char* const kSscMsg = "satelliteScenario: ";
const char* const kAssetMsg = "assetStates: ";

// AssetStateFrames (objectStateHistory.jl).
const char* const kAssetStateFrames[] = {"inertial", "geographic", "ecef"};

std::string FrameList() {
  return std::string(kAssetStateFrames[0]) + ", " + kAssetStateFrames[1] + ", " +
         kAssetStateFrames[2];
}

// _validate_state_frame (objectStateHistory.jl).
const std::string& ValidateStateFrame(const std::string& frame) {
  for (const char* supported : kAssetStateFrames) {
    if (frame == supported) {
      return frame;
    }
  }
  throw ScenarioError(std::string(kAssetMsg) + "`CoordinateFrame` \"" + frame +
                      "\" is not supported. Use " + FrameList() + ".");
}

// _ensure_simulated!: авто-режим + NeedToSimulate -> simulate!
void EnsureSimulated(Simulator* sim) {
  if (sim->simulation_mode == kModeAuto && sim->need_to_simulate) {
    sim->Simulate();
  }
}

// _assert_time_in_window (objectStateHistory.jl).
void AssertTimeInWindow(const Simulator& sim, const DateTime& time,
                        const std::string& name) {
  if (time < sim.start_time) {
    throw ScenarioError(std::string(kAssetMsg) + name + " (" + time.ToString() +
                        ") is before StartTime (" + sim.start_time.ToString() + ").");
  }
  if (time > sim.stop_time) {
    throw ScenarioError(std::string(kAssetMsg) + name + " (" + time.ToString() +
                        ") is after StopTime (" + sim.stop_time.ToString() + ").");
  }
}

// _restore_time! (objectStateHistory.jl): возврат ручного режима в исходную
// точку после advance! по стороннему времени.
void RestoreTime(Simulator* sim, const DateTime& time, int time_index) {
  if (sim->simulation_mode != kModeManual) {
    return;
  }
  sim->time = time;
  if (time_index > 0) {
    sim->AdvanceForManualSim();
  }
}

// omega = [0; 0; _EarthAngularVelocity] (objectStateHistory.jl).
Vec3 OmegaInertial() { return Vec3{0.0, 0.0, kEarthAngularVelocity}; }

// Доступ к состояниям актива: Satellite/GroundStation/Platform имеют одинаковые
// имена аксессоров (Position/Velocity/PositionITRF/..., истории, Latitude...).
template <typename Object>
Vec3 GeoOf(const Object& object) {
  return Vec3{object.latitude(), object.longitude(), object.altitude()};
}

template <typename Object>
Vec3 GeoAt(const Object& object, std::size_t index) {
  return Vec3{object.latitude_history()[index], object.longitude_history()[index],
              object.altitude_history()[index]};
}

// _object_ned_velocity (objectStateHistory.jl): NED-скорость по мгновенным
// ITRF-состояниям объекта.
template <typename Object>
Vec3 NedVelocity(const Simulator& sim, const Object& object) {
  const Vec3 omega_itrf = sim.itrf2tirf_transform.Transposed() * OmegaInertial();
  const Vec3 inertial_velocity_itrf = sim.itrf2gcrf_transform.Transposed() * object.velocity();
  const Vec3 velocity_itrf =
      inertial_velocity_itrf - Cross(omega_itrf, object.position_itrf());
  const Vec3 geographic = Vec3{Deg2Rad(object.latitude()), Deg2Rad(object.longitude()), 0.0};
  return ITRFToNEDTransform(geographic) * velocity_itrf;
}

// _object_ned_velocity_at (objectStateHistory.jl).
template <typename Object>
Vec3 NedVelocityAt(const Simulator& sim, const Object& object, std::size_t index) {
  const Dcm tirf = sim.itrf2tirf_transform_history.At(index);
  const Dcm gcrf = sim.itrf2gcrf_transform_history.At(index);
  const Vec3 omega_itrf = tirf.Transposed() * OmegaInertial();
  const Matrix& position_itrf = object.position_itrf_history();
  const Matrix& velocity = object.velocity_history();
  const Vec3 pos_itrf{position_itrf.at(0, index), position_itrf.at(1, index),
                      position_itrf.at(2, index)};
  const Vec3 inertial_velocity_itrf =
      gcrf.Transposed() * Vec3{velocity.at(0, index), velocity.at(1, index),
                               velocity.at(2, index)};
  const Vec3 velocity_itrf = inertial_velocity_itrf - Cross(omega_itrf, pos_itrf);
  const Vec3 geographic = Vec3{Deg2Rad(object.latitude_history()[index]),
                               Deg2Rad(object.longitude_history()[index]), 0.0};
  return ITRFToNEDTransform(geographic) * velocity_itrf;
}

// _object_state_at_index (objectStateHistory.jl) — колонка истории по кадру.
template <typename Object>
void StateAtColumn(const Simulator& sim, const Object& object, const std::string& frame,
                   std::size_t index, Vec3* position, Vec3* velocity) {
  if (frame == "inertial") {
    *position = Vec3{object.position_history().at(0, index), object.position_history().at(1, index),
                     object.position_history().at(2, index)};
    *velocity = Vec3{object.velocity_history().at(0, index), object.velocity_history().at(1, index),
                     object.velocity_history().at(2, index)};
    return;
  }
  if (frame == "ecef") {
    *position =
        Vec3{object.position_itrf_history().at(0, index), object.position_itrf_history().at(1, index),
             object.position_itrf_history().at(2, index)};
    *velocity =
        Vec3{object.velocity_itrf_history().at(0, index), object.velocity_itrf_history().at(1, index),
             object.velocity_itrf_history().at(2, index)};
    return;
  }
  *position = GeoAt(object, index);
  *velocity = NedVelocityAt(sim, object, index);
}

// _object_instant_pos_vel (objectStateHistory.jl).
template <typename Object>
void InstantState(const Simulator& sim, const Object& object, const std::string& frame,
                  Vec3* position, Vec3* velocity) {
  if (frame == "inertial") {
    *position = object.position();
    *velocity = object.velocity();
    return;
  }
  if (frame == "ecef") {
    *position = object.position_itrf();
    *velocity = object.velocity_itrf();
    return;
  }
  *position = GeoOf(object);
  *velocity = NedVelocity(sim, object);
}

// _object_state_history! (objectStateHistory.jl) для Satellite/GroundStation/
// Platform: истории [1:n], гео-кадр считается по историям широты/долготы/высоты.
template <typename Object>
SatelliteScenario::AssetStates ObjectStateHistory(const Simulator& sim, const Object& object,
                                                  const std::string& frame, int n) {
  SatelliteScenario::AssetStates states;
  if (n == 0) {
    // Julia: zeros(Float64, 3, 0) — матрицы 3 x 0 (не 0 x 0).
    states.position = Matrix(3, 0);
    states.velocity = Matrix(3, 0);
    return states;
  }
  const std::size_t count = static_cast<std::size_t>(n);
  states.position = Matrix(3, count);
  states.velocity = Matrix(3, count);
  states.time.assign(sim.time_history.begin(), sim.time_history.begin() + count);

  if (frame == "geographic") {
    const std::vector<double>& latitudes = object.latitude_history();
    const std::vector<double>& longitudes = object.longitude_history();
    const std::vector<double>& altitudes = object.altitude_history();
    for (std::size_t index = 0; index < count; ++index) {
      states.position.at(0, index) = latitudes[index];
      states.position.at(1, index) = longitudes[index];
      states.position.at(2, index) = altitudes[index];
      const Vec3 ned = NedVelocityAt(sim, object, index);
      states.velocity.at(0, index) = ned.x;
      states.velocity.at(1, index) = ned.y;
      states.velocity.at(2, index) = ned.z;
    }
    return states;
  }

  const Matrix& positions = frame == "inertial" ? object.position_history()
                                                : object.position_itrf_history();
  const Matrix& velocities = frame == "inertial" ? object.velocity_history()
                                                 : object.velocity_itrf_history();
  for (std::size_t index = 0; index < count; ++index) {
    for (std::size_t row = 0; row < 3; ++row) {
      states.position.at(row, index) = positions.at(row, index);
      states.velocity.at(row, index) = velocities.at(row, index);
    }
  }
  return states;
}

// _object_instant_state(sim, obj, time) (objectStateHistory.jl).
template <typename Object>
SatelliteScenario::AssetStates ObjectInstantState(Simulator* sim, const Object& object,
                                                  const DateTime& time,
                                                  const std::string& frame) {
  AssertTimeInWindow(*sim, time, "time");

  const DateTime original_time = sim->time;
  const int original_time_index = sim->time_index;

  SatelliteScenario::AssetStates states;
  try {
    sim->Advance(time);
    Vec3 position;
    Vec3 velocity;
    InstantState(*sim, object, frame, &position, &velocity);
    states.position = Matrix(3, 1);
    states.velocity = Matrix(3, 1);
    states.position.SetColumn(0, position);
    states.velocity.SetColumn(0, velocity);
    states.time = {time};
  } catch (...) {
    RestoreTime(sim, original_time, original_time_index);
    throw;
  }
  RestoreTime(sim, original_time, original_time_index);
  return states;
}

}  // namespace

// === internal: objectStateHistory.jl (_object_by_id / _require_*) ===

namespace internal {

Satellite* ObjectById(Simulator* sim, std::int64_t id) {
  sim->MemoizeSimID();
  const int satellite_index = sim->FindSatelliteIndex(id);
  if (satellite_index >= 0) {
    return sim->satellites[static_cast<std::size_t>(satellite_index)].get();
  }
  const int ground_station_index = sim->FindGroundStationIndex(id);
  if (ground_station_index >= 0) {
    // Julia: «asset $id is a GroundStation, not a satellite».
    throw ScenarioError(std::string(kAssetMsg) + "asset " + std::to_string(id) +
                        " is a GroundStation, not a satellite.");
  }
  const int platform_index = sim->FindPlatformIndex(id);
  if (platform_index >= 0) {
    throw ScenarioError(std::string(kAssetMsg) + "asset " + std::to_string(id) +
                        " is a Platform, not a satellite.");
  }
  throw ScenarioError(std::string(kAssetMsg) + "no asset with ID " + std::to_string(id) +
                      " in the simulator (satellites: " + std::to_string(sim->num_satellites) +
                      ", ground stations: " + std::to_string(sim->num_ground_stations) +
                      ", platforms: " + std::to_string(sim->num_platforms) + ").");
}

Satellite* RequireSatellite(Simulator* sim, std::int64_t id) { return ObjectById(sim, id); }

GroundStation* RequireGroundStation(Simulator* sim, std::int64_t id) {
  sim->MemoizeSimID();
  const int index = sim->FindGroundStationIndex(id);
  if (index < 0) {
    if (sim->FindSatelliteIndex(id) >= 0) {
      throw ScenarioError(std::string(kAssetMsg) + "asset " + std::to_string(id) +
                          " is a Satellite, not a ground station.");
    }
    if (sim->FindPlatformIndex(id) >= 0) {
      throw ScenarioError(std::string(kAssetMsg) + "asset " + std::to_string(id) +
                          " is a Platform, not a ground station.");
    }
    throw ScenarioError(std::string(kAssetMsg) + "no asset with ID " + std::to_string(id) +
                        " in the simulator (satellites: " + std::to_string(sim->num_satellites) +
                        ", ground stations: " + std::to_string(sim->num_ground_stations) +
                        ", platforms: " + std::to_string(sim->num_platforms) + ").");
  }
  return sim->ground_stations[static_cast<std::size_t>(index)].get();
}

Platform* RequirePlatform(Simulator* sim, std::int64_t id) {
  sim->MemoizeSimID();
  const int index = sim->FindPlatformIndex(id);
  if (index < 0) {
    if (sim->FindSatelliteIndex(id) >= 0) {
      throw ScenarioError(std::string(kAssetMsg) + "asset " + std::to_string(id) +
                          " is a Satellite, not a platform.");
    }
    if (sim->FindGroundStationIndex(id) >= 0) {
      throw ScenarioError(std::string(kAssetMsg) + "asset " + std::to_string(id) +
                          " is a GroundStation, not a platform.");
    }
    throw ScenarioError(std::string(kAssetMsg) + "no asset with ID " + std::to_string(id) +
                        " in the simulator (satellites: " + std::to_string(sim->num_satellites) +
                        ", ground stations: " + std::to_string(sim->num_ground_stations) +
                        ", platforms: " + std::to_string(sim->num_platforms) + ").");
  }
  return sim->platforms[static_cast<std::size_t>(index)].get();
}

Gimbal* RequireGimbal(Simulator* sim, std::int64_t id) {
  sim->MemoizeSimID();
  const int index = sim->FindGimbalIndex(id);
  if (index < 0) {
    throw ScenarioError(std::string(kAssetMsg) + "no gimbal with ID " + std::to_string(id) +
                        " in the simulator (gimbals: " + std::to_string(sim->num_gimbals) + ").");
  }
  return sim->gimbals[static_cast<std::size_t>(index)].get();
}

// _node_type (so_satellite_scenario.jl).
int NodeType(Simulator* sim, std::int64_t id) {
  if (sim->need_to_memoize_sim_id) {
    sim->MemoizeSimID();
  }

  if (sim->id_index_satellites.find(id) != sim->id_index_satellites.end()) {
    return kSatellite;
  }
  if (sim->id_index_ground_stations.find(id) != sim->id_index_ground_stations.end()) {
    return kGroundStation;
  }
  if (sim->id_index_gimbals.find(id) != sim->id_index_gimbals.end()) {
    return kGimbal;
  }
  if (sim->id_index_platforms.find(id) != sim->id_index_platforms.end()) {
    return kPlatform;
  }
  for (const std::shared_ptr<ConicalSensor>& sensor : sim->conical_sensors) {
    if (sensor->id() == id) {
      return kConicalSensor;
    }
  }
  for (const std::shared_ptr<Transmitter>& transmitter : sim->transmitters) {
    if (transmitter->id() == id) {
      return kTransmitter;
    }
  }
  for (const std::shared_ptr<Receiver>& receiver : sim->receivers) {
    if (receiver->id() == id) {
      return kReceiver;
    }
  }

  throw ScenarioError(std::string(kSscMsg) + "asset with ID " + std::to_string(id) +
                      " is not registered in the scenario (satellites: " +
                      std::to_string(sim->num_satellites) + ", ground stations: " +
                      std::to_string(sim->num_ground_stations) + ", platforms: " +
                      std::to_string(sim->num_platforms) + ", gimbals: " +
                      std::to_string(sim->num_gimbals) + ", sensors: " +
                      std::to_string(sim->num_conical_sensors) + ", transmitters: " +
                      std::to_string(sim->num_transmitters) + ", receivers: " +
                      std::to_string(sim->num_receivers) + ")");
}

// _asset_ref (so_satellite_scenario.jl).
AssetRef ResolveAssetRef(Simulator* sim, const AssetRef& ref) {
  if (ref.type != 0) {
    return AssetRef(ref.id, ref.type);
  }
  return AssetRef(ref.id, NodeType(sim, ref.id));
}

// _asset_object_by_ref (so_satellite_scenario.jl).
ParentObject AssetObjectByRef(Simulator* sim, std::int64_t id, int node_type) {
  switch (node_type) {
    case kSatellite:
      return RequireSatellite(sim, id);
    case kGroundStation:
      return RequireGroundStation(sim, id);
    case kGimbal:
      return RequireGimbal(sim, id);
    case kPlatform:
      return RequirePlatform(sim, id);
    default:
      break;
  }

  // Julia: nodeType == 3 -> ConicalSensors, 5 -> Transmitters, иначе Receivers.
  if (node_type == kConicalSensor) {
    for (const std::shared_ptr<ConicalSensor>& sensor : sim->conical_sensors) {
      if (sensor->id() == id) {
        return sensor.get();
      }
    }
    throw ScenarioError(std::string(kSscMsg) + "no conical sensor with ID " +
                        std::to_string(id) + " in the scenario.");
  }
  if (node_type == kTransmitter) {
    for (const std::shared_ptr<Transmitter>& transmitter : sim->transmitters) {
      if (transmitter->id() == id) {
        return transmitter.get();
      }
    }
    throw ScenarioError(std::string(kSscMsg) + "no transmitter with ID " + std::to_string(id) +
                        " in the scenario.");
  }
  for (const std::shared_ptr<Receiver>& receiver : sim->receivers) {
    if (receiver->id() == id) {
      return receiver.get();
    }
  }
  throw ScenarioError(std::string(kSscMsg) + "no receiver with ID " + std::to_string(id) +
                      " in the scenario.");
}

// _gimbal_parent (so_satellite_scenario.jl).
std::pair<std::int64_t, int> GimbalParent(Simulator* sim, const AssetRef& parent) {
  if (parent.type != 0) {
    const int parent_type = GimbalParentType(parent.type);
    if (parent_type == 0) {
      throw ScenarioError(
          std::string(kSscMsg) +
          "`gimbal` parent cannot own a gimbal. Use a satellite, ground station, "
          "platform, or gimbal.");
    }
    return {parent.id, parent_type};
  }

  sim->MemoizeSimID();
  const std::int64_t id = parent.id;
  if (sim->id_index_satellites.find(id) != sim->id_index_satellites.end()) {
    return {id, kSatellite};
  }
  if (sim->id_index_ground_stations.find(id) != sim->id_index_ground_stations.end()) {
    return {id, kGroundStation};
  }
  if (sim->id_index_gimbals.find(id) != sim->id_index_gimbals.end()) {
    return {id, kGimbal};
  }
  if (sim->id_index_platforms.find(id) != sim->id_index_platforms.end()) {
    return {id, kPlatform};
  }
  throw ScenarioError(std::string(kSscMsg) + "`gimbal` parent with ID " + std::to_string(id) +
                      " is not found in the scenario.");
}

// _check_asset_node_types (so_satellite_scenario.jl).
void CheckAssetNodeTypes(const std::vector<std::int64_t>& node_types,
                         const std::vector<int>& allowed, const std::string& name,
                         const std::string& what) {
  for (std::size_t index = 0; index < node_types.size(); ++index) {
    bool is_allowed = false;
    for (const int type : allowed) {
      if (node_types[index] == type) {
        is_allowed = true;
        break;
      }
    }
    if (is_allowed) {
      continue;
    }
    std::string allowed_text;
    for (std::size_t i = 0; i < allowed.size(); ++i) {
      if (i != 0) {
        allowed_text += ", ";
      }
      allowed_text += std::to_string(allowed[i]);
    }
    throw ScenarioError(std::string(kSscMsg) + "`" + name + "` " + what + " " +
                        std::to_string(index + 1) + " must be one of " + allowed_text +
                        " asset types, got type " + std::to_string(node_types[index]) + ".");
  }
}

// _register_scenario_analysis! (so_satellite_scenario.jl).
void RegisterScenarioAnalysis(Simulator* sim,
                              std::vector<std::shared_ptr<Access>>* accesses,
                              std::vector<std::shared_ptr<Link>>* links,
                              std::vector<std::vector<std::int64_t>>* map, int kind) {
  if (sim->need_to_memoize_sim_id) {
    sim->MemoizeSimID();
  }

  std::vector<std::int64_t> sequence;
  std::int64_t analysis_id = 0;
  if (kind == 0) {
    const std::shared_ptr<Access>& analysis = sim->accesses.back();
    sequence = analysis->sequence();
    analysis_id = analysis->id();
    accesses->push_back(analysis);
  } else {
    const std::shared_ptr<Link>& analysis = sim->links.back();
    sequence = analysis->sequence();
    analysis_id = analysis->id();
    links->push_back(analysis);
  }

  std::int64_t max_id = 0;
  for (const std::int64_t node_id : sequence) {
    if (node_id > max_id) {
      max_id = node_id;
    }
  }
  // Julia: map — 1-базовый вектор длиной >= maxID; C++: 0-базовый.
  if (static_cast<std::int64_t>(map->size()) < max_id) {
    map->resize(static_cast<std::size_t>(max_id));
  }
  for (const std::int64_t node_id : sequence) {
    if (node_id >= 1) {
      (*map)[static_cast<std::size_t>(node_id - 1)].push_back(analysis_id);
    }
  }
}

// _attach_analysis_to_nodes! (so_satellite_scenario.jl).
void AttachAnalysisToNodes(Simulator* sim, const std::vector<AssetRef>& refs,
                           const std::shared_ptr<Access>& analysis) {
  for (const AssetRef& ref : refs) {
    if (ref.type != kSatellite && ref.type != kGroundStation && ref.type != kPlatform) {
      continue;
    }
    AttachAsset(AssetObjectByRef(sim, ref.id, ref.type), analysis);
  }
}

}  // namespace internal

// === AssetRefOf: объект актива -> ссылка (id, type) ===

MountedObjectRef AssetRefOf(const Satellite& object) {
  return MountedObjectRef(object.id(), kSatellite);
}
MountedObjectRef AssetRefOf(const GroundStation& object) {
  return MountedObjectRef(object.id(), kGroundStation);
}
MountedObjectRef AssetRefOf(const ConicalSensor& object) {
  return MountedObjectRef(object.id(), kConicalSensor);
}
MountedObjectRef AssetRefOf(const Gimbal& object) {
  return MountedObjectRef(object.id(), kGimbal);
}
MountedObjectRef AssetRefOf(const Transmitter& object) {
  return MountedObjectRef(object.id(), kTransmitter);
}
MountedObjectRef AssetRefOf(const Receiver& object) {
  return MountedObjectRef(object.id(), kReceiver);
}
MountedObjectRef AssetRefOf(const Platform& object) {
  return MountedObjectRef(object.id(), kPlatform);
}

// === simulate!(scenario.Simulator) ===
void SatelliteScenario::Simulate() { simulator_->Simulate(); }

// AeroCIP tables: набор таблиц CIP задаётся движку (эфемериды, вращения).
void SatelliteScenario::SetCipTables(const CipTables& cip_tables) {
  simulator_->cip_tables = cip_tables;
}

// === states(scenario, id; CoordinateFrame) (_object_state_history!) ===
SatelliteScenario::AssetStates SatelliteScenario::States(std::int64_t asset_id,
                                                         const std::string& frame) const {
  Simulator* sim = simulator_.get();
  ValidateStateFrame(frame);
  EnsureSimulated(sim);

  const int n = sim->time_index;
  if (sim->FindSatelliteIndex(asset_id) >= 0) {
    return ObjectStateHistory(*sim, *internal::RequireSatellite(sim, asset_id), frame, n);
  }
  if (sim->FindGroundStationIndex(asset_id) >= 0) {
    return ObjectStateHistory(*sim, *internal::RequireGroundStation(sim, asset_id), frame, n);
  }
  if (sim->FindPlatformIndex(asset_id) >= 0) {
    return ObjectStateHistory(*sim, *internal::RequirePlatform(sim, asset_id), frame, n);
  }
  internal::ObjectById(sim, asset_id);  // бросает ScenarioError
  return AssetStates{};
}

// === states(scenario, id, time; CoordinateFrame) (_object_instant_state) ===
SatelliteScenario::AssetStates SatelliteScenario::States(std::int64_t asset_id,
                                                         const DateTime& time,
                                                         const std::string& frame) const {
  Simulator* sim = simulator_.get();
  ValidateStateFrame(frame);

  if (sim->FindSatelliteIndex(asset_id) >= 0) {
    return ObjectInstantState(sim, *internal::RequireSatellite(sim, asset_id), time, frame);
  }
  if (sim->FindGroundStationIndex(asset_id) >= 0) {
    return ObjectInstantState(sim, *internal::RequireGroundStation(sim, asset_id), time, frame);
  }
  if (sim->FindPlatformIndex(asset_id) >= 0) {
    return ObjectInstantState(sim, *internal::RequirePlatform(sim, asset_id), time, frame);
  }
  internal::ObjectById(sim, asset_id);  // бросает ScenarioError
  return AssetStates{};
}

// === _GROUND_STATION_VISUAL_OPTIONS (скалярные опции) ===
void SatelliteScenario::ApplyGroundStationVisuals(GroundStation* ground_station,
                                                  const GroundStationOptions& options) const {
  if (options.coordinate_axes.has_value()) {
    ground_station->set_coordinate_axes(*options.coordinate_axes);
  }
  if (options.marker_color.has_value()) {
    ground_station->set_marker_color(*options.marker_color);
  }
  if (options.marker_size.has_value()) {
    ground_station->set_marker_size(*options.marker_size);
  }
  if (options.show_label.has_value()) {
    ground_station->set_show_label(*options.show_label);
  }
  if (options.label_font_color.has_value()) {
    ground_station->set_label_font_color(*options.label_font_color);
  }
  if (options.label_font_size.has_value()) {
    ground_station->set_label_font_size(*options.label_font_size);
  }
  ground_station->set_name(
      options.name.value_or("Ground station " + std::to_string(ground_station->id())));
}

// === _apply_satellite_physical_properties! ===
void SatelliteScenario::ApplySatellitePhysicalProperties(Satellite* satellite,
                                                         const SatelliteOptions& options) const {
  satellite->set_mass(options.mass);
  satellite->set_drag_coefficient(options.drag_coefficient);
  satellite->set_drag_area(options.drag_area);
  satellite->set_reflectivity_coefficient(options.reflectivity_coefficient);
  satellite->set_srp_area(options.srp_area);
}

// === _apply_satellite_visuals! (порядок _SATELLITE_VISUAL_OPTIONS) ===
void SatelliteScenario::ApplySatelliteVisuals(Satellite* satellite, int index, int n,
                                              const SatelliteOptions& options) {
  (void)index;
  (void)n;
  // Julia: значения визуальных опций могут быть векторами длины n (по активу);
  // в C++ опции скалярные (см. шапку satellite_scenario.h), индекс не используется.
  if (options.coordinate_axes.has_value()) {
    *satellite->mutable_coordinate_axes() = *options.coordinate_axes;
  }
  if (options.marker_color.has_value()) {
    satellite->set_marker_color(*options.marker_color);
  }
  if (options.marker_size.has_value()) {
    satellite->set_marker_size(*options.marker_size);
  }
  if (options.show_label.has_value()) {
    satellite->set_show_label(*options.show_label);
  }
  if (options.label_font_color.has_value()) {
    satellite->set_label_font_color(*options.label_font_color);
  }
  if (options.label_font_size.has_value()) {
    satellite->set_label_font_size(*options.label_font_size);
  }
  if (options.visual_3d_model.has_value()) {
    satellite->set_visual_3d_model(*options.visual_3d_model);
  }
  if (options.visual_3d_model_scale.has_value()) {
    satellite->set_visual_3d_model_scale(*options.visual_3d_model_scale);
  }
  if (options.name.has_value()) {
    satellite->set_name(*options.name);
  } else {
    satellite->set_name("Satellite " + std::to_string(satellite->id()));
  }
}

// === _add_satellite! ===
std::shared_ptr<Satellite> SatelliteScenario::AddSatellite(
    const std::function<std::int64_t()>& adder, const SatelliteWindow& window,
    const SatelliteOptions& options, const DateTime& epoch, int index, int n) {
  AdoptDefaultTimes(epoch);
  CheckTimeInSimWindow(epoch, "satellite epoch");

  const std::int64_t id = adder();
  Satellite* satellite = internal::RequireSatellite(simulator_.get(), id);

  ApplySatellitePhysicalProperties(satellite, options);
  satellite->set_pointing_mode(options.pointing_mode);
  satellite->set_pointing_target_id(options.pointing_target_id);
  ApplySatelliteVisuals(satellite, index, n, options);

  satellites_added_before_ = true;
  MarkNeedToSimulate();

  // _extend_default_window! по типу пропагатора.
  switch (window.kind) {
    case SatelliteWindow::Kind::kTwoBody: {
      const double period = window.semi_major_axis > 0.0
                                ? 2.0 * M_PI * std::sqrt(window.semi_major_axis *
                                                         window.semi_major_axis *
                                                         window.semi_major_axis / kSscMu)
                                : kInfinity;
      ExtendDefaultWindow(period, period / (kSscDefaultNumSamples - 1.0));
      break;
    }
    case SatelliteWindow::Kind::kTle: {
      const double period = window.mean_motion_rad_min > 0.0
                                ? 2.0 * M_PI * 60.0 / window.mean_motion_rad_min
                                : kInfinity;
      ExtendDefaultWindow(period, period / (kSscDefaultNumSamples - 1.0));
      break;
    }
    case SatelliteWindow::Kind::kEphemeris:
      ExtendDefaultWindowEphemeris(window.ephemeris_stop_time);
      break;
    case SatelliteWindow::Kind::kInfinite:
      ExtendDefaultWindow(kInfinity, kInfinity);
      break;
  }
  return simulator_->satellites[static_cast<std::size_t>(
      simulator_->FindSatelliteIndex(id))];
}

// === _apply_platform_visuals! (порядок _PLATFORM_VISUAL_OPTIONS) ===
void SatelliteScenario::ApplyPlatformVisuals(Platform* platform, int index, int n,
                                             const PlatformOptions& options,
                                             const std::string& name) {
  (void)index;
  (void)n;
  if (options.coordinate_axes.has_value()) {
    platform->set_coordinate_axes(*options.coordinate_axes);
  }
  if (options.marker_color.has_value()) {
    platform->set_marker_color(*options.marker_color);
  }
  if (options.marker_size.has_value()) {
    platform->set_marker_size(*options.marker_size);
  }
  if (options.show_label.has_value()) {
    platform->set_show_label(*options.show_label);
  }
  if (options.label_font_color.has_value()) {
    platform->set_label_font_color(*options.label_font_color);
  }
  if (options.label_font_size.has_value()) {
    platform->set_label_font_size(*options.label_font_size);
  }
  if (options.visual_3d_model.has_value()) {
    platform->set_visual_3d_model(*options.visual_3d_model);
  }
  if (options.visual_3d_model_scale.has_value()) {
    platform->set_visual_3d_model_scale(*options.visual_3d_model_scale);
  }
  if (options.name.has_value()) {
    platform->set_name(*options.name);
  } else {
    platform->set_name(name.empty() ? "Platform " + std::to_string(platform->id()) : name);
  }
}

// === _add_platform! ===
std::shared_ptr<Platform> SatelliteScenario::AddPlatform(
    std::shared_ptr<Trajectory> trajectory, const PlatformOptions& options,
    const DateTime& epoch, int index, int n, const std::string& name) {
  AdoptDefaultTimes(epoch);
  CheckTimeInSimWindow(epoch, "platform epoch");

  const std::int64_t id = simulator_->AddPlatform(trajectory);
  Platform* platform = internal::RequirePlatform(simulator_.get(), id);

  ApplyPlatformVisuals(platform, index, n, options, name);

  platforms_added_before_ = true;
  MarkNeedToSimulate();
  ExtendDefaultWindowTrajectory(trajectory->position_table());
  return simulator_->platforms[static_cast<std::size_t>(
      simulator_->FindPlatformIndex(id))];
}

// === states(scenario, [ids]; CoordinateFrame) (so_satellite.jl:
// states(obj, refs::AbstractVector; CoordinateFrame)) — 3 x n x m выдача.
//
// Отклонение: Julia возвращает один 3D-массив Array{Float64,3}; C++ Matrix
// плоский, поэтому MultiAssetStates несёт 2D-матрицы position/velocity (3 x n)
// и вектор AssetStates по каждому id (доступ кslice pos[:, :, k] через
// assets[k].position; тесты сравнивают 2D-срезы).
SatelliteScenario::MultiAssetStates SatelliteScenario::States(
    const std::vector<std::int64_t>& ids, const std::string& frame) const {
  Simulator* sim = simulator_.get();
  ValidateStateFrame(frame);
  EnsureSimulated(sim);

  MultiAssetStates out;
  if (ids.empty()) {
    // Julia: isempty(refs) && throw(ArgumentError("`ids` must be a nonempty
    // vector.")).
    throw ScenarioError(std::string(kAssetMsg) + "`ids` must be a nonempty vector.");
  }

  out.assets.reserve(ids.size());
  for (const std::int64_t id : ids) {
    AssetStates states = States(id, frame);
    out.assets.push_back(std::move(states));
  }

  const std::size_t m = ids.size();
  const std::size_t cols = out.assets.front().position.cols();
  out.position = Matrix(3, cols);
  out.velocity = Matrix(3, cols);
  for (std::size_t k = 0; k < m; ++k) {
    const Matrix& position_k = out.assets[k].position;
    const Matrix& velocity_k = out.assets[k].velocity;
    for (std::size_t r = 0; r < 3 && r < position_k.rows(); ++r) {
      for (std::size_t c = 0; c < cols; ++c) {
        out.position.at(r, c) = position_k.at(r, c);
        out.velocity.at(r, c) = velocity_k.at(r, c);
      }
    }
  }
  out.time = out.assets.front().time;
  return out;
}

// === physicalProperties(scenario, id) (so_satellite.jl: _physical_properties)
SatelliteScenario::PhysicalPropertiesSnapshot SatelliteScenario::PhysicalProperties(
    std::int64_t asset_id) const {
  Simulator* sim = simulator_.get();
  EnsureMemoized();
  Satellite* satellite = internal::RequireSatellite(sim, asset_id);

  PhysicalPropertiesSnapshot snapshot;
  snapshot.mass = satellite->mass();
  snapshot.drag_coefficient = satellite->drag_coefficient();
  snapshot.drag_area = satellite->drag_area();
  snapshot.reflectivity_coefficient = satellite->reflectivity_coefficient();
  snapshot.srp_area = satellite->srp_area();
  return snapshot;
}

// === updatePhysicalProperties(scenario, id; kwargs) (so_satellite.jl:
// _update_physical_properties + updatePhysicalProperties(sat; kwargs...)) ===
SatelliteScenario::PhysicalPropertiesSnapshot SatelliteScenario::UpdatePhysicalProperties(
    std::int64_t asset_id, std::optional<double> mass,
    std::optional<double> drag_coefficient, std::optional<double> drag_area,
    std::optional<double> reflectivity_coefficient, std::optional<double> srp_area) {
  CheckScenarioEditable("physical properties");

  Simulator* sim = simulator_.get();
  Satellite* satellite = internal::RequireSatellite(sim, asset_id);

  bool changed = false;
  // apply: значение проходит валидацию set_* и меняется только при отличии.
  auto apply = [&satellite, &changed](double value, double& target,
                                      void (Satellite::*setter)(double)) {
    if (target != value) {
      (satellite->*setter)(value);
      target = value;
      changed = true;
    }
  };
  // Значения проверены в Satellite::set_* (конечность, Mass > 0, остальные >= 0).
  if (mass.has_value()) {
    apply(*mass, satellite->mass_ref(), &Satellite::set_mass);
  }
  if (drag_coefficient.has_value()) {
    apply(*drag_coefficient, satellite->drag_coefficient_ref(),
          &Satellite::set_drag_coefficient);
  }
  if (drag_area.has_value()) {
    apply(*drag_area, satellite->drag_area_ref(), &Satellite::set_drag_area);
  }
  if (reflectivity_coefficient.has_value()) {
    apply(*reflectivity_coefficient, satellite->reflectivity_coefficient_ref(),
          &Satellite::set_reflectivity_coefficient);
  }
  if (srp_area.has_value()) {
    apply(*srp_area, satellite->srp_area_ref(), &Satellite::set_srp_area);
  }

  if (changed) {
    MarkNeedToSimulate();
  }
  return PhysicalProperties(asset_id);
}

// === pointAt(scenario, id, target) (so_satellite.jl: _point_at,
// so_Simulator.jl: _apply_point_at!(sim, id, target::Integer)) ===
//
// Julia: _asset_kind(sim, targetID) -> :satellite/:groundstation/:platform;
// mode = satellite -> 1, platform -> 7, groundstation -> 2; иначе ArgumentError.
// _check_not_self_pointing отклоняет наведение на себя.
std::int64_t SatelliteScenario::PointAt(std::int64_t asset_id,
                                        std::int64_t target_id) {
  CheckScenarioEditable("pointAt");

  Simulator* sim = simulator_.get();
  Satellite* satellite = internal::RequireSatellite(sim, asset_id);
  const int target_type = internal::NodeType(sim, target_id);
  if (target_type != kSatellite && target_type != kGroundStation &&
      target_type != kPlatform) {
    throw ScenarioError(std::string(kSscMsg) +
                        "`pointAt` target must be a satellite, platform, ground "
                        "station, coordinates vector, or \"nadir\".");
  }

  satellite->PointAtObject(target_id, target_type);
  MarkNeedToSimulate();
  return satellite->id();
}

// === pointAt(scenario, id, [lat; lon; alt]) (so_satellite.jl) ===
void SatelliteScenario::PointAt(std::int64_t asset_id,
                                const std::vector<double>& lat_lon_alt) {
  CheckScenarioEditable("pointAt");

  Simulator* sim = simulator_.get();
  Satellite* satellite = internal::RequireSatellite(sim, asset_id);
  satellite->PointAtCoordinates(lat_lon_alt);
  MarkNeedToSimulate();
}

// === pointAt(scenario, id, "nadir") (so_satellite.jl) ===
void SatelliteScenario::PointAt(std::int64_t asset_id, const std::string& mode) {
  CheckScenarioEditable("pointAt");

  Simulator* sim = simulator_.get();
  Satellite* satellite = internal::RequireSatellite(sim, asset_id);
  satellite->PointAtMode(mode);
  MarkNeedToSimulate();
}

// === attitude / attitudeHistory (objectStateHistory.jl: _object_attitude_history
// / _object_current_attitude; so_satellite.jl: _attitude / _attitude_history) ===
Vec3 SatelliteScenario::Attitude(std::int64_t asset_id) const {
  Simulator* sim = simulator_.get();
  ValidateStateFrame("inertial");  // только проверка SimID-индекса
  EnsureSimulated(sim);

  Satellite* satellite = internal::RequireSatellite(sim, asset_id);
  // _object_current_attitude: в auto-режиме берём AttitudeHistory[time_index],
  // иначе текущее значение.
  const int n = sim->time_index;
  const Matrix& history = satellite->attitude_history();
  if (sim->simulation_mode == kModeAuto && n > 0 && history.cols() >= static_cast<std::size_t>(n)) {
    const std::size_t index = static_cast<std::size_t>(n - 1);
    return Vec3{history.at(0, index), history.at(1, index), history.at(2, index)};
  }
  return satellite->attitude();
}

Matrix SatelliteScenario::AttitudeHistory(std::int64_t asset_id) const {
  Simulator* sim = simulator_.get();
  EnsureSimulated(sim);

  Satellite* satellite = internal::RequireSatellite(sim, asset_id);
  const Matrix& history = satellite->attitude_history();
  const int n = sim->time_index;
  if (n == 0 || history.empty()) {
    return Matrix(3, 0);
  }
  const std::size_t cols = std::min(history.cols(), static_cast<std::size_t>(n));
  return history.FirstColumns(cols);
}

// === itrf2BodyTransform / itrf2BodyTransformHistory (objectStateHistory.jl:
// _object_transform_history / _object_current_transform) ===
Dcm SatelliteScenario::Itrf2BodyTransform(std::int64_t asset_id) const {
  Simulator* sim = simulator_.get();
  EnsureSimulated(sim);

  Satellite* satellite = internal::RequireSatellite(sim, asset_id);
  const int n = sim->time_index;
  const DcmHistory& history = satellite->itrf2body_transform_history();
  if (sim->simulation_mode == kModeAuto && n > 0 &&
      history.size() >= static_cast<std::size_t>(n)) {
    return history.At(static_cast<std::size_t>(n - 1));
  }
  return satellite->itrf2body_transform();
}

std::vector<Dcm> SatelliteScenario::Itrf2BodyTransformHistory(
    std::int64_t asset_id) const {
  Simulator* sim = simulator_.get();
  EnsureSimulated(sim);

  Satellite* satellite = internal::RequireSatellite(sim, asset_id);
  const DcmHistory& history = satellite->itrf2body_transform_history();
  const int n = sim->time_index;
  const std::size_t cols = n <= 0 ? 0 : std::min(history.size(), static_cast<std::size_t>(n));
  std::vector<Dcm> out(cols);
  for (std::size_t i = 0; i < cols; ++i) {
    out[i] = history.At(i);
  }
  return out;
}

}  // namespace scenario
