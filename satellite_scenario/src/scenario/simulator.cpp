// Перенос so_Simulator.jl (конструктор Simulator, addSimObjectID!, add*!,
// _resolve_parent_link, _register_object!) и sim_helpers.jl (memoizeSimID!,
// resolveParentLinks!).
#include "scenario/simulator.h"

#include <algorithm>
#include <string>
#include <unordered_map>
#include <vector>

#include "scenario/core/geodesy.h"
#include "scenario/core/validation.h"

namespace scenario {
namespace {

// sim_helpers.jl: _resolve_one_parent_link! (шаблон: Gimbal/ConicalSensor/
// Transmitter/Receiver имеют одинаковый набор ссылок на родителя).
template <typename MountedObject>
void ResolveOneParentLink(Simulator* sim, MountedObject* object,
                          const std::unordered_map<std::int64_t, int>& id_to_type) {
  const std::int64_t pid = object->parent_simulator_id();
  if (pid == 0) {
    return;
  }
  int parent_type = object->parent_type();
  if (parent_type == 0) {
    const auto found = id_to_type.find(pid);
    parent_type = found == id_to_type.end() ? 0 : found->second;
    object->SetParentLinks(pid, parent_type, object->grand_parent_simulator_id(),
                           object->grand_parent_type());
  }
  if (parent_type == 0) {
    return;
  }
  if (object->grand_parent_type() != 0) {
    return;
  }
  if (parent_type == kSatellite || parent_type == kGroundStation ||
      parent_type == kPlatform) {
    object->SetParentLinks(pid, parent_type, pid, parent_type);
  } else if (parent_type == kGimbal) {
    Gimbal* parent = nullptr;
    for (const std::shared_ptr<Gimbal>& gimbal : sim->gimbals) {
      if (gimbal->id() == pid) {
        parent = gimbal.get();
        break;
      }
    }
    if (parent == nullptr) {
      return;
    }
    // Julia: _resolve_one_parent_link!(id2obj[pid], ...) — рекурсия по родителю.
    ResolveOneParentLink(sim, parent, id_to_type);
    object->SetParentLinks(pid, parent_type, parent->grand_parent_simulator_id(),
                           parent->grand_parent_type());
  }
}

}  // namespace

Simulator::Simulator() : Simulator(DateTime(2020, 9, 4), DateTime(2020, 9, 4, 1), 60000) {}

Simulator::Simulator(const DateTime& start_time_, const DateTime& stop_time_,
                     std::int64_t sample_time_ms)
    : start_time(start_time_),
      stop_time(stop_time_),
      sample_time(sample_time_ms),
      time(start_time_) {
  // Julia: SimulationMode = 0 (ни ручной, ни автоматический); сценарий ставит
  // 1 (manual) или 2 (auto).
  simulation_mode = 0;
}

std::int64_t Simulator::AddSimObjectID() {
  // addSimObjectID!
  sim_object_id += 1;
  return sim_object_id;
}

// === Вспомогательные функции реестра ===

std::shared_ptr<Satellite> Simulator::AddSatelliteTemplate() {
  // _add_satellite_template!
  const std::int64_t id = AddSimObjectID();
  Satellite::Options options;
  options.time = start_time;
  options.id = id;
  std::shared_ptr<Satellite> satellite = std::make_shared<Satellite>(options);
  satellite->set_grand_parent(id, kSatellite);
  satellites.push_back(satellite);
  num_satellites += 1;
  need_to_memoize_sim_id = true;
  return satellite;
}

std::shared_ptr<Satellite> Simulator::AddSatelliteStatesInternal(const Vec3& pos,
                                                                 const Vec3& vel) {
  // _add_satellite_states!
  std::shared_ptr<Satellite> satellite = AddSatelliteTemplate();
  satellite->set_propagator_type(kPropagatorInitialState);
  satellite->set_epoch_position(pos);
  satellite->set_epoch_velocity(vel);
  *satellite->mutable_position() = pos;
  *satellite->mutable_velocity() = vel;
  return satellite;
}

std::int64_t Simulator::AddSatelliteTBK(const TwoBodyKeplerian& propagator) {
  std::shared_ptr<Satellite> satellite = AddSatelliteTemplate();
  satellite->SetPropagatorTBK(propagator);
  return satellite->id();
}

std::int64_t Simulator::AddSatelliteSGP4(const SGP4& propagator) {
  std::shared_ptr<Satellite> satellite = AddSatelliteTemplate();
  satellite->SetPropagatorSGP4(propagator);
  return satellite->id();
}

std::int64_t Simulator::AddSatelliteSDP4(const SDP4& propagator) {
  std::shared_ptr<Satellite> satellite = AddSatelliteTemplate();
  satellite->SetPropagatorSDP4(propagator);
  return satellite->id();
}

std::int64_t Simulator::AddSatelliteEphemeris(const Ephemeris& propagator) {
  std::shared_ptr<Satellite> satellite = AddSatelliteTemplate();
  satellite->SetPropagatorEphemeris(propagator);
  return satellite->id();
}

std::int64_t Simulator::AddSatelliteGPS(const GPS& propagator) {
  std::shared_ptr<Satellite> satellite = AddSatelliteTemplate();
  satellite->SetPropagatorGPS(propagator);
  return satellite->id();
}

std::int64_t Simulator::AddSatelliteStates(const std::vector<double>& states) {
  // addSatellite!(sim, states::AbstractVector{<:Real})
  if (states.size() != 6) {
    throw ScenarioError(
        "`propagatorOrInitialStates` должен быть вектором из 6 элементов [pos; vel], "
        "получен длины " +
        std::to_string(states.size()));
  }
  const Vec3 pos{states[0], states[1], states[2]};
  const Vec3 vel{states[3], states[4], states[5]};
  return AddSatelliteStatesInternal(pos, vel)->id();
}

std::int64_t Simulator::AddSatelliteStates(const Matrix& states) {
  // addSatellite!(sim, states::AbstractMatrix{<:Real})
  if (states.rows() != 3 || states.cols() != 2) {
    throw ScenarioError(
        "`propagatorOrInitialStates` должен быть матрицей 3×2 [pos vel], получен (" +
        std::to_string(states.rows()) + ", " + std::to_string(states.cols()) + ")");
  }
  const Vec3 pos{states.at(0, 0), states.at(1, 0), states.at(2, 0)};
  const Vec3 vel{states.at(0, 1), states.at(1, 1), states.at(2, 1)};
  return AddSatelliteStatesInternal(pos, vel)->id();
}

std::int64_t Simulator::AddPlatform(const std::shared_ptr<Trajectory>& propagator) {
  // addPlatform!(sim, propagator::Trajectory)
  const std::int64_t id = AddSimObjectID();
  Platform::Options options;
  options.id = id;
  options.propagator_trajectory = propagator;
  std::shared_ptr<Platform> platform = std::make_shared<Platform>(options);
  platform->SetPropagatorTrajectory(propagator);
  platform->set_grand_parent(id, kPlatform);
  platforms.push_back(platform);
  num_platforms += 1;
  need_to_memoize_sim_id = true;
  return id;
}

std::int64_t Simulator::AddGroundStation(double lat_deg, double lon_deg, double alt_m,
                                         double min_elevation_angle_deg) {
  // addGroundStation!
  GroundStation::Options options;
  options.latitude = lat_deg;
  options.longitude = lon_deg;
  options.altitude = alt_m;
  options.min_elevation_angle = min_elevation_angle_deg;
  std::shared_ptr<GroundStation> ground_station =
      std::make_shared<GroundStation>(options);

  const std::int64_t id = AddSimObjectID();
  ground_station->set_id(id);
  ground_station->set_position_itrf(
      GeographicToITRF(Vec3{Deg2Rad(lat_deg), Deg2Rad(lon_deg), alt_m}));
  ground_station->set_velocity_itrf(Vec3{0.0, 0.0, 0.0});
  ground_station->set_itrf2body_transform(
      ITRFToNEDTransform(Vec3{Deg2Rad(lat_deg), Deg2Rad(lon_deg), 0.0}));
  ground_station->set_grand_parent(id, kGroundStation);

  ground_stations.push_back(ground_station);
  num_ground_stations += 1;
  need_to_memoize_sim_id = true;
  return id;
}

Simulator::ParentLinks Simulator::ResolveParentLink(std::int64_t parent_sim_id,
                                                    int parent_type) {
  // _resolve_parent_link
  if (parent_type != kSatellite && parent_type != kGroundStation &&
      parent_type != kGimbal && parent_type != kPlatform) {
    throw ScenarioError("Неизвестный parentType = " + std::to_string(parent_type) +
                        " (ожидается 1, 2, 4 или 7)");
  }

  ParentLinks links;
  links.parent_sim_id = parent_sim_id;
  links.parent_type = parent_type;

  if (parent_type == kGimbal) {
    const int index = FindGimbalIndex(parent_sim_id);
    if (index < 0) {
      throw ScenarioError("Родительский объект (тип 4) с ID = " +
                          std::to_string(parent_sim_id) +
                          " не найден в сценарии");
    }
    const Gimbal& parent = *gimbals[static_cast<std::size_t>(index)];
    links.grand_parent_type = parent.grand_parent_type();
    links.grand_parent_sim_id = parent.grand_parent_simulator_id();
    return links;
  }

  const bool found = parent_type == kSatellite
                         ? FindSatelliteIndex(parent_sim_id) >= 0
                         : parent_type == kGroundStation
                               ? FindGroundStationIndex(parent_sim_id) >= 0
                               : FindPlatformIndex(parent_sim_id) >= 0;
  if (!found) {
    throw ScenarioError("Родительский объект (тип " + std::to_string(parent_type) +
                        ") с ID = " + std::to_string(parent_sim_id) +
                        " не найден в сценарии");
  }
  links.grand_parent_type = parent_type;
  links.grand_parent_sim_id = parent_sim_id;
  return links;
}

int Simulator::FindSatelliteIndex(std::int64_t id) const {
  for (std::size_t i = 0; i < satellites.size(); ++i) {
    if (satellites[i]->id() == id) {
      return static_cast<int>(i);
    }
  }
  return -1;
}

int Simulator::FindGroundStationIndex(std::int64_t id) const {
  for (std::size_t i = 0; i < ground_stations.size(); ++i) {
    if (ground_stations[i]->id() == id) {
      return static_cast<int>(i);
    }
  }
  return -1;
}

int Simulator::FindPlatformIndex(std::int64_t id) const {
  for (std::size_t i = 0; i < platforms.size(); ++i) {
    if (platforms[i]->id() == id) {
      return static_cast<int>(i);
    }
  }
  return -1;
}

int Simulator::FindGimbalIndex(std::int64_t id) const {
  for (std::size_t i = 0; i < gimbals.size(); ++i) {
    if (gimbals[i]->id() == id) {
      return static_cast<int>(i);
    }
  }
  return -1;
}

int Simulator::FindConicalSensorIndex(std::int64_t id) const {
  for (std::size_t i = 0; i < conical_sensors.size(); ++i) {
    if (conical_sensors[i]->id() == id) {
      return static_cast<int>(i);
    }
  }
  return -1;
}

int Simulator::FindTransmitterIndex(std::int64_t id) const {
  for (std::size_t i = 0; i < transmitters.size(); ++i) {
    if (transmitters[i]->id() == id) {
      return static_cast<int>(i);
    }
  }
  return -1;
}

int Simulator::FindReceiverIndex(std::int64_t id) const {
  for (std::size_t i = 0; i < receivers.size(); ++i) {
    if (receivers[i]->id() == id) {
      return static_cast<int>(i);
    }
  }
  return -1;
}

std::int64_t Simulator::AddConicalSensor(const Vec3& mounting_location,
                                         const Vec3& mounting_angles,
                                         double max_view_angle,
                                         std::int64_t parent_sim_id, int parent_type) {
  const ParentLinks links = ResolveParentLink(parent_sim_id, parent_type);
  const std::int64_t id = AddSimObjectID();
  ConicalSensor::Options options;
  options.id = id;
  options.max_view_angle = max_view_angle;
  std::shared_ptr<ConicalSensor> sensor = std::make_shared<ConicalSensor>(options);
  sensor->set_mounting_location(mounting_location);
  sensor->set_mounting_angles(mounting_angles);
  sensor->SetParentLinks(links.parent_sim_id, links.parent_type,
                         links.grand_parent_sim_id, links.grand_parent_type);
  conical_sensors.push_back(sensor);
  num_conical_sensors += 1;
  need_to_memoize_sim_id = true;
  return id;
}

std::int64_t Simulator::AddGimbal(const Vec3& mounting_location,
                                  const Vec3& mounting_angles,
                                  std::int64_t parent_sim_id, int parent_type) {
  const ParentLinks links = ResolveParentLink(parent_sim_id, parent_type);
  const std::int64_t id = AddSimObjectID();
  Gimbal::Options options;
  options.id = id;
  std::shared_ptr<Gimbal> gimbal = std::make_shared<Gimbal>(options);
  gimbal->set_mounting_location(mounting_location);
  gimbal->set_mounting_angles(mounting_angles);
  gimbal->SetParentLinks(links.parent_sim_id, links.parent_type,
                         links.grand_parent_sim_id, links.grand_parent_type);
  gimbals.push_back(gimbal);
  num_gimbals += 1;
  need_to_memoize_sim_id = true;
  return id;
}

std::int64_t Simulator::AddTransmitter(const Vec3& mounting_location,
                                       const Vec3& mounting_angles,
                                       std::int64_t parent_sim_id, int parent_type,
                                       double frequency, double bit_rate, double power,
                                       double system_loss, int antenna_type,
                                       int antenna_pattern_resolution,
                                       const std::optional<Table>& antenna) {
  const ParentLinks links = ResolveParentLink(parent_sim_id, parent_type);
  const std::int64_t id = AddSimObjectID();
  Transmitter::Options options;
  options.id = id;
  options.frequency = frequency;
  options.bit_rate = bit_rate;
  options.power = power;
  options.system_loss = system_loss;
  options.antenna_type = antenna_type;
  options.antenna = antenna;
  std::shared_ptr<Transmitter> transmitter = std::make_shared<Transmitter>(options);

  // _apply_antenna_defaults!: AntennaType = 2 (ФАР) — вес по умолчанию из
  // antenna.Taper, разрешение паттерна 1; AntennaType = 1 — переданное.
  if (antenna_type == 2) {
    if (antenna.has_value() && antenna->HasColumn("Taper") && antenna->nrow() > 0) {
      transmitter->antenna_block().phased_array_weights_default = antenna->Column("Taper")[0];
    }
    transmitter->antenna_block().antenna_pattern_resolution = 1;
  } else if (antenna_type == 1) {
    transmitter->antenna_block().antenna_pattern_resolution = antenna_pattern_resolution;
  }
  transmitter->set_mounting_location(mounting_location);
  transmitter->set_mounting_angles(mounting_angles);
  transmitter->SetParentLinks(links.parent_sim_id, links.parent_type,
                              links.grand_parent_sim_id, links.grand_parent_type);
  transmitters.push_back(transmitter);
  num_transmitters += 1;
  need_to_memoize_sim_id = true;
  return id;
}

std::int64_t Simulator::AddReceiver(const Vec3& mounting_location,
                                    const Vec3& mounting_angles,
                                    std::int64_t parent_sim_id, int parent_type,
                                    double required_eb_no,
                                    double gain_to_noise_temperature_ratio,
                                    double system_loss, double pre_receiver_loss,
                                    int antenna_type, int antenna_pattern_resolution,
                                    const std::optional<Table>& antenna) {
  const ParentLinks links = ResolveParentLink(parent_sim_id, parent_type);
  const std::int64_t id = AddSimObjectID();
  Receiver::Options options;
  options.id = id;
  options.required_eb_no = required_eb_no;
  options.gain_to_noise_temperature_ratio = gain_to_noise_temperature_ratio;
  options.system_loss = system_loss;
  options.pre_receiver_loss = pre_receiver_loss;
  options.antenna_type = antenna_type;
  options.antenna = antenna;
  std::shared_ptr<Receiver> receiver = std::make_shared<Receiver>(options);

  // _apply_antenna_defaults! (см. AddTransmitter).
  if (antenna_type == 2) {
    if (antenna.has_value() && antenna->HasColumn("Taper") && antenna->nrow() > 0) {
      receiver->antenna_block().phased_array_weights_default = antenna->Column("Taper")[0];
    }
    receiver->antenna_block().antenna_pattern_resolution = 1;
  } else if (antenna_type == 1) {
    receiver->antenna_block().antenna_pattern_resolution = antenna_pattern_resolution;
  }
  receiver->set_mounting_location(mounting_location);
  receiver->set_mounting_angles(mounting_angles);
  receiver->SetParentLinks(links.parent_sim_id, links.parent_type,
                           links.grand_parent_sim_id, links.grand_parent_type);
  receivers.push_back(receiver);
  num_receivers += 1;
  need_to_memoize_sim_id = true;
  return id;
}

std::int64_t Simulator::AddAccess(const std::vector<std::int64_t>& sequence,
                                  const std::vector<std::int64_t>& node_type) {
  if (sequence.size() != node_type.size()) {
    throw ScenarioError("`sequence` и `nodeType` должны быть одной длины");
  }
  const std::int64_t id = AddSimObjectID();
  Access::Options options;
  options.id = id;
  options.sequence = sequence;
  options.node_type = node_type;
  accesses.push_back(std::make_shared<Access>(options));
  num_accesses += 1;
  need_to_memoize_sim_id = true;
  return id;
}

std::int64_t Simulator::AddLink(const std::vector<std::int64_t>& sequence,
                                const std::vector<std::int64_t>& node_type) {
  if (sequence.size() != node_type.size()) {
    throw ScenarioError("`sequence` и `nodeType` должны быть одной длины");
  }
  const std::int64_t id = AddSimObjectID();
  Link::Options options;
  options.id = id;
  options.sequence = sequence;
  options.node_type = node_type;
  links.push_back(std::make_shared<Link>(options));
  num_links += 1;
  need_to_memoize_sim_id = true;
  return id;
}

std::int64_t Simulator::AddFieldOfView(std::int64_t source_id) {
  const std::int64_t id = AddSimObjectID();
  FieldOfView::Options options;
  options.id = id;
  options.source_id = source_id;
  std::shared_ptr<FieldOfView> field_of_view = std::make_shared<FieldOfView>(options);
  fields_of_view.push_back(field_of_view);
  num_fields_of_view += 1;
  need_to_memoize_sim_id = true;
  return id;
}

std::int64_t Simulator::AddEclipse(std::int64_t source_id, int source_type,
                                   int eclipse_model, bool include_lunar_eclipse) {
  const std::int64_t id = AddSimObjectID();
  Eclipse::Options options;
  options.id = id;
  options.source_id = source_id;
  options.source_type = source_type;
  options.eclipse_model = eclipse_model;
  options.include_lunar_eclipse = include_lunar_eclipse;
  eclipses.push_back(std::make_shared<Eclipse>(options));
  num_eclipses += 1;
  need_to_memoize_sim_id = true;
  return id;
}

// === memoizeSimID! / resolveParentLinks! ===

void Simulator::ResolveParentLinks() {
  // resolveParentLinks! (sim_helpers.jl)
  std::unordered_map<std::int64_t, int> id_to_type;
  for (const std::shared_ptr<Satellite>& satellite : satellites) {
    id_to_type[satellite->id()] = kSatellite;
  }
  for (const std::shared_ptr<GroundStation>& ground_station : ground_stations) {
    id_to_type[ground_station->id()] = kGroundStation;
  }
  for (const std::shared_ptr<Platform>& platform : platforms) {
    id_to_type[platform->id()] = kPlatform;
  }
  for (const std::shared_ptr<Gimbal>& gimbal : gimbals) {
    id_to_type[gimbal->id()] = kGimbal;
  }

  for (const std::shared_ptr<Satellite>& satellite : satellites) {
    if (satellite->grand_parent_simulator_id() == 0) {
      satellite->set_grand_parent(satellite->id(), kSatellite);
    }
  }
  for (const std::shared_ptr<Platform>& platform : platforms) {
    if (platform->grand_parent_simulator_id() == 0) {
      platform->set_grand_parent(platform->id(), kPlatform);
    }
  }
  for (const std::shared_ptr<GroundStation>& ground_station : ground_stations) {
    if (ground_station->grand_parent_simulator_id() == 0) {
      ground_station->set_grand_parent(ground_station->id(), kGroundStation);
    }
  }

  // _resolve_one_parent_link! для Gimbals, ConicalSensors, Transmitters, Receivers
  // (в этом порядке, как в Julia: mounted = (Gimbals, ConicalSensors, ...)).
  for (const std::shared_ptr<Gimbal>& gimbal : gimbals) {
    ResolveOneParentLink(this, gimbal.get(), id_to_type);
  }
  for (const std::shared_ptr<ConicalSensor>& sensor : conical_sensors) {
    ResolveOneParentLink(this, sensor.get(), id_to_type);
  }
  for (const std::shared_ptr<Transmitter>& transmitter : transmitters) {
    ResolveOneParentLink(this, transmitter.get(), id_to_type);
  }
  for (const std::shared_ptr<Receiver>& receiver : receivers) {
    ResolveOneParentLink(this, receiver.get(), id_to_type);
  }
}

void Simulator::MemoizeSimID() {
  // memoizeSimID! (sim_helpers.jl)
  if (!need_to_memoize_sim_id) {
    return;
  }
  ResolveParentLinks();

  std::int64_t max_id = sim_object_id;
  const auto scan = [&](const auto& collection) {
    for (const auto& object : collection) {
      if (object->id() > max_id) {
        max_id = object->id();
      }
    }
  };
  scan(satellites);
  scan(ground_stations);
  scan(platforms);
  scan(gimbals);
  scan(conical_sensors);
  scan(transmitters);
  scan(receivers);
  scan(links);
  scan(accesses);
  scan(fields_of_view);
  scan(eclipses);

  sim_id_memo.assign(static_cast<std::size_t>(max_id) + 1, 0);
  const auto memoize = [&](const auto& collection) {
    for (std::size_t i = 0; i < collection.size(); ++i) {
      const std::int64_t id = collection[i]->id();
      if (id >= 1 && id <= max_id) {
        sim_id_memo[static_cast<std::size_t>(id)] = static_cast<std::int64_t>(i + 1);
      }
    }
  };
  memoize(satellites);
  memoize(ground_stations);
  memoize(platforms);
  memoize(gimbals);
  memoize(conical_sensors);
  memoize(transmitters);
  memoize(receivers);
  memoize(links);
  memoize(accesses);
  memoize(fields_of_view);
  memoize(eclipses);

  const auto build_index = [](const auto& collection,
                              std::unordered_map<std::int64_t, int>* index) {
    index->clear();
    for (std::size_t i = 0; i < collection.size(); ++i) {
      (*index)[collection[i]->id()] = static_cast<int>(i);
    }
  };
  build_index(satellites, &id_index_satellites);
  build_index(ground_stations, &id_index_ground_stations);
  build_index(platforms, &id_index_platforms);
  build_index(gimbals, &id_index_gimbals);

  need_to_memoize_sim_id = false;
}

// === BuildTimeHistory (resetStateHistory.jl / simulate.jl) ===

void Simulator::BuildTimeHistory(bool append_stop_time) {
  // num_time_samples = floor((stop - start) / sample) + 1
  if (sample_time <= 0) {
    throw ScenarioError("`sampleTime` должен быть положительным");
  }
  const std::int64_t span = stop_time - start_time;
  const std::int64_t count = span / sample_time + 1;
  time_history.clear();
  time_history.reserve(static_cast<std::size_t>(count));
  for (std::int64_t i = 0; i < count; ++i) {
    time_history.push_back(start_time + i * sample_time);
  }
  // simulate.jl: если StopTime не попал в сетку, он дописывается в конец.
  if (append_stop_time && (time_history.empty() || time_history.back() != stop_time)) {
    time_history.push_back(stop_time);
  }
  num_time_samples = static_cast<int>(time_history.size());
  time_index = 0;
}

}  // namespace scenario
