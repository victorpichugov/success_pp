// Внутренние хелперы модуля сценария, общие для satellite_scenario.cpp,
// scenario_factories.cpp и scenario_time.cpp (so_satellite_scenario.jl:
// _node_type, _asset_ref, _asset_object_by_ref, _attach_asset!,
// _gimbal_parent, _check_asset_node_types, _register_scenario_analysis!,
// _attach_analysis_to_nodes!; objectStateHistory.jl: _object_by_id,
// _require_satellite/_require_ground_station/_require_platform/_require_gimbal).
//
// ЗАМЕТКИ о переносе:
// * Julia-иерархия AerospaceObject с _asset_node_type(obj) передана кодом
//   объекта (ObjectType) и типом ссылки MountedObjectRef/AssetRef: type = 0
//   означает «определить тип по SimID» (_node_type).
// * Object-форма фабрик Julia (conicalSensor(parent; ...) через
//   _require_asset_scenario + реестр _ASSET_SCENARIOS) в C++ не переносится:
//   сценарий задаётся явным вызовом метода объекта SatelliteScenario.
//   Глобального реестра «объект -> сценарий» в C++ нет.
// * _attach_asset! в Julia проверяет наличие поля у родителя (hasfield);
//   в C++ проверка выражена концептом «у родителя есть mutable_<поле>()».
#ifndef SCENARIO_SCENARIO_INTERNAL_H_
#define SCENARIO_SCENARIO_INTERNAL_H_

#include <cstdint>
#include <memory>
#include <string>
#include <type_traits>
#include <utility>
#include <variant>
#include <vector>

#include "scenario/objects/assets.h"
#include "scenario/objects/gimbal.h"
#include "scenario/objects/ground_station.h"
#include "scenario/objects/platform.h"
#include "scenario/objects/satellite.h"
#include "scenario/satellite_scenario.h"
#include "scenario/simulator.h"

namespace scenario {
namespace internal {

// Родитель вложенного актива (_asset_object_by_ref): типы 1, 2, 4, 7 и 3, 5, 6.
using ParentObject = std::variant<Satellite*, GroundStation*, Platform*, Gimbal*,
                                  ConicalSensor*, Transmitter*, Receiver*>;

// objectStateHistory.jl: _object_by_id / _require_*. Бросают ScenarioError
// с префиксом "assetStates: ".
Satellite* ObjectById(Simulator* sim, std::int64_t id);
Satellite* RequireSatellite(Simulator* sim, std::int64_t id);
GroundStation* RequireGroundStation(Simulator* sim, std::int64_t id);
Platform* RequirePlatform(Simulator* sim, std::int64_t id);
Gimbal* RequireGimbal(Simulator* sim, std::int64_t id);

// so_satellite_scenario.jl: _node_type — Type актива по SimID (1..7).
int NodeType(Simulator* sim, std::int64_t id);

// so_satellite_scenario.jl: _asset_ref — (SimID, Type) из ссылки.
AssetRef ResolveAssetRef(Simulator* sim, const AssetRef& ref);

// so_satellite_scenario.jl: _asset_object_by_ref(sim, id, nodeType).
ParentObject AssetObjectByRef(Simulator* sim, std::int64_t id, int node_type);

// so_satellite_scenario.jl: _gimbal_parent — (SimID, Type) родителя гимбала.
// type = 0 -> поиск по SimID (сообщение «is not found in the scenario»),
// иначе проверка допустимого типа (сообщение «cannot own a gimbal»).
std::pair<std::int64_t, int> GimbalParent(Simulator* sim, const AssetRef& parent);

// so_satellite_scenario.jl: _check_asset_node_types.
void CheckAssetNodeTypes(const std::vector<std::int64_t>& node_types,
                         const std::vector<int>& allowed, const std::string& name,
                         const std::string& what);

// so_satellite_scenario.jl: _attach_asset! — актив в список родителя; у
// родителя без соответствующего поля (Access/Eclipse у сенсоров/гимбалов)
// добавление пропускается.
template <typename Asset>
void AttachToParent(auto* parent, const std::shared_ptr<Asset>& asset) {
  if constexpr (std::is_same_v<Asset, ConicalSensor> &&
                requires { parent->mutable_conical_sensors(); }) {
    parent->mutable_conical_sensors()->push_back(asset);
  } else if constexpr (std::is_same_v<Asset, Gimbal> &&
                       requires { parent->mutable_gimbals(); }) {
    parent->mutable_gimbals()->push_back(asset);
  } else if constexpr (std::is_same_v<Asset, Transmitter> &&
                       requires { parent->mutable_transmitters(); }) {
    parent->mutable_transmitters()->push_back(asset);
  } else if constexpr (std::is_same_v<Asset, Receiver> &&
                       requires { parent->mutable_receivers(); }) {
    parent->mutable_receivers()->push_back(asset);
  } else if constexpr (std::is_same_v<Asset, Access> &&
                       requires { parent->mutable_accesses(); }) {
    parent->mutable_accesses()->push_back(asset);
  } else if constexpr (std::is_same_v<Asset, Eclipse> &&
                       requires { parent->mutable_eclipse(); }) {
    parent->mutable_eclipse()->push_back(asset);
  }
}

template <typename Asset>
void AttachAsset(const ParentObject& parent, const std::shared_ptr<Asset>& asset) {
  std::visit([&](auto* object) { AttachToParent(object, asset); }, parent);
}

// so_satellite_scenario.jl: _register_scenario_analysis! — анализ в список
// анализов сценария и в реестр по SimID узлов последовательности.
// kind: 0 = Accesses/AccessMap, 1 = Links/LinkMap.
void RegisterScenarioAnalysis(Simulator* sim,
                              std::vector<std::shared_ptr<Access>>* accesses,
                              std::vector<std::shared_ptr<Link>>* links,
                              std::vector<std::vector<std::int64_t>>* map, int kind);

// so_satellite_scenario.jl: _attach_analysis_to_nodes! — анализ в списки
// Accesses узлов типов 1, 2, 7.
void AttachAnalysisToNodes(Simulator* sim, const std::vector<AssetRef>& refs,
                           const std::shared_ptr<Access>& analysis);

}  // namespace internal
}  // namespace scenario

#endif  // SCENARIO_SCENARIO_INTERNAL_H_
