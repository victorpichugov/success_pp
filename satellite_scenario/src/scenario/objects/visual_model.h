// Общий помощник _satellite_visual_model (so_satellite.jl): проверка расширения
// и существования файла Visual3DModel. Используется Satellite и Platform
// (в Julia Platform наследует ту же проверку через setproperty!).
//
// Файл служебный: не входит в публичный API переноса (в Julia это функция с
// подчёркиванием).
#ifndef SCENARIO_OBJECTS_VISUAL_MODEL_H_
#define SCENARIO_OBJECTS_VISUAL_MODEL_H_

#include <string>

namespace scenario {

// so_satellite.jl: _satellite_visual_model.
// Пустая строка допустима; иначе расширение .glb/.gltf/.stl (регистронезависимо)
// и path_check (файл существует). Возвращает исходную строку, иначе бросает
// ScenarioError с текстом Julia.
std::string CheckVisual3DModel(const std::string& visual_3d_model);

}  // namespace scenario

#endif  // SCENARIO_OBJECTS_VISUAL_MODEL_H_
