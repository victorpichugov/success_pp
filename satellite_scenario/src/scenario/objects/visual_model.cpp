// so_satellite.jl: _satellite_visual_model.
#include "scenario/objects/visual_model.h"

#include <cctype>
#include <string>

#include "scenario/objects/options.h"

namespace scenario {
namespace {

// _VISUAL_3D_MODEL_EXTENSIONS = (".glb", ".gltf", ".stl").
bool EndsWithExtension(const std::string& model, const std::string& extension) {
  if (model.size() < extension.size()) {
    return false;
  }
  const std::size_t offset = model.size() - extension.size();
  for (std::size_t i = 0; i < extension.size(); ++i) {
    const char left =
        static_cast<char>(std::tolower(static_cast<unsigned char>(model[offset + i])));
    if (left != extension[i]) {
      return false;
    }
  }
  return true;
}

}  // namespace

std::string CheckVisual3DModel(const std::string& visual_3d_model) {
  if (visual_3d_model.empty()) {
    return visual_3d_model;
  }
  if ((EndsWithExtension(visual_3d_model, ".glb") ||
       EndsWithExtension(visual_3d_model, ".gltf") ||
       EndsWithExtension(visual_3d_model, ".stl")) &&
      PathCheck(visual_3d_model)) {
    return visual_3d_model;
  }
  throw ScenarioError("Unable to add file " + visual_3d_model +
                      " as a `Visual3DModel`. `Visual3DModel` file must have a .GLB, "
                      ".GLTF, or .STL extension and must be in current folder, on Engee "
                      "path, or specified with a complete filepath");
}

}  // namespace scenario
