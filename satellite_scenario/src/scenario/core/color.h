// Цвета маркеров/подписей: перенос _COLOR_NAME_MAP, _parse_color,
// _ground_station_color, _satellite_color из src/core/so_groundstation.jl
// и src/core/so_satellite.jl.
#ifndef SCENARIO_CORE_COLOR_H_
#define SCENARIO_CORE_COLOR_H_

#include <array>
#include <string>

namespace scenario {

// Julia SMatrix{1,3,Float64,3}
struct Rgb {
  std::array<double, 3> v{1.0, 0.0, 0.0};

  double& operator[](std::size_t i) { return v[i]; }
  double operator[](std::size_t i) const { return v[i]; }

  friend bool operator==(const Rgb& lhs, const Rgb& rhs) { return lhs.v == rhs.v; }
};

// _parse_color: имя ("red", "g", ...) или HEX "#F80"/"#FF8800".
// Бросает ScenarioError при недопустимом формате.
Rgb ParseColor(const std::string& color);

// _ground_station_color / _satellite_color: парсинг + проверка 0..1.
Rgb CheckColor(const std::string& name, const std::string& color);
Rgb CheckColor(const std::string& name, const Rgb& color);

}  // namespace scenario

#endif  // SCENARIO_CORE_COLOR_H_
