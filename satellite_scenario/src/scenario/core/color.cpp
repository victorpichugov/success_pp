// Перенос _parse_color / _COLOR_NAME_MAP / _ground_station_color из
// src/core/so_groundstation.jl.
#include "scenario/core/color.h"

#include <cctype>
#include <map>
#include <string>

#include "scenario/core/validation.h"

namespace scenario {
namespace {

const std::map<std::string, Rgb>& ColorNameMap() {
  static const std::map<std::string, Rgb> kMap = {
      {"r", Rgb{{1, 0, 0}}},       {"red", Rgb{{1, 0, 0}}},
      {"g", Rgb{{0, 1, 0}}},       {"green", Rgb{{0, 1, 0}}},
      {"b", Rgb{{0, 0, 1}}},       {"blue", Rgb{{0, 0, 1}}},
      {"c", Rgb{{0, 1, 1}}},       {"cyan", Rgb{{0, 1, 1}}},
      {"m", Rgb{{1, 0, 1}}},       {"magenta", Rgb{{1, 0, 1}}},
      {"y", Rgb{{1, 1, 0}}},       {"yellow", Rgb{{1, 1, 0}}},
      {"k", Rgb{{0, 0, 0}}},       {"black", Rgb{{0, 0, 0}}},
      {"w", Rgb{{1, 1, 1}}},       {"white", Rgb{{1, 1, 1}}},
  };
  return kMap;
}

std::string ToLower(const std::string& value) {
  std::string out = value;
  for (char& symbol : out) {
    symbol = static_cast<char>(std::tolower(static_cast<unsigned char>(symbol)));
  }
  return out;
}

int HexValue(char symbol) {
  if (symbol >= '0' && symbol <= '9') {
    return symbol - '0';
  }
  if (symbol >= 'a' && symbol <= 'f') {
    return symbol - 'a' + 10;
  }
  if (symbol >= 'A' && symbol <= 'F') {
    return symbol - 'A' + 10;
  }
  return -1;
}

// Julia: parse(Int, x, base=16) / 255 — бросает исключение на неверном символе.
double ParseHexPair(const std::string& digits, std::size_t offset) {
  const int high = HexValue(digits[offset]);
  const int low = HexValue(digits[offset + 1]);
  if (high < 0 || low < 0) {
    throw ScenarioError("Invalid HEX color format: \"" + digits +
                        "\". Use 3 or 6 hexadecimal digits, e.g. \"#F80\" or \"#FF8800\"");
  }
  return (high * 16 + low) / 255.0;
}

}  // namespace

Rgb ParseColor(const std::string& color) {
  const std::string lowered = ToLower(color);
  const auto found = ColorNameMap().find(lowered);
  if (found != ColorNameMap().end()) {
    return found->second;
  }

  if (lowered.empty() || lowered[0] != '#') {
    throw ScenarioError("Invalid color: \"" + color +
                        "\". Use a color name (\"red\", \"g\", ...) or a 3/6 digit HEX "
                        "value, e.g. \"#F80\".");
  }

  const std::string hex = lowered.substr(1);
  if (hex.size() != 3 && hex.size() != 6) {
    throw ScenarioError("Invalid HEX color format: \"" + color +
                        "\". Use 3 or 6 hexadecimal digits, e.g. \"#F80\" or \"#FF8800\"");
  }

  std::string digits = hex;
  if (hex.size() == 3) {
    digits = std::string() + hex[0] + hex[0] + hex[1] + hex[1] + hex[2] + hex[2];
  }
  return Rgb{
      {ParseHexPair(digits, 0), ParseHexPair(digits, 2), ParseHexPair(digits, 4)}};
}

Rgb CheckColor(const std::string& name, const Rgb& color) {
  for (const double component : color.v) {
    if (!(0.0 <= component && component <= 1.0)) {
      throw ScenarioError("`" + name + "`: Element `" + name +
                          "` must be between 0 and 1.");
    }
  }
  return color;
}

Rgb CheckColor(const std::string& name, const std::string& color) {
  return CheckColor(name, ParseColor(color));
}

}  // namespace scenario
