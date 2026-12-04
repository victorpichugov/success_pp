// Валидация параметров: перенос макросов src/utils/validation_macro/* и
// хелперов _satellite_range / _pointing_coordinate.
//
// Тексты соответствуют режиму «число»/«массив» макросов Julia; Julia добавляет
// к сообщению error(...) перевод строки, в C++ он не добавляется.
#include "scenario/core/validation.h"

#include <cmath>
#include <string>

#include "scenario/core/format.h"

namespace scenario {

void CheckBetweenScalar(const std::string& name, double value, double low, double high,
                        const std::string& low_text, const std::string& high_text) {
  // between.jl, режим числа.
  if (!(low <= value && value <= high)) {
    throw ScenarioError("`" + name + "`: Variable `" + name + "` must be between " +
                        low_text + " and " + high_text + ". Received: " +
                        FormatJuliaNumber(value));
  }
}

void CheckBetweenAll(const std::string& name, const std::vector<double>& values,
                     double low, double high, const std::string& low_text,
                     const std::string& high_text) {
  // between.jl, режим массива.
  for (const double value : values) {
    if (!(low <= value && value <= high)) {
      throw ScenarioError("`" + name + "`: Element `" + name + "` must be between " +
                          low_text + " and " + high_text + ".");
    }
  }
}

void CheckStrictlyIncreasing(const std::string& name, const std::vector<double>& values) {
  // increasing.jl, режим массива: индексы в сообщении 1-базовые (Julia).
  for (std::size_t i = 1; i < values.size(); ++i) {
    if (values[i - 1] >= values[i]) {
      const std::string sign = values[i - 1] == values[i] ? "==" : ">";
      throw ScenarioError("`" + name + "`: Element `" + name
                          + "` is not strictly increasing. " + name + "[" +
                          std::to_string(i) + "] " + sign + " " + name + "[" +
                          std::to_string(i + 1) + "] (" + FormatJuliaNumber(values[i - 1]) +
                          " " + sign + " " + FormatJuliaNumber(values[i]) + ")");
    }
  }
}

void CheckPositive(const std::string& name, double value) {
  // positive.jl, режим числа: !(v > 0).
  if (!(value > 0.0)) {
    throw ScenarioError("`" + name + "`: Variable `" + name +
                        "` must be positive. Received: " + FormatJuliaNumber(value));
  }
}

void CheckNonNegative(const std::string& name, double value) {
  // nonnegative.jl, режим числа: !(v >= 0).
  if (!(value >= 0.0)) {
    throw ScenarioError("`" + name + "`: Variable `" + name +
                        "` must be non-negative. Received: " + FormatJuliaNumber(value));
  }
}

void CheckSatelliteRange(const std::string& name, double value, double low, double high,
                         const std::string& low_text, const std::string& high_text) {
  // _satellite_range (so_satellite.jl): isfinite(value) && low <= value <= high.
  if (!(std::isfinite(value) && low <= value && value <= high)) {
    throw ScenarioError("`" + name + "` = " + FormatJuliaNumber(value) + " must be in [" +
                        low_text + ", " + high_text + "].");
  }
}

void CheckAllFinite(const std::string& name, const std::vector<double>& values) {
  for (const double value : values) {
    if (!std::isfinite(value)) {
      throw ScenarioError("`" + name + "` values must be finite.");
    }
  }
}

void CheckAllFinite(const std::string& name, const Matrix& values) {
  for (std::size_t r = 0; r < values.rows(); ++r) {
    for (std::size_t c = 0; c < values.cols(); ++c) {
      if (!std::isfinite(values.at(r, c))) {
        throw ScenarioError("`" + name + "` values must be finite.");
      }
    }
  }
}

Vec3 CheckVector3(const std::string& name, const std::vector<double>& values) {
  if (values.size() != 3) {
    throw ScenarioError("`" + name + "` must be a three-element vector, got " +
                        std::to_string(values.size()) + ".");
  }
  for (const double value : values) {
    if (!std::isfinite(value)) {
      throw ScenarioError("`" + name + "` values must be finite.");
    }
  }
  return Vec3{values[0], values[1], values[2]};
}

}  // namespace scenario
