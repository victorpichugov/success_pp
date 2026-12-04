// Валидация параметров: замена макросов @positive/@between/@nonnegative/
// @increasing/@vector из src/utils/validation_macro/* и хелперов
// _satellite_range/_check_param_finite из so_satellite.jl,
// _check_ground_station_coordinates из so_satellite_scenario.jl.
//
// julia ArgumentError -> ScenarioError (наследник std::invalid_argument),
// сообщения дословно повторяют тексты Julia.
#ifndef SCENARIO_CORE_VALIDATION_H_
#define SCENARIO_CORE_VALIDATION_H_

#include <initializer_list>
#include <limits>
#include <stdexcept>
#include <string>
#include <vector>

#include "scenario/core/linalg.h"

namespace scenario {

class ScenarioError : public std::invalid_argument {
 public:
  explicit ScenarioError(const std::string& what) : std::invalid_argument(what) {}
};

// @positive :Name value (режим «число»)
void CheckPositive(const std::string& name, double value);
// @nonnegative :Name value (режим «число»)
void CheckNonNegative(const std::string& name, double value);
// isfinite(value) && low <= value <= high (so_satellite.jl: _satellite_range);
// границы печатаются текстом вызова: "eps()" -> "2.220446049250313e-16", "30".
void CheckSatelliteRange(const std::string& name, double value, double low, double high,
                         const std::string& low_text, const std::string& high_text);
// all(isfinite, values) (_check_param_finite)
void CheckAllFinite(const std::string& name, const std::vector<double>& values);
void CheckAllFinite(const std::string& name, const Matrix& values);

// _gimbal_mounting / _mounting_svector: three-element finite vector
Vec3 CheckVector3(const std::string& name, const std::vector<double>& values);

// Печать чисел в сообщениях — FormatJuliaNumber из scenario/core/format.h
// (Julia "$(value)": кратчайшая round-trip форма, целые со ".0", "Inf", "NaN").
//
// Макрос @between (src/utils/validation_macro/between.jl) печатает границы через
// $(low)/$(high) литералами из вызова: целые "30", eps() — "2.220446049250313e-16".
// Границы передаются текстом (low_text/high_text), проверка — числами.

// @between в скалярном режиме:
// "`Name`: Variable `Name` must be between $low and $high. Received: $value"
void CheckBetweenScalar(const std::string& name, double value, double low, double high,
                        const std::string& low_text, const std::string& high_text);

// @between в режиме массива:
// "`Name`: Element `Name` must be between $low and $high."
void CheckBetweenAll(const std::string& name, const std::vector<double>& values,
                     double low, double high, const std::string& low_text,
                     const std::string& high_text);

// @increasing в режиме массива (индексы 1-базовые, как в Julia):
// "`Name`: Element `Name` is not strictly increasing. Name[i] >= Name[i+1] (v1 >= v2)"
void CheckStrictlyIncreasing(const std::string& name, const std::vector<double>& values);

inline constexpr double kInfinity = std::numeric_limits<double>::infinity();

}  // namespace scenario

#endif  // SCENARIO_CORE_VALIDATION_H_
