// Форматирование чисел для сообщений об ошибках: Julia при интерполяции
// "$(value)" печатает Float64 в кратчайшей round-trip записи, целые значения —
// с ".0"; очень малые/большие — в экспоненциальной форме.
#ifndef SCENARIO_CORE_FORMAT_H_
#define SCENARIO_CORE_FORMAT_H_

#include <string>

namespace scenario {

std::string FormatJuliaNumber(double value);

}  // namespace scenario

#endif  // SCENARIO_CORE_FORMAT_H_
