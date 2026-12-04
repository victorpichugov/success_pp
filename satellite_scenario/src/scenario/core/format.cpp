// Эмуляция формата печати Float64 в Julia (print / интерполяция "$(x)"):
// кратчайшая round-trip запись (Ryu), позиционная форма при малом порядке,
// экспоненциальная — при большом; целые значения — с ".0".
#include "scenario/core/format.h"

#include <array>
#include <charconv>
#include <cmath>
#include <cstdio>
#include <string>

namespace scenario {
namespace {

// Позиционная форма Julia: 0.0001, 12345.0; экспоненциальная: 1.0e-5, 1.0e6.
// Точка (позиция десятичной запятой) point = s + 1, где s — показатель
// нормальной формы d.dddde+s. Julia печатает позиционно при -3 <= point <= 6
// (то есть для значений от 1e-4 до 999999).
bool IsPositional(int point) { return point >= -3 && point <= 6; }
std::string Zeros(int count) { return std::string(static_cast<std::size_t>(count), '0'); }

}  // namespace

std::string FormatJuliaNumber(double value) {
  if (std::isnan(value)) {
    return "NaN";
  }
  if (std::isinf(value)) {
    return value > 0.0 ? "Inf" : "-Inf";
  }

  const bool negative = std::signbit(value);

  // Кратчайшая round-trip мантисса в нормальной форме: "d[.ddd]e±XX".
  std::array<char, 64> buffer{};
  const std::to_chars_result result = std::to_chars(
      buffer.data(), buffer.data() + buffer.size(), negative ? -value : value,
      std::chars_format::scientific);
  if (result.ec != std::errc()) {
    char fallback[64];
    std::snprintf(fallback, sizeof(fallback), "%.17g", value);
    return std::string(fallback);
  }
  const std::string text(buffer.data(), result.ptr);

  const std::size_t exponent_at = text.find('e');
  std::string mantissa = text.substr(0, exponent_at);
  const int exponent =
      exponent_at == std::string::npos
          ? 0
          : std::stoi(text.substr(exponent_at + 1));

  // Цифры мантиссы (без разделителя) и позиция десятичной точки.
  std::string digits;
  for (const char symbol : mantissa) {
    if (symbol != '.') {
      digits.push_back(symbol);
    }
  }
  const int point = exponent + 1;

  std::string out;
  if (IsPositional(point)) {
    if (point <= 0) {
      out = "0." + Zeros(-point) + digits;
    } else if (static_cast<std::size_t>(point) >= digits.size()) {
      out = digits + Zeros(point - static_cast<int>(digits.size())) + ".0";
    } else {
      out = digits.substr(0, static_cast<std::size_t>(point)) + "." +
            digits.substr(static_cast<std::size_t>(point));
    }
  } else {
    out = digits.substr(0, 1) + "." + (digits.size() > 1 ? digits.substr(1) : "0") +
          "e" + (exponent < 0 ? "-" : "") + std::to_string(exponent < 0 ? -exponent : exponent);
  }
  return (negative ? "-" : "") + out;
}

}  // namespace scenario
