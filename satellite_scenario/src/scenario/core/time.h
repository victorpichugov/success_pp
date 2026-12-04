// Перенос типов времени Julia (Dates.DateTime, Dates.Period, Dates.Millisecond)
// из src/core/satellite_scenario/so_satellite_scenario.jl,
// src/core/simulator/so_Simulator.jl, src/core/spaceweather/juliandate.jl.
//
// Julia DateTime имеет разрешение в миллисекунды; все длительности
// (SampleTime, дельты) в исходнике выражаются через Millisecond.
// В C++ это отображается целым числом миллисекунд (int64_t), отсчитанным от
// 1970-01-01T00:00:00 (то же начало отсчёта, что у Julia DateTime epoch).
#ifndef SCENARIO_CORE_TIME_H_
#define SCENARIO_CORE_TIME_H_

#include <cstdint>
#include <string>

namespace scenario {

// JulianDate (juliandate.jl): юлианская дата для момента времени.
double JulianDate(int year, int month, int day, int milliseconds_of_day);

struct DateTime {
  std::int64_t ms = 0;  // миллисекунды с 1970-01-01T00:00:00

  constexpr DateTime() = default;
  constexpr explicit DateTime(std::int64_t milliseconds) : ms(milliseconds) {}

  // Julia: DateTime(y, m, d) / DateTime(y, m, d, hh, mm, ss)
  DateTime(int year, int month, int day = 1, int hour = 0, int minute = 0,
           int second = 0, int millisecond = 0);

  // Julia: now() (локальное время, округление до мс)
  static DateTime Now();

  constexpr bool operator<(const DateTime& other) const { return ms < other.ms; }
  constexpr bool operator>(const DateTime& other) const { return ms > other.ms; }
  constexpr bool operator<=(const DateTime& other) const { return ms <= other.ms; }
  constexpr bool operator>=(const DateTime& other) const { return ms >= other.ms; }
  constexpr bool operator==(const DateTime& other) const { return ms == other.ms; }
  constexpr bool operator!=(const DateTime& other) const { return ms != other.ms; }

  // Julia: dt + Millisecond(n) / dt - Millisecond(n)
  constexpr DateTime operator+(std::int64_t delta_ms) const {
    return DateTime{ms + delta_ms};
  }
  constexpr DateTime operator-(std::int64_t delta_ms) const {
    return DateTime{ms - delta_ms};
  }
  // Julia: dt1 - dt2 -> Duration (Dates.value -> миллисекунды)
  constexpr std::int64_t operator-(const DateTime& other) const {
    return ms - other.ms;
  }

  int Year() const;
  int Month() const;
  int Day() const;
  int Hours() const;
  int Minutes() const;
  int Seconds() const;
  int MillisecondsPart() const;

  // Длительность JulianDate(dt) для формулы из juliandate.jl.
  double JulianDateValue() const;

  // ISO-8601 как у Julia (например "2024-01-01T00:00:00"), для сообщений об
  // ошибках и тестов.
  std::string ToString() const;
};

// Julia: Millisecond / Second / Minute (Dates.Period)
inline constexpr std::int64_t Milliseconds(std::int64_t value) { return value; }
inline constexpr std::int64_t Seconds(std::int64_t value) { return value * 1000; }
inline constexpr std::int64_t Minutes(std::int64_t value) { return value * 60000; }

// Julia: seconds(x::Real) = Dates.Millisecond(round(Int, x * 1000))
std::int64_t SecondsToMs(double value);

}  // namespace scenario

#endif  // SCENARIO_CORE_TIME_H_
