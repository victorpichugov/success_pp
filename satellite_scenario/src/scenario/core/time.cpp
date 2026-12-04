#include "scenario/core/time.h"

#include <chrono>
#include <cmath>
#include <cstdio>
#include <ctime>

namespace scenario {
namespace {

// Алгоритмы Ховарда Хиннанта для пролептического григорианского календаря
// (тот же календарь, что у Julia Dates).
constexpr std::int64_t DaysFromCivil(std::int64_t y, std::int64_t m, std::int64_t d) {
  y -= m <= 2;
  const std::int64_t era = (y >= 0 ? y : y - 399) / 400;
  const std::int64_t yoe = y - era * 400;
  const std::int64_t doy = (153 * (m + (m > 2 ? -3 : 9)) + 2) / 5 + d - 1;
  const std::int64_t doe = yoe * 365 + yoe / 4 - yoe / 100 + doy;
  return era * 146097 + doe - 719468;
}

struct Civil {
  std::int64_t year;
  std::int64_t month;
  std::int64_t day;
};

Civil CivilFromDays(std::int64_t z) {
  z += 719468;
  const std::int64_t era = (z >= 0 ? z : z - 146096) / 146097;
  const std::int64_t doe = z - era * 146097;
  const std::int64_t yoe =
      (doe - doe / 1460 + doe / 36524 - doe / 146096) / 365;
  const std::int64_t y = yoe + era * 400;
  const std::int64_t doy = doe - (365 * yoe + yoe / 4 - yoe / 100);
  const std::int64_t mp = (5 * doy + 2) / 153;
  const std::int64_t d = doy - (153 * mp + 2) / 5 + 1;
  const std::int64_t m = mp + (mp < 10 ? 3 : -9);
  return Civil{y + (m <= 2), m, d};
}

constexpr std::int64_t kMsPerDay = 86400000;

}  // namespace

DateTime::DateTime(int year, int month, int day, int hour, int minute, int second,
                   int millisecond) {
  const std::int64_t days = DaysFromCivil(year, month, day);
  ms = days * kMsPerDay +
       (static_cast<std::int64_t>(hour) * 3600 + minute * 60 + second) * 1000 +
       millisecond;
}

DateTime DateTime::Now() {
  const auto now = std::chrono::system_clock::now().time_since_epoch();
  return DateTime{
      std::chrono::duration_cast<std::chrono::milliseconds>(now).count()};
}

int DateTime::Year() const { return static_cast<int>(CivilFromDays(ms / kMsPerDay).year); }
int DateTime::Month() const { return static_cast<int>(CivilFromDays(ms / kMsPerDay).month); }
int DateTime::Day() const { return static_cast<int>(CivilFromDays(ms / kMsPerDay).day); }

int DateTime::Hours() const {
  return static_cast<int>((ms % kMsPerDay) / 3600000);
}
int DateTime::Minutes() const {
  return static_cast<int>((ms % 3600000) / 60000);
}
int DateTime::Seconds() const { return static_cast<int>((ms % 60000) / 1000); }
int DateTime::MillisecondsPart() const { return static_cast<int>(ms % 1000); }

double DateTime::JulianDateValue() const {
  const std::int64_t days = ms / kMsPerDay;
  const std::int64_t ms_of_day = ms - days * kMsPerDay;
  const Civil civil = CivilFromDays(days);
  return JulianDate(static_cast<int>(civil.year), static_cast<int>(civil.month),
                    static_cast<int>(civil.day), static_cast<int>(ms_of_day));
}

std::string DateTime::ToString() const {
  const Civil civil = CivilFromDays(ms / kMsPerDay);
  char buffer[40];
  const int written = std::snprintf(buffer, sizeof(buffer),
                                    "%04d-%02d-%02dT%02d:%02d:%02d",
                                    static_cast<int>(civil.year),
                                    static_cast<int>(civil.month),
                                    static_cast<int>(civil.day), Hours(), Minutes(),
                                    Seconds());
  const int milliseconds = MillisecondsPart();
  if (milliseconds != 0) {
    std::snprintf(buffer + (written > 0 ? written : 0),
                  sizeof(buffer) - (written > 0 ? written : 0), ".%03d",
                  milliseconds);
  }
  return std::string(buffer);
}

std::int64_t SecondsToMs(double value) {
  return static_cast<std::int64_t>(std::llround(value * 1000.0));
}

// juliandate.jl:
// jd = 367*y - div(7*(y + div(m+9,12)),4) + div(275*m,9) + d + 1721013.5 + ms/86400000
double JulianDate(int year, int month, int day, int milliseconds_of_day) {
  const int div12 = (month + 9) / 12;
  const int term1 = (7 * (year + div12)) / 4;
  const int term2 = (275 * month) / 9;
  return 367.0 * year - term1 + term2 + day + 1721013.5 +
         milliseconds_of_day / 86400000.0;
}

}  // namespace scenario
