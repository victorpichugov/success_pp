// Перенос фабрик src/core/satellite_scenario/so_satellite_scenario.jl:
// satellite/satellites (кеплеровы элементы, пропагаторы, начальные состояния,
// TLE/OMM, таблицы/временные ряды, файлы, GPS-альманах), groundStation,
// gimbal, conicalSensor, transmitter, receiver, access, link, eclipse,
// fieldOfView, platform/platforms, walkerDelta/walkerStar,
// _as_coord_table(s), _as_geographic_tables, _platform_companion_tables,
// _walker_constellation, _broadcast_param/_vector_param/_validate_vector_param!.
//
// ЗАМЕТКИ о переносе (совпадают с шапкой satellite_scenario.h):
// * Julia kwargs -> структуры <...>Options; неизвестные опции в Julia дают
//   ArgumentError («unknown ... option(s)»), в C++ список опций фиксирован
//   структурой (_reject_unknown_options не требуется).
// * Визуальные опции в Julia допускают векторы по числу активов
//   (_asset_visual_value); в C++ опции скалярные — значение применяется ко
//   всем активам вызова. Векторные Name/CoordinateAxes (массивы строк и
//   CoordinateAxes у groundStations) не переносены.
// * TimeSeries в Julia — DataFrame с колонками данных; C++ TimeSeries
//   (core/tables.h) — матрица без имён колонок, поэтому колонки
//   временного ряда получают имена «1», «2», ... (имя группы = имя первой
//   колонки), дальше _as_coord_tables переименовывает их в X/Y/Z (Vx/Vy/Vz).
// * Julia satellite(file) для RINEX (.20n/.21n/.21g/.30n) читает
//   CausalNavigation.rinexread; низкоуровневые навигационные читатели в
//   объём переноса не входят — бросается ScenarioError.
// * Julia satellite(scenario, propagator) принимает пропагаторы по значению;
//   в C++ — по константной ссылке (пропагаторы копируются в объект Satellite).
#include "scenario/satellite_scenario.h"

#include <algorithm>
#include <cmath>
#include <cctype>
#include <fstream>
#include <sstream>
#include <string>
#include <vector>

#include "scenario/core/constants.h"
#include "scenario/core/format.h"
#include "scenario/core/tables.h"
#include "scenario/core/validation.h"
#include "scenario/scenario_internal.h"

namespace scenario {
namespace {

// _SSC_MSG (so_satellite_scenario.jl).
const char* const kSscMsg = "satelliteScenario: ";

// _SSC_POSITION_COLUMNS / _SSC_VELOCITY_COLUMNS / _SSC_PLATFORM_ATTITUDE_COLUMNS.
const char* const kPositionColumns[] = {"X", "Y", "Z"};
const char* const kVelocityColumns[] = {"Vx", "Vy", "Vz"};
const char* const kAttitudeColumns[] = {"qw", "qx", "qy", "qz"};

// _SSC_EPHEMERIC_FRAMES.
const char* const kEphemerisFrames[] = {"inertial", "geographic", "ecef"};

std::string ColumnList(const char* const* columns, std::size_t count) {
  std::string joined;
  for (std::size_t i = 0; i < count; ++i) {
    if (i != 0) {
      joined += ", ";
    }
    joined += columns[i];
  }
  return joined;
}

std::vector<std::string> ColumnNames(const char* const* columns, std::size_t count) {
  return std::vector<std::string>(columns, columns + count);
}

// Julia-интерполяция «$value» для вещественных параметров сообщений.
std::string Number(double value) { return FormatJuliaNumber(value); }

// _vector_param: длина вектора должна равняться числу активов.
std::vector<double> VectorParam(const std::vector<double>& values, std::size_t n,
                                const std::string& name, const std::string& asset) {
  if (values.size() == n) {
    return values;
  }
  throw ScenarioError(std::string(kSscMsg) + "`" + name + "` has " +
                      std::to_string(values.size()) + " elements, but " + std::to_string(n) +
                      " " + asset + " were requested.");
}

// _broadcast_param: скаляр -> вектор, вектор -> проверка длины.
std::vector<double> BroadcastParam(const std::vector<double>& values, std::size_t n,
                                   const std::string& name) {
  return VectorParam(values, n, name, "satellites");
}

// _validate_vector_param!
void ValidateVectorParam(const std::vector<double>& values, const std::string& name,
                         const std::function<bool(double)>& check, const std::string& msg) {
  for (std::size_t index = 0; index < values.size(); ++index) {
    if (check(values[index])) {
      continue;
    }
    throw ScenarioError(std::string(kSscMsg) + "`" + name + "` at index " +
                        std::to_string(index + 1) + " = " + Number(values[index]) + " " + msg);
  }
}

// _check_param_finite
void CheckParamFinite(const std::vector<double>& values, const std::string& name) {
  CheckAllFinite(name, values);
}

// _as_coord_table: одна группа координат (3 колонки).
Table AsCoordTable(const std::string& name, const Table& source,
                   const char* const* columns, std::size_t count) {
  const std::vector<CoordGroup> groups =
      AsCoordTables(name, source, ColumnNames(columns, count));
  if (groups.size() != 1) {
    throw ScenarioError(std::string(kSscMsg) + "`" + name + "Table` must provide 3 " +
                        "coordinate columns `" + ColumnList(columns, count) +
                        "` for one asset; got " + std::to_string(groups.size()) + " groups.");
  }
  return groups.front().table;
}

// Julia: velocity.Time == position.Time.
void CheckTimesMatch(const Table& position, const Table& velocity, const std::string& label) {
  if (velocity.time() != position.time()) {
    throw ScenarioError(std::string(kSscMsg) + "`" + label +
                        "Table` times must match `positionTable` times.");
  }
}

// TimeSeries -> Table (имена колонок данных — «1», «2», ...; см. шапку).
Table TableFromTimeSeries(const TimeSeries& series) {
  Table table;
  table.time() = series.time;
  for (std::size_t column = 0; column < series.data.cols(); ++column) {
    std::vector<double> values(series.data.rows());
    for (std::size_t row = 0; row < series.data.rows(); ++row) {
      values[row] = series.data.at(row, column);
    }
    table.AppendColumn(std::to_string(column + 1), values);
  }
  return table;
}

// _as_geographic_tables: координаты [широта, долгота] в градусах -> радианы.
std::vector<CoordGroup> AsGeographicTables(const std::string& label, const Table& source) {
  std::vector<CoordGroup> groups = AsCoordTables(label, source, ColumnNames(kPositionColumns, 3));
  for (CoordGroup& group : groups) {
    const std::size_t rows = group.table.nrow();
    const std::vector<double>& latitudes = group.table.Column("X");
    const std::vector<double>& longitudes = group.table.Column("Y");
    const std::vector<double>& altitudes = group.table.Column("Z");
    for (std::size_t row = 0; row < rows; ++row) {
      CheckGroundStationCoordinates(latitudes[row], longitudes[row], altitudes[row], 0.0);
    }
    std::vector<double> latitudes_rad(rows);
    std::vector<double> longitudes_rad(rows);
    for (std::size_t row = 0; row < rows; ++row) {
      latitudes_rad[row] = Deg2Rad(latitudes[row]);
      longitudes_rad[row] = Deg2Rad(longitudes[row]);
    }
    group.table.SetColumn("X", latitudes_rad);
    group.table.SetColumn("Y", longitudes_rad);
  }
  return groups;
}

// _platform_companion_tables: таблица-компаньон (скорость/ориентация) по группам.
std::vector<std::optional<Table>> PlatformCompanionTables(
    const std::string& label, const std::optional<Table>& source,
    const std::vector<CoordGroup>& positions, const char* const* columns, std::size_t count) {
  std::vector<std::optional<Table>> tables(positions.size(), std::nullopt);
  if (!source.has_value()) {
    return tables;
  }

  const std::vector<CoordGroup> source_groups =
      AsCoordTables(label, *source, ColumnNames(columns, count));
  if (source_groups.size() != positions.size()) {
    throw ScenarioError(std::string(kSscMsg) + "`" + label + "Table` provides " +
                        std::to_string(source_groups.size()) + " platforms, expected " +
                        std::to_string(positions.size()) + " to match `positionTable`.");
  }
  for (std::size_t index = 0; index < positions.size(); ++index) {
    if (source_groups[index].table.time() != positions[index].table.time()) {
      throw ScenarioError(std::string(kSscMsg) + "`" + label +
                          "Table` times must match `positionTable` times.");
    }
    tables[index] = source_groups[index].table;
  }
  return tables;
}

// _gimbal_mounting: три конечных числа.
Vec3 GimbalMounting(const Vec3& value, const std::string& name) {
  CheckVector3(name, {value.x, value.y, value.z});
  return value;
}

// _platform_epochs (Julia): StartTime опции либо StartTime сценария.
DateTime PlatformEpoch(const PlatformOptions& options, const Simulator& sim) {
  return options.start_time.value_or(sim.start_time);
}


// === Читатели файлов (tleread.jl / ommread.jl / semread.jl) ===
// tleread.jl / ommread.jl: deg/s-форма MeanMotion (usingDegrees = true):
// rev/day * 360 / 86400.
constexpr double kRevDayToDegPerSecond = 360.0 / (24.0 * 60.0 * 60.0);

// propagators.jl: _TLE_MEAN_MOTION_TO_RAD_PER_MIN = pi / 3.
constexpr double kDegPerSecondToRadPerMinute = M_PI / 3.0;

std::string Strip(const std::string& text) {
  std::size_t begin = 0;
  while (begin < text.size() &&
         (std::isspace(static_cast<unsigned char>(text[begin])) != 0)) {
    ++begin;
  }
  std::size_t end = text.size();
  while (end > begin && (std::isspace(static_cast<unsigned char>(text[end - 1])) != 0)) {
    --end;
  }
  return text.substr(begin, end - begin);
}

// Julia line[a:b] (1-базовые inclusive). Возвращает пустую строку, если
// диапазон выходит за пределы строки.
std::string Slice(const std::string& text, std::size_t from_1based, std::size_t to_1based) {
  if (from_1based == 0 || from_1based > text.size()) {
    return std::string();
  }
  const std::size_t begin = from_1based - 1;
  const std::size_t end = std::min(text.size(), to_1based);
  return text.substr(begin, end - begin);
}

// Julia parse(Int, strip(s)) / parse(Float64, s).
int ParseIntOrThrow(const std::string& text, const std::string& what) {
  const std::string value = Strip(text);
  try {
    return std::stoi(value);
  } catch (const std::exception&) {
    throw ScenarioError("File parsing: invalid integer `" + value + "` (" + what + ")");
  }
}

double ParseDoubleOrThrow(const std::string& text, const std::string& what) {
  const std::string value = Strip(text);
  try {
    return std::stod(value);
  } catch (const std::exception&) {
    throw ScenarioError("File parsing: invalid number `" + value + "` (" + what + ")");
  }
}

// tleread.jl: parse_bstar(line1[54:61]) — «0.xxxxx» * 10^exp, знак вынесен
// в первую позицию («+»/«-»).
double ParseBStar(const std::string& field) {
  const std::string text = Strip(field);
  if (text.empty()) {
    return 0.0;
  }
  std::string body = text;
  double sign = 1.0;
  if (body[0] == '+' || body[0] == '-') {
    sign = body[0] == '-' ? -1.0 : 1.0;
    body.erase(body.begin());
  }
  if (body.size() < 6) {
    // Формат нарушен — Julia упала бы на parse; сохраняем поведение «ошибка».
    throw ScenarioError("File parsing: invalid BStar field `" + field + "`");
  }
  const double mantissa = ParseDoubleOrThrow("0." + body.substr(0, 5), "BStar");
  const int exponent = ParseIntOrThrow(body.substr(5), "BStar exponent");
  return sign * mantissa * std::pow(10.0, exponent);
}

// tleread.jl: datetime_from_year_and_day.
DateTime DateTimeFromYearAndDay(int year, double day_of_year) {
  const int day_int = static_cast<int>(std::floor(day_of_year));
  const double fractional_day = day_of_year - day_int;
  // Julia: DateTime(year, 1, 1) + Day(day_int - 1) + Second(floor(frac*86400)).
  DateTime base(year, 1, 1);
  return base + static_cast<std::int64_t>((day_int - 1) * 86400000LL) +
         static_cast<std::int64_t>(std::floor(fractional_day * 86400.0) * 1000.0);
}

std::vector<std::string> ReadNonEmptyLines(const std::string& file) {
  std::ifstream stream(file);
  if (!stream) {
    throw ScenarioError("File not found: " + file);
  }
  std::vector<std::string> lines;
  std::string line;
  while (std::getline(stream, line)) {
    if (!line.empty() && line.back() == '\r') {
      line.pop_back();
    }
    if (!Strip(line).empty()) {
      lines.push_back(line);
    }
  }
  return lines;
}

std::string ReadFileToString(const std::string& file) {
  std::ifstream stream(file);
  if (!stream) {
    throw ScenarioError("File not found: " + file);
  }
  std::ostringstream buffer;
  buffer << stream.rdbuf();
  return buffer.str();
}

bool EndsWithLower(const std::string& value, const std::string& suffix) {
  if (value.size() < suffix.size()) {
    return false;
  }
  return value.compare(value.size() - suffix.size(), suffix.size(), suffix) == 0;
}

// ommread.jl: parse_epoch — первые 19 символов «yyyy-mm-ddTHH:MM:SS».
DateTime ParseOmmEpoch(const std::string& text) {
  const std::string clean = text.substr(0, std::string::size_type(19));
  const auto to_int = [&clean](std::size_t pos, std::size_t len) {
    return std::stoi(clean.substr(pos, len));
  };
  if (clean.size() < 19) {
    throw ScenarioError("File parsing: invalid OMM epoch `" + text + "`");
  }
  return DateTime(to_int(0, 4), to_int(5, 2), to_int(8, 2), to_int(11, 2), to_int(14, 2),
                  to_int(17, 2));
}

// Минимальный поиск содержимого тега <TAG>...</TAG> (EzXML findfirst).
bool FindXmlElement(const std::string& xml, const std::string& tag, std::string* content) {
  const std::string open = "<" + tag;
  const std::size_t begin = xml.find(open);
  if (begin == std::string::npos) {
    return false;
  }
  const std::size_t open_end = xml.find('>', begin);
  if (open_end == std::string::npos) {
    return false;
  }
  const std::string close = "</" + tag + ">";
  const std::size_t end = xml.find(close, open_end);
  if (end == std::string::npos) {
    return false;
  }
  *content = xml.substr(open_end + 1, end - open_end - 1);
  return true;
}

// Минимальный разбор JSON-объекта: значение по ключу "KEY" (JSON3.read).
bool FindJsonKey(const std::string& json, const std::string& key, std::string* value) {
  const std::string needle = "\"" + key + "\"";
  const std::size_t begin = json.find(needle);
  if (begin == std::string::npos) {
    return false;
  }
  const std::size_t colon = json.find(':', begin + needle.size());
  if (colon == std::string::npos) {
    return false;
  }
  std::size_t pos = colon + 1;
  while (pos < json.size() && std::isspace(static_cast<unsigned char>(json[pos])) != 0) {
    ++pos;
  }
  if (pos >= json.size()) {
    return false;
  }
  if (json[pos] == '"') {
    const std::size_t end = json.find('"', pos + 1);
    if (end == std::string::npos) {
      return false;
    }
    *value = json.substr(pos + 1, end - pos - 1);
    return true;
  }
  std::size_t end = pos;
  while (end < json.size() && json[end] != ',' && json[end] != '}' && json[end] != ']' &&
         std::isspace(static_cast<unsigned char>(json[end])) == 0) {
    ++end;
  }
  *value = json.substr(pos, end - pos);
  return true;
}

double JsonNumber(const std::string& json, const std::string& key, double fallback) {
  std::string value;
  if (!FindJsonKey(json, key, &value) || value.empty()) {
    return fallback;
  }
  try {
    return std::stod(value);
  } catch (const std::exception&) {
    return fallback;
  }
}

std::string JsonString(const std::string& json, const std::string& key,
                       const std::string& fallback) {
  std::string value;
  if (!FindJsonKey(json, key, &value) || value.empty()) {
    return fallback;
  }
  return value;
}

// gps.jl: getLeapSeconds( DateTime(1980,1,6), week, tow ) (CausalNavigation).
int SemLeapSeconds(const DateTime& approximate_time) {
  static const std::pair<DateTime, int> kLeapSecondDates[] = {
      {DateTime(1981, 6, 30), 1}, {DateTime(1982, 6, 30), 1}, {DateTime(1983, 6, 30), 1},
      {DateTime(1985, 6, 30), 1}, {DateTime(1987, 12, 31), 1}, {DateTime(1989, 12, 31), 1},
      {DateTime(1990, 12, 31), 1}, {DateTime(1992, 6, 30), 1}, {DateTime(1993, 6, 30), 1},
      {DateTime(1994, 6, 30), 1}, {DateTime(1995, 12, 31), 1}, {DateTime(1997, 6, 30), 1},
      {DateTime(1998, 12, 31), 1}, {DateTime(2005, 12, 31), 1}, {DateTime(2008, 12, 31), 1},
      {DateTime(2012, 6, 30), 1},  {DateTime(2015, 6, 30), 1},  {DateTime(2016, 12, 31), 1},
  };
  int total = 0;
  for (const auto& entry : kLeapSecondDates) {
    if (entry.first <= approximate_time) {
      total += entry.second;
    }
  }
  return total;
}

// semread.jl: getLocalTime(gpsWeekNum, gpsTimeOfApplicability).
DateTime SemLocalTime(int week, int tow) {
  static const DateTime kGpsStartTime(1980, 1, 6);
  const DateTime approximate_time =
      kGpsStartTime + static_cast<std::int64_t>((week * 604800LL + tow) * 1000LL);
  const int leap_seconds = SemLeapSeconds(approximate_time);
  return kGpsStartTime +
         static_cast<std::int64_t>((week * 604800LL + tow - leap_seconds) * 1000LL);
}

// semread.jl: getNumGPSWeekNumRollOvers("") = floor(getGPSWeekRollOvers(now())).
int SemWeekRollOvers() {
  static const DateTime kGpsStartTime(1980, 1, 6);
  const double weeks =
      static_cast<double>(DateTime::Now() - kGpsStartTime) / (7.0 * 24.0 * 60.0 * 60.0 * 1000.0);
  return static_cast<int>(std::floor(weeks / 1024.0));
}

// semread.jl: strsplitCG — разбивка по пробельным символам с границами
// блоков (пустая строка завершает блок). Возвращает токены и число элементов
// в блоках (numElementsPerBlock, с служебным нулевым первым элементом).
void SemSplit(const std::string& text, std::vector<std::string>* tokens,
              std::vector<int>* elements_per_block) {
  const std::string patterns = " \r\n\f\t\v";
  std::string current;
  std::vector<int> elements_per_line(1, 0);
  elements_per_block->push_back(0);
  bool new_block_flag = false;
  for (const char ch : text) {
    if (patterns.find(ch) == std::string::npos) {
      current += ch;
      continue;
    }
    if (!current.empty()) {
      if (new_block_flag) {
        elements_per_block->push_back(0);
        new_block_flag = false;
      }
      tokens->push_back(current);
      elements_per_line.back() += 1;
      elements_per_block->back() += 1;
      current.clear();
    }
    if (ch == '\n') {
      if (elements_per_line.back() == 0 && elements_per_block->back() != 0) {
        new_block_flag = true;
      }
      elements_per_line.push_back(0);
    }
  }
  if (!current.empty()) {
    tokens->push_back(current);
    elements_per_line.back() += 1;
    elements_per_block->back() += 1;
  }
}
}  // namespace

// === satellite(scenario; SemiMajorAxis = 7000e3, ...) — один спутник TBK ===
std::shared_ptr<Satellite> SatelliteScenario::satellite(double semi_major_axis,
                                                        double eccentricity,
                                                        double inclination,
                                                        double right_ascension_of_ascending_node,
                                                        double argument_of_periapsis,
                                                        double true_anomaly_at_epoch,
                                                        const SatelliteOptions& options) {
  const std::vector<std::shared_ptr<Satellite>> satellites = this->satellites(
      std::vector<double>{semi_major_axis}, eccentricity, inclination,
      right_ascension_of_ascending_node, argument_of_periapsis, true_anomaly_at_epoch,
      options);
  return satellites.front();
}

// === satellite(scenario, semiMajorAxis::AbstractArray, ...; Epoch = ...) ===
std::vector<std::shared_ptr<Satellite>> SatelliteScenario::satellites(
    const std::vector<double>& semi_major_axis, const std::vector<double>& eccentricity,
    const std::vector<double>& inclination, const std::vector<double>& raan,
    const std::vector<double>& argument_of_periapsis,
    const std::vector<double>& true_anomaly_at_epoch, const SatelliteOptions& options) {
  CheckScenarioEditable("satellite");

  CheckParamFinite(semi_major_axis, "SemiMajorAxis");
  const std::vector<double> a = semi_major_axis;
  const std::size_t n = a.size();

  CheckParamFinite(eccentricity, "Eccentricity");
  const std::vector<double> e = BroadcastParam(eccentricity, n, "Eccentricity");

  CheckParamFinite(inclination, "Inclination");
  const std::vector<double> i = BroadcastParam(inclination, n, "Inclination");

  CheckParamFinite(raan, "RightAscensionOfAscendingNode");
  const std::vector<double> raan_values =
      BroadcastParam(raan, n, "RightAscensionOfAscendingNode");

  CheckParamFinite(argument_of_periapsis, "ArgumentOfPeriapsis");
  const std::vector<double> aop =
      BroadcastParam(argument_of_periapsis, n, "ArgumentOfPeriapsis");

  CheckParamFinite(true_anomaly_at_epoch, "TrueAnomalyAtEpoch");
  const std::vector<double> nu =
      BroadcastParam(true_anomaly_at_epoch, n, "TrueAnomalyAtEpoch");

  ValidateVectorParam(a, "SemiMajorAxis", [](double x) { return x > 0.0; },
                      "must be positive");
  ValidateVectorParam(e, "Eccentricity", [](double x) { return 0.0 <= x && x < 1.0; },
                      "must satisfy 0 <= e < 1");
  ValidateVectorParam(i, "Inclination", [](double x) { return -90.0 <= x && x <= 90.0; },
                      "must be in [-90, 90] degrees");

  const DateTime epoch = options.epoch.value_or(simulator_->start_time);

  std::vector<std::shared_ptr<Satellite> > satellites;
  satellites.reserve(n);
  for (std::size_t index = 0; index < n; ++index) {
    const TwoBodyKeplerian::Options kepler_options{
        a[index], e[index], Deg2Rad(i[index]), Deg2Rad(raan_values[index]),
        Deg2Rad(aop[index]), Deg2Rad(nu[index]), kMuEarth, epoch};
    const TwoBodyKeplerian propagator(kepler_options);
    satellites.push_back(AddSatellite(
        [this, &propagator]() { return simulator_->AddSatelliteTBK(propagator); },
        SatelliteWindow::TwoBody(a[index]), options, epoch, static_cast<int>(index + 1),
        static_cast<int>(n)));
  }
  return satellites;
}

// Julia: _broadcast_param(value::Real, n) = fill(value, n) — скаляры
// broadcast'ятся на все N спутников (_scalar_param, so_satellite_scenario.jl:848).
std::vector<std::shared_ptr<Satellite>> SatelliteScenario::satellites(
    const std::vector<double>& semi_major_axis, double eccentricity, double inclination,
    double raan, double argument_of_periapsis, double true_anomaly_at_epoch,
    const SatelliteOptions& options) {
  const std::size_t n = semi_major_axis.size();
  return satellites(semi_major_axis, std::vector<double>(n, eccentricity),
                    std::vector<double>(n, inclination), std::vector<double>(n, raan),
                    std::vector<double>(n, argument_of_periapsis),
                    std::vector<double>(n, true_anomaly_at_epoch), options);
}

// === satellite(scenario, propagator::Union{TBK, SGP4, SDP4, Ephemeris, GPS}) ===
std::shared_ptr<Satellite> SatelliteScenario::satellite(const TwoBodyKeplerian& propagator,
                                                        const SatelliteOptions& options) {
  CheckScenarioEditable("satellite");

  const DateTime epoch = propagator.initial_time();
  CheckTimeInSimWindow(epoch, "propagator epoch");
  return AddSatellite(
      [this, &propagator]() { return simulator_->AddSatelliteTBK(propagator); },
      SatelliteWindow::TwoBody(propagator.semi_major_axis()), options, epoch,
      simulator_->num_satellites + 1, simulator_->num_satellites + 1);
}

std::shared_ptr<Satellite> SatelliteScenario::satellite(const SGP4& propagator,
                                                        const SatelliteOptions& options) {
  CheckScenarioEditable("satellite");

  const DateTime epoch = propagator.epoch();
  CheckTimeInSimWindow(epoch, "propagator epoch");
  return AddSatellite(
      [this, &propagator]() { return simulator_->AddSatelliteSGP4(propagator); },
      SatelliteWindow::Tle(propagator.mean_motion()), options, epoch,
      simulator_->num_satellites + 1, simulator_->num_satellites + 1);
}

std::shared_ptr<Satellite> SatelliteScenario::satellite(const SDP4& propagator,
                                                        const SatelliteOptions& options) {
  CheckScenarioEditable("satellite");

  const DateTime epoch = propagator.epoch();
  CheckTimeInSimWindow(epoch, "propagator epoch");
  return AddSatellite(
      [this, &propagator]() { return simulator_->AddSatelliteSDP4(propagator); },
      SatelliteWindow::Tle(propagator.mean_motion()), options, epoch,
      simulator_->num_satellites + 1, simulator_->num_satellites + 1);
}

std::shared_ptr<Satellite> SatelliteScenario::satellite(const Ephemeris& propagator,
                                                        const SatelliteOptions& options) {
  CheckScenarioEditable("satellite");

  const DateTime epoch = propagator.initial_time();
  CheckTimeInSimWindow(epoch, "propagator epoch");
  return AddSatellite(
      [this, &propagator]() { return simulator_->AddSatelliteEphemeris(propagator); },
      SatelliteWindow::Ephemeris(propagator.stop_time()), options, epoch,
      simulator_->num_satellites + 1, simulator_->num_satellites + 1);
}

std::shared_ptr<Satellite> SatelliteScenario::satellite(const GPS& propagator,
                                                        const SatelliteOptions& options) {
  CheckScenarioEditable("satellite");

  const DateTime epoch = propagator.initial_time();
  CheckTimeInSimWindow(epoch, "propagator epoch");
  return AddSatellite(
      [this, &propagator]() { return simulator_->AddSatelliteGPS(propagator); },
      SatelliteWindow::Infinite(), options, epoch, simulator_->num_satellites + 1,
      simulator_->num_satellites + 1);
}

// === satellite(scenario, states::AbstractVector / AbstractMatrix) ===
std::shared_ptr<Satellite> SatelliteScenario::satellite(const std::vector<double>& states,
                                                        const SatelliteOptions& options) {
  CheckScenarioEditable("satellite");

  return AddSatellite(
      [this, &states]() { return simulator_->AddSatelliteStates(states); },
      SatelliteWindow::Infinite(), options, simulator_->start_time,
      simulator_->num_satellites + 1, simulator_->num_satellites + 1);
}

std::shared_ptr<Satellite> SatelliteScenario::satellite(const Matrix& states,
                                                        const SatelliteOptions& options) {
  CheckScenarioEditable("satellite");

  return AddSatellite(
      [this, &states]() { return simulator_->AddSatelliteStates(states); },
      SatelliteWindow::Infinite(), options, simulator_->start_time,
      simulator_->num_satellites + 1, simulator_->num_satellites + 1);
}

// === satellite(scenario, tle) / satellites(scenario, tles) ===
std::shared_ptr<Satellite> SatelliteScenario::satellite(const TleFields& tle,
                                                        const SatelliteOptions& options) {
  const std::vector<std::shared_ptr<Satellite>> satellites =
      this->satellites(std::vector<TleFields>{tle}, options);
  return satellites.front();
}

std::vector<std::shared_ptr<Satellite>> SatelliteScenario::satellites(
    const std::vector<TleFields>& tles, const SatelliteOptions& options) {
  CheckScenarioEditable("satellite");

  if (tles.empty()) {
    throw ScenarioError(std::string(kSscMsg) + "`tle` records are empty.");
  }

  std::vector<std::shared_ptr<Satellite>> satellites;
  satellites.reserve(tles.size());
  for (std::size_t index = 0; index < tles.size(); ++index) {
    const TleFields& tle = tles[index];
    if (TleIsDeepSpace(tle)) {
      const SDP4 propagator(tle);
      satellites.push_back(AddSatellite(
          [this, &propagator]() { return simulator_->AddSatelliteSDP4(propagator); },
          SatelliteWindow::Tle(propagator.mean_motion()), options, tle.epoch,
          static_cast<int>(index + 1), static_cast<int>(tles.size())));
    } else {
      const SGP4 propagator(tle);
      satellites.push_back(AddSatellite(
          [this, &propagator]() { return simulator_->AddSatelliteSGP4(propagator); },
          SatelliteWindow::Tle(propagator.mean_motion()), options, tle.epoch,
          static_cast<int>(index + 1), static_cast<int>(tles.size())));
    }
  }
  return satellites;
}

std::shared_ptr<Satellite> SatelliteScenario::satelliteFromOmm(const OmmRecord& omm,
                                                               const SatelliteOptions& options) {
  return satellite(OmmAsTle(omm), options);
}

// === satellite(scenario, positionTable[, velocityTable]) (_add_satellite_from_table) ===
std::shared_ptr<Satellite> SatelliteScenario::satelliteFromTable(
    const Table& position_table, const Table& velocity_table, const SatelliteOptions& options) {
  CheckScenarioEditable("satellite");

  const Table position = AsCoordTable("position", position_table, kPositionColumns, 3);
  const Table velocity = AsCoordTable("velocity", velocity_table, kVelocityColumns, 3);
  CheckTimesMatch(position, velocity, "velocity");

  bool frame_supported = false;
  for (const char* frame : kEphemerisFrames) {
    if (options.coordinate_frame == frame) {
      frame_supported = true;
      break;
    }
  }
  if (!frame_supported) {
    throw ScenarioError(std::string(kSscMsg) + "`CoordinateFrame` = `" + options.coordinate_frame +
                        "` is not supported. Use one of: `\"inertial\"`, `\"geographic\"`, "
                        "`\"ecef\"`.");
  }

  const DateTime epoch_time = options.epoch.value_or(position.time().front());

  Ephemeris::Options ephemeris_options;
  ephemeris_options.coord_frame = options.coordinate_frame;
  ephemeris_options.initial_time = epoch_time;
  ephemeris_options.position_table = position;
  ephemeris_options.velocity_table = velocity;
  const Ephemeris propagator(ephemeris_options, simulator_->cip_tables);

  return AddSatellite(
      [this, &propagator]() { return simulator_->AddSatelliteEphemeris(propagator); },
      SatelliteWindow::Ephemeris(propagator.stop_time()), options, epoch_time,
      simulator_->num_satellites + 1, simulator_->num_satellites + 1);
}

std::shared_ptr<Satellite> SatelliteScenario::satelliteFromTable(
    const Table& position_table, const SatelliteOptions& options) {
  CheckScenarioEditable("satellite");

  const Table position = AsCoordTable("position", position_table, kPositionColumns, 3);

  bool frame_supported = false;
  for (const char* frame : kEphemerisFrames) {
    if (options.coordinate_frame == frame) {
      frame_supported = true;
      break;
    }
  }
  if (!frame_supported) {
    throw ScenarioError(std::string(kSscMsg) + "`CoordinateFrame` = `" + options.coordinate_frame +
                        "` is not supported. Use one of: `\"inertial\"`, `\"geographic\"`, "
                        "`\"ecef\"`.");
  }

  const DateTime epoch_time = options.epoch.value_or(position.time().front());
  if (position.nrow() < 2) {
    throw ScenarioError(
        std::string(kSscMsg) + "`positionTable` must have at least 2 rows when "
                               "`velocityTable` is not provided (the velocity is computed "
                               "numerically from the positions).");
  }

  Ephemeris::Options ephemeris_options;
  ephemeris_options.coord_frame = options.coordinate_frame;
  ephemeris_options.initial_time = epoch_time;
  ephemeris_options.position_table = position;
  const Ephemeris propagator(ephemeris_options, simulator_->cip_tables);

  return AddSatellite(
      [this, &propagator]() { return simulator_->AddSatelliteEphemeris(propagator); },
      SatelliteWindow::Ephemeris(propagator.stop_time()), options, epoch_time,
      simulator_->num_satellites + 1, simulator_->num_satellites + 1);
}

std::shared_ptr<Satellite> SatelliteScenario::satelliteFromTimeSeries(
    const TimeSeries& position_series, const SatelliteOptions& options) {
  return satelliteFromTable(TableFromTimeSeries(position_series), options);
}

std::shared_ptr<Satellite> SatelliteScenario::satelliteFromTimeSeries(
    const TimeSeries& position_series, const TimeSeries& velocity_series,
    const SatelliteOptions& options) {
  return satelliteFromTable(TableFromTimeSeries(position_series),
                            TableFromTimeSeries(velocity_series), options);
}

// === satellite(scenario, file) — almanac / OMM / RINEX / TLE ===
std::vector<std::shared_ptr<Satellite>> SatelliteScenario::satellitesFromFile(
    const std::string& file, const SatelliteOptions& options) {
  const std::size_t dot = file.find_last_of('.');
  std::string extension = dot == std::string::npos ? std::string() : file.substr(dot);
  std::transform(extension.begin(), extension.end(), extension.begin(),
                 [](unsigned char c) { return static_cast<char>(std::tolower(c)); });

  const char* const almanac_extensions[] = {".sem", ".txt", ".almanac"};
  const char* const omm_extensions[] = {".xml", ".omm"};
  const char* const rinex_extensions[] = {".20n", ".21n", ".21g", ".30n"};
  const auto in_list = [&extension](const char* const* list, std::size_t count) {
    return std::find(list, list + count, extension) != list + count;
  };

  if (in_list(almanac_extensions, 3)) {
    return satellitesFromAlmanac(file, options);
  }
  if (in_list(omm_extensions, 2)) {
    std::ifstream stream(file);
    if (!stream) {
      throw ScenarioError(std::string(kSscMsg) + "OMM file not found: `" + file + "`.");
    }
    stream.close();
    const std::vector<OmmRecord> omm = ReadOmmFile(file);
    // ommread.jl: больше одной записи — ошибка (ArgumentError без префикса сценария).
    if (omm.size() > 1) {
      throw ScenarioError(
          "File contains more than one satellite. ommread can handle only one "
          "satellite at a time");
    }
    return std::vector<std::shared_ptr<Satellite>>{satelliteFromOmm(omm.front(), options)};
  }
  if (in_list(rinex_extensions, 4)) {
    // CausalNavigation.rinexread в объём переноса не входит (низкоуровневые
    // навигационные модели).
    throw ScenarioError(std::string(kSscMsg) + "RINEX file `" + file +
                        "` is not supported: the RINEX reader is out of the port scope.");
  }

  std::ifstream stream(file);
  if (!stream) {
    throw ScenarioError(std::string(kSscMsg) + "TLE file not found: `" + file + "`.");
  }
  stream.close();
  const std::vector<TleFields> tles = ReadTleFile(file);
  return satellites(tles, options);
}

// === _satellites_from_almanac: GPS-альманах SEM ===
std::vector<std::shared_ptr<Satellite>> SatelliteScenario::satellitesFromAlmanac(
    const std::string& file, const SatelliteOptions& options) {
  CheckScenarioEditable("satellite");

  std::ifstream stream(file);
  if (!stream) {
    throw ScenarioError(std::string(kSscMsg) + "GPS almanac file not found: `" + file + "`.");
  }
  stream.close();

  const std::vector<SemAlmanacRecord> records = ReadSemAlmanac(file);
  if (records.empty()) {
    throw ScenarioError(std::string(kSscMsg) + "GPS almanac file `" + file +
                        "` has no records.");
  }

  std::vector<std::shared_ptr<Satellite>> satellites;
  satellites.reserve(records.size());
  for (std::size_t index = 0; index < records.size(); ++index) {
    const SemAlmanacRecord& record = records[index];
    GPS::Options gps_options;
    gps_options.gps_week_number = record.gps_week_number;
    gps_options.gps_time_of_applicability = record.gps_time_of_applicability;
    gps_options.almanac_data = record.almanac;
    gps_options.initial_time = record.time;
    const GPS propagator(gps_options);
    satellites.push_back(AddSatellite(
        [this, &propagator]() { return simulator_->AddSatelliteGPS(propagator); },
        SatelliteWindow::Infinite(), options, record.time, static_cast<int>(index + 1),
        static_cast<int>(records.size())));
  }
  return satellites;
}

// === groundStation(scenario, lat, lon; ...) ===
std::shared_ptr<GroundStation> SatelliteScenario::groundStation(
    double latitude, double longitude, const GroundStationOptions& options) {
  CheckScenarioEditable("ground station");
  CheckGroundStationCoordinates(latitude, longitude, options.altitude,
                               options.min_elevation_angle);

  const std::int64_t id = simulator_->AddGroundStation(latitude, longitude, options.altitude,
                                                      options.min_elevation_angle);
  GroundStation* ground_station = internal::RequireGroundStation(simulator_.get(), id);

  ApplyGroundStationVisuals(ground_station, options);

  ground_stations_added_before_ = true;
  MarkNeedToSimulate();
  return simulator_->ground_stations[static_cast<std::size_t>(
      simulator_->FindGroundStationIndex(id))];
}

// === groundStation(scenario; kwargs...) (groundStation.jl:1-14) ===
// Julia: координаты по умолчанию 42.3001, -71.3504 (get(options, :Latitude, ...)).
std::shared_ptr<GroundStation> SatelliteScenario::groundStation(
    const GroundStationOptions& options) {
  return groundStation(42.3001, -71.3504, options);
}

// === groundStation(scenario, lat::AbstractArray, lon::AbstractArray; ...) ===
std::vector<std::shared_ptr<GroundStation>> SatelliteScenario::groundStations(
    const std::vector<double>& latitude, const std::vector<double>& longitude,
    const std::vector<double>& altitude, const std::vector<double>& min_elevation_angle,
    const GroundStationOptions& options) {
  CheckScenarioEditable("ground station");

  const std::size_t n = latitude.size();
  if (longitude.size() != n) {
    throw ScenarioError(std::string(kSscMsg) + "`Latitude` (length " + std::to_string(n) +
                        ") and `Longitude` (length " + std::to_string(longitude.size()) +
                        ") must have the same length");
  }

  CheckParamFinite(altitude, "Altitude");
  const std::vector<double> altitudes = VectorParam(altitude, n, "Altitude", "ground stations");

  CheckParamFinite(min_elevation_angle, "MinElevationAngle");
  const std::vector<double> min_elevation_angles =
      VectorParam(min_elevation_angle, n, "MinElevationAngle", "ground stations");

  std::vector<std::shared_ptr<GroundStation>> stations;
  stations.reserve(n);
  for (std::size_t index = 0; index < n; ++index) {
    CheckGroundStationCoordinates(latitude[index], longitude[index], altitudes[index],
                                 min_elevation_angles[index]);

    const std::int64_t id = simulator_->AddGroundStation(
        latitude[index], longitude[index], altitudes[index], min_elevation_angles[index]);
    GroundStation* ground_station = internal::RequireGroundStation(simulator_.get(), id);
    ApplyGroundStationVisuals(ground_station, options);
    stations.push_back(simulator_->ground_stations[static_cast<std::size_t>(
        simulator_->FindGroundStationIndex(id))]);
  }

  ground_stations_added_before_ = true;
  MarkNeedToSimulate();
  return stations;
}

// === gimbal(scenario, parent; MountingLocation, MountingAngles, Name) ===
std::shared_ptr<Gimbal> SatelliteScenario::gimbal(std::int64_t parent_id,
                                                  const GimbalOptions& options) {
  return gimbal(MountedObjectRef(parent_id, 0), options);
}

std::shared_ptr<Gimbal> SatelliteScenario::gimbal(const MountedObjectRef& parent,
                                                  const GimbalOptions& options) {
  CheckScenarioEditable("gimbal");

  const Vec3 mounting_location = GimbalMounting(options.mounting_location, "MountingLocation");
  const Vec3 mounting_angles = GimbalMounting(options.mounting_angles, "MountingAngles");

  const std::pair<std::int64_t, int> parent_link = internal::GimbalParent(simulator_.get(), parent);
  const std::int64_t id =
      simulator_->AddGimbal(mounting_location, mounting_angles, parent_link.first, parent_link.second);
  Gimbal* gimbal = internal::RequireGimbal(simulator_.get(), id);
  gimbal->set_name(options.name.value_or("Gimbal " + std::to_string(gimbal->id())));
  internal::AttachAsset(internal::AssetObjectByRef(simulator_.get(), parent_link.first,
                                                   parent_link.second),
                        simulator_->gimbals[static_cast<std::size_t>(
                            simulator_->FindGimbalIndex(id))]);

  MarkNeedToSimulate();
  return simulator_->gimbals[static_cast<std::size_t>(simulator_->FindGimbalIndex(id))];
}

// === conicalSensor(scenario, parent; MaxViewAngle = 30) ===
std::shared_ptr<ConicalSensor> SatelliteScenario::conicalSensor(
    std::int64_t parent_id, const ConicalSensorOptions& options) {
  return conicalSensor(AssetRef(parent_id, 0), options);
}

std::shared_ptr<ConicalSensor> SatelliteScenario::conicalSensor(
    const AssetRef& parent, const ConicalSensorOptions& options) {
  CheckScenarioEditable("conical sensor");

  const Vec3 mounting_location = GimbalMounting(options.mounting_location, "MountingLocation");
  const Vec3 mounting_angles = GimbalMounting(options.mounting_angles, "MountingAngles");
  if (!(std::isfinite(options.max_view_angle) && options.max_view_angle > 0.0 &&
        options.max_view_angle < 180.0)) {
    throw ScenarioError(std::string(kSscMsg) + "`MaxViewAngle` = " +
                        Number(options.max_view_angle) + " must be in (0, 180) degrees.");
  }

  const std::pair<std::int64_t, int> parent_link = internal::GimbalParent(simulator_.get(), parent);
  const std::int64_t id = simulator_->AddConicalSensor(
      mounting_location, mounting_angles, options.max_view_angle, parent_link.first,
      parent_link.second);
  const std::shared_ptr<ConicalSensor>& sensor =
      simulator_->conical_sensors[static_cast<std::size_t>(
          simulator_->FindConicalSensorIndex(id))];
  internal::AttachAsset(internal::AssetObjectByRef(simulator_.get(), parent_link.first,
                                                   parent_link.second),
                        sensor);

  MarkNeedToSimulate();
  return sensor;
}

// === transmitter(scenario, parent; Frequency = 14e9, ...) ===
std::shared_ptr<Transmitter> SatelliteScenario::transmitter(
    std::int64_t parent_id, const TransmitterScenarioOptions& options) {
  return transmitter(AssetRef(parent_id, 0), options);
}

std::shared_ptr<Transmitter> SatelliteScenario::transmitter(
    const AssetRef& parent, const TransmitterScenarioOptions& options) {
  CheckScenarioEditable("transmitter");

  const Vec3 mounting_location = GimbalMounting(options.mounting_location, "MountingLocation");
  const Vec3 mounting_angles = GimbalMounting(options.mounting_angles, "MountingAngles");
  if (!(std::isfinite(options.frequency) && options.frequency > 0.0)) {
    throw ScenarioError(std::string(kSscMsg) + "`Frequency` = " + Number(options.frequency) +
                        " must be positive.");
  }
  if (!(std::isfinite(options.bit_rate) && options.bit_rate > 0.0)) {
    throw ScenarioError(std::string(kSscMsg) + "`BitRate` = " + Number(options.bit_rate) +
                        " must be positive.");
  }

  const std::pair<std::int64_t, int> parent_link = internal::GimbalParent(simulator_.get(), parent);
  const std::int64_t id = simulator_->AddTransmitter(
      mounting_location, mounting_angles, parent_link.first, parent_link.second,
      options.frequency, options.bit_rate, options.power, options.system_loss,
      options.antenna_type, options.antenna_pattern_resolution, options.antenna);
  const std::shared_ptr<Transmitter>& transmitter =
      simulator_->transmitters[static_cast<std::size_t>(
          simulator_->FindTransmitterIndex(id))];
  internal::AttachAsset(internal::AssetObjectByRef(simulator_.get(), parent_link.first,
                                                   parent_link.second),
                        transmitter);

  MarkNeedToSimulate();
  return transmitter;
}

// === receiver(scenario, parent; GainToNoiseTemperatureRatio = 3, ...) ===
std::shared_ptr<Receiver> SatelliteScenario::receiver(std::int64_t parent_id,
                                                     const ReceiverScenarioOptions& options) {
  return receiver(AssetRef(parent_id, 0), options);
}

std::shared_ptr<Receiver> SatelliteScenario::receiver(const AssetRef& parent,
                                                     const ReceiverScenarioOptions& options) {
  CheckScenarioEditable("receiver");

  const Vec3 mounting_location = GimbalMounting(options.mounting_location, "MountingLocation");
  const Vec3 mounting_angles = GimbalMounting(options.mounting_angles, "MountingAngles");

  const std::pair<std::int64_t, int> parent_link = internal::GimbalParent(simulator_.get(), parent);
  // Порядок позиционных аргументов движка: requiredEbNo, gainToNoiseTemperatureRatio.
  const std::int64_t id = simulator_->AddReceiver(
      mounting_location, mounting_angles, parent_link.first, parent_link.second,
      options.required_eb_no, options.gain_to_noise_temperature_ratio, options.system_loss,
      options.pre_receiver_loss, options.antenna_type, options.antenna_pattern_resolution,
      options.antenna);
  const std::shared_ptr<Receiver>& receiver =
      simulator_->receivers[static_cast<std::size_t>(simulator_->FindReceiverIndex(id))];
  internal::AttachAsset(internal::AssetObjectByRef(simulator_.get(), parent_link.first,
                                                   parent_link.second),
                        receiver);

  MarkNeedToSimulate();
  return receiver;
}

// === access(scenario, asset1, asset2, ...) ===
std::shared_ptr<Access> SatelliteScenario::access(const std::vector<AssetRef>& refs) {
  CheckScenarioEditable("access analysis");
  if (refs.size() < 2) {
    throw ScenarioError(std::string(kSscMsg) +
                        "`access` requires a source asset and at least one node.");
  }

  std::vector<std::int64_t> sequence;
  std::vector<std::int64_t> node_types;
  std::vector<AssetRef> resolved;
  sequence.reserve(refs.size());
  node_types.reserve(refs.size());
  resolved.reserve(refs.size());
  for (const AssetRef& ref : refs) {
    const AssetRef asset_ref = internal::ResolveAssetRef(simulator_.get(), ref);
    resolved.push_back(asset_ref);
    sequence.push_back(asset_ref.id);
    node_types.push_back(asset_ref.type);
  }
  internal::CheckAssetNodeTypes(node_types, {kSatellite, kGroundStation, kConicalSensor,
                                             kPlatform},
                                "access", "node");

  simulator_->AddAccess(sequence, node_types);
  const std::shared_ptr<Access>& analysis = simulator_->accesses.back();
  internal::RegisterScenarioAnalysis(simulator_.get(), &accesses_, &links_, &access_map_, 0);
  internal::AttachAnalysisToNodes(simulator_.get(), resolved, analysis);

  MarkNeedToSimulate();
  return analysis;
}

// === link(scenario, node1, node2, ...) ===
std::shared_ptr<Link> SatelliteScenario::link(const std::vector<AssetRef>& refs) {
  CheckScenarioEditable("link");
  if (refs.size() < 2) {
    throw ScenarioError(std::string(kSscMsg) +
                        "`link` requires a transmitter and a receiver node.");
  }

  std::vector<std::int64_t> sequence;
  std::vector<std::int64_t> node_types;
  sequence.reserve(refs.size());
  node_types.reserve(refs.size());
  for (const AssetRef& ref : refs) {
    const AssetRef asset_ref = internal::ResolveAssetRef(simulator_.get(), ref);
    sequence.push_back(asset_ref.id);
    node_types.push_back(asset_ref.type);
  }

  const std::size_t n = node_types.size();
  if (node_types[0] != kTransmitter) {
    throw ScenarioError(std::string(kSscMsg) +
                        "the first `link` node must be a transmitter (type 5), got type " +
                        std::to_string(node_types[0]) + ".");
  }
  if (node_types[n - 1] != kReceiver) {
    throw ScenarioError(std::string(kSscMsg) +
                        "the last `link` node must be a receiver (type 6), got type " +
                        std::to_string(node_types[n - 1]) + ".");
  }
  const std::vector<std::int64_t> middle(node_types.begin() + 1, node_types.end() - 1);
  internal::CheckAssetNodeTypes(middle, {kTransmitter, kReceiver}, "link", "node");

  simulator_->AddLink(sequence, node_types);
  const std::shared_ptr<Link>& analysis = simulator_->links.back();
  internal::RegisterScenarioAnalysis(simulator_.get(), &accesses_, &links_, &link_map_, 1);

  MarkNeedToSimulate();
  return analysis;
}

// === eclipse(scenario, source; EclipseModel = "dual-cone") ===
std::shared_ptr<Eclipse> SatelliteScenario::eclipse(std::int64_t source_id,
                                                    const EclipseScenarioOptions& options) {
  return eclipse(AssetRef(source_id, 0), options);
}

std::shared_ptr<Eclipse> SatelliteScenario::eclipse(const AssetRef& source,
                                                    const EclipseScenarioOptions& options) {
  CheckScenarioEditable("eclipse analysis");

  int model_int = 0;
  if (options.eclipse_model == "dual-cone") {
    model_int = 0;
  } else if (options.eclipse_model == "cylindrical") {
    model_int = 1;
  } else {
    throw ScenarioError(std::string(kSscMsg) + "`EclipseModel` \"" + options.eclipse_model +
                        "\" is not supported. Use \"dual-cone\" or \"cylindrical\".");
  }

  const AssetRef source_ref = internal::ResolveAssetRef(simulator_.get(), source);
  if (source_ref.type != kSatellite && source_ref.type != kGroundStation &&
      source_ref.type != kPlatform) {
    throw ScenarioError(
        std::string(kSscMsg) +
        "`eclipse` source must be a satellite, ground station, or platform (types 1, 2, 7), "
        "got type " +
        std::to_string(source_ref.type) + ".");
  }

  simulator_->AddEclipse(source_ref.id, source_ref.type, model_int,
                         options.include_lunar_eclipse);
  const std::shared_ptr<Eclipse>& analysis = simulator_->eclipses.back();
  internal::AttachAsset(internal::AssetObjectByRef(simulator_.get(), source_ref.id,
                                                   source_ref.type),
                        analysis);

  MarkNeedToSimulate();
  return analysis;
}

// === fieldOfView(scenario, sensor) ===
std::shared_ptr<FieldOfView> SatelliteScenario::fieldOfView(std::int64_t sensor_id) {
  return fieldOfView(AssetRef(sensor_id, 0));
}

std::shared_ptr<FieldOfView> SatelliteScenario::fieldOfView(const AssetRef& source) {
  CheckScenarioEditable("field of view");

  const AssetRef source_ref = internal::ResolveAssetRef(simulator_.get(), source);
  if (source_ref.type != kConicalSensor) {
    throw ScenarioError(std::string(kSscMsg) +
                        "`fieldOfView` source must be a conical sensor (type 3), got type " +
                        std::to_string(source_ref.type) + ".");
  }

  simulator_->AddFieldOfView(source_ref.id);
  MarkNeedToSimulate();
  return simulator_->fields_of_view.back();
}

// === platform(scenario, trajectory; StartTime = ...) ===
std::shared_ptr<Platform> SatelliteScenario::platform(const Trajectory& trajectory,
                                                     const PlatformOptions& options) {
  const std::vector<std::shared_ptr<Platform>> platforms =
      this->platforms(std::vector<std::shared_ptr<Trajectory>>{
                          std::make_shared<Trajectory>(trajectory)},
                      options);
  return platforms.front();
}

std::vector<std::shared_ptr<Platform>> SatelliteScenario::platforms(
    const std::vector<std::shared_ptr<Trajectory>>& trajectories,
    const PlatformOptions& options) {
  CheckScenarioEditable("platform");

  if (trajectories.empty()) {
    throw ScenarioError(std::string(kSscMsg) + "`trajectories` must be a nonempty vector.");
  }

  const DateTime epoch = PlatformEpoch(options, *simulator_);
  std::vector<std::shared_ptr<Platform>> platforms;
  platforms.reserve(trajectories.size());
  for (std::size_t index = 0; index < trajectories.size(); ++index) {
    platforms.push_back(AddPlatform(trajectories[index], options, epoch,
                                    static_cast<int>(index + 1),
                                    static_cast<int>(trajectories.size()), ""));
  }
  return platforms;
}

// === platform(scenario, positionTable[, velocityTable]; Attitude = ...) ===
std::vector<std::shared_ptr<Platform>> SatelliteScenario::platformsFromTable(
    const Table& position_table, const std::optional<Table>& velocity_table,
    const std::optional<Table>& attitude_table, const PlatformOptions& options) {
  CheckScenarioEditable("platform");

  const std::vector<CoordGroup> positions = AsGeographicTables("position", position_table);
  const std::size_t n = positions.size();

  std::vector<std::optional<Table>> velocities =
      PlatformCompanionTables("velocity", velocity_table, positions, kVelocityColumns, 3);
  std::vector<std::optional<Table>> attitudes =
      PlatformCompanionTables("attitude", attitude_table, positions, kAttitudeColumns, 4);

  // Julia: имена групп используются, только если Name не передан и n > 1.
  std::vector<std::string> names(n, "");
  if (!options.name.has_value() && n > 1) {
    for (std::size_t index = 0; index < n; ++index) {
      names[index] = positions[index].name;
    }
  }

  std::vector<std::shared_ptr<Platform>> platforms;
  platforms.reserve(n);
  for (std::size_t index = 0; index < n; ++index) {
    Trajectory::Options trajectory_options;
    trajectory_options.position_table = positions[index].table;
    trajectory_options.velocity_table = velocities[index];
    trajectory_options.attitude_table = attitudes[index];
    trajectory_options.coord_frame = "geographic";
    const std::shared_ptr<Trajectory> trajectory =
        std::make_shared<Trajectory>(trajectory_options);
    const DateTime epoch = positions[index].table.time().front();
    platforms.push_back(AddPlatform(trajectory, options, epoch, static_cast<int>(index + 1),
                                    static_cast<int>(n), names[index]));
  }
  return platforms;
}

std::shared_ptr<Platform> SatelliteScenario::platformFromTable(const Table& position_table,
                                                               const PlatformOptions& options) {
  const std::vector<std::shared_ptr<Platform>> platforms =
      platformsFromTable(position_table, std::nullopt, options.attitude, options);
  return platforms.front();
}

std::shared_ptr<Platform> SatelliteScenario::platformFromTable(const Table& position_table,
                                                               const Table& velocity_table,
                                                               const PlatformOptions& options) {
  const std::vector<std::shared_ptr<Platform>> platforms =
      platformsFromTable(position_table, velocity_table, options.attitude, options);
  return platforms.front();
}

// === walkerDelta / walkerStar (_walker_constellation) ===
std::vector<std::shared_ptr<Satellite>> SatelliteScenario::WalkerConstellation(
    double r, double i, int T, int P, double F, double raan_spread, double raan,
    double argument_of_latitude) {
  CheckScenarioEditable("walker constellation");

  if (!(T >= 1)) {
    throw ScenarioError(std::string(kSscMsg) + "`T` = " + std::to_string(T) +
                        " must be a positive integer.");
  }
  if (!(P >= 1)) {
    throw ScenarioError(std::string(kSscMsg) + "`P` = " + std::to_string(P) +
                        " must be a positive integer.");
  }
  if (!(std::isfinite(F) && 0.0 <= F && F < static_cast<double>(P))) {
    throw ScenarioError(std::string(kSscMsg) + "`F` = " + Number(F) +
                        " must satisfy 0 <= F < P = " + std::to_string(P) + ".");
  }
  if (!(std::isfinite(r) && r > kEarthEquatorialRadius)) {
    throw ScenarioError(std::string(kSscMsg) + "`r` = " + Number(r) +
                        " must exceed the Earth equatorial radius " +
                        Number(kEarthEquatorialRadius) + " m.");
  }
  if (!std::isfinite(i)) {
    throw ScenarioError(std::string(kSscMsg) + "`i` = " + Number(i) +
                        " must be finite (degrees).");
  }
  if (T % P != 0) {
    throw ScenarioError(std::string(kSscMsg) + "`T` = " + std::to_string(T) +
                        " must be divisible by `P` = " + std::to_string(P) +
                        " (walker constellation).");
  }

  const int s = T / P;
  const int num_planes = P;
  const int num_satellites = T;

  const double raan_interval = raan_spread / num_planes;
  const double argument_of_latitude_interval = 360.0 / s;
  const double phi_interval = F * 360.0 / num_satellites;

  std::vector<double> raan_values(static_cast<std::size_t>(num_satellites));
  std::vector<double> true_anomaly(static_cast<std::size_t>(num_satellites));
  for (int plane_index = 1; plane_index <= num_planes; ++plane_index) {
    const double plane_raan = raan + (plane_index - 1) * raan_interval;
    const double phi = phi_interval * (plane_index - 1);
    for (int k = 1; k <= s; ++k) {
      const std::size_t position = static_cast<std::size_t>((plane_index - 1) * s + k - 1);
      raan_values[position] = plane_raan;
      true_anomaly[position] =
          argument_of_latitude + (k - 1) * argument_of_latitude_interval + phi;
    }
  }

  const std::size_t total = static_cast<std::size_t>(num_satellites);
  return satellites(std::vector<double>(total, r), std::vector<double>(total, 0.0),
                    std::vector<double>(total, i), raan_values,
                    std::vector<double>(total, 0.0), true_anomaly);
}

std::vector<std::shared_ptr<Satellite>> SatelliteScenario::WalkerDelta(
    double r, double i, int T, int P, double F, double raan, double argument_of_latitude) {
  return WalkerConstellation(r, i, T, P, F, 360.0, raan, argument_of_latitude);
}

std::vector<std::shared_ptr<Satellite>> SatelliteScenario::WalkerStar(
    double r, double i, int T, int P, double F, double raan, double argument_of_latitude) {
  return WalkerConstellation(r, i, T, P, F, 180.0, raan, argument_of_latitude);
}


// === tleread: ParseTleLine / ReadTleFile ===

// tleread.jl: parse_single_tle (usingDegrees = true) + propagators.jl:
// _tle_propagator_fields (углы -> rad, MeanMotion deg/s -> rad/min).
TleFields ParseTleLine(const std::string& line1, const std::string& line2) {
  TleFields tle;
  tle.satellite_number = ParseIntOrThrow(Slice(line1, 3, 7), "line1 satellite number");

  const std::string epoch_str = Slice(line1, 19, 32);
  int year = ParseIntOrThrow(Slice(epoch_str, 1, 2), "epoch year");
  year += (year < 57 ? 2000 : 1900);
  const double day_of_year = ParseDoubleOrThrow(Slice(epoch_str, 3, epoch_str.size()),
                                                "epoch day of year");
  tle.epoch = DateTimeFromYearAndDay(year, day_of_year);

  tle.bstar = ParseBStar(Slice(line1, 54, 61));

  const double inclination_deg = ParseDoubleOrThrow(Slice(line2, 9, 16), "inclination");
  const double raan_deg = ParseDoubleOrThrow(Slice(line2, 18, 25), "RAAN");
  tle.eccentricity =
      ParseDoubleOrThrow("0." + Slice(line2, 27, 33), "eccentricity");
  const double argument_of_periapsis_deg =
      ParseDoubleOrThrow(Slice(line2, 35, 42), "argument of perigee");
  const double mean_anomaly_deg = ParseDoubleOrThrow(Slice(line2, 44, 51), "mean anomaly");
  const double mean_motion_rev_per_day =
      ParseDoubleOrThrow(Slice(line2, 53, 63), "mean motion");

  // _tle_propagator_fields.
  tle.mean_motion = mean_motion_rev_per_day * kRevDayToDegPerSecond * kDegPerSecondToRadPerMinute;
  tle.inclination = inclination_deg * M_PI / 180.0;
  tle.raan = raan_deg * M_PI / 180.0;
  tle.argument_of_periapsis = argument_of_periapsis_deg * M_PI / 180.0;
  tle.mean_anomaly = mean_anomaly_deg * M_PI / 180.0;
  return tle;
}

// tleread.jl: tleread(file) — тройки строк (имя, line1, line2).
std::vector<TleFields> ReadTleFile(const std::string& file) {
  if (!EndsWithLower(file, ".tle")) {
    throw ScenarioError("`tleFile` must be .tle format");
  }
  const std::vector<std::string> lines = ReadNonEmptyLines(file);
  if (lines.size() % 3 != 0) {
    throw ScenarioError("Invalid TLE data — total non-empty lines not divisible by 3");
  }

  std::vector<TleFields> tles;
  for (std::size_t i = 0; i < lines.size(); i += 3) {
    const std::string& line1 = lines[i + 1];
    const std::string& line2 = lines[i + 2];
    if (line1.empty() || line1[0] != '1' || line2.empty() || line2[0] != '2') {
      throw ScenarioError("Invalid TLE format at lines " + std::to_string(i + 2) + " and " +
                          std::to_string(i + 3));
    }
    tles.push_back(ParseTleLine(line1, line2));
  }
  return tles;
}

// === ommread: ReadOmmFile ===
//
// Поля OmmRecord — как в Julia OMM (углы в градусах, MeanMotion в deg/s).
std::vector<OmmRecord> ReadOmmFile(const std::string& file) {
  const std::string text = ReadFileToString(file);
  const std::size_t dot = file.find_last_of('.');
  const std::string extension =
      dot == std::string::npos ? std::string() : file.substr(dot);
  std::string lower = extension;
  std::transform(lower.begin(), lower.end(), lower.begin(),
                 [](unsigned char c) { return static_cast<char>(std::tolower(c)); });

  std::string name;
  std::string catalog;
  std::string epoch_text;
  double bstar = 0.0;
  double raan = 0.0;
  double eccentricity = 0.0;
  double inclination = 0.0;
  double argument_of_periapsis = 0.0;
  double mean_anomaly = 0.0;
  double mean_motion = 0.0;

  if (lower == ".xml") {
    const std::size_t first = text.find("<segment");
    const std::size_t second = first == std::string::npos ? std::string::npos
                                                          : text.find("<segment", first + 1);
    if (second != std::string::npos) {
      throw ScenarioError("File contains more than one satellite. ommread can handle only "
                          "one satellite at a time");
    }
    const auto get_tag = [&text, &file](const std::string& tag, bool required) {
      std::string content;
      if (!FindXmlElement(text, tag, &content)) {
        if (required) {
          throw ScenarioError("OMM XML file `" + file + "` has no tag <" + tag + ">");
        }
        return std::string();
      }
      return Strip(content);
    };
    const auto get_number = [&get_tag](const std::string& tag, const std::string& what) {
      return ParseDoubleOrThrow(get_tag(tag, true), what);
    };
    name = get_tag("OBJECT_NAME", false);
    catalog = get_tag("NORAD_CAT_ID", true);
    epoch_text = get_tag("EPOCH", true);
    bstar = get_number("BSTAR", "BSTAR");
    eccentricity = get_number("ECCENTRICITY", "ECCENTRICITY");
    inclination = get_number("INCLINATION", "INCLINATION");
    raan = get_number("RA_OF_ASC_NODE", "RA_OF_ASC_NODE");
    argument_of_periapsis = get_number("ARG_OF_PERICENTER", "ARG_OF_PERICENTER");
    mean_anomaly = get_number("MEAN_ANOMALY", "MEAN_ANOMALY");
    mean_motion = get_number("MEAN_MOTION", "MEAN_MOTION");
  } else if (lower == ".json") {
    name = JsonString(text, "OBJECT_NAME", "UNKNOWN");
    catalog = JsonString(text, "NORAD_CAT_ID", "-1");
    epoch_text = JsonString(text, "EPOCH", "");
    bstar = JsonNumber(text, "BSTAR", 0.0);
    eccentricity = JsonNumber(text, "ECCENTRICITY", 0.0);
    inclination = JsonNumber(text, "INCLINATION", 0.0);
    raan = JsonNumber(text, "RA_OF_ASC_NODE", 0.0);
    argument_of_periapsis = JsonNumber(text, "ARG_OF_PERICENTER", 0.0);
    mean_anomaly = JsonNumber(text, "MEAN_ANOMALY", 0.0);
    mean_motion = JsonNumber(text, "MEAN_MOTION", 0.0);
  } else {
    throw ScenarioError("Unsupported file format. Only `JSON` and `XML` files are supported");
  }

  OmmRecord record;
  record.name = name.empty() ? "UNKNOWN" : name;
  record.satellite_catalog_number = ParseIntOrThrow(catalog, "NORAD_CAT_ID");
  record.epoch = ParseOmmEpoch(epoch_text);
  record.bstar = bstar;
  record.eccentricity = eccentricity;
  record.inclination = inclination;
  record.right_ascension_of_ascending_node = raan;
  record.argument_of_periapsis = argument_of_periapsis;
  record.mean_anomaly = mean_anomaly;
  // ommread.jl (usingDegrees = true): MeanMotion = rev/day * 360 / 86400.
  record.mean_motion = mean_motion * kRevDayToDegPerSecond;
  return std::vector<OmmRecord>{record};
}

// _omm_as_tle + _tle_propagator_fields.
TleFields OmmAsTle(const OmmRecord& omm) {
  TleFields tle;
  tle.satellite_number = omm.satellite_catalog_number;
  tle.epoch = omm.epoch;
  tle.bstar = omm.bstar;
  tle.eccentricity = omm.eccentricity;
  tle.mean_motion = omm.mean_motion * kDegPerSecondToRadPerMinute;
  tle.inclination = omm.inclination * M_PI / 180.0;
  tle.raan = omm.right_ascension_of_ascending_node * M_PI / 180.0;
  tle.argument_of_periapsis = omm.argument_of_periapsis * M_PI / 180.0;
  tle.mean_anomaly = omm.mean_anomaly * M_PI / 180.0;
  return tle;
}

// _SSC_SEM_ALMANAC_FIELDS: 14 полей записи SEM + нулевые поля альманаха.
// Поля, не входящие в GpsAlmanac, сохранены в SemAlmanacRecord.
namespace {
const char* const kSemFieldNames[] = {
    "PRNNumber",
    "SVN",
    "AverageURANumber",
    "Eccentricity",
    "InclinationOffset",
    "RateOfRightAscension",
    "SqrtOfSemiMajorAxis",
    "GeographicLongitudeOfOrbitalPlane",
    "ArgumentOfPerigee",
    "MeanAnomaly",
    "ZerothOrderClockCorrection",
    "FirstOrderClockCorrection",
    "SatelliteHealth",
    "SatelliteConfiguration",
};
constexpr int kSemFieldCount = 14;
}  // namespace

// semread.jl: readSEMAlmanac.
std::vector<SemAlmanacRecord> ReadSemAlmanac(const std::string& file) {
  const std::string text = ReadFileToString(file);

  std::vector<std::string> tokens;
  std::vector<int> elements_per_block;
  SemSplit(text, &tokens, &elements_per_block);

  // Julia: numElementsPerBlock[1] (1-базовый индекс = C++ [0]) должен быть
  // 3 или 4 — размер заголовочного блока.
  if (elements_per_block.empty()) {
    throw ScenarioError("Invalid header in SEM almanac file");
  }
  const int header_elements = elements_per_block[0];
  if (header_elements != 3 && header_elements != 4) {
    throw ScenarioError("Invalid header in SEM almanac file");
  }

  if (tokens.empty()) {
    throw ScenarioError("Number of records out of range");
  }
  const int num_records = ParseIntOrThrow(tokens[0], "SEM record count");
  if (!(0 <= num_records && num_records <= 32)) {
    throw ScenarioError("Number of records out of range");
  }

  // gpsWeekNum/gpsTimeOfApplicability — элементы 2 и 3 заголовка
  // (filetextSplit[numElementsPerBlock[1] - 1], [numElementsPerBlock[1]]):
  // Julia 1-базовые индексы -> C++ 0-базовые (-1).
  const int gps_week_number =
      ParseIntOrThrow(tokens[static_cast<std::size_t>(header_elements) - 2], "GPSWeekNumber");
  const int gps_time_of_applicability =
      ParseIntOrThrow(tokens[static_cast<std::size_t>(header_elements) - 1],
                      "GPSTimeOfApplicability");

  // Индексы блоков из 14 элементов (numElementsPerBlock[2:end] .== 14):
  // C++ [1:] (пропускаем заголовочный блок [0]).
  std::vector<int> record_block_indices;
  for (std::size_t block = 1; block < elements_per_block.size(); ++block) {
    if (elements_per_block[block] == kSemFieldCount) {
      record_block_indices.push_back(static_cast<int>(block));
    }
  }

  const int roll_overs = SemWeekRollOvers();
  const int week = gps_week_number + roll_overs * 1024;
  const DateTime time = SemLocalTime(week, gps_time_of_applicability);

  std::vector<SemAlmanacRecord> records;
  for (const int block_index : record_block_indices) {
    // index = sum(numElementsPerBlock[1:idxRecordsToPopulate[i]]) + j
    // (Julia 1-базовые; idxRecordsToPopulate — индексы в numElementsPerBlock[2:end],
    // поэтому sum захватывает блоки до записываемого: [0..block_index-1]).
    int sum = 0;
    for (int block = 0; block < block_index; ++block) {
      sum += elements_per_block[static_cast<std::size_t>(block)];
    }
    SemAlmanacRecord record;
    record.time = time;
    record.gps_week_number = week;
    record.gps_time_of_applicability = gps_time_of_applicability;
    for (int j = 1; j <= kSemFieldCount; ++j) {
      const std::size_t token_index = static_cast<std::size_t>(sum + j - 1);
      if (token_index >= tokens.size()) {
        throw ScenarioError("Invalid SEM almanac record");
      }
      record.field_values.push_back(
          ParseDoubleOrThrow(tokens[token_index], kSemFieldNames[static_cast<std::size_t>(j - 1)]));
    }

    // recordsTable = recordsTable[PRNNumber .>= 1 .&& PRNNumber .<= 32, :]
    const double prn = record.field_values[0];
    if (!(prn >= 1.0 && prn <= 32.0)) {
      continue;
    }

    // _gps_almanac_from_sem: поля SEM с теми же именами, что у GpsAlmanac;
    // остальные поля альманаха — 0 (_SSC_ALMANAC_ZERO_FIELDS).
    GpsAlmanac almanac;
    almanac.eccentricity = record.field_values[3];
    almanac.inclination_offset = record.field_values[4];
    almanac.rate_of_right_ascension = record.field_values[5];
    almanac.sqrt_of_semi_major_axis = record.field_values[6];
    almanac.geographic_longitude_of_orbital_plane = record.field_values[7];
    almanac.argument_of_perigee = record.field_values[8];
    almanac.mean_anomaly = record.field_values[9];
    record.almanac = almanac;
    records.push_back(record);
  }

  return records;
}

// _check_ground_station_coordinates (so_satellite_scenario.jl):
// широта [-90, 90], долгота [-180, 180], высота конечна,
// MinElevationAngle [-90, 90] (градусы).
void CheckGroundStationCoordinates(double latitude, double longitude, double altitude,
                                   double min_elevation_angle) {
  if (!(std::isfinite(latitude) && -90.0 <= latitude && latitude <= 90.0)) {
    throw ScenarioError(std::string(kSscMsg) + "`Latitude` = " + FormatJuliaNumber(latitude) +
                        " must be in [-90, 90] degrees.");
  }
  if (!(std::isfinite(longitude) && -180.0 <= longitude && longitude <= 180.0)) {
    throw ScenarioError(std::string(kSscMsg) + "`Longitude` = " + FormatJuliaNumber(longitude) +
                        " must be in [-180, 180] degrees.");
  }
  if (!std::isfinite(altitude)) {
    throw ScenarioError(std::string(kSscMsg) + "`Altitude` = " + FormatJuliaNumber(altitude) +
                        " must be finite.");
  }
  if (!(std::isfinite(min_elevation_angle) && -90.0 <= min_elevation_angle &&
        min_elevation_angle <= 90.0)) {
    throw ScenarioError(std::string(kSscMsg) +
                        "`MinElevationAngle` = " + FormatJuliaNumber(min_elevation_angle) +
                        " must be in [-90, 90] degrees.");
  }
}

// _gimbal_parent: Satellite 1, GroundStation 2, Gimbal 4, Platform 7.
int GimbalParentType(int parent_type) {
  switch (parent_type) {
    case kSatellite:
    case kGroundStation:
    case kGimbal:
    case kPlatform:
      return parent_type;
    default:
      return 0;
  }
}

// _tle_is_deep_space: MeanMotion[rev/day] * 240 < 1440/225.
// TleFields.mean_motion — rad/min: rev/day = mean_motion * 60 / (2*pi).
bool TleIsDeepSpace(const TleFields& tle) {
  // Julia: _tle_is_deep_space(tle) = TLE.MeanMotion * 240 < 1440/225, где
  // TLE.MeanMotion = rev/day/240 (tleread.jl, usingDegrees) -> условие
  // эквивалентно rev/day < 1440/225. C++ mean_motion в rad/min =
  // rev/day * 2pi/1440 -> rev/day = mean_motion * 1440/(2pi).
  const double rev_per_day = tle.mean_motion * 1440.0 / (2.0 * M_PI);
  return rev_per_day < kSscDeepSpaceMeanMotion;
}

}  // namespace scenario
