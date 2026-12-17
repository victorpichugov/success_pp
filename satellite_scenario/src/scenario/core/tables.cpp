// Реализация Table / AsCoordTables — замена DataFrames в объёме, который
// использует SatelliteScenario (so_satellite_scenario.jl: _as_coord_tables).
#include "scenario/core/tables.h"

#include <algorithm>
#include <cmath>
#include <string>

#include "scenario/core/validation.h"

namespace scenario {

bool Table::HasColumn(const std::string& name) const {
  return ColumnIndex(name) >= 0;
}

int Table::ColumnIndex(const std::string& name) const {
  for (std::size_t i = 0; i < column_names_.size(); ++i) {
    if (column_names_[i] == name) {
      return static_cast<int>(i);
    }
  }
  return -1;
}

const std::vector<double>& Table::Column(const std::string& name) const {
  const int index = ColumnIndex(name);
  if (index < 0) {
    throw ScenarioError("Table has no column `" + name + "`");
  }
  return columns_[static_cast<std::size_t>(index)];
}

void Table::SetColumn(const std::string& name, const std::vector<double>& values) {
  const int index = ColumnIndex(name);
  if (index < 0) {
    AppendColumn(name, values);
    return;
  }
  columns_[static_cast<std::size_t>(index)] = values;
}

void Table::AppendColumn(const std::string& name, const std::vector<double>& values) {
  column_names_.push_back(name);
  columns_.push_back(values);
}

Table Table::Coordinates(const std::vector<DateTime>& time, const std::string& name,
                         const std::vector<double>& x, const std::vector<double>& y,
                         const std::vector<double>& z) {
  Table table(time, {name + "_X", name + "_Y", name + "_Z"}, {x, y, z});
  return table;
}

// _as_coord_tables: проверки + группировка колонок по 3.
std::vector<CoordGroup> AsCoordTables(const std::string& label, const Table& source,
                                      const std::vector<std::string>& columns) {
  const std::string label_with_suffix = label + "Table";

  if (source.nrow() == 0) {
    throw ScenarioError("satelliteScenario: `" + label_with_suffix + "` must be nonempty.");
  }

  std::vector<std::string> coordinate_names;
  for (const std::string& name : source.column_names()) {
    coordinate_names.push_back(name);
  }

  if (coordinate_names.empty() || coordinate_names.size() % columns.size() != 0) {
    std::string joined;
    for (std::size_t i = 0; i < coordinate_names.size(); ++i) {
      if (i != 0) {
        joined += ", ";
      }
      joined += coordinate_names[i];
    }
    throw ScenarioError("satelliteScenario: `" + label_with_suffix + "` must provide " +
                        std::to_string(columns.size()) +
                        " coordinate columns per asset; got: " + joined + ".");
  }

  const std::vector<DateTime>& times = source.time();
  if (!std::is_sorted(times.begin(), times.end())) {
    throw ScenarioError("satelliteScenario: `" + label_with_suffix +
                        ".Time` must be sorted.");
  }

  std::vector<CoordGroup> groups;
  const std::size_t num_groups = coordinate_names.size() / columns.size();
  for (std::size_t group = 0; group < num_groups; ++group) {
    Table result;
    result.time() = times;
    std::string group_name;
    for (std::size_t column = 0; column < columns.size(); ++column) {
      const std::string& source_column =
          coordinate_names[columns.size() * group + column];
      // Julia: names[group] = String(coordNames[N*(group-1)+1]) — имя первой
      // колонки группы.
      if (column == 0) {
        group_name = source_column;
      }
      const std::vector<double>& values = source.Column(source_column);
      for (const double value : values) {
        if (!std::isfinite(value)) {
          throw ScenarioError("satelliteScenario: `" + label_with_suffix + "." +
                              source_column + "` values must be finite.");
        }
      }
      result.AppendColumn(columns[column], values);
    }
    groups.push_back(CoordGroup{group_name, std::move(result)});
  }
  return groups;
}

}  // namespace scenario
