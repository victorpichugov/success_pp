// Замена DataFrames.DataFrame и TimeSeries.TimeSeries (src/core/propagators/
// timeSeries.jl) в объёме, который используется SatelliteScenario:
// таблица с колонкой `Time` и числовыми колонками X/Y/Z, Vx/Vy/Vz, qw/qx/qy/qz.
//
// Julia допускает произвольные имена колонок и группировку по 3 колонки на
// объект (_as_coord_tables); это сохранено: колонки упорядочены, группы
// формируются по порядку появления.
#ifndef SCENARIO_CORE_TABLES_H_
#define SCENARIO_CORE_TABLES_H_

#include <string>
#include <vector>

#include "scenario/core/linalg.h"
#include "scenario/core/time.h"

namespace scenario {

class Table {
 public:
  Table() = default;
  Table(const std::vector<DateTime>& time, const std::vector<std::string>& column_names,
        std::vector<std::vector<double>> columns)
      : time_(time), column_names_(column_names), columns_(std::move(columns)) {}

  const std::vector<DateTime>& time() const { return time_; }
  std::vector<DateTime>& time() { return time_; }
  const std::vector<std::string>& column_names() const { return column_names_; }
  const std::vector<std::vector<double>>& columns() const { return columns_; }
  std::vector<std::vector<double>>& columns() { return columns_; }

  bool empty() const { return time_.empty(); }
  std::size_t nrow() const { return time_.size(); }
  std::size_t ncol() const { return column_names_.size(); }

  bool HasColumn(const std::string& name) const;
  // Индекс колонки по имени, -1 если нет.
  int ColumnIndex(const std::string& name) const;
  const std::vector<double>& Column(const std::string& name) const;
  // Julia: table[!, :X] = values
  void SetColumn(const std::string& name, const std::vector<double>& values);
  void AppendColumn(const std::string& name, const std::vector<double>& values);

  // Таблица из трёх колонок X/Y/Z (результат группировки координат).
  static Table Coordinates(const std::vector<DateTime>& time, const std::string& name,
                           const std::vector<double>& x, const std::vector<double>& y,
                           const std::vector<double>& z);

 private:
  std::vector<DateTime> time_;
  std::vector<std::string> column_names_;
  std::vector<std::vector<double>> columns_;
};

// Результат _as_coord_tables: одна группа (три колонки) на объект.
struct CoordGroup {
  std::string name;  // имя первой колонки группы (Julia: names[group])
  Table table;       // Time + 3 колонки
};

// _as_coord_tables: проверка `Time`, непустоты, кратности 3 колонок,
// сортировки времени, конечности значений; группировка по 3 колонки.
// Бросает ScenarioError с текстом Julia.
std::vector<CoordGroup> AsCoordTables(const std::string& label, const Table& source,
                                      const std::vector<std::string>& columns);

// TimeSeries (timeSeries.jl): Time + Data (n x m).
struct TimeSeries {
  std::vector<DateTime> time;
  Matrix data;
};

}  // namespace scenario

#endif  // SCENARIO_CORE_TABLES_H_
