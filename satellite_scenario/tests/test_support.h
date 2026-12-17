// Общие помощники тестов: поиск каталога с данными, сравнения с допуском,
// проверка сообщений исключений.
//
// Данные (TLE/OMM/SEM fixtures) перенесены в tests/data из
// test/test_core/test_readers/test_readers_data и
// test/test_core/test_satellite_scenario/test_satellite_scenario_data.
#ifndef SCENARIO_TESTS_TEST_SUPPORT_H_
#define SCENARIO_TESTS_TEST_SUPPORT_H_

#include <cmath>
#include <cstdlib>
#include <filesystem>
#include <string>

#include "scenario/core/linalg.h"

namespace test_support {

// Каталог с файлами данных: переменная окружения SCENARIO_TEST_DATA, иначе
// каталог data рядом с исходным файлом теста, иначе ./tests/data.
inline std::string DataPath(const std::string& file_name) {
  const char* env = std::getenv("SCENARIO_TEST_DATA");
  if (env != nullptr) {
    const std::filesystem::path candidate = std::filesystem::path(env) / file_name;
    if (std::filesystem::exists(candidate)) {
      return candidate.string();
    }
  }
  const std::filesystem::path here = std::filesystem::path(__FILE__).parent_path();
  for (const std::filesystem::path& candidate :
       {here / "data", here / "tests" / "data", std::filesystem::path("tests/data") /
                                                     file_name}) {
    const std::filesystem::path full = candidate.filename() == file_name
                                           ? candidate
                                           : candidate / file_name;
    if (std::filesystem::exists(full)) {
      return full.string();
    }
  }
  return (here / "data" / file_name).string();
}

// Julia `a ≈ b`: isapprox по умолчанию (rtol = sqrt(eps)).
inline bool NearRelative(double a, double b, double rtol = 1.4901161215329497e-8,
                         double atol = 0.0) {
  if (std::isnan(a) || std::isnan(b)) {
    return false;
  }
  return std::fabs(a - b) <= atol + rtol * std::fabs(b);
}

// Rgb{{r, g, b}} в макросах gtest ломается на запятых, поэтому — функция.
inline scenario::Rgb RgbOf(double red, double green, double blue) {
  return scenario::Rgb{{red, green, blue}};
}

inline double Norm(const scenario::Vec3& v) {
  return std::sqrt(v.x * v.x + v.y * v.y + v.z * v.z);
}

inline double ColumnNorm(const scenario::Matrix& m, std::size_t column) {
  const double x = m.at(0, column);
  const double y = m.at(1, column);
  const double z = m.at(2, column);
  return std::sqrt(x * x + y * y + z * z);
}

}  // namespace test_support

// Проверка выброса ScenarioError с подстрокой в сообщении.
#define EXPECT_THROW_MESSAGE(STATEMENT, SUBSTRING)                             \
  do {                                                                         \
    bool thrown = false;                                                       \
    std::string what_text;                                                     \
    try {                                                                      \
      (void)(STATEMENT);                                                       \
    } catch (const scenario::ScenarioError& error) {                           \
      thrown = true;                                                           \
      what_text = error.what();                                                \
    } catch (const std::exception& error) {                                    \
      thrown = true;                                                           \
      what_text = error.what();                                                \
    }                                                                          \
    EXPECT_TRUE(thrown) << #STATEMENT << " не бросил исключение";              \
    if (thrown) {                                                              \
      EXPECT_NE(what_text.find(SUBSTRING), std::string::npos)                  \
          << "сообщение: " << what_text << "\nожидалось: " << SUBSTRING;       \
    }                                                                          \
  } while (false)

#endif  // SCENARIO_TESTS_TEST_SUPPORT_H_
