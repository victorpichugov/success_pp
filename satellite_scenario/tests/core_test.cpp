// Тесты базовых модулей переноса: время, формат чисел, валидация, цвета,
// таблицы, геодезия, преобразования координат.
//
// Соответствие Julia: test/test_core/test_transform/*, test_readers (парсинг
// чисел), тексты сообщений из src/utils/validation_macro/*.jl.
#include <cmath>
#include <string>
#include <vector>

#include "gtest/gtest.h"

#include "scenario/core/color.h"
#include "scenario/core/constants.h"
#include "scenario/core/format.h"
#include "scenario/core/geodesy.h"
#include "scenario/core/linalg.h"
#include "scenario/core/tables.h"
#include "scenario/core/time.h"
#include "scenario/core/transform.h"
#include "scenario/core/validation.h"

#include "test_support.h"

namespace scenario {
namespace {

using test_support::NearRelative;
using test_support::RgbOf;

constexpr double kDeg2Rad = M_PI / 180.0;

// ============ time.h: DateTime / JulianDate ============

TEST(CoreTime, ConstructionAndFields) {
  const DateTime dt(2024, 1, 1, 1, 2, 3, 500);
  EXPECT_EQ(dt.Year(), 2024);
  EXPECT_EQ(dt.Month(), 1);
  EXPECT_EQ(dt.Day(), 1);
  EXPECT_EQ(dt.Hours(), 1);
  EXPECT_EQ(dt.Minutes(), 2);
  EXPECT_EQ(dt.Seconds(), 3);
  EXPECT_EQ(dt.MillisecondsPart(), 500);
  EXPECT_EQ(DateTime(2020, 6, 2).ToString(), "2020-06-02T00:00:00");
  EXPECT_EQ(dt.ToString(), "2024-01-01T01:02:03.500");
}

TEST(CoreTime, ComparisonsAndDeltas) {
  const DateTime start(2024, 1, 1);
  const DateTime stop(2024, 1, 1, 1);
  EXPECT_LT(start, stop);
  EXPECT_EQ(stop - start, Minutes(60));
  EXPECT_EQ(start - Seconds(1), DateTime(2023, 12, 31, 23, 59, 59));
  EXPECT_EQ(Seconds(60), 60000);
  EXPECT_EQ(Minutes(10), 600000);
  EXPECT_EQ(SecondsToMs(60.5), 60500);
  EXPECT_EQ(SecondsToMs(1.0 / 3.0), 333);
}

TEST(CoreTime, JulianDate) {
  // julianvalue(DateTime(2024, 1, 1)) = 2460310.5
  EXPECT_NEAR(JulianDate(2024, 1, 1, 0), 2460310.5, 1e-9);
  // J2000.0: 2000-01-01T12:00 = 2451545.0
  EXPECT_NEAR(JulianDate(2000, 1, 1, 43200000), 2451545.0, 1e-9);
  EXPECT_NEAR(DateTime(2024, 1, 1).JulianDateValue(), 2460310.5, 1e-9);
  EXPECT_NEAR(DateTime(2024, 1, 1, 12).JulianDateValue(), 2460311.0, 1e-9);
}

// ============ format.h: формат Float64 как в Julia ============

TEST(FormatJuliaNumber, PositionsAndExponentials) {
  // Julia: print(1.0) == "1.0", print(0.0001) == "0.0001",
  // print(1e-5) == "1.0e-5", print(1e6) == "1.0e6".
  EXPECT_EQ(FormatJuliaNumber(1.0), "1.0");
  EXPECT_EQ(FormatJuliaNumber(0.5), "0.5");
  EXPECT_EQ(FormatJuliaNumber(-3.0), "-3.0");
  EXPECT_EQ(FormatJuliaNumber(31.0), "31.0");
  EXPECT_EQ(FormatJuliaNumber(0.0001), "0.0001");
  EXPECT_EQ(FormatJuliaNumber(1e-5), "1.0e-5");
  EXPECT_EQ(FormatJuliaNumber(123456.0), "123456.0");
  EXPECT_EQ(FormatJuliaNumber(1e6), "1.0e6");
  EXPECT_EQ(FormatJuliaNumber(2.220446049250313e-16), "2.220446049250313e-16");
  EXPECT_EQ(FormatJuliaNumber(std::nan("")), "NaN");
  EXPECT_EQ(FormatJuliaNumber(kInfinity), "Inf");
  EXPECT_EQ(FormatJuliaNumber(-kInfinity), "-Inf");
}

// ============ validation.h: тексты сообщений ============

TEST(Validation, PositiveAndNonNegative) {
  EXPECT_THROW_MESSAGE(CheckPositive("x", 0.0),
                       "`x`: Variable `x` must be positive. Received: 0.0");
  EXPECT_THROW_MESSAGE(CheckPositive("x", -1.0), "Received: -1.0");
  EXPECT_NO_THROW(CheckPositive("x", 1.0));
  EXPECT_THROW_MESSAGE(CheckNonNegative("y", -1.0),
                       "`y`: Variable `y` must be non-negative. Received: -1.0");
  EXPECT_NO_THROW(CheckNonNegative("y", 0.0));
}

TEST(Validation, SatelliteRangeAndBetween) {
  // Julia: "`MarkerSize` = 31.0 must be in [2.220446049250313e-16, 30]."
  EXPECT_THROW_MESSAGE(
      CheckSatelliteRange("MarkerSize", 31.0, 2.220446049250313e-16, 30.0,
                          "2.220446049250313e-16", "30"),
      "`MarkerSize` = 31.0 must be in [2.220446049250313e-16, 30].");
  EXPECT_NO_THROW(CheckSatelliteRange("MarkerSize", 30.0, 2.220446049250313e-16, 30.0,
                                      "2.220446049250313e-16", "30"));
  EXPECT_THROW_MESSAGE(CheckSatelliteRange("x", std::nan(""), 0.0, 1.0, "0", "1"),
                       "must be in [0, 1].");
  // between.jl, скалярный режим.
  EXPECT_THROW_MESSAGE(CheckBetweenScalar("Latitude", 95.0, -90.0, 90.0, "-90", "90"),
                       "`Latitude`: Variable `Latitude` must be between -90 and 90. "
                       "Received: 95.0");
  EXPECT_THROW_MESSAGE(CheckBetweenAll("MarkerColor", {1.0, 2.0, 0.0}, 0.0, 1.0, "0", "1"),
                       "`MarkerColor`: Element `MarkerColor` must be between 0 and 1.");
}

TEST(Validation, VectorsFiniteIncreasing) {
  EXPECT_THROW_MESSAGE(CheckVector3("PointingCoordinates", {1.0, 2.0}),
                       "`PointingCoordinates` must be a three-element vector, got 2.");
  EXPECT_THROW_MESSAGE(CheckVector3("p", {1.0, kInfinity, 3.0}),
                       "`p` values must be finite.");
  const Vec3 point = CheckVector3("p", {1.0, 2.0, 3.0});
  EXPECT_EQ(point, Vec3(1.0, 2.0, 3.0));

  EXPECT_THROW_MESSAGE(CheckAllFinite("X", std::vector<double>{1.0, std::nan("")}),
                       "`X` values must be finite.");
  EXPECT_THROW_MESSAGE(CheckStrictlyIncreasing("Time", {1.0, 1.0, 2.0}),
                       "not strictly increasing");
  EXPECT_NO_THROW(CheckStrictlyIncreasing("Time", {1.0, 2.0, 3.0}));
}

// ============ color.h: имена и HEX (so_groundstation.jl / so_satellite.jl) ============

TEST(Color, NamesAndHex) {
  const Rgb red = ParseColor("red");
  EXPECT_EQ(red, RgbOf(1, 0, 0));
  EXPECT_EQ(ParseColor("r"), red);
  EXPECT_EQ(ParseColor("G"), RgbOf(0, 1, 0));
  EXPECT_EQ(ParseColor("blue"), RgbOf(0, 0, 1));
  EXPECT_EQ(ParseColor("cyan"), RgbOf(0, 1, 1));
  EXPECT_EQ(ParseColor("magenta"), RgbOf(1, 0, 1));
  EXPECT_EQ(ParseColor("yellow"), RgbOf(1, 1, 0));
  EXPECT_EQ(ParseColor("black"), RgbOf(0, 0, 0));
  EXPECT_EQ(ParseColor("white"), RgbOf(1, 1, 1));
  EXPECT_EQ(ParseColor("#FF0000"), RgbOf(1, 0, 0));
  // Julia: #F80 -> [1, 0x88/255, 0].
  const Rgb orange = ParseColor("#F80");
  EXPECT_NEAR(orange[0], 1.0, 1e-15);
  EXPECT_NEAR(orange[1], 0.5333333333333333, 1e-15);
  EXPECT_NEAR(orange[2], 0.0, 1e-15);
  const Rgb blue6 = ParseColor("#0072BD");
  EXPECT_NEAR(blue6[0], 0.0, 1e-15);
  EXPECT_NEAR(blue6[1], 0.447058823529412, 1e-15);
  EXPECT_NEAR(blue6[2], 0.741176470588235, 1e-15);
}

TEST(Color, InvalidValues) {
  EXPECT_THROW_MESSAGE(ParseColor("#12345"),
                       "Invalid HEX color format: \"#12345\". Use 3 or 6 hexadecimal "
                       "digits, e.g. \"#F80\" or \"#FF8800\"");
  EXPECT_THROW_MESSAGE(ParseColor("#GG0000"), "Invalid HEX color format");
  EXPECT_THROW_MESSAGE(ParseColor("banana"),
                       "Invalid color: \"banana\". Use a color name");
  EXPECT_THROW_MESSAGE(CheckColor("MarkerColor", RgbOf(1.0, 2.0, 0.0)),
                       "`MarkerColor`: Element `MarkerColor` must be between 0 and 1.");
  EXPECT_NO_THROW(CheckColor("MarkerColor", RgbOf(0.0, 0.5, 1.0)));
}

// ============ tables.h: Table / AsCoordTables (_as_coord_tables) ============

TEST(Tables, Columns) {
  const std::vector<DateTime> time = {DateTime(2024, 1, 1), DateTime(2024, 1, 1, 0, 1)};
  Table table(time, {"X", "Y"}, {{1.0, 2.0}, {3.0, 4.0}});
  EXPECT_TRUE(table.HasColumn("X"));
  EXPECT_EQ(table.ColumnIndex("Y"), 1);
  EXPECT_EQ(table.ColumnIndex("Z"), -1);
  EXPECT_EQ(table.Column("X"), (std::vector<double>{1.0, 2.0}));
  table.AppendColumn("Z", {5.0, 6.0});
  EXPECT_EQ(table.ncol(), 3u);
  table.SetColumn("X", {9.0, 8.0});
  EXPECT_EQ(table.Column("X"), (std::vector<double>{9.0, 8.0}));
}

TEST(Tables, AsCoordTables) {
  const std::vector<DateTime> time = {DateTime(2024, 1, 1), DateTime(2024, 1, 1, 0, 1)};
  Table table(time, {"X1", "Y1", "Z1", "X2", "Y2", "Z2"},
              {{1.0, 2.0}, {3.0, 4.0}, {5.0, 6.0}, {7.0, 8.0}, {9.0, 10.0},
               {11.0, 12.0}});
  // Julia: _as_coord_tables(table, [:X, :Y, :Z]) — колонки результата X/Y/Z,
  // имя группы — имя первой колонки исходной таблицы.
  const std::vector<CoordGroup> groups = AsCoordTables("Position", table, {"X", "Y", "Z"});
  ASSERT_EQ(groups.size(), 2u);
  EXPECT_EQ(groups[0].name, "X1");
  EXPECT_EQ(groups[1].name, "X2");
  EXPECT_EQ(groups[1].table.Column("X"), (std::vector<double>{7.0, 8.0}));

  EXPECT_THROW_MESSAGE(AsCoordTables("Position", Table(), {"X", "Y", "Z"}),
                       "satelliteScenario: `PositionTable` must be nonempty.");
  Table bad(time, {"X", "Y"}, {{1.0, 2.0}, {3.0, 4.0}});
  EXPECT_THROW_MESSAGE(AsCoordTables("Position", bad, {"X", "Y", "Z"}),
                       "satelliteScenario: `PositionTable` must provide 3 coordinate "
                       "columns per asset; got: X, Y.");
  Table not_finite(time, {"X", "Y", "Z"}, {{1.0, std::nan("")}, {3.0, 4.0}, {5.0, 6.0}});
  EXPECT_THROW_MESSAGE(AsCoordTables("Position", not_finite, {"X", "Y", "Z"}),
                       "satelliteScenario: `PositionTable.X` values must be finite.");
  Table unsorted({DateTime(2024, 1, 1, 0, 1), DateTime(2024, 1, 1)}, {"X", "Y", "Z"},
                 {{1.0, 2.0}, {3.0, 4.0}, {5.0, 6.0}});
  EXPECT_THROW_MESSAGE(AsCoordTables("Position", unsorted, {"X", "Y", "Z"}),
                       "satelliteScenario: `PositionTable.Time` must be sorted.");
}

// ============ geodesy.h ============

TEST(Geodesy, GeographicToITRF) {
  const Vec3 equator = GeographicToITRF(Vec3(0.0, 0.0, 0.0));
  EXPECT_NEAR(equator.x, 6378137.0, 1e-9);
  EXPECT_NEAR(equator.y, 0.0, 1e-9);
  EXPECT_NEAR(equator.z, 0.0, 1e-9);

  const Vec3 pole = GeographicToITRF(Vec3(kDeg2Rad * 90.0, 0.0, 0.0));
  EXPECT_NEAR(pole.x, 0.0, 1e-6);
  EXPECT_NEAR(pole.y, 0.0, 1e-6);
  EXPECT_NEAR(pole.z, 6356752.314245179, 1e-6);

  // Обратное преобразование использует другой eccentricity (transform.jl:
  // _EarthEccentricity = 0.081819221456 против f = 1/298.257223563 в
  // geographic2itrf.jl), как в Julia: обратный ход даёт высоту с погрешностью
  // ~7 мм. Широта — бисекция с tol 1e-15: ~1e-8 рад.
  const Vec3 geo(kDeg2Rad * 42.3001, kDeg2Rad * -71.3504, 120.0);
  const Vec3 round_trip = ITRFToGeographic(GeographicToITRF(geo));
  EXPECT_NEAR(round_trip.x, geo.x, 1e-8);
  EXPECT_NEAR(round_trip.y, geo.y, 1e-12);
  EXPECT_NEAR(round_trip.z, geo.z, 1e-2);
}

TEST(Geodesy, NedTransformAndWrap) {
  const Vec3 geo(kDeg2Rad * 55.75, kDeg2Rad * 37.62, 0.0);
  const Dcm ned = ITRFToNEDTransform(geo);
  const Dcm identity = Dcm::Identity();
  const Dcm product = ned * ned.Transposed();
  for (int i = 0; i < 9; ++i) {
    EXPECT_NEAR(product.m[static_cast<std::size_t>(i)],
                identity.m[static_cast<std::size_t>(i)], 1e-12);
  }
  // Третья строка itrf2nedTransform — «вниз» (itrf2nedTransform.jl:
  // [-cl*c_phi, -sl*c_phi, -s_phi]), поэтому геодезическая «вертикаль» переходит
  // в (0, 0, -1).
  const Vec3 up(std::cos(geo.y) * std::cos(geo.x), std::sin(geo.y) * std::cos(geo.x),
                std::sin(geo.x));
  const Vec3 down = ned * up;
  EXPECT_NEAR(down.x, 0.0, 1e-12);
  EXPECT_NEAR(down.y, 0.0, 1e-12);
  EXPECT_NEAR(down.z, -1.0, 1e-12);

  EXPECT_NEAR(WrapLongitude180(370.0), 10.0, 1e-12);
  EXPECT_NEAR(WrapLongitude180(-190.0), 170.0, 1e-12);
  // wraplongitude.jl: условие `value > maxLon`, граница 180 остаётся 180.
  EXPECT_NEAR(WrapLongitude180(180.0), 180.0, 1e-12);
  EXPECT_NEAR(WrapLongitude180(180.0001), -179.9999, 1e-9);
  EXPECT_FALSE(WrapLongitude(10.0, 180.0).wrapped);
  EXPECT_TRUE(WrapLongitude(370.0, 180.0).wrapped);
  // maxLon = 2pi: диапазон [0, 2pi).
  EXPECT_NEAR(WrapLongitude(2 * M_PI + 1.0, 2 * M_PI).value, 1.0, 1e-12);
}

// ============ transform.h: ITRF <-> GCRF ============
//
// ЗАМЕТКА о переносе: в C++ нет таблицы aeroCIP2006 (бинарный JLD2), поэтому
// используется только полином IAU2006; периодические члены нутации (~1e-7 rad)
// отсутствуют. Проверки ниже аналитические и не зависят от таблицы.
namespace {

// Полином IAU2006 для X (микроугловые секунды) — независимая запись формулы.
double CipXPoly(double t) {
  return -16617.0 + 2004191898.0 * t - 429782.9 * t * t - 198618.34 * t * t * t +
         7.578 * std::pow(t, 4) + 5.9285 * std::pow(t, 5);
}

double CipYPoly(double t) {
  return -6951.0 - 25896.0 * t - 22407274.7 * t * t + 1900.59 * std::pow(t, 3) +
         1112.526 * std::pow(t, 4);
}

double Mod360(double value) {
  const double result = std::fmod(value, 360.0);
  return result < 0.0 ? result + 360.0 : result;
}

double ExpectedCip(double microarcsec_poly) {
  const double degrees = Mod360(microarcsec_poly * 1e-6 / 3600.0);
  double radians = degrees * kDeg2Rad;
  if (radians > M_PI) {
    radians -= 2.0 * M_PI;
  }
  return radians;
}

}  // namespace

TEST(Transform, EmptyTablesAnalyticPn) {
  const CipTables tables = CipTables::Empty();
  const RotationTriple triple = ItrfToGCRFTransform(DateTime(2024, 1, 1), 0.0, tables);

  const double t = (2460310.5 - 2451545.0) / 36525.0;
  const double expected_x = ExpectedCip(CipXPoly(t));
  const double expected_y = ExpectedCip(CipYPoly(t));

  // Регрессия исправленного бага: Mod(...) применялся к радианам, из-за чего
  // X/Y (и DCM) давали значения ~353 rad и NaN в histories.
  // Третья колонка tirf2gcrf = pn * R(-ERA) * itrf2tirf не зависит от ERA и s':
  // это третья колонка pn = (x, y, 1 - a*(x^2 + y^2)).
  EXPECT_NEAR(triple.tirf2gcrf.at(0, 2), expected_x, 2e-6);
  EXPECT_NEAR(triple.tirf2gcrf.at(1, 2), expected_y, 2e-6);
  const double radius_sq = expected_x * expected_x + expected_y * expected_y;
  const double d = std::atan(std::sqrt(radius_sq / (1.0 - radius_sq)));
  const double a = 1.0 / (1.0 + std::cos(d));
  EXPECT_NEAR(triple.tirf2gcrf.at(2, 2), 1.0 - a * radius_sq, 1e-12);
  for (int i = 0; i < 9; ++i) {
    const double value = triple.itrf2gcrf.m[static_cast<std::size_t>(i)];
    ASSERT_TRUE(std::isfinite(value)) << "элемент DCM не конечен";
    EXPECT_LE(std::fabs(value), 1.0 + 1e-12);
  }

  // itrf2tirf — чистый поворот вокруг Z на -s' (s' ~ 5e-11 rad).
  const Dcm& itrf2tirf = triple.itrf2tirf;
  EXPECT_NEAR(itrf2tirf.at(2, 2), 1.0, 1e-15);
  EXPECT_NEAR(itrf2tirf.at(0, 2), 0.0, 1e-15);
  EXPECT_NEAR(itrf2tirf.at(2, 0), 0.0, 1e-15);
  EXPECT_LT(std::fabs(itrf2tirf.at(0, 1)), 1e-9);

  // itrf2gcrf = pn * R(-ERA) * itrf2tirf.
  const Dcm product = triple.tirf2gcrf * triple.itrf2tirf;
  for (int i = 0; i < 9; ++i) {
    EXPECT_NEAR(product.m[static_cast<std::size_t>(i)],
                triple.itrf2gcrf.m[static_cast<std::size_t>(i)], 1e-15);
  }

  // Ортогональность и ориентация.
  const Dcm gram = triple.itrf2gcrf * triple.itrf2gcrf.Transposed();
  const Dcm identity = Dcm::Identity();
  for (int i = 0; i < 9; ++i) {
    EXPECT_NEAR(gram.m[static_cast<std::size_t>(i)],
                identity.m[static_cast<std::size_t>(i)], 1e-12);
  }
  const Vec3 radius(7000e3, 0.0, 0.0);
  EXPECT_NEAR(Norm(triple.itrf2gcrf * radius), 7000e3, 1e-6);
}

TEST(Transform, HistoryMatchesScalar) {
  const std::vector<DateTime> times = {DateTime(2024, 1, 1), DateTime(2024, 1, 1, 0, 1),
                                       DateTime(2024, 1, 1, 0, 2)};
  const CipTables tables = CipTables::Empty();
  const RotationHistories histories = ItrfToGCRFTransformHistory(times, 0.0, tables);
  ASSERT_EQ(histories.itrf2gcrf.size(), 3u);
  const RotationTriple single = ItrfToGCRFTransform(times[1], 0.0, tables);
  EXPECT_EQ(histories.itrf2gcrf.At(1), single.itrf2gcrf);
  EXPECT_EQ(histories.itrf2tirf.At(1), single.itrf2tirf);
  EXPECT_EQ(histories.tirf2gcrf.At(1), single.tirf2gcrf);

  // omegaITRF = itrf2tirf' * [0; 0; omega] (calculateGroundStationStateHistory.jl).
  const Matrix omega = ComputeOmegaITRFHistory(histories.itrf2tirf);
  ASSERT_EQ(omega.cols(), 3u);
  EXPECT_NEAR(Norm(Vec3(omega.at(0, 0), omega.at(1, 0), omega.at(2, 0))),
              kEarthAngularVelocity, 1e-15);
}

TEST(Transform, TemeToITRFAndRoundTrip) {
  const Vec3 teme(7000e3, 1000e3, -2000e3);
  const Vec3 itrf = TemeToITRF(teme, 2460310.5);
  EXPECT_NEAR(Norm(itrf), Norm(teme), 1e-6);

  const CipTables tables = CipTables::Empty();
  const RotationTriple triple = ItrfToGCRFTransform(DateTime(2024, 1, 1), 0.0, tables);
  const Vec3 gcrf = triple.itrf2gcrf * itrf;
  EXPECT_NEAR(Norm(gcrf), Norm(teme), 1e-6);
  const Vec3 back = triple.itrf2gcrf.Transposed() * gcrf;
  EXPECT_NEAR(back.x, itrf.x, 1e-6);
  EXPECT_NEAR(back.y, itrf.y, 1e-6);
  EXPECT_NEAR(back.z, itrf.z, 1e-6);
}

}  // namespace
}  // namespace scenario
