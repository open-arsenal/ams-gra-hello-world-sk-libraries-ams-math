/// \file Constants.h
/// \brief A file containing constants.
/// This file contains common constants that may be useful when writing code.

#ifndef OLY_CONSTANTS_H
#define OLY_CONSTANTS_H

// C/C++ includes
#include <string_view>

/// \namespace ams math utils
/// \brief A namespace for Government Reference Architecture Math Utilities.
namespace ams::util::math::constants
{
	/// \namespace math
	/// \brief A namespace for math constants.

	// --------------------------------------------- ERROR MESSAGES ---------------------------------------------
	/// \brief Error message for index out of bounds
	constexpr std::string_view INDEX_OUT_OF_BOUNDS_MSG("Index is out of bounds.");

	/// \brief Error message for non-invertible matrix
	constexpr std::string_view MATRIX_NOT_INVERTIBLE_MSG("Provided matrix is not invertible.");

	/// \brief Error message for degenerate matrix
	constexpr std::string_view DEGENERATE_MATRIX_MSG("Provided matrix is degenerate");

	/// \brief Error message for non-symmetric matrix for LDU function
	constexpr std::string_view MATRIX_NOT_SYMMETRIC_MSG("Matrix must be symmetric for this particular LDU function.");

	/// \brief Error message for matrix with zero values for LDU function
	constexpr std::string_view ZERO_VALUES_IN_MATRIX_MSG("Matrix must not have zero values on the diagonal for this particular LDU function.");

	/// \brief Error message for non-positive semidefinite matrix for Cholesky decomposition
	constexpr std::string_view NON_POSITIVE_SEMIDEFINITE_MSG("Matrix must be positive semidefinite for Cholesky decomposition.");

	/// \brief Log message for invalid rotation matrix parameter
	constexpr std::string_view INVALID_ROTATION_MATRIX_MSG(
		"Invalid rotation matrix passed to CoordinateTransformUtils::eulerAngles; returning null pointer.");

	/// \brief Log message for no altitude provided
	constexpr std::string_view NO_ALTITUDE_MSG("No altitude provided. Assuming altitude of 0 meters.");

	/// \brief Log message for negative dimension
	constexpr std::string_view NEGATIVE_DIMENSION_MSG(" Negative dimension, returning zero area.");

	/// \brief Log message for imaginary area
	constexpr std::string_view IMAGINARY_AREA_MSG("Received an imaginary area, this should never happen. Area = 0");

	// --------------------------------------------- VECTOR LENGTHS ---------------------------------------------
	/// \brief constant for the length of a 3-dimensional vector
	constexpr int VECTOR_OF_LENGTH_3(3);

	/// \brief constant for the length of a 6-dimensional vector
	constexpr int VECTOR_OF_LENGTH_6(6);

	// --------------------------------------------- RATIOS ---------------------------------------------
	/// \brief constant to get tenth of a value
	constexpr double TENTH(0.1);

	/// \brief constant to halve a value
	constexpr double HALF(0.5);

	/// \brief constant to double a value
	constexpr double DOUBLE(2.0);

	// --------------------------------------------- ANGLES & CIRCLES ---------------------------------------------
	/// \brief constant factor to calculate the maximum radius
	constexpr double MAX_RADIUS_FACTOR(2.5);

	/// \brief The number of degrees in a circle
	constexpr double DEGREES_IN_CIRCLE(360.0);

	/// \brief pi
	constexpr double PI(3.1415926535897932384626433832795);

	/// \brief pi/2
	constexpr double PI_OVER_TWO(PI / 2);

	/// \brief pi/4
	constexpr double PI_OVER_FOUR(PI / 4);

	/// \brief 2*pi
	constexpr double TWO_PI(2 * PI);

	/// \brief 3*pi/2
	constexpr double THREE_PI_OVER_TWO(3 * PI_OVER_TWO);

	/// \brief 3*pi/4
	constexpr double THREE_PI_OVER_FOUR(3 * PI_OVER_FOUR);

	// --------------------------------------------- PRECISIONS, THRESHOLDS, TOLERANCES ---------------------------------------------
	/// \brief Very small number to represent aprox 0 for a real number
	constexpr double NEAR_ZERO(1.0E-30);

	/// \brief Small number to represent an arbitrary tolerance value
	constexpr double TOLERANCE(1.0E-10);

	/// \brief Threshold for stable asin value
	constexpr double STABLE_ASIN_THRESHOLD(0.296631678);

	/// \brief Maximum precision of a double
	constexpr double MAX_PRECISION(1.0E-14);

	// --------------------------------------------- UNIT CONVERSIONS ---------------------------------------------
	// ANGLE ---------------------------------------------
	/// \brief Convert degrees to radians
	constexpr double DEG_TO_RAD(PI / 180);

	/// \brief Conver radians to degrees
	constexpr double RAD_TO_DEG(1 / DEG_TO_RAD);

	// DISTANCE ---------------------------------------------
	/// \brief Convert feet to meters
	constexpr double FEET_TO_METERS(0.3048);

	/// \brief Convert meters to feet
	constexpr double METERS_TO_FEET(1.0 / FEET_TO_METERS);

	/// \brief Convert miles to meters
	constexpr double MILES_TO_METERS(1609.344);

	/// \brief Feet per nautical mile (ie, nautical miles to feet)
	constexpr double FEET_PER_NAUTICAL_MILE(6076.1155);

	/// \brief Feet per statute mile (ie, statute miles to feet)
	constexpr double FEET_PER_STATUTE_MILE(5280.0);

	/// \brief Feet per meter (ie, meters to feet, even though this is already defined?)
	constexpr double FEET_PER_METER(3.2808399);

	/// \brief Meters per nautical mile
	constexpr double METERS_PER_NAUTICAL_MILE(1852);

	/// \brief Meters to nautical mile (ie, nautical miles per meter)
	constexpr double METERS_TO_NAUTICAL_MILE(1 / METERS_PER_NAUTICAL_MILE);

	// SPEED ---------------------------------------------
	/// \brief Convert miles/hour to meters/second
	constexpr double MPH_TO_MPS(0.44704);

	/// \brief Convert nautical miles/hour to meters/second
	constexpr double NMPH_TO_MPH(1.15077945);

	/// \brief Feet/second to knots
	constexpr double KNOTS_TO_FPS(1.68780986);

	/// \brief Feet/second to knots
	constexpr double FPS_TO_KNOTS(1 / KNOTS_TO_FPS);

	/// \brief Knots to meters/second
	constexpr double KNOTS_TO_MPS(FEET_PER_NAUTICAL_MILE / 3600.00 / FEET_PER_METER);

	/// \brief meters/second to knots
	constexpr double MPS_TO_KNOTS(1.9438445);

	// MASS / WEIGHT ---------------------------------------------
	/// \brief Pounds to Kilograms
	constexpr double LBS_TO_KG(0.45359237);

	/// \brief Kilograms to Pounds
	constexpr double KG_TO_LBS(1 / (LBS_TO_KG));

	// TIME ---------------------------------------------
	/// \brief Milliseconds to Nanoseconds
	constexpr long long MILLISEC_TO_NANOSEC(1000000LL);

	/// \brief Nanoseconds to Milliseconds
	constexpr double NANOSEC_TO_MILLISEC(1.0 / MILLISEC_TO_NANOSEC);

	/// \brief Seconds to Nanoseconds
	constexpr long long SEC_TO_NANOSEC(1000000000LL);

	/// \brief Nanoseconds to Seconds
	constexpr double NANOSEC_TO_SEC(1.0 / SEC_TO_NANOSEC);

	/// \brief Seconds to Microseconds
	constexpr int SEC_TO_MICROSEC(1000000);

	/// \brief Microseconds to Seconds
	constexpr double MICROSEC_TO_SEC(1.0 / SEC_TO_MICROSEC);

	/// \brief Seconds to Milliseconds
	constexpr int SEC_TO_MILLISEC(1000);

	/// \brief Milliseconds to Seconds
	constexpr double MILLISEC_TO_SEC(1.0 / SEC_TO_MILLISEC);

	// TEMPERATURE ---------------------------------------------
	/// \brief Celsius per Fahrenheit
	constexpr double CELSIUS_PER_FAHRENHEIT(5.0 / 9.0);

	/// \brief Fahrenheit per Celsius
	constexpr double FAHRENHEIT_PER_CELSIUS(9.0 / 5.0);

	// --------------------------------------------- PHYSICAL CONSTANTS ---------------------------------------------
	/// \brief Earth's radius in meters (at equator?  average?)
	constexpr double EARTH_RADIUS_METERS(6366706.9942);

	/// \brief Earth's radius at the equator in nautical miles
	constexpr double EARTH_EQUATORIAL_RADIUS_N_MILES(3443.89);

	/// \brief Earth's radius at the poles in nautical miles
	constexpr double EARTH_POLAR_RADIUS_N_MILES(3432.34);

	/// \brief Acceleration due to gravity (presumably at sea level)
	constexpr double GRAVITY_METERS_PER_SECOND_PER_SECOND(9.80665); /// \brief FROM NIST

	/// \brief Acceleration due to gravity (presumably at sea level)
	constexpr double GRAVITY_NAUTICAL_MILES_PER_HOUR_PER_HOUR(68625.3693305); /// \brief FROM NIST

	/// \brief Speed of light in vacuum in meters/second
	constexpr double SPEED_OF_LIGHT_METERS_PER_SECOND(299792458.0);

	/// \brief 0 degrees Celcius in Kelvin
	constexpr double CELSIUS_ZERO_IN_KELVIN(273.15);

	/// \brief Water triple point in Kelvin
	constexpr double WATER_TRIPLE_POINT_IN_KELVIN(273.16);

	/// \brief 0 degrees Celcius in Fahrenheit
	constexpr double CELSIUS_ZERO_IN_FAHRENHEIT(32.0);

	/// \brief Absolute 0 in Fahrenheit
	constexpr double ABSOLUTE_ZERO_IN_FAHRENHEIT(-459.67);

	/// \brief Average wingspan of a bald eagle in meters according to wikipedia (1.8 - 2.3m)
	constexpr double WINGSPAN_OF_BALD_EAGLE(2.05);

	/// \brief Normal equatorial value for gravity.
	constexpr double EQUATORIAL_GRAVITY_VALUE(9.780327);

	/// \brief Free Air Correction (FAC) factor
	constexpr double FREE_AIR_CORRECTION_FACTOR(-3.086e-6);

	// --------------------------------------------- GEODETIC SYSTEMS ---------------------------------------------
	/// \brief GRS80 coefficient A for gravity calculation
	constexpr double GRS80_COEFFICIENT_A(0.0053024);

	/// \brief GRS80 coefficient B for gravity calculation
	constexpr double GRS80_COEFFICIENT_B(0.0000058);

	/// \brief WGS84 Earth radius in meters - source NMA TR8350.2
	constexpr double WGS84_ELLIPSOID_RADIUS_METERS(6378137.0);

	/// \brief WGS84 F inverse value - source NMA TR8350.2
	constexpr double WGS84_F_INVERSE(298.257223563);

	/// \brief WGS84 ellipsoid flattening value - source NMA TR8350.2
	constexpr double WGS84_FLATTENING(1.0 / WGS84_F_INVERSE);

	/// \brief Semi-major axis of the WGS 84 ellipsoid in meters.
	constexpr double WGS84_SEMI_MAJOR_METERS(6378137.0);

	/// \brief Semi-minor axis of the WGS 84 ellipsoid in meters.
	constexpr double WGS84_SEMI_MINOR_METERS(6356752.314245);

	/// \brief The first eccentricity value of the WGS 84 ellipsoid, squared.
	constexpr double WGS84_FIRST_ECCENTRICITY_SQUARED(6.69437999014E-3);

	/// \brief The second eccentricity value of the WGS 84 ellipsoid, squared.
	constexpr double WGS84_SECOND_ECCENTRICITY_SQUARED(6.73949674228E-3);

	/// \brief Unit prefixes
	/// @{
	constexpr double PICO = 1e-12;
	constexpr double NANO = 1e-9;
	constexpr double MICRO = 1e-6;
	constexpr double MILLI = 1e-3;
	constexpr double KILO = 1e3;
	constexpr double MEGA = 1e6;
	constexpr double GIGA = 1e9;
	constexpr double TERA = 1e12;

	constexpr double THZ = TERA;
	constexpr double GHZ = GIGA;
	constexpr double MHZ = MEGA;
	constexpr double KHZ = KILO;
	/// @}
} // namespace ams::util::math::constants

#endif
