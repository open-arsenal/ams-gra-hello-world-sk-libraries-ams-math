/// \file UnitConversions.h
/// \brief A file containing conversion methods for units.
/// This file contains methods to convert from one unit to another.

#ifndef UNIT_CONVERSIONS_H_
#define UNIT_CONVERSIONS_H_

// C/C++ Includes
#include <chrono>

// Project Includes
#include <math/utilities/Constants.h>

/// \namespace ams math utils
/// \brief A namespace for Government Reference Architecture Math Utilities.
namespace ams::util::math
{
	/// \brief Convert degrees to radians.
	/// \param[in] deg The value in degrees.
	/// \return A double representing the value in radians.
	inline double DegToRad(double deg)
	{
		return deg * constants::DEG_TO_RAD; /* pi/180 */
	}

	/// \brief Convert radians to degrees.
	/// \param[in] rad The value in radians.
	/// \return A double representing the value in degrees.
	inline double RadToDeg(double rad)
	{
		return rad * constants::RAD_TO_DEG; /* 180/pi */
	}

	/// \brief Convert Kelvin to Fahrenheit
	/// \param[in] k Kelvin value
	/// \return A double representing the value in degrees.
	inline double kelvinToFahrenheit(double k)
	{
		return (k * constants::FAHRENHEIT_PER_CELSIUS) + constants::ABSOLUTE_ZERO_IN_FAHRENHEIT;
	}

	/// \brief Convert Kelvin to Celsius
	/// \param[in] k Kelvin value
	/// \return A double representing the value in celsius.
	inline double kelvinToCelsius(double k)
	{
		return k - constants::CELSIUS_ZERO_IN_KELVIN;
	}

	/// \brief Convert Celsius to Fahrenheit
	/// \param[in] c Celsius value
	/// \return A double representing the value in fahrenheit.
	inline double celsiusToFahrenheit(double c)
	{
		return (c * constants::FAHRENHEIT_PER_CELSIUS) + constants::CELSIUS_ZERO_IN_FAHRENHEIT;
	}

	/// \brief Convert Celsius to Kelvin
	/// \param[in] c Celsius value
	/// \return A double representing the value in kelvin.
	inline double celsiusToKelvin(double c)
	{
		return c + constants::CELSIUS_ZERO_IN_KELVIN;
	}

	/// \brief Convert Fahrenheit to Celsius
	/// \param[in] f Fahrenheit value
	/// \return A double representing the value in celsius.
	inline double fahrenheitToCelsius(double f)
	{
		return (f - constants::CELSIUS_ZERO_IN_FAHRENHEIT) / constants::FAHRENHEIT_PER_CELSIUS;
	}

	/// \brief Convert Fahrenheit to Kelvin
	/// \param[in] f Fahrenheit value
	/// \return A double representing the value in kelvin.
	inline double fahrenheitToKelvin(double f)
	{
		return (f - constants::ABSOLUTE_ZERO_IN_FAHRENHEIT) / constants::FAHRENHEIT_PER_CELSIUS;
	}

	/// \brief Converts a duration to a double of seconds
	/// \param[in] aDuration The duration to convert
	/// \return A double representing aDuration in seconds
	template <class Rep, class Period>
	inline double toSeconds(const std::chrono::duration<Rep, Period>& aDuration)
	{
		// First cast to nanoseconds, the highest resolution available, to avoid truncation
		return (std::chrono::duration_cast<std::chrono::nanoseconds>(aDuration)).count() / static_cast<double>(std::nano::den);
	}
} // namespace ams::util::math

#endif
