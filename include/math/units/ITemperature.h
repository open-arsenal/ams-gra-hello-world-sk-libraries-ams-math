/// \file ITemperature.h
/// \brief Defines the abstract interface for temperature units.
/// This file contains the abstract interface for temperature units. It allows
/// conversion between Fahrenheit, Celsius and Kelvin.

#ifndef _I_TEMPERATURE_H_
#define _I_TEMPERATURE_H_

/// \namespace ams math utils
/// \brief A namespace for Government Reference Architecture Math Utilities.
namespace ams::util::math
{
	/// \class ITemperature
	/// \brief an interface class for Temperature units in Fahrenheit, Celsius and Kelvin.
	class ITemperature
	{
	public:
		virtual ~ITemperature() = default;

		/// \brief Returns the value of the current temperature in celsius.
		/// \return A double representing the temperature in celsius.
		virtual double valueCelsius() const = 0;

		/// \brief Returns the value of the current temperature in fahrenheit.
		/// \return A double representing the temperature in fahrenheit.
		virtual double valueFahrenheit() const = 0;

		/// \brief Returns the value of the current temperature in kelvin.
		/// \return A double representing the temperature in kelvin.
		virtual double valueKelvin() const = 0;
	};
} // namespace ams::util::math

#endif // _I_TEMPERATURE_H_
