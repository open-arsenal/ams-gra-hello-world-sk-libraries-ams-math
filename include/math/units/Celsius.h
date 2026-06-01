/// \file Celsius.h
/// \brief Defines the interface for Celsius.
/// This file contains the interface for Celsius. It allows
/// conversion between Fahrenheit, Celsius and Kelvin.

#ifndef _CELSIUS_H_
#define _CELSIUS_H_

// Project Includes
#include <math/units/ITemperature.h>
#include <math/units/UnitConversions.h>
#include <math/utilities/Constants.h>
#include <math/utilities/MathUtils.h>

/// \namespace ams math utils
/// \brief A namespace for Government Reference Architecture Math Utilities.
namespace ams::util::math
{
	/// \class Celsius
	/// \brief a class for tempature related operations for the Celsius scale
	class Celsius : public ITemperature
	{
	public:
		/// \brief Double constructor
		/// \remark input must already be in degrees.
		/// \param[in] c The temperature value as a double.
		explicit Celsius(double c = 0) : mValue(c)
		{
		}

		/// \brief ITemperature constructor
		/// \param[in] rhs The temperature value as an ITemperature.
		explicit Celsius(const ITemperature& rhs) : mValue(rhs.valueCelsius())
		{
		}

		/// \brief Returns the value of the current temperature in fahrenheit.
		/// \return A double representing the temperature in fahrenheit.
		double valueFahrenheit() const override
		{
			return celsiusToFahrenheit(mValue);
		}

		/// \brief Returns the value of the current temperature in celsius.
		/// \return A double representing the temperature in celsius.
		double valueCelsius() const override
		{
			return mValue;
		}

		/// \brief Returns the value of the current temperature in kelvin.
		/// \return A double representing the temperature in kelvin.
		double valueKelvin() const override
		{
			return celsiusToKelvin(mValue);
		}

		/// \brief Operator equals for Celsius and double.
		/// \param[in] aOther The double that will be set.
		/// \return This as a Celsius object.
		Celsius& operator=(const double& aOther)
		{
			mValue = aOther;
			return *this;
		}

		/// \brief Operator equals for Celsius and ITemperature.
		/// \param[in] aOther The ITemperature that will be set.
		/// \return This as a Celsius object.
		Celsius& operator=(const ITemperature& aOther)
		{
			mValue = aOther.valueCelsius();
			return *this;
		}

		/// \brief Positive operator for Celsius.
		/// \return This as a Celsius object.
		const Celsius& operator+() const
		{
			return *this;
		}

		/// \brief Negative operator for Celsius.
		/// \return This as a Celsius object.
		Celsius operator-() const
		{
			return Celsius(-mValue);
		}

		/// \brief Addition operator for Celsius and ITemperature.
		/// \param[in] aOther The ITemperature that will be added.
		/// \return The result as a Celsius object.
		Celsius operator+(const ITemperature& aOther) const
		{
			return Celsius(mValue + aOther.valueCelsius());
		}

		/// \brief Addition equals operator for Celsius and ITemperature.
		/// \param[in] aOther The ITemperature that will be added.
		/// \return This as a Celsius object.
		Celsius& operator+=(const ITemperature& aOther)
		{
			mValue += aOther.valueCelsius();
			return *this;
		}

		/// \brief Subtraction operator for Celsius and ITemperature.
		/// \param[in] aOther The ITemperature that will be subtracted.
		/// \return The result as a Celsius object.
		Celsius operator-(const ITemperature& aOther) const
		{
			return Celsius(mValue - aOther.valueCelsius());
		}

		/// \brief Subtraction equals operator for Celsius and ITemperature.
		/// \param[in] aOther The ITemperature that will be subtracted.
		/// \return This as a Celsius object.
		Celsius& operator-=(const ITemperature& aOther)
		{
			mValue -= aOther.valueCelsius();
			return *this;
		}

		/// \brief Multiplication operator for Celsius and double.
		/// \param[in] aOther The double that will be multiplied.
		/// \return The result as a Celsius object.
		Celsius operator*(double aOther) const
		{
			return Celsius(mValue * aOther);
		}

		/// \brief Multiplication operator for Celsius and ITemperature.
		/// \param[in] aOther The ITemperature that will be multiplied.
		/// \return This as a Celsius object.
		Celsius operator*(const ITemperature& aOther) const
		{
			return Celsius(mValue * aOther.valueCelsius());
		}

		/// \brief Multiplication equals operator for Celsius and double.
		/// \param[in] aOther The double that will be multiplied.
		/// \return This as a Celsius object.
		Celsius& operator*=(double aOther)
		{
			mValue *= aOther;
			return *this;
		}

		/// \brief Multiplication equals operator for Celsius and ITemperature.
		/// \param[in] aOther The ITemperature that will be multiplied.
		/// \return This as a Celsius object.
		Celsius& operator*=(const ITemperature& aOther)
		{
			mValue *= aOther.valueCelsius();
			return *this;
		}

		/// \brief Division operator for Celsius and double.
		/// \param[in] aOther The double that will be divided.
		/// \return The result as a Celsius object.
		Celsius operator/(double aOther) const
		{
			return Celsius(mValue / aOther);
		}

		/// \brief Division operator for Celsius and ITemperature.
		/// \param[in] aOther The ITemperature that will be divided.
		/// \return This as a Celsius object.
		Celsius operator/(const ITemperature& aOther) const
		{
			return Celsius(mValue / aOther.valueCelsius());
		}

		/// \brief Division equals operator for Celsius and double.
		/// \param[in] aOther The double that will be divided.
		/// \return This as a Celsius object.
		Celsius& operator/=(double aOther)
		{
			mValue /= aOther;
			return *this;
		}

		/// \brief Division equals operator for Celsius and ITemperature.
		/// \param[in] aOther The ITemperature that will be divided.
		/// \return This as a Celsius object.
		Celsius& operator/=(const ITemperature& aOther)
		{
			mValue /= aOther.valueCelsius();
			return *this;
		}

		/// \brief Less than operator for Celsius and ITemperature.
		/// \param[in] aOther The ITemperature that will be compared.
		/// \return True if this is less than aOther.
		bool operator<(const ITemperature& aOther) const
		{
			return mValue < aOther.valueCelsius();
		}

		/// \brief Less than or equal to operator for Celsius and ITemperature.
		/// \param[in] aOther The ITemperature that will be compared.
		/// \return True if this is less than or equal to aOther.
		bool operator<=(const ITemperature& aOther) const
		{
			return mValue <= aOther.valueCelsius();
		}

		/// \brief Equality function for Celsius and ITemperature.
		/// \param[in] aOther The ITemperature that will be compared.
		/// \return True if this is equal to aOther.
		[[nodiscard]] bool equals(const ITemperature& aOther) const
		{
			return isNearZero(mValue - aOther.valueCelsius(), constants::TOLERANCE);
		}

		/// \brief Greater than operator for Celsius and ITemperature.
		/// \param[in] aOther The ITemperature that will be compared.
		/// \return True if this is greater than aOther.
		bool operator>(const ITemperature& aOther) const
		{
			return mValue > aOther.valueCelsius();
		}

		/// \brief Greater than or equal to operator for Celsius and ITemperature.
		/// \param[in] aOther The ITemperature that will be compared.
		/// \return True if this is greater than or equal to aOther.
		bool operator>=(const ITemperature& aOther) const
		{
			return mValue >= aOther.valueCelsius();
		}

	private:
		/// \brief The value of the temperature in Celsius.
		double mValue;
	};
} // namespace ams::util::math
#endif // _CELSIUS_H_
