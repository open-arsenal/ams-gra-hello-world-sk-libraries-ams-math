/// \file Fahrenheit.h
/// \brief Defines the interface for Fahrenheit.
/// This file contains the interface for Fahrenheit. It allows
/// conversion between Fahrenheit, Celsius and Kelvin.

#ifndef _FAHRENHEIT_H_
#define _FAHRENHEIT_H_

// Project Includes
#include <math/units/ITemperature.h>
#include <math/units/UnitConversions.h>
#include <math/utilities/Constants.h>
#include <math/utilities/MathUtils.h>

/// \namespace ams math utils
/// \brief A namespace for Government Reference Architecture Math Utilities.
namespace ams::util::math
{
	/// \class Fahrenheit
	/// \brief a class for tempature related operations for the Fehrenheit scale
	class Fahrenheit : public ITemperature
	{
	public:
		/// \brief Double constructor
		/// \remark input must already be in Fahrenheit.
		/// \param[in] aOther The ITemperature value as a double.
		explicit Fahrenheit(double aOther = 0) : mValue(aOther)
		{
		}

		/// \brief ITemperature constructor
		/// \param[in] aOther The temperature value as an ITemperature.
		explicit Fahrenheit(const ITemperature& aOther) : mValue(aOther.valueFahrenheit())
		{
		}

		/// \brief Returns the value of the current temperature in fahrenheit.
		/// \return A double representing the temperature in fahrenheit.
		double valueFahrenheit() const override
		{
			return mValue;
		}

		/// \brief Returns the value of the current temperature in celsius.
		/// \return A double representing the temperature in celsius.
		double valueCelsius() const override
		{
			return fahrenheitToCelsius(mValue);
		}

		/// \brief Returns the value of the current temperature in kelvin.
		/// \return A double representing the temperature in kelvin.
		double valueKelvin() const override
		{
			return fahrenheitToKelvin(mValue);
		}

		/// \brief Operator equals for Fahrenheit and double.
		/// \param[in] aOther The double that will be set.
		/// \return This as a Fahrenheit object.
		Fahrenheit& operator=(const double& aOther)
		{
			mValue = aOther;
			return *this;
		}

		/// \brief Operator equals for Fahrenheit and ITemperature.
		/// \param[in] aOther The ITemperature that will be set.
		/// \return This as a Fahrenheit object.
		Fahrenheit& operator=(const ITemperature& aOther)
		{
			mValue = aOther.valueFahrenheit();
			return *this;
		}

		/// \brief Positive operator for Fahrenheit.
		/// \return This as a Fahrenheit object.
		const Fahrenheit& operator+() const
		{
			return *this;
		}

		/// \brief Negative operator for Fahrenheit.
		/// \return This as a Fahrenheit object.
		Fahrenheit operator-() const
		{
			return Fahrenheit(-mValue);
		}

		/// \brief Addition operator for Fahrenheit and ITemperature.
		/// \param[in] aOther The ITemperature that will be added.
		/// \return The result as a Fahrenheit object.
		Fahrenheit operator+(const ITemperature& aOther) const
		{
			return Fahrenheit(mValue + aOther.valueFahrenheit());
		}

		/// \brief Addition equals operator for Fahrenheit and ITemperature.
		/// \param[in] aOther The ITemperature that will be added.
		/// \return This as a Fahrenheit object.
		Fahrenheit& operator+=(const ITemperature& aOther)
		{
			mValue += aOther.valueFahrenheit();
			return *this;
		}

		/// \brief Subtraction operator for Fahrenheit and ITemperature.
		/// \param[in] aOther The ITemperature that will be subtracted.
		/// \return The result as a Fahrenheit object.
		Fahrenheit operator-(const ITemperature& aOther) const
		{
			return Fahrenheit(mValue - aOther.valueFahrenheit());
		}

		/// \brief Subtraction equals operator for Fahrenheit and ITemperature.
		/// \param[in] aOther The ITemperature that will be subtracted.
		/// \return This as a Fahrenheit object.
		Fahrenheit& operator-=(const ITemperature& aOther)
		{
			mValue -= aOther.valueFahrenheit();
			return *this;
		}

		/// \brief Multiplication operator for Fahrenheit and double.
		/// \param[in] aOther The double that will be multiplied.
		/// \return The result as a Fahrenheit object.
		Fahrenheit operator*(double aOther) const
		{
			return Fahrenheit(mValue * aOther);
		}

		/// \brief Multiplication operator for Fahrenheit and ITemperature.
		/// \param[in] aOther The ITemperature that will be multiplied.
		/// \return This as a Fahrenheit object.
		Fahrenheit operator*(const ITemperature& aOther) const
		{
			return Fahrenheit(mValue * aOther.valueFahrenheit());
		}

		/// \brief Multiplication equals operator for Fahrenheit and double.
		/// \param[in] aOther The double that will be multiplied.
		/// \return This as a Fahrenheit object.
		Fahrenheit& operator*=(double aOther)
		{
			mValue *= aOther;
			return *this;
		}

		/// \brief Multiplication equals operator for Fahrenheit and ITemperature.
		/// \param[in] aOther The ITemperature that will be multiplied.
		/// \return This as a Fahrenheit object.
		Fahrenheit& operator*=(const ITemperature& aOther)
		{
			mValue *= aOther.valueFahrenheit();
			return *this;
		}

		/// \brief Division operator for Fahrenheit and double.
		/// \param[in] aOther The double that will be divided.
		/// \return The result as a Fahrenheit object.
		Fahrenheit operator/(double aOther) const
		{
			return Fahrenheit(mValue / aOther);
		}

		/// \brief Division operator for Fahrenheit and ITemperature.
		/// \param[in] aOther The ITemperature that will be divided.
		/// \return This as a Fahrenheit object.
		Fahrenheit operator/(const ITemperature& aOther) const
		{
			return Fahrenheit(mValue / aOther.valueFahrenheit());
		}

		/// \brief Division equals operator for Fahrenheit and double.
		/// \param[in] aOther The double that will be divided.
		/// \return This as a Fahrenheit object.
		Fahrenheit& operator/=(double aOther)
		{
			mValue /= aOther;
			return *this;
		}

		/// \brief Division equals operator for Fahrenheit and ITemperature.
		/// \param[in] aOther The ITemperature that will be divided.
		/// \return This as a Fahrenheit object.
		Fahrenheit& operator/=(const ITemperature& aOther)
		{
			mValue /= aOther.valueFahrenheit();
			return *this;
		}

		/// \brief Less than operator for Fahrenheit and ITemperature.
		/// \param[in] aOther The ITemperature that will be compared.
		/// \return True if this is less than aOther.
		bool operator<(const ITemperature& aOther) const
		{
			return mValue < aOther.valueFahrenheit();
		}

		/// \brief Less than or equal to operator for Fahrenheit and ITemperature.
		/// \param[in] aOther The ITemperature that will be compared.
		/// \return True if this is less than or equal to aOther.
		bool operator<=(const ITemperature& aOther) const
		{
			return mValue <= aOther.valueFahrenheit();
		}

		/// \brief Equality function for Fahrenheit and ITemperature.
		/// \param[in] aOther The ITemperature that will be compared.
		/// \return True if this is equal to aOther.
		[[nodiscard]] bool equals(const ITemperature& aOther) const
		{
			return isNearZero(mValue - aOther.valueFahrenheit(), constants::TOLERANCE);
		}

		/// \brief Greater than operator for Fahrenheit and ITemperature.
		/// \param[in] aOther The ITemperature that will be compared.
		/// \return True if this is greater than aOther.
		bool operator>(const ITemperature& aOther) const
		{
			return mValue > aOther.valueFahrenheit();
		}

		/// \brief Greater than or equal to operator for Fahrenheit and ITemperature.
		/// \param[in] aOther The ITemperature that will be compared.
		/// \return True if this is greater than or equal to aOther.
		bool operator>=(const ITemperature& aOther) const
		{
			return mValue >= aOther.valueFahrenheit();
		}

	private:
		/// \brief The value of the angle in fharenheit.
		double mValue;
	};
} // namespace ams::util::math

#endif // _FAHRENHEIT_H_
