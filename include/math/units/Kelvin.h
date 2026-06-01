/// \file Kelvin.h
/// \brief Defines the interface for Kelvins.
/// This file contains the interface for Kelvins. It allows
/// conversion between Fahrenheit, Celsius and Kelvin.

#ifndef _KELVIN_H_
#define _KELVIN_H_

// Project Includes
#include <math/units/ITemperature.h>
#include <math/units/UnitConversions.h>
#include <math/utilities/Constants.h>
#include <math/utilities/MathUtils.h>

/// \namespace ams math utils
/// \brief A namespace for Government Reference Architecture Math Utilities.
namespace ams::util::math
{
	/// \class Kelvin
	/// \brief a class for tempature related operations for the Kelvin scale
	class Kelvin : public ITemperature
	{
	public:
		/// \brief Double constructor
		/// \remark input must already be in kelvin.
		/// \param[in] aOther The temperature value as a double.
		explicit Kelvin(double aOther = 0) : mValue(aOther)
		{
		}

		/// \brief ITemperature constructor
		/// \param[in] aOther The temperature value as an ITemperature.
		explicit Kelvin(const ITemperature& aOther) : mValue(aOther.valueKelvin())
		{
		}

		/// \brief Returns the value of the current temperature in fahrenheit.
		/// \return A double representing the temperature in fahrenheit.
		double valueKelvin() const override
		{
			return mValue;
		}

		/// \brief Returns the value of the current temperature in Kelvin.
		/// \return A double representing the temperature in Kelvin.
		double valueFahrenheit() const override
		{
			return kelvinToFahrenheit(mValue);
		}

		/// \brief Returns the value of the current temperature in kelvin.
		/// \return A double representing the temperature in kelvin.
		double valueCelsius() const override
		{
			return kelvinToCelsius(mValue);
		}

		/// \brief Operator equals for Kelvin and double.
		/// \param[in] aOther The double that will be set.
		/// \return This as a Kelvin object.
		Kelvin& operator=(const double& aOther)
		{
			mValue = aOther;
			return *this;
		}

		/// \brief Operator equals for Kelvin and ITemperature.
		/// \param[in] aOther The ITemperature that will be set.
		/// \return This as a Kelvin object.
		Kelvin& operator=(const ITemperature& aOther)
		{
			mValue = aOther.valueKelvin();
			return *this;
		}

		/// \brief Positive operator for Kelvin.
		/// \return This as a Kelvin object.
		const Kelvin& operator+() const
		{
			return *this;
		}

		/// \brief Negative operator for Kelvin.
		/// \return This as a Kelvin object.
		Kelvin operator-() const
		{
			return Kelvin(-mValue);
		}

		/// \brief Addition operator for Kelvin and ITemperature.
		/// \param[in] aOther The ITemperature that will be added.
		/// \return The result as a Kelvin object.
		Kelvin operator+(const ITemperature& aOther) const
		{
			return Kelvin(mValue + aOther.valueKelvin());
		}

		/// \brief Addition equals operator for Kelvin and ITemperature.
		/// \param[in] aOther The ITemperature that will be added.
		/// \return This as a Kelvin object.
		Kelvin& operator+=(const ITemperature& aOther)
		{
			mValue += aOther.valueKelvin();
			return *this;
		}

		/// \brief Subtraction operator for Kelvin and ITemperature.
		/// \param[in] aOther The ITemperature that will be subtracted.
		/// \return The result as a Kelvin object.
		Kelvin operator-(const ITemperature& aOther) const
		{
			return Kelvin(mValue - aOther.valueKelvin());
		}

		/// \brief Subtraction equals operator for Kelvin and ITemperature.
		/// \param[in] aOther The ITemperature that will be subtracted.
		/// \return This as a Kelvin object.
		Kelvin& operator-=(const ITemperature& aOther)
		{
			mValue -= aOther.valueKelvin();
			return *this;
		}

		/// \brief Multiplication operator for Kelvin and double.
		/// \param[in] aOther The double that will be multiplied.
		/// \return The result as a Kelvin object.
		Kelvin operator*(double aOther) const
		{
			return Kelvin(mValue * aOther);
		}

		/// \brief Multiplication operator for Kelvin and ITemperature.
		/// \param[in] aOther The ITemperature that will be multiplied.
		/// \return This as a Kelvin object.
		Kelvin operator*(const ITemperature& aOther) const
		{
			return Kelvin(mValue * aOther.valueKelvin());
		}

		/// \brief Multiplication equals operator for Kelvin and double.
		/// \param[in] aOther The double that will be multiplied.
		/// \return This as a Kelvin object.
		Kelvin& operator*=(double aOther)
		{
			mValue *= aOther;
			return *this;
		}

		/// \brief Multiplication equals operator for Kelvin and ITemperature.
		/// \param[in] aOther The ITemperature that will be multiplied.
		/// \return This as a Kelvin object.
		Kelvin& operator*=(const ITemperature& aOther)
		{
			mValue *= aOther.valueKelvin();
			return *this;
		}

		/// \brief Division operator for Kelvin and double.
		/// \param[in] aOther The double that will be divided.
		/// \return The result as a Kelvin object.
		Kelvin operator/(double aOther) const
		{
			return Kelvin(mValue / aOther);
		}

		/// \brief Division operator for Kelvin and ITemperature.
		/// \param[in] aOther The ITemperature that will be divided.
		/// \return This as a Kelvin object.
		Kelvin operator/(const ITemperature& aOther) const
		{
			return Kelvin(mValue / aOther.valueKelvin());
		}

		/// \brief Division equals operator for Kelvin and double.
		/// \param[in] aOther The double that will be divided.
		/// \return This as a Kelvin object.
		Kelvin& operator/=(double aOther)
		{
			mValue /= aOther;
			return *this;
		}

		/// \brief Division equals operator for Kelvin and ITemperature.
		/// \param[in] aOther The ITemperature that will be divided.
		/// \return This as a Kelvin object.
		Kelvin& operator/=(const ITemperature& aOther)
		{
			mValue /= aOther.valueKelvin();
			return *this;
		}

		/// \brief Less than operator for Kelvin and ITemperature.
		/// \param[in] aOther The ITemperature that will be compared.
		/// \return True if this is less than aOther.
		bool operator<(const ITemperature& aOther) const
		{
			return mValue < aOther.valueKelvin();
		}

		/// \brief Less than or equal to operator for Kelvin and ITemperature.
		/// \param[in] aOther The ITemperature that will be compared.
		/// \return True if this is less than or equal to aOther.
		bool operator<=(const ITemperature& aOther) const
		{
			return mValue <= aOther.valueKelvin();
		}

		/// \brief Equality operator for Kelvin and ITemperature.
		/// \param[in] aOther The ITemperature that will be compared.
		/// \return True if this is equal to aOther.
		[[nodiscard]] bool equals(const ITemperature& aOther) const
		{
			return isNearZero(mValue - aOther.valueKelvin(), constants::TOLERANCE);
		}

		/// \brief Greater than operator for Kelvin and ITemperature.
		/// \param[in] aOther The ITemperature that will be compared.
		/// \return True if this is greater than aOther.
		bool operator>(const ITemperature& aOther) const
		{
			return mValue > aOther.valueKelvin();
		}

		/// \brief Greater than or equal to operator for Kelvin and ITemperature.
		/// \param[in] aOther The ITemperature that will be compared.
		/// \return True if this is greater than or equal to aOther.
		bool operator>=(const ITemperature& aOther) const
		{
			return mValue >= aOther.valueKelvin();
		}

	private:
		/// \brief The value of the temperature in Kelvins.
		double mValue;
	};
} // namespace ams::util::math

#endif // _KELVIN_H_
