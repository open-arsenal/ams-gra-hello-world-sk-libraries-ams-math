/// \file Feet.h
/// \brief Defines the interface for Feet.
/// This file contains the interface for Feet. It allows
/// conversion between Feet, Meters and NMiles.

#ifndef _FEET_H_
#define _FEET_H_

// Project Includes
#include <math/units/IDistance.h>
#include <math/utilities/Constants.h>
#include <math/utilities/MathUtils.h>

/// \namespace ams math utils
/// \brief A namespace for Government Reference Architecture Math Utilities.
namespace ams::util::math
{
	/// \class Feet
	/// \brief a class with functions and operations for distance in the units of Feet
	class Feet : public IDistance
	{
	public:
		/// \brief Double constructor
		/// \remark input must already be in feet.
		/// \param[in] aOther The distance value as a double.
		explicit Feet(double aOther = 0) : mValue(aOther)
		{
		}

		/// \brief IDistance constructor
		/// \param[in] aOther The distance value as an IDistance.
		explicit Feet(const IDistance& aOther) : mValue(aOther.valueFeet())
		{
		}

		/// \brief Returns the value of the current distance in feet.
		/// \return A double representing the distance in feet.
		double valueFeet() const override
		{
			return mValue;
		}

		/// \brief Returns the value of the current distance in meters.
		/// \return A double representing the distance in meters.
		double valueMeters() const override
		{
			return mValue * constants::FEET_TO_METERS;
		}

		/// \brief Returns the value of the current distance in NMiles.
		/// \return A double representing the distance in NMiles.
		double valueNMiles() const override
		{
			return mValue / constants::FEET_PER_NAUTICAL_MILE;
		}

		/// \brief Operator equals for Feet and double.
		/// \param[in] aOther The double that will be set.
		/// \return This as a Feet object.
		Feet& operator=(const double& aOther)
		{
			mValue = aOther;
			return *this;
		}

		/// \brief Operator equals for Feet and IDistance.
		/// \param[in] aOther The IDistance that will be set.
		/// \return This as a Feet object.
		Feet& operator=(const IDistance& aOther)
		{
			mValue = aOther.valueFeet();
			return *this;
		}

		/// \brief Positive operator for Feet.
		/// \return This as a Feet object.
		const Feet& operator+() const
		{
			return *this;
		}

		/// \brief Negative operator for Feet.
		/// \return This as a Feet object.
		Feet operator-() const
		{
			return Feet(-mValue);
		}

		/// \brief Addition operator for Feet and IDistance.
		/// \param[in] aOther The IDistance that will be added.
		/// \return The result as a Feet object.
		Feet operator+(const IDistance& aOther) const
		{
			return Feet(mValue + aOther.valueFeet());
		}

		/// \brief Addition equals operator for Feet and IDistance.
		/// \param[in] aOther The IDistance that will be added.
		/// \return This as a Feet object.
		Feet& operator+=(const IDistance& aOther)
		{
			mValue += aOther.valueFeet();
			return *this;
		}

		/// \brief Subtraction operator for Feet and IDistance.
		/// \param[in] aOther The IDistance that will be subtracted.
		/// \return The result as a Feet object.
		Feet operator-(const IDistance& aOther) const
		{
			return Feet(mValue - aOther.valueFeet());
		}

		/// \brief Subtraction equals operator for Feet and IDistance.
		/// \param[in] aOther The IDistance that will be subtracted.
		/// \return This as a Feet object.
		Feet& operator-=(const IDistance& aOther)
		{
			mValue -= aOther.valueFeet();
			return *this;
		}

		/// \brief Multiplication operator for Feet and double.
		/// \param[in] aOther The double that will be multiplied.
		/// \return The result as a Feet object.
		Feet operator*(double aOther) const
		{
			return Feet(mValue * aOther);
		}

		/// \brief Multiplication operator for Feet and IDistance.
		/// \param[in] aOther The IDistance that will be multiplied.
		/// \return This as a Feet object.
		Feet operator*(const IDistance& aOther) const
		{
			return Feet(mValue * aOther.valueFeet());
		}

		/// \brief Multiplication equals operator for Feet and double.
		/// \param[in] aOther The double that will be multiplied.
		/// \return This as a Feet object.
		Feet& operator*=(double aOther)
		{
			mValue *= aOther;
			return *this;
		}

		/// \brief Multiplication equals operator for Feet and IDistance.
		/// \param[in] aOther The IDistance that will be multiplied.
		/// \return This as a Feet object.
		Feet& operator*=(const IDistance& aOther)
		{
			mValue *= aOther.valueFeet();
			return *this;
		}

		/// \brief Division operator for Feet and double.
		/// \param[in] aOther The double that will be divided.
		/// \return The result as a Feet object.
		Feet operator/(double aOther) const
		{
			return Feet(mValue / aOther);
		}

		/// \brief Division operator for Feet and IDistance.
		/// \param[in] aOther The IDistance that will be divided.
		/// \return This as a Feet object.
		Feet operator/(const IDistance& aOther) const
		{
			return Feet(mValue / aOther.valueFeet());
		}

		/// \brief Division equals operator for Feet and double.
		/// \param[in] aOther The double that will be divided.
		/// \return This as a Feet object.
		Feet& operator/=(double aOther)
		{
			mValue /= aOther;
			return *this;
		}

		/// \brief Division equals operator for Feet and IDistance.
		/// \param[in] aOther The IDistance that will be divided.
		/// \return This as a Feet object.
		Feet& operator/=(const IDistance& aOther)
		{
			mValue /= aOther.valueFeet();
			return *this;
		}

		/// \brief Less than operator for Feet and IDistance.
		/// \param[in] aOther The IDistance that will be compared.
		/// \return True if this is less than aOther.
		bool operator<(const IDistance& aOther) const
		{
			return mValue < aOther.valueFeet();
		}

		/// \brief Less than or equal to operator for Feet and IDistance.
		/// \param[in] aOther The IDistance that will be compared.
		/// \return True if this is less than or equal to aOther.
		bool operator<=(const IDistance& aOther) const
		{
			return mValue <= aOther.valueFeet();
		}

		/// \brief Equality operator for Feet and IDistance.
		/// \param[in] aOther The IDistance that will be compared.
		/// \return True if this is equal to aOther.
		[[nodiscard]] bool equals(const IDistance& aOther) const
		{
			return isNearZero(mValue - aOther.valueFeet(), constants::TOLERANCE);
		}

		/// \brief Greater than operator for Feet and IDistance.
		/// \param[in] aOther The IDistance that will be compared.
		/// \return True if this is greater than aOther.
		bool operator>(const IDistance& aOther) const
		{
			return mValue > aOther.valueFeet();
		}

		/// \brief Greater than or equal to operator for Feet and IDistance.
		/// \param[in] aOther The IDistance that will be compared.
		/// \return True if this is greater than or equal to aOther.
		bool operator>=(const IDistance& aOther) const
		{
			return mValue >= aOther.valueFeet();
		}

	private:
		double mValue;
	};
} // namespace ams::util::math

#endif // _FEET_H_
