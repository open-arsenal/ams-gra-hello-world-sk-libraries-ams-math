/// \file Meters.h
/// \brief Defines the interface for Meters.
/// This file contains the interface for Meters. It allows
/// conversion between Feet, Meters and NMiles.

#ifndef _METERS_H_
#define _METERS_H_

// Project Includes
#include <math/units/IDistance.h>
#include <math/utilities/Constants.h>
#include <math/utilities/MathUtils.h>

/// \namespace ams math utils
/// \brief A namespace for Government Reference Architecture Math Utilities.
namespace ams::util::math
{
	/// \class Meters
	/// \brief a class with functions and operations for distance in the units of Meters
	class Meters : public IDistance
	{
	public:
		/// \brief Double constructor
		/// \remark input must already be in meters.
		/// \param[in] aOther The distance value as a double.
		explicit Meters(double aOther = 0) : mValue(aOther)
		{
		}

		/// \brief IDistance constructor
		/// \param[in] aOther The distance value as an IDistance.
		explicit Meters(const IDistance& aOther) : mValue(aOther.valueMeters())
		{
		}

		/// \brief Returns the value of the current distance in feet.
		/// \return A double representing the distance in feet.
		double valueFeet() const override
		{
			return mValue * constants::METERS_TO_FEET;
		}

		/// \brief Returns the value of the current distance in meters.
		/// \return A double representing the distance in meters.
		double valueMeters() const override
		{
			return mValue;
		}

		/// \brief Returns the value of the current distance in NMiles.
		/// \return A double representing the distance in NMiles.
		double valueNMiles() const override
		{
			return mValue * constants::METERS_TO_NAUTICAL_MILE;
		}

		/// \brief Operator equals for Meters and double.
		/// \param[in] aOther The double that will be set.
		/// \return This as a Meters object.
		Meters& operator=(const double& aOther)
		{
			mValue = aOther;
			return *this;
		}

		/// \brief Operator equals for Meters and IDistance.
		/// \param[in] aOther The IDistance that will be set.
		/// \return This as a Meters object.
		Meters& operator=(const IDistance& aOther)
		{
			mValue = aOther.valueMeters();
			return *this;
		}

		/// \brief Positive operator for Meters.
		/// \return This as a Meters object.
		const Meters& operator+() const
		{
			return *this;
		}

		/// \brief Negative operator for Meters.
		/// \return This as a Meters object.
		Meters operator-() const
		{
			return Meters(-mValue);
		}

		/// \brief Addition operator for Meters and IDistance.
		/// \param[in] aOther The IDistance that will be added.
		/// \return The result as a Meters object.
		Meters operator+(const IDistance& aOther) const
		{
			return Meters(mValue + aOther.valueMeters());
		}

		/// \brief Addition equals operator for Meters and IDistance.
		/// \param[in] aOther The IDistance that will be added.
		/// \return This as a Meters object.
		Meters& operator+=(const IDistance& aOther)
		{
			mValue += aOther.valueMeters();
			return *this;
		}

		/// \brief Subtraction operator for Meters and IDistance.
		/// \param[in] aOther The IDistance that will be subtracted.
		/// \return The result as a Meters object.
		Meters operator-(const IDistance& aOther) const
		{
			return Meters(mValue - aOther.valueMeters());
		}

		/// \brief Subtraction equals operator for Meters and IDistance.
		/// \param[in] aOther The IDistance that will be subtracted.
		/// \return This as a Meters object.
		Meters& operator-=(const IDistance& aOther)
		{
			mValue -= aOther.valueMeters();
			return *this;
		}

		/// \brief Multiplication operator for Meters and double.
		/// \param[in] aOther The double that will be multiplied.
		/// \return The result as a Meters object.
		Meters operator*(double aOther) const
		{
			return Meters(mValue * aOther);
		}

		/// \brief Multiplication operator for Meters and IDistance.
		/// \param[in] aOther The IDistance that will be multiplied.
		/// \return This as a Meters object.
		Meters operator*(const IDistance& aOther) const
		{
			return Meters(mValue * aOther.valueMeters());
		}

		/// \brief Multiplication equals operator for Meters and double.
		/// \param[in] aOther The double that will be multiplied.
		/// \return This as a Meters object.
		Meters& operator*=(double aOther)
		{
			mValue *= aOther;
			return *this;
		}

		/// \brief Multiplication equals operator for Meters and IDistance.
		/// \param[in] aOther The IDistance that will be multiplied.
		/// \return This as a Meters object.
		Meters& operator*=(const IDistance& aOther)
		{
			mValue *= aOther.valueMeters();
			return *this;
		}

		/// \brief Division operator for Meters and double.
		/// \param[in] aOther The double that will be divided.
		/// \return The result as a Meters object.
		Meters operator/(double aOther) const
		{
			return Meters(mValue / aOther);
		}

		/// \brief Division operator for Meters and IDistance.
		/// \param[in] aOther The IDistance that will be divided.
		/// \return This as a Meters object.
		Meters operator/(const IDistance& aOther) const
		{
			return Meters(mValue / aOther.valueMeters());
		}

		/// \brief Division equals operator for Meters and double.
		/// \param[in] aOther The double that will be divided.
		/// \return This as a Meters object.
		Meters& operator/=(double aOther)
		{
			mValue /= aOther;
			return *this;
		}

		/// \brief Division equals operator for Meters and IDistance.
		/// \param[in] aOther The IDistance that will be divided.
		/// \return This as a Meters object.
		Meters& operator/=(const IDistance& aOther)
		{
			mValue /= aOther.valueMeters();
			return *this;
		}

		/// \brief Less than operator for Meters and IDistance.
		/// \param[in] aOther The IDistance that will be compared.
		/// \return True if this is less than aOther.
		bool operator<(const IDistance& aOther) const
		{
			return mValue < aOther.valueMeters();
		}

		/// \brief Less than or equal to operator for Meters and IDistance.
		/// \param[in] aOther The IDistance that will be compared.
		/// \return True if this is less than or equal to aOther.
		bool operator<=(const IDistance& aOther) const
		{
			return mValue <= aOther.valueMeters();
		}

		/// \brief Equality operator for Meters and IDistance.
		/// \param[in] aOther The IDistance that will be compared.
		/// \return True if this is equal to aOther.
		[[nodiscard]] bool equals(const IDistance& aOther) const
		{
			return isNearZero(mValue - aOther.valueMeters(), constants::TOLERANCE);
		}

		/// \brief Greater than operator for Meters and IDistance.
		/// \param[in] aOther The IDistance that will be compared.
		/// \return True if this is greater than aOther.
		bool operator>(const IDistance& aOther) const
		{
			return mValue > aOther.valueMeters();
		}

		/// \brief Greater than or equal to operator for Meters and IDistance.
		/// \param[in] aOther The IDistance that will be compared.
		/// \return True if this is greater than or equal to aOther.
		bool operator>=(const IDistance& aOther) const
		{
			return mValue >= aOther.valueMeters();
		}

	private:
		double mValue;
	};
} // namespace ams::util::math

#endif // _METERS_H_
