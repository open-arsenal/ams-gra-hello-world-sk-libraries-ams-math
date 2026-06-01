/// \file MetNMilesers.h
/// \brief Defines the interface for Nautical Miles.
/// This file contains the interface for NMiles. It allows
/// conversion between Feet, Meters and NMiles.

#ifndef _NMILES_H_
#define _NMILES_H_

// Project Includes
#include <math/units/IDistance.h>
#include <math/utilities/Constants.h>
#include <math/utilities/MathUtils.h>

/// \namespace ams math utils
/// \brief A namespace for Government Reference Architecture Math Utilities.
namespace ams::util::math
{
	/// \class NMiles
	/// \brief a class with functions and operations for distance in the units of Nautical Miles
	class NMiles : public IDistance
	{
	public:
		/// \brief Double constructor
		/// \remark input must already be in NMiles.
		/// \param[in] aOther The distance value as a double.
		explicit NMiles(double aOther = 0) : mValue(aOther)
		{
		}

		/// \brief IDistance constructor
		/// \param[in] aOther The distance value as an IDistance.
		explicit NMiles(const IDistance& aOther) : mValue(aOther.valueNMiles())
		{
		}

		/// \brief Returns the value of the current distance in feet.
		/// \return A double representing the distance in feet.
		double valueFeet() const override
		{
			return mValue * constants::FEET_PER_NAUTICAL_MILE;
		}

		/// \brief Returns the value of the current distance in meters.
		/// \return A double representing the distance in meters.
		double valueMeters() const override
		{
			return mValue * constants::METERS_PER_NAUTICAL_MILE;
		}

		/// \brief Returns the value of the current distance in NMiles.
		/// \return A double representing the distance in NMiles.
		double valueNMiles() const override
		{
			return mValue;
		}

		/// \brief Operator equals for NMiles and double.
		/// \param[in] aOther The double that will be set.
		/// \return This as a NMiles object.
		NMiles& operator=(const double& aOther)
		{
			mValue = aOther;
			return *this;
		}

		/// \brief Operator equals for NMiles and IDistance.
		/// \param[in] aOther The IDistance that will be set.
		/// \return This as a NMiles object.
		NMiles& operator=(const IDistance& aOther)
		{
			mValue = aOther.valueNMiles();
			return *this;
		}

		/// \brief Positive operator for NMiles.
		/// \return This as a NMiles object.
		const NMiles& operator+() const
		{
			return *this;
		}

		/// \brief Negative operator for NMiles.
		/// \return This as a NMiles object.
		NMiles operator-() const
		{
			return NMiles(-mValue);
		}

		/// \brief Addition operator for NMiles and IDistance.
		/// \param[in] aOther The IDistance that will be added.
		/// \return The result as a NMiles object.
		NMiles operator+(const IDistance& aOther) const
		{
			return NMiles(mValue + aOther.valueNMiles());
		}

		/// \brief Addition equals operator for NMiles and IDistance.
		/// \param[in] aOther The IDistance that will be added.
		/// \return This as a NMiles object.
		NMiles& operator+=(const IDistance& aOther)
		{
			mValue += aOther.valueNMiles();
			return *this;
		}

		/// \brief Subtraction operator for NMiles and IDistance.
		/// \param[in] aOther The IDistance that will be subtracted.
		/// \return The result as a NMiles object.
		NMiles operator-(const IDistance& aOther) const
		{
			return NMiles(mValue - aOther.valueNMiles());
		}

		/// \brief Subtraction equals operator for NMiles and IDistance.
		/// \param[in] aOther The IDistance that will be subtracted.
		/// \return This as a NMiles object.
		NMiles& operator-=(const IDistance& aOther)
		{
			mValue -= aOther.valueNMiles();
			return *this;
		}

		/// \brief Multiplication operator for NMiles and double.
		/// \param[in] aOther The double that will be multiplied.
		/// \return The result as a NMiles object.
		NMiles operator*(double aOther) const
		{
			return NMiles(mValue * aOther);
		}

		/// \brief Multiplication operator for NMiles and IDistance.
		/// \param[in] aOther The IDistance that will be multiplied.
		/// \return This as a NMiles object.
		NMiles operator*(const IDistance& aOther) const
		{
			return NMiles(mValue * aOther.valueNMiles());
		}

		/// \brief Multiplication equals operator for NMiles and double.
		/// \param[in] aOther The double that will be multiplied.
		/// \return This as a NMiles object.
		NMiles& operator*=(double aOther)
		{
			mValue *= aOther;
			return *this;
		}

		/// \brief Multiplication equals operator for NMiles and IDistance.
		/// \param[in] aOther The IDistance that will be multiplied.
		/// \return This as a NMiles object.
		NMiles& operator*=(const IDistance& aOther)
		{
			mValue *= aOther.valueNMiles();
			return *this;
		}

		/// \brief Division operator for NMiles and double.
		/// \param[in] aOther The double that will be divided.
		/// \return The result as a NMiles object.
		NMiles operator/(double aOther) const
		{
			return NMiles(mValue / aOther);
		}

		/// \brief Division operator for NMiles and IDistance.
		/// \param[in] aOther The IDistance that will be divided.
		/// \return This as a NMiles object.
		NMiles operator/(const IDistance& aOther) const
		{
			return NMiles(mValue / aOther.valueNMiles());
		}

		/// \brief Division equals operator for NMiles and double.
		/// \param[in] aOther The double that will be divided.
		/// \return This as a NMiles object.
		NMiles& operator/=(double aOther)
		{
			mValue /= aOther;
			return *this;
		}

		/// \brief Division equals operator for NMiles and IDistance.
		/// \param[in] aOther The IDistance that will be divided.
		/// \return This as a NMiles object.
		NMiles& operator/=(const IDistance& aOther)
		{
			mValue /= aOther.valueNMiles();
			return *this;
		}

		/// \brief Less than operator for NMiles and IDistance.
		/// \param[in] aOther The IDistance that will be compared.
		/// \return True if this is less than aOther.
		bool operator<(const IDistance& aOther) const
		{
			return mValue < aOther.valueNMiles();
		}

		/// \brief Less than or equal to operator for NMiles and IDistance.
		/// \param[in] aOther The IDistance that will be compared.
		/// \return True if this is less than or equal to aOther.
		bool operator<=(const IDistance& aOther) const
		{
			return mValue <= aOther.valueNMiles();
		}

		/// \brief Equality operator for NMiles and IDistance.
		/// \param[in] aOther The IDistance that will be compared.
		/// \return True if this is equal to aOther.
		[[nodiscard]] bool equals(const IDistance& aOther) const
		{
			return isNearZero(mValue - aOther.valueNMiles(), constants::TOLERANCE);
		}

		/// \brief Greater than operator for NMiles and IDistance.
		/// \param[in] aOther The IDistance that will be compared.
		/// \return True if this is greater than aOther.
		bool operator>(const IDistance& aOther) const
		{
			return mValue > aOther.valueNMiles();
		}

		/// \brief Greater than or equal to operator for NMiles and IDistance.
		/// \param[in] aOther The IDistance that will be compared.
		/// \return True if this is greater than or equal to aOther.
		bool operator>=(const IDistance& aOther) const
		{
			return mValue >= aOther.valueNMiles();
		}

	private:
		double mValue;
	};
} // namespace ams::util::math

#endif // _NMILES_H_
