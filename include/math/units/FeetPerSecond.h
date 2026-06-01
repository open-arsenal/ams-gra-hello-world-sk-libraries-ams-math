/// \file FeetPerSecond.h
/// \brief Defines the interface for Feet Per Second.
/// This file contains the interface for Feet Per Second. It allows
/// conversion between Meters Per Second, Knots and Feet Per Second.

#ifndef _FEETPERSECOND_H_
#define _FEETPERSECOND_H_

// Project Includes
#include <math/units/IVelocity.h>
#include <math/utilities/Constants.h>
#include <math/utilities/MathUtils.h>

/// \namespace ams math utils
/// \brief A namespace for Government Reference Architecture Math Utilities.
namespace ams::util::math
{
	/// \class FeetPerSecond
	/// \brief a class with functions and operations for Velocity in the units of Feet Per Second
	class FeetPerSecond : public IVelocity
	{
	public:
		/// \brief Double constructor
		/// \remark input must already be in FeetPerSecond.
		/// \param[in] aOther The velocity value as a double.
		explicit FeetPerSecond(double aOther = 0) : mValue(aOther)
		{
		}

		/// \brief IVelocity constructor
		/// \param[in] aOther The velocity value as an IVelocity.
		explicit FeetPerSecond(const IVelocity& aOther) : mValue(aOther.valueFeetPerSecond())
		{
		}

		/// \brief Returns the value of the current velocity in feet per second.
		/// \return A double representing the velocity in feet per second.
		double valueFeetPerSecond() const override
		{
			return mValue;
		}

		/// \brief Returns the value of the current velocity in meters per second.
		/// \return A double representing the velocity in meters per second.
		double valueMetersPerSecond() const override
		{
			return mValue * constants::FEET_TO_METERS;
		}

		/// \brief Returns the value of the current velocity in meters per second.
		/// \return A double representing the velocity in knots.
		double valueKnots() const override
		{
			return mValue * constants::FPS_TO_KNOTS;
		}

		/// \brief Operator equals for FeetPerSecond and double.
		/// \param[in] aOther The double that will be set.
		/// \return This as a FeetPerSecond object.
		FeetPerSecond& operator=(const double& aOther)
		{
			mValue = aOther;
			return *this;
		}

		/// \brief Operator equals for FeetPerSecond and IVelocity.
		/// \param[in] aOther The IVelocity that will be set.
		/// \return This as a FeetPerSecond object.
		FeetPerSecond& operator=(const IVelocity& aOther)
		{
			mValue = aOther.valueFeetPerSecond();
			return *this;
		}

		/// \brief Positive operator for FeetPerSecond.
		/// \return This as a FeetPerSecond object.
		const FeetPerSecond& operator+() const
		{
			return *this;
		}

		/// \brief Negative operator for FeetPerSecond.
		/// \return This as a FeetPerSecond object.
		FeetPerSecond operator-() const
		{
			return FeetPerSecond(-mValue);
		}

		/// \brief Addition operator for FeetPerSecond and IVelocity.
		/// \param[in] aOther The IVelocity that will be added.
		/// \return The result as a FeetPerSecond object.
		FeetPerSecond operator+(const IVelocity& aOther) const
		{
			return FeetPerSecond(mValue + aOther.valueFeetPerSecond());
		}

		/// \brief Addition equals operator for FeetPerSecond and IVelocity.
		/// \param[in] aOther The IVelocity that will be added.
		/// \return This as a FeetPerSecond object.
		FeetPerSecond& operator+=(const IVelocity& aOther)
		{
			mValue += aOther.valueFeetPerSecond();
			return *this;
		}

		/// \brief Subtraction operator for FeetPerSecond and IVelocity.
		/// \param[in] aOther The IVelocity that will be subtracted.
		/// \return The result as a FeetPerSecond object.
		FeetPerSecond operator-(const IVelocity& aOther) const
		{
			return FeetPerSecond(mValue - aOther.valueFeetPerSecond());
		}

		/// \brief Subtraction equals operator for FeetPerSecond and IVelocity.
		/// \param[in] aOther The IVelocity that will be subtracted.
		/// \return This as a FeetPerSecond object.
		FeetPerSecond& operator-=(const IVelocity& aOther)
		{
			mValue -= aOther.valueFeetPerSecond();
			return *this;
		}

		/// \brief Multiplication operator for FeetPerSecond and double.
		/// \param[in] aOther The double that will be multiplied.
		/// \return The result as a FeetPerSecond object.
		FeetPerSecond operator*(double aOther) const
		{
			return FeetPerSecond(mValue * aOther);
		}

		/// \brief Multiplication operator for FeetPerSecond and IVelocity.
		/// \param[in] aOther The IVelocity that will be multiplied.
		/// \return This as a FeetPerSecond object.
		FeetPerSecond operator*(const IVelocity& aOther) const
		{
			return FeetPerSecond(mValue * aOther.valueFeetPerSecond());
		}

		/// \brief Multiplication equals operator for FeetPerSecond and double.
		/// \param[in] aOther The double that will be multiplied.
		/// \return This as a FeetPerSecond object.
		FeetPerSecond& operator*=(double aOther)
		{
			mValue *= aOther;
			return *this;
		}

		/// \brief Multiplication equals operator for FeetPerSecond and IVelocity.
		/// \param[in] aOther The IVelocity that will be multiplied.
		/// \return This as a FeetPerSecond object.
		FeetPerSecond& operator*=(const IVelocity& aOther)
		{
			mValue *= aOther.valueFeetPerSecond();
			return *this;
		}

		/// \brief Division operator for FeetPerSecond and double.
		/// \param[in] aOther The double that will be divided.
		/// \return The result as a FeetPerSecond object.
		FeetPerSecond operator/(double aOther) const
		{
			return FeetPerSecond(mValue / aOther);
		}

		/// \brief Division operator for FeetPerSecond and IVelocity.
		/// \param[in] aOther The IVelocity that will be divided.
		/// \return This as a FeetPerSecond object.
		FeetPerSecond operator/(const IVelocity& aOther) const
		{
			return FeetPerSecond(mValue / aOther.valueFeetPerSecond());
		}

		/// \brief Division equals operator for FeetPerSecond and double.
		/// \param[in] aOther The double that will be divided.
		/// \return This as a FeetPerSecond object.
		FeetPerSecond& operator/=(double aOther)
		{
			mValue /= aOther;
			return *this;
		}

		/// \brief Division equals operator for FeetPerSecond and IVelocity.
		/// \param[in] aOther The IVelocity that will be divided.
		/// \return This as a FeetPerSecond object.
		FeetPerSecond& operator/=(const IVelocity& aOther)
		{
			mValue /= aOther.valueFeetPerSecond();
			return *this;
		}

		/// \brief Less than operator for FeetPerSecond and IVelocity.
		/// \param[in] aOther The IVelocity that will be compared.
		/// \return True if this is less than aOther.
		bool operator<(const IVelocity& aOther) const
		{
			return mValue < aOther.valueFeetPerSecond();
		}

		/// \brief Less than or equal to operator for FeetPerSecond and IVelocity.
		/// \param[in] aOther The IVelocity that will be compared.
		/// \return True if this is less than or equal to aOther.
		bool operator<=(const IVelocity& aOther) const
		{
			return mValue <= aOther.valueFeetPerSecond();
		}

		/// \brief Equality operator for FeetPerSecond and IVelocity.
		/// \param[in] aOther The IVelocity that will be compared.
		/// \return True if this is equal to aOther.
		[[nodiscard]] bool equals(const IVelocity& aOther) const
		{
			return isNearZero(mValue - aOther.valueFeetPerSecond(), constants::TOLERANCE);
		}

		/// \brief Greater than operator for FeetPerSecond and IVelocity.
		/// \param[in] aOther The IVelocity that will be compared.
		/// \return True if this is greater than aOther.
		bool operator>(const IVelocity& aOther) const
		{
			return mValue > aOther.valueFeetPerSecond();
		}

		/// \brief Greater than or equal to operator for FeetPerSecond and IVelocity.
		/// \param[in] aOther The IVelocity that will be compared.
		/// \return True if this is greater than or equal to aOther.
		bool operator>=(const IVelocity& aOther) const
		{
			return mValue >= aOther.valueFeetPerSecond();
		}

	private:
		double mValue;
	};
} // namespace ams::util::math
#endif // _FEETPERSECOND_H_
