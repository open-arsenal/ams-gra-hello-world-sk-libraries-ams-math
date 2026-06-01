/// \file Knots.h
/// \brief Defines the interface for Knots.
/// This file contains the interface for Knots. It allows
/// conversion between Meters Per Second, Knots and Feet Per Second.

#ifndef _KNOTS_H_
#define _KNOTS_H_

// Project Includes
#include <math/units/IVelocity.h>
#include <math/utilities/Constants.h>
#include <math/utilities/MathUtils.h>

/// \namespace ams math utils
/// \brief A namespace for Government Reference Architecture Math Utilities.
namespace ams::util::math
{
	/// \class Knots
	/// \brief a class with functions and operations for Velocity in the units of Knots.
	class Knots : public IVelocity
	{
	public:
		/// \brief Double constructor
		/// \remark input must already be in Knots.
		/// \param[in] aOther The speed value as a double.
		explicit Knots(double aOther = 0) : mValue(aOther)
		{
		}

		/// \brief IVelocity constructor
		/// \param[in] aOther The speed value as an IVelocity.
		explicit Knots(const IVelocity& aOther) : mValue(aOther.valueKnots())
		{
		}

		/// \brief Returns the value of the current speed in feet per second.
		/// \return A double representing the speed in feet per second.
		double valueFeetPerSecond() const override
		{
			return mValue * constants::KNOTS_TO_FPS;
		}

		/// \brief Returns the value of the current speed in meters per second.
		/// \return A double representing the speed in meters per second.
		double valueMetersPerSecond() const override
		{
			return mValue * constants::KNOTS_TO_MPS;
		}

		/// \brief Returns the value of the current speed Knots.
		/// \return A double representing the speed in Knots.
		double valueKnots() const override
		{
			return mValue;
		}

		/// \brief Operator equals for Knots and double.
		/// \param[in] aOther The double that will be set.
		/// \return This as a Knots object.
		Knots& operator=(const double& aOther)
		{
			mValue = aOther;
			return *this;
		}

		/// \brief Operator equals for Knots and IVelocity.
		/// \param[in] aOther The IVelocity that will be set.
		/// \return This as a Knots object.
		Knots& operator=(const IVelocity& aOther)
		{
			mValue = aOther.valueKnots();
			return *this;
		}

		/// \brief Positive operator for Knots.
		/// \return This as a Knots object.
		const Knots& operator+() const
		{
			return *this;
		}

		/// \brief Negative operator for Knots.
		/// \return This as a Knots object.
		Knots operator-() const
		{
			return Knots(-mValue);
		}

		/// \brief Addition operator for Knots and IVelocity.
		/// \param[in] aOther The IVelocity that will be added.
		/// \return The result as a Knots object.
		Knots operator+(const IVelocity& aOther) const
		{
			return Knots(mValue + aOther.valueKnots());
		}

		/// \brief Addition equals operator for Knots and IVelocity.
		/// \param[in] aOther The IVelocity that will be added.
		/// \return This as a Knots object.
		Knots& operator+=(const IVelocity& aOther)
		{
			mValue += aOther.valueKnots();
			return *this;
		}

		/// \brief Subtraction operator for Knots and IVelocity.
		/// \param[in] aOther The IVelocity that will be subtracted.
		/// \return The result as a Knots object.
		Knots operator-(const IVelocity& aOther) const
		{
			return Knots(mValue - aOther.valueKnots());
		}

		/// \brief Subtraction equals operator for Knots and IVelocity.
		/// \param[in] aOther The IVelocity that will be subtracted.
		/// \return This as a Knots object.
		Knots& operator-=(const IVelocity& aOther)
		{
			mValue -= aOther.valueKnots();
			return *this;
		}

		/// \brief Multiplication operator for Knots and double.
		/// \param[in] aOther The double that will be multiplied.
		/// \return The result as a Knots object.
		Knots operator*(double aOther) const
		{
			return Knots(mValue * aOther);
		}

		/// \brief Multiplication operator for Knots and IVelocity.
		/// \param[in] aOther The IVelocity that will be multiplied.
		/// \return This as a Knots object.
		Knots operator*(const IVelocity& aOther) const
		{
			return Knots(mValue * aOther.valueKnots());
		}

		/// \brief Multiplication equals operator for Knots and double.
		/// \param[in] aOther The double that will be multiplied.
		/// \return This as a Knots object.
		Knots& operator*=(double aOther)
		{
			mValue *= aOther;
			return *this;
		}

		/// \brief Multiplication equals operator for Knots and IVelocity.
		/// \param[in] aOther The IVelocity that will be multiplied.
		/// \return This as a Knots object.
		Knots& operator*=(const IVelocity& aOther)
		{
			mValue *= aOther.valueKnots();
			return *this;
		}

		/// \brief Division operator for Knots and double.
		/// \param[in] aOther The double that will be divided.
		/// \return The result as a Knots object.
		Knots operator/(double aOther) const
		{
			return Knots(mValue / aOther);
		}

		/// \brief Division operator for Knots and IVelocity.
		/// \param[in] aOther The IVelocity that will be divided.
		/// \return This as a Knots object.
		Knots operator/(const IVelocity& aOther) const
		{
			return Knots(mValue / aOther.valueKnots());
		}

		/// \brief Division equals operator for Knots and double.
		/// \param[in] aOther The double that will be divided.
		/// \return This as a Knots object.
		Knots& operator/=(double aOther)
		{
			mValue /= aOther;
			return *this;
		}

		/// \brief Division equals operator for Knots and IVelocity.
		/// \param[in] aOther The IVelocity that will be divided.
		/// \return This as a Knots object.
		Knots& operator/=(const IVelocity& aOther)
		{
			mValue /= aOther.valueKnots();
			return *this;
		}

		/// \brief Less than operator for Knots and IVelocity.
		/// \param[in] aOther The IVelocity that will be compared.
		/// \return True if this is less than aOther.
		bool operator<(const IVelocity& aOther) const
		{
			return mValue < aOther.valueKnots();
		}

		/// \brief Less than or equal to operator for Knots and IVelocity.
		/// \param[in] aOther The IVelocity that will be compared.
		/// \return True if this is less than or equal to aOther.
		bool operator<=(const IVelocity& aOther) const
		{
			return mValue <= aOther.valueKnots();
		}

		/// \brief Equality operator for Knots and IVelocity.
		/// \param[in] aOther The IVelocity that will be compared.
		/// \return True if this is equal to aOther.
		[[nodiscard]] bool equals(const IVelocity& aOther) const
		{
			return isNearZero(mValue - aOther.valueKnots(), constants::TOLERANCE);
		}

		/// \brief Greater than operator for Knots and IVelocity.
		/// \param[in] aOther The IVelocity that will be compared.
		/// \return True if this is greater than aOther.
		bool operator>(const IVelocity& aOther) const
		{
			return mValue > aOther.valueKnots();
		}

		/// \brief Greater than or equal to operator for Knots and IVelocity.
		/// \param[in] aOther The IVelocity that will be compared.
		/// \return True if this is greater than or equal to aOther.
		bool operator>=(const IVelocity& aOther) const
		{
			return mValue >= aOther.valueKnots();
		}

	private:
		double mValue;
	};
} // namespace ams::util::math
#endif // _KNOTS_H_
