/// \file IVelocity.h
/// \brief Defines the abstract interface for velocity units.
/// This file contains the abstract interface for velocity units. It allows
/// conversion between Meters Per Second, Knots and Feet Per Second.

#ifndef _I_VELOCITY_H
#define _I_VELOCITY_H

/// \namespace ams math utils
/// \brief A namespace for Government Reference Architecture Math Utilities.
namespace ams::util::math
{
	/// \class IVelocity
	/// \brief an interface class for velocity units in Meters or Feet Per Second or Knots.
	class IVelocity
	{
	public:
		virtual ~IVelocity() = default;

		/// \brief Returns the value of the current velocity in meters per second.
		/// \return A double representing the current velocity in meters per second.
		virtual double valueMetersPerSecond() const = 0;

		/// \brief Returns the value of the current velocity in knots.
		/// \return A double representing the current velocity in knots.
		virtual double valueKnots() const = 0;

		/// \brief Returns the value of the current velocity in feet per second.
		/// \return A double representing the current velocity in feet per second.
		virtual double valueFeetPerSecond() const = 0;
	};
} // namespace ams::util::math

#endif // _I_VELOCITY_H
