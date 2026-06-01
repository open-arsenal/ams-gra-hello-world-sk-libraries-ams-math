/// \file IDistance.h
/// \brief Defines the abstract interface for distance units.
/// This file contains the abstract interface for distance units. It allows
/// conversion between Feet, meters and NMiles.

#ifndef _I_DISTANCE_H
#define _I_DISTANCE_H

/// \namespace ams math utils
/// \brief A namespace for Government Reference Architecture Math Utilities.
namespace ams::util::math
{
	/// \class IDistance
	/// \brief an interface class for distance units in Feet, Meters, or NMiles
	class IDistance
	{
	public:
		virtual ~IDistance() = default;

		/// \brief Returns the value of the current distance in feet.
		/// \return A double representing the distance in feet.
		virtual double valueFeet() const = 0;

		/// \brief Returns the value of the current distance in meters.
		/// \return A double representing the distance in meters.
		virtual double valueMeters() const = 0;

		/// \brief Returns the value of the current distance in nautical miles.
		/// \return A double representing the distance in nautical miles.
		virtual double valueNMiles() const = 0;
	};
} // namespace ams::util::math

#endif // _I_DISTANCE_H
