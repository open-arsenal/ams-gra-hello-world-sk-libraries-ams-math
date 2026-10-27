/// \file CoordinateTransformUtils.cpp
/// \brief Contains functions that manipulate coordinate systems

#include <iostream>
#include <math/utilities/CoordinateTransformUtils.h>
#include <math/utilities/LinearAlgebraUtils.h>
#include <cmath>
#include <algorithm>
#include <memory>
#include <stdexcept>
#include <utility>
#include <vector>

/// \namespace ams math utils
/// \brief A namespace for Government Reference Architecture Math Utilities.
namespace ams::util::math
{
	linearalgebra::Vector<double, 3> coordinateTransform::AzElRangeToECEF(const linearalgebra::Vector<double, 3>& targetAzElRange,
																				const linearalgebra::Vector<double, 3>& observerECEF,
																				const linearalgebra::Matrix<double, 3, 3>& dcm)
	{
		// Extract components of target state
		const double az = targetAzElRange.at(0);
		const double el = targetAzElRange.at(1);
		const double range = targetAzElRange.at(2);

		// Convert from spherical to NED
		linearalgebra::Vector<double, 3> targetNED;
		targetNED.at(0) = range * std::cos(el) * std::cos(az);
		targetNED.at(1) = range * std::cos(el) * std::sin(az);
		targetNED.at(2) = (-1.0) * range * std::sin(el);

		// The targetECEF is observerECEF + dcm*targetNED
		return add(observerECEF, multiply(dcm, targetNED));
	}

	// ------------------------------------------------------------------------------------------------
	linearalgebra::Matrix<double, 3, 3> math::coordinateTransform::eulerRotationMatrix(const Radian& yaw, const Radian& pitch, const Radian& roll)
	{
		// numbering according to Ashish Tewari "Atmospheric and Space Flight Dynamics"
		double phi(roll.valueRadians());
		double theta(pitch.valueRadians());
		double psi(yaw.valueRadians());

		// Save off math values so only one computation needed
		double cosPhi(std::cos(phi));
		double sinPhi(std::sin(phi));
		double cosTheta(std::cos(theta));
		double sinTheta(std::sin(theta));
		double cosPsi(std::cos(psi));
		double sinPsi(std::sin(psi));

		// Create Roll Matrix
		/// |    1    |    0     |    0     |
		/// |    0    | cos(phi) | sin(phi) |
		/// |    0    | -sin(phi)| cos(phi) |
		linearalgebra::Matrix<double, 3, 3> rollMatrix;
		rollMatrix.at(0, 0) = 1.0;
		rollMatrix.at(0, 1) = 0.0;
		rollMatrix.at(0, 2) = 0.0;
		rollMatrix.at(1, 0) = 0.0;
		rollMatrix.at(1, 1) = cosPhi;
		rollMatrix.at(1, 2) = sinPhi;
		rollMatrix.at(2, 0) = 0.0;
		rollMatrix.at(2, 1) = -sinPhi;
		rollMatrix.at(2, 2) = cosPhi;

		// Create Pitch Matrix
		/// |cos(theta)|    0     |-sin(theta)|
		/// |     0    |    1     |     0     |
		/// |sin(theta)|    0     | cos(theta)|
		linearalgebra::Matrix<double, 3, 3> pitchMatrix;
		pitchMatrix.at(0, 0) = cosTheta;
		pitchMatrix.at(0, 1) = 0.0;
		pitchMatrix.at(0, 2) = -sinTheta;
		pitchMatrix.at(1, 0) = 0.0;
		pitchMatrix.at(1, 1) = 1.0;
		pitchMatrix.at(1, 2) = 0.0;
		pitchMatrix.at(2, 0) = sinTheta;
		pitchMatrix.at(2, 1) = 0.0;
		pitchMatrix.at(2, 2) = cosTheta;

		// Create Yaw Matrix
		/// |cos(psi) |sin(psi)|  0  |
		/// |-sin(psi)|cos(psi)|  0  |
		/// |    0    |    0   |  1  |
		linearalgebra::Matrix<double, 3, 3> yawMatrix;
		yawMatrix.at(0, 0) = cosPsi;
		yawMatrix.at(0, 1) = sinPsi;
		yawMatrix.at(0, 2) = 0.0;
		yawMatrix.at(1, 0) = -sinPsi;
		yawMatrix.at(1, 1) = cosPsi;
		yawMatrix.at(1, 2) = 0.0;
		yawMatrix.at(2, 0) = 0.0;
		yawMatrix.at(2, 1) = 0.0;
		yawMatrix.at(2, 2) = 1.0;

		// Combine them to make the full rotation matrix
		return multiply(multiply(rollMatrix, pitchMatrix), yawMatrix);
	}

	// ------------------------------------------------------------------------------------------------
	std::shared_ptr<linearalgebra::Vector<Radian, 3>> math::coordinateTransform::eulerAngles(
		const linearalgebra::Matrix<double, 3, 3>& rotationMatrix)
	{
		// For consistency, we will use the same setup as the eulerRotationMatrix() function, i.e. a rotation order of:
		// first yaw (CW by psi), then pitch (CCW by theta), then roll (CW by phi)
		// This means we will be solving for psi, theta, and phi by viewing rotationMatrix as having the following form,
		// which is precisely the output of eulerRotationMatrix():
		// | cos(theta)cos(psi)                            | cos(theta)sin(psi)                            | -sin(theta) | |
		// sin(phi)sin(theta)cos(psi) - cos(phi)sin(psi) | sin(phi)sin(theta)sin(psi) + cos(phi)cos(psi) | sin(phi)cos(theta) | |
		// cos(phi)sin(theta)cos(psi) + sin(phi)sin(psi) | cos(phi)sin(theta)sin(psi) - sin(phi)cos(psi) | cos(phi)cos(theta) |

		// Initialize result as null pointer
		std::shared_ptr<linearalgebra::Vector<Radian, 3>> pYawPitchRoll(nullptr);

		// First check that the input matrix has the properties necessary to be viewed as a rotation
		if(math::linearalgebra::isValidAsRotation(rotationMatrix))
		{
			// Initialize Euler angles to zero
			Radian yaw(0.0);   // psi
			Radian pitch(0.0); // theta
			Radian roll(0.0);  // phi

			// Get the upper-right matrix entry, equal to -sin(theta)
			const double minusSineTheta(rotationMatrix.at(0, 2));

			// Case 1: pitch is not near vertical (up or down)
			if(!isNear(minusSineTheta, 1.0) && !isNear(minusSineTheta, -1.0))
			{
				pitch = (-1.0) * std::asin(minusSineTheta);
				const double cosineTheta(std::cos(pitch.valueRadians())); // nonzero because -sin(theta) != +/- 1

				// Note, we use atan2 instead of asin to allow for roll and yaw to be in the interval [-pi,pi], not just [-pi/2,pi/2]
				roll = std::atan2(rotationMatrix.at(1, 2) / cosineTheta, rotationMatrix.at(2, 2) / cosineTheta);
				yaw = std::atan2(rotationMatrix.at(0, 1) / cosineTheta, rotationMatrix.at(0, 0) / cosineTheta);
			}
			else // Case 2: pitch is near vertical, leave yaw = 0 and derive roll from that
			{
				// Case 2a: Pitch is near 90 degrees up
				if(isNear(minusSineTheta, -1.0))
				{
					pitch = constants::PI_OVER_TWO;
					roll = std::atan2(rotationMatrix.at(1, 0), rotationMatrix.at(2, 0));
				}
				// Case 2b: pitch is near 90 degrees down
				else
				{
					pitch = (-1.0) * constants::PI_OVER_TWO;
					roll = std::atan2(-1.0 * rotationMatrix.at(1, 0), -1.0 * rotationMatrix.at(2, 0));
				}
			}

			// Store angles in pointer to be returned
			pYawPitchRoll = std::make_shared<linearalgebra::Vector<Radian, 3>>(yaw, pitch, roll);
		}
		else
		{
			std::cerr << "WARNING: " << constants::INVALID_ROTATION_MATRIX_MSG << "\n";
		}

		return pYawPitchRoll;
	}

	// ------------------------------------------------------------------------------------------------
	linearalgebra::Vector<Radian, 2> math::coordinateTransform::getAntennaAzElFromPlatform(const linearalgebra::Vector<Radian, 2>& platformAzEl,
																						   const linearalgebra::Vector<Radian, 3>& bodyYPR,
																						   const linearalgebra::Vector<Radian, 3>& mountingYPR)
	{
		// Get the North-referenced AzEl in terms of an NED vector
		double north(std::cos(platformAzEl.at(0).valueRadians()) * std::cos(platformAzEl.at(1).valueRadians()));
		double east(std::sin(platformAzEl.at(0).valueRadians()) * std::cos(platformAzEl.at(1).valueRadians()));
		double down(-std::sin(platformAzEl.at(1).valueRadians()));
		linearalgebra::Vector<double, 3> NED(north, east, down);

		// Transform from NED into Body Cartesian Coordinates
		// i.e. a unit vector relative to the platform's XYZ coordinate system
		// Assume that the body coordinate system is +X -> forward, +Y -> right, +Z -> down
		Radian yawBody(bodyYPR.at(0));
		Radian pitchBody(bodyYPR.at(1));
		Radian rollBody(bodyYPR.at(2));
		linearalgebra::Matrix<double, 3, 3> CNEDToBody(eulerRotationMatrix(yawBody, pitchBody, rollBody));
		// To transform from NED to body, premultiply the vector by the matrix
		linearalgebra::Vector<double, 3> unitVectorBodyCoordinates(multiply(CNEDToBody, NED));

		// Transform the Body to Antenna Cartesian system, using the mounting YPR angles
		// The angles describe how the +X,Y,Z of the antenna are defined relative to the
		// +X,Y,Z of the body
		Radian yawAntenna(mountingYPR.at(0));
		Radian pitchAntenna(mountingYPR.at(1));
		Radian rollAntenna(mountingYPR.at(2));
		linearalgebra::Matrix<double, 3, 3> CBodyToAntenna(eulerRotationMatrix(yawAntenna, pitchAntenna, rollAntenna));
		// To transform from Body to Antenna, premultiply the vector by the matrix
		linearalgebra::Vector<double, 3> unitVectorAntennaCoordinates(multiply(CBodyToAntenna, unitVectorBodyCoordinates));

		// Finally, Azimuth and Elevation of the target, relative to the
		// antenna's coordinate system, can be computed directly
		double xAntenna(unitVectorAntennaCoordinates.at(0));
		double yAntenna(unitVectorAntennaCoordinates.at(1));
		double zAntenna(unitVectorAntennaCoordinates.at(2));
		// Compute Az/El from the Antenna's point of view.
		double azimuthAntenna(std::atan2(yAntenna, xAntenna));
		double elevationAntenna(std::atan2(-zAntenna, std::sqrt(std::pow(xAntenna, 2) + std::pow(yAntenna, 2))));

		// std::atan2 puts az/el in the range of -pi to pi
		// Modify the azimuth so that it is between 0 and 2pi
		if(isNearZero(azimuthAntenna, constants::TOLERANCE))
		{
			azimuthAntenna = 0.0;
		}
		else if(azimuthAntenna < 0)
		{
			azimuthAntenna += constants::TWO_PI;
		}

		linearalgebra::Vector<Radian, 2> returnVector;
		returnVector.at(0) = Radian(azimuthAntenna);
		returnVector.at(1) = Radian(elevationAntenna);

		return returnVector;
	}

	// ------------------------------------------------------------------------------------------------
	linearalgebra::Vector<Radian, 2> math::coordinateTransform::getPlatformAzElFromAntenna(const linearalgebra::Vector<Radian, 2>& antennaAzEl,
																						   const linearalgebra::Vector<Radian, 3>& mountingYPR,
																						   const linearalgebra::Vector<Radian, 3>& bodyYPR)
	{
		// Get the antenna AzEl in terms of an forward/right/down vector
		double antennaForward(std::cos(antennaAzEl.at(0).valueRadians()) * std::cos(antennaAzEl.at(1).valueRadians()));
		double antennaRight(std::sin(antennaAzEl.at(0).valueRadians()) * std::cos(antennaAzEl.at(1).valueRadians()));
		double antennaDown(-std::sin(antennaAzEl.at(1).valueRadians()));
		linearalgebra::Vector<double, 3> antennaFRD(antennaForward, antennaRight, antennaDown);

		// Transform from antenna FRD into Body Cartesian Coordinates
		// i.e. a unit vector relative to the mounting's XYZ coordinate system
		// Assume that the antenna coordinate system is +X -> forward, +Y -> right, +Z -> down
		Radian yawAntenna(mountingYPR.at(0));
		Radian pitchAntenna(mountingYPR.at(1));
		Radian rollAntenna(mountingYPR.at(2));
		linearalgebra::Matrix<double, 3, 3> CAntennaToBody(transpose(eulerRotationMatrix(yawAntenna, pitchAntenna, rollAntenna)));
		linearalgebra::Vector<double, 3> unitVectorBodyCoordinates(multiply(CAntennaToBody, antennaFRD));

		// Transform the Body to NED Cartesian system, using the body YPR angles
		// The angles describe how the +X,Y,Z of the body are defined relative to the
		// +X,Y,Z of the body
		Radian yawBody(bodyYPR.at(0));
		Radian pitchBody(bodyYPR.at(1));
		Radian rollBody(bodyYPR.at(2));
		linearalgebra::Matrix<double, 3, 3> CBodyToNED(transpose(eulerRotationMatrix(yawBody, pitchBody, rollBody)));
		linearalgebra::Vector<double, 3> unitVectorNEDCoordinates(multiply(CBodyToNED, unitVectorBodyCoordinates));

		// Finally, Azimuth and Elevation of the target, relative to
		// true north, can be computed directly
		double north(unitVectorNEDCoordinates.at(0));
		double east(unitVectorNEDCoordinates.at(1));
		double down(unitVectorNEDCoordinates.at(2));
		// Compute Az/El from true north.
		double azimuth(std::atan2(east, north));
		double elevation(std::atan2(-down, std::sqrt(std::pow(north, 2) + std::pow(east, 2))));

		// std::atan2 puts az/el in the range of -pi to pi
		// Modify the azimuth so that it is between 0 and 2pi
		if(isNearZero(azimuth, constants::TOLERANCE))
		{
			azimuth = 0.0;
		}
		else if(azimuth < 0)
		{
			azimuth += constants::TWO_PI;
		}

		linearalgebra::Vector<Radian, 2> returnVector;
		returnVector.at(0) = Radian(azimuth);
		returnVector.at(1) = Radian(elevation);

		return returnVector;
	}

	// ----------------------------------------------------------------------------
	std::pair<Radian, linearalgebra::Vector<double, 3>> math::coordinateTransform::constrainConicToPiOverTwo(
		const Radian& conicAngle, const linearalgebra::Vector<double, 3>& conicDirection)
	{
		// First ensure the conic angle is in 0-2pi
		Radian conicAngleNormalized = conicAngle;
		conicAngleNormalized.normalize();
		double angle = conicAngleNormalized.valueRadians();
		linearalgebra::Vector<double, 3> direction = conicDirection;

		// Then, since the conic angle is symmetric about 0 and pi, we can
		// mirror about pi to place it in[0 pi)
		if(angle >= math::constants::PI)
		{
			angle = math::constants::TWO_PI - angle; // a cone angle near 0 ~cone angle near 2pi
		}

		// Constrain conic angle to [0 pi/2]
		// If the angle is still greater than pi/2, then we can flip the direction of the baseline's +X and reduce the angle to [0 pi/2]
		if(angle > math::constants::PI_OVER_TWO)
		{
			// Flip the direction vector and mirror about 0.5*pi
			angle = math::constants::PI - angle;
			direction = multiply(-1.0, direction);
		}

		// Convert back to Radian structure
		Radian modifiedConicAngle(angle);

		// Return the result
		return std::make_pair(modifiedConicAngle, direction);
	}

	// ------------------------------------------------------------------------------------------------
	linearalgebra::Vector<double, 3> math::coordinateTransform::LLAToECEF(const linearalgebra::Vector<double, 3>& LLA)
	{
		// Create return value
		linearalgebra::Vector<double, 3> ECEF;

		// (U) Set the sine/cosine values of the inputs
		double sin_lat(std::sin(LLA[0]));
		double cos_lat(std::cos(LLA[0]));
		double sin_lon(std::sin(LLA[1]));
		double cos_lon(std::cos(LLA[1]));

		// (U) WGS84 Square of the First Eccentricity (en.wikipedia.org/wiki/Geodetic_datum)
		const double e2(constants::WGS84_FIRST_ECCENTRICITY_SQUARED);

		// (U) WGS84 Semi-Major Axis (m)
		const double a = constants::WGS84_SEMI_MAJOR_METERS;

		// (U) Define 'magic number' constant
		const double f1(1.0);

		// (U) Calculate the radius of curvature in the prime vertical
		double rn(a / std::sqrt(f1 - e2 * sin_lat * sin_lat));

		double altitude = 0.0;
		// Check to make sure it is a number.
		if(std::isnan(LLA[2]))
		{
			std::cerr << "WARNING: " << constants::NO_ALTITUDE_MSG << "\n";
		}
		else
		{
			altitude = LLA[2];
		}
		// (U) Calculate the target altitude (same direction)
		double ra(rn + altitude);

		// (U) Calculate the Cartesian components
		ECEF[0] = ra * cos_lat * cos_lon;
		ECEF[1] = ra * cos_lat * sin_lon;
		ECEF[2] = (rn * (f1 - e2) + altitude) * sin_lat;
		return ECEF;
	}

	// ------------------------------------------------------------------------------------------------
	linearalgebra::Vector<double, 3> math::coordinateTransform::ECEFToLLA(const linearalgebra::Vector<double, 3>& ECEF)
	{
		// Declare constants to use: radius of the Earth, eccentricity of the ellipsoid squared, minor axis of
		// ellipsoid, and flattening factor to reduce circular conversion error in spherical coordinates.
		const double majorRadius(constants::WGS84_SEMI_MAJOR_METERS);

		const double eccentricitySquared(constants::WGS84_FIRST_ECCENTRICITY_SQUARED);

		// returned LLA vector
		linearalgebra::Vector<double, 3> LLA;

		// convenience values to improve readibility
		double modifiedRadius = majorRadius * eccentricitySquared;
		double modRadiusSquared = modifiedRadius * modifiedRadius;
		double alternateModifiedRadius = modifiedRadius * eccentricitySquared / constants::DOUBLE;
		double maximumRadius = constants::MAX_RADIUS_FACTOR * modRadiusSquared;
		double totalRadius = modifiedRadius + alternateModifiedRadius;
		double eccentrictySquaredAdditiveInverse = 1.0 - eccentricitySquared;
		double x = ECEF[0];
		double y = ECEF[1];
		double z = ECEF[2];
		double zPositive = fabs(z);
		double twoDimensionHypotenuse = sqrt(x * x + y * y);
		double threeDimensionHypotenuse = sqrt(twoDimensionHypotenuse * twoDimensionHypotenuse + z * z);

		if(threeDimensionHypotenuse < 100000.0)
		{
			LLA[0] = 0.0;
			LLA[1] = 0.0;
			LLA[2] = -1000000.0;
			return LLA;
		}

		// precise calculation of the longitude
		LLA[1] = atan2(y, x);

		// estimates the latitude
		double sinEstimate = sqrt((z * z) / (threeDimensionHypotenuse * threeDimensionHypotenuse));
		double cosEstimate = sqrt((twoDimensionHypotenuse * twoDimensionHypotenuse) / (threeDimensionHypotenuse * threeDimensionHypotenuse));
		double radiusRatio = modRadiusSquared / threeDimensionHypotenuse;
		double amrMinusMaxRatio = alternateModifiedRadius - maximumRadius / threeDimensionHypotenuse;
		double sine = NAN;
		double cosine = NAN;
		double latEstimate = NAN;
		double sinSquared = NAN;

		if(cosEstimate * cosEstimate > constants::STABLE_ASIN_THRESHOLD) // checking to see if in region where asin is stable (+/-57deg)
		{
			sine = (zPositive / threeDimensionHypotenuse)
				   * (1.0
					  + cosEstimate * cosEstimate * (modifiedRadius + radiusRatio + sinEstimate * sinEstimate * amrMinusMaxRatio)
							/ threeDimensionHypotenuse);
			latEstimate = asin(sine);
			sinSquared = sine * sine;
			cosine = sqrt(1.0 - sinSquared);
		}
		else // otherwise estimate cosine and get sine from that
		{
			cosine = (twoDimensionHypotenuse / threeDimensionHypotenuse)
					 * (1.0
						- sinEstimate * sinEstimate * (totalRadius - radiusRatio - cosEstimate * cosEstimate * amrMinusMaxRatio)
							  / threeDimensionHypotenuse);
			latEstimate = acos(cosine);
			sinSquared = 1.0 - (cosine * cosine);
			sine = sqrt(sinSquared);
		}

		// calculate precise latitude and altitude values
		double eccentricityAtLatitude = 1.0 - eccentricitySquared * sinSquared;
		double primeVertical = majorRadius / sqrt(eccentricityAtLatitude);
		double flattenedRadius = eccentrictySquaredAdditiveInverse * primeVertical;

		double remainingXYDistance = twoDimensionHypotenuse - primeVertical * cosine;
		double remainingZDistance = zPositive - flattenedRadius * sine;

		double distanceFromCircleToEllipsoid = cosine * remainingXYDistance + sine * remainingZDistance;
		double distanceFromEstimateToTrue = cosine * remainingZDistance - sine * remainingXYDistance;
		double radiusOfCurvature = distanceFromEstimateToTrue / (flattenedRadius / eccentricityAtLatitude + distanceFromCircleToEllipsoid);

		double latitude = latEstimate + radiusOfCurvature;
		double altitude = distanceFromCircleToEllipsoid + distanceFromEstimateToTrue * radiusOfCurvature / constants::DOUBLE;

		LLA[2] = altitude;
		LLA[0] = ((z < 0.0 ? -1.0 : 1.0) * latitude);
		return LLA;
	}

	// ------------------------------------------------------------------------------------------------
	linearalgebra::Vector<double, 2> math::coordinateTransform::ECEFtoBearingElevation(const linearalgebra::Vector<double, 3>& stateDiff,
																					   const linearalgebra::Matrix<double, 3, 3>& dcm)
	{
		// Declare function constant
		static const double twoPi(constants::TWO_PI);

		// Convert stateDiff to NED
		linearalgebra::Vector<double, 3> stateNED = multiply(dcm, stateDiff);

		// Get useful references
		const double north = stateNED.at(0);
		const double east = stateNED.at(1);
		const double up = (-1.0) * stateNED.at(2);
		const double denominator = std::sqrt(north * north + east * east);

		// Transform stateNED to (az,el) with respect to the observer
		linearalgebra::Vector<double, 2> stateLOS;
		stateLOS.at(0) = std::atan2(east, north);
		stateLOS.at(1) = std::atan2(up, denominator);

		// Ensure we return an azimuth which is within the UCI bounds of 0 to 2pi
		if(stateLOS.at(0) < 0.0)
		{
			stateLOS.at(0) = twoPi - fmod(fabs(stateLOS.at(0)), twoPi);
		}
		else if(stateLOS.at(0) > twoPi)
		{
			stateLOS.at(0) = fmod(stateLOS.at(0), twoPi);
		}

		return stateLOS;
	}

	// ------------------------------------------------------------------------------------------------
	linearalgebra::Matrix<double, 3, 3> math::coordinateTransform::getECEFToNEDDCMSurface(double lat, double lon)
	{
		// Transposing the rotational matrix of the latitude and longitude, to ensure that we are going from ECEF to NED
		// and not from NED to ECEF
		return transpose(getNEDToECEFDCMSurface(lat, lon));
	}

	// ------------------------------------------------------------------------------------------------
	linearalgebra::Matrix<double, 3, 3> math::coordinateTransform::getNEDToECEFDCMSurface(double lat, double lon)
	{
		// assign latitude and longitude to sin and cosine to allow for easier reference
		double sin_lat(std::sin(lat)); // sin(phi)
		double cos_lat(std::cos(lat));
		double sin_lon(std::sin(lon)); // sin(lambda)
		double cos_lon(std::cos(lon));

		// create a rotational matrix
		linearalgebra::Matrix<double, 3, 3> dcm;
		dcm.at(0, 0) = -1.0 * sin_lat * cos_lon;
		dcm.at(0, 1) = -1.0 * sin_lon;
		dcm.at(0, 2) = -1.0 * cos_lat * cos_lon;
		dcm.at(1, 0) = -1.0 * sin_lat * sin_lon;
		dcm.at(1, 1) = cos_lon;
		dcm.at(1, 2) = -1.0 * cos_lat * sin_lon;
		dcm.at(2, 0) = cos_lat;
		dcm.at(2, 1) = 0.0;
		dcm.at(2, 2) = -1.0 * sin_lat;

		// return the rotational matrix
		return dcm;
	}

	// ----------------------------------------------------------------------------
	linearalgebra::Matrix<double, 3, 3> math::coordinateTransform::jacobianAzElRangetoNED(const linearalgebra::Vector<double, 3>& AzElRange)
	{
		// AzElRange corresponds to:
		// Azimuth, measured clockwise about the observer's local horizontal plane starting at true North
		// Elevation, measured from the observer's horizontal plane upwards
		// Range, measured from the observer

		// Create the matrix
		linearalgebra::Matrix<double, 3, 3> jacobian;

		// Store off commonly used values
		const double sinAz(std::sin(AzElRange.at(0)));
		const double cosAz(std::cos(AzElRange.at(0)));
		const double sinEl(std::sin(AzElRange.at(1)));
		const double cosEl(std::cos(AzElRange.at(1)));
		const double range(AzElRange.at(2));

		// First row is the derivative of North position with respect to Az,El,Range respectively
		// North position is Range*cos(Az)*cos(El)
		jacobian.at(0, 0) = (-1.0) * sinAz * cosEl * range;
		jacobian.at(0, 1) = (-1.0) * cosAz * sinEl * range;
		jacobian.at(0, 2) = cosAz * cosEl;

		// Second row is the derivative of East position with respect to Az,El,Range respectively
		// East position is Range*sin(Az)*cos(El)
		jacobian.at(1, 0) = cosAz * cosEl * range;
		jacobian.at(1, 1) = (-1.0) * sinAz * sinEl * range;
		jacobian.at(1, 2) = sinAz * cosEl;

		// Third row is the derivative of Down position with respect to Az,El,Range respectively
		// Down position is Range*sin(-El) = -1.0*Range*sin(El)
		jacobian.at(2, 0) = 0.0;
		jacobian.at(2, 1) = (-1.0) * cosEl * range;
		jacobian.at(2, 2) = (-1.0) * sinEl;

		return jacobian;
	}

	// ----------------------------------------------------------------------------
	linearalgebra::Matrix<double, 2, 3> math::coordinateTransform::jacobianNEDtoAzEl(const linearalgebra::Vector<double, 3>& NED)
	{
		// Initialize result
		linearalgebra::Matrix<double, 2, 3> jacobian;

		// Create useful constants
		const double north(NED.at(0));
		const double east(NED.at(1));
		const double down(NED.at(2));
		const double planarSquared(north * north + east * east);
		const double planarDist(std::sqrt(planarSquared));
		const double rangeSquared(planarSquared + down * down);

		// Populate top row with partial derivatives of AZIMUTH with respect to
		// North, East, and Down, evaluated at the input NED vector
		jacobian.at(0, 0) = (-1.0) * east / planarSquared;
		jacobian.at(0, 1) = north / planarSquared;
		jacobian.at(0, 2) = 0.0;

		// Populate bottom row with partial derivatives of ELEVATION with respect to
		// North, East, and Down, evaluated at the input NED vector
		jacobian.at(1, 0) = north * down / (rangeSquared * planarDist);
		jacobian.at(1, 1) = east * down / (rangeSquared * planarDist);
		jacobian.at(1, 2) = (-1.0) * planarDist / rangeSquared;

		return jacobian;
	}

	// ----------------------------------------------------------------------------
	linearalgebra::Matrix<double, 6, 6> math::coordinateTransform::jacobianNEDtoSpherical(const linearalgebra::Vector<double, 6>& NED)
	{
		// Initialize result
		linearalgebra::Matrix<double, 6, 6> jacobian;

		// Decompose the NED6 vector into the variables
		const double north(NED.at(0));
		const double east(NED.at(1));
		const double down(NED.at(2));
		const double northSpeed(NED.at(3));
		const double eastSpeed(NED.at(4));
		const double downSpeed(NED.at(5));

		// Create useful constants
		const double planarSquared(north * north + east * east);
		const double planarDist(std::sqrt(planarSquared));
		const double rangeSquared(planarSquared + down * down);
		const double range = std::sqrt(rangeSquared);

		// Make sure the product of all the denominator terms is non-zero
		if((range * planarDist) > math::constants::TOLERANCE)
		{
			// Populate top row with partial derivatives of AZIMUTH with respect to
			// North, East, and Down, evaluated at the input NED vector
			jacobian.at(0, 0) = (-1.0) * east / planarSquared;
			jacobian.at(0, 1) = north / planarSquared;
			jacobian.at(0, 2) = 0.0;
			// The derivative of azimuth with respect to any of the NED speeds is 0

			// Populate next row with partial derivatives of ELEVATION with respect to
			// North, East, and Down, evaluated at the input NED vector
			jacobian.at(1, 0) = north * down / (rangeSquared * planarDist);
			jacobian.at(1, 1) = east * down / (rangeSquared * planarDist);
			jacobian.at(1, 2) = (-1.0) * planarDist / rangeSquared;
			// The derivative of elevation with respect to any of the NED speeds is 0

			// Populate the next with partial derivatives of RANGE with respect to
			// North, East and Down, evaluated at the input NED vector
			jacobian.at(2, 0) = north / range;
			jacobian.at(2, 1) = east / range;
			jacobian.at(2, 2) = down / range;
			// The derivative of range with respect to any of the NED speeds is 0

			// Populate the next row with partial derivatives of AZIMUTH RATE with respect to
			// NED position and NED Speeds, evaluated at the input NED vector
			jacobian.at(3, 0) =
				(east * east * eastSpeed + 2.0 * east * north * northSpeed - eastSpeed * north * north) / std::pow(planarSquared, 2.0);
			jacobian.at(3, 1) =
				(east * east * northSpeed - 2.0 * east * eastSpeed * north - north * north * northSpeed) / std::pow(planarSquared, 2.0);
			jacobian.at(3, 2) = 0.0;
			jacobian.at(3, 3) = -east / planarSquared;
			jacobian.at(3, 4) = north / planarSquared;
			jacobian.at(3, 5) = 0.0;

			// Populate next row with partial derivatives of ELEVATION RATE with respect to
			// NED position and NED Speeds, evaluated at the input NED vector
			jacobian.at(4, 0) =
				(down * planarSquared * (-2.0 * north * north * northSpeed - 3.0 * north * east * eastSpeed + northSpeed * east * east)
				 - north * downSpeed * planarSquared * (planarSquared - down * down)
				 + east * std::pow(down, 3.0) * (northSpeed * east - north * eastSpeed))
				/ std::pow(planarSquared, 1.5) / std::pow(range, 4.0);
			jacobian.at(4, 1) =
				(-down * planarSquared * (-north * north * eastSpeed + 3.0 * north * northSpeed * east + 2.0 * east * east * eastSpeed)
				 - east * downSpeed * planarSquared * (planarSquared - down * down)
				 + north * std::pow(down, 3.0) * (north * eastSpeed - northSpeed * east))
				/ std::pow(planarSquared, 1.5) / std::pow(range, 4.0);
			jacobian.at(4, 2) =
				((planarSquared - down * down) * (north * northSpeed + east * eastSpeed) - 2.0 * down * downSpeed * planarSquared)
				/ planarDist / std::pow(range, 4.0);
			jacobian.at(4, 3) = north * down / planarDist / rangeSquared;
			jacobian.at(4, 4) = east * down / planarDist / rangeSquared;
			jacobian.at(4, 5) = planarDist / rangeSquared;

			// Populate the next with partial derivatives of RANGE RATE with respect to
			// NED position and NED Speeds, evaluated at the input NED vector
			jacobian.at(5, 0) =
				(east * east * northSpeed - east * eastSpeed * north - north * down * downSpeed + northSpeed * down * down)
				/ std::pow(range, 3.0);
			jacobian.at(5, 1) =
				-(east * north * northSpeed + east * down * downSpeed - eastSpeed * north * north - eastSpeed * down * down)
				/ std::pow(range, 3.0);
			jacobian.at(5, 2) =
				(east * east * downSpeed - east * eastSpeed * down + north * north * downSpeed - north * northSpeed * down)
				/ std::pow(range, 3.0);
			jacobian.at(5, 3) = north / range;
			jacobian.at(5, 4) = east / range;
			jacobian.at(5, 5) = down / range;
		}									   // else set Jacobian to identity matrix and log an error (this shouldn't ever happen)
		else
		{
			std::cerr << "WARNING: Computing the Jacobian from NED to Spherical involves zero range.\n";

			throw std::domain_error("Attempted to divide by zero.");
		}

		return jacobian;
	}

	// ----------------------------------------------------------------------------
	linearalgebra::Matrix<double, 1, 3> math::coordinateTransform::jacobianAntennaToConic(const linearalgebra::Vector<double, 3>& antennaState)
	{
		// Initialize result
		linearalgebra::Matrix<double, 1, 3> jacobian;

		// Extract components from inputs
		const double x = antennaState.at(0);
		const double y = antennaState.at(1);
		const double z = antennaState.at(2);

		// Define the range and s
		const double range = antennaState.norm();

		// Defensive check
		if(range > math::constants::TOLERANCE)
		{
			// Define some constants
			const double rangeCubed = range * range * range;
			const double s = std::sqrt(1.0 - std::pow(x / range, constants::DOUBLE));

			// The partial derivatives of theta with respect to x, y, z where
			// theta = acos(x / range) and range = sqrt(x ^ 2 + y ^ 2 + z ^ 2)
			jacobian.at(0, 0) = (-1.0 / range) * s;
			jacobian.at(0, 1) = (x * y) / (rangeCubed * s);
			jacobian.at(0, 2) = (x * z) / (rangeCubed * s);
		}
		else
		{
			// Return the Jacobian equal to [1 0 0]
			jacobian.at(0, 0) = 1.0;
		}
		return jacobian;
	}

	// ----------------------------------------------------------------------------
	linearalgebra::Matrix<double, 2, 3> math::coordinateTransform::jacobianAntennaToConicRange(const linearalgebra::Vector<double, 3>& antennaState)
	{
		// Initialize result
		linearalgebra::Matrix<double, 2, 3> jacobian;

		// Extract components from inputs
		const double x = antennaState.at(0);
		const double y = antennaState.at(1);
		const double z = antennaState.at(2);

		// Define the range and s
		const double range = antennaState.norm();

		// Defensive check
		if(range > math::constants::TOLERANCE)
		{
			// Define some constants
			const double inverseRange = 1.0 / range;
			const double s = std::sqrt(1.0 - std::pow(x * inverseRange, constants::DOUBLE));
			const double rangeCubed = range * range * range;

			// The partial derivatives of theta with respect to x, y, z where
			// theta = acos(x / range) and range = sqrt(x ^ 2 + y ^ 2 + z ^ 2)
			jacobian.at(0, 0) = (-inverseRange) * s;
			jacobian.at(0, 1) = (x * y) / (rangeCubed * s);
			jacobian.at(0, 2) = (x * z) / (rangeCubed * s);

			// 2nd row is the derivatives of range w.r.t.x, y, z
			// where range = sqrt(x ^ 2 + y ^ 2 + z ^ 2)
			jacobian.at(1, 0) = x * inverseRange;
			jacobian.at(1, 1) = y * inverseRange;
			jacobian.at(1, 2) = z * inverseRange;
		}
		else
		{
			// Return the Jacobian equal to [1 0 0; 1 0 0]
			jacobian.at(0, 0) = 1.0;
			jacobian.at(1, 0) = 1.0;
		}
		return jacobian;
	}

	// ----------------------------------------------------------------------------
	linearalgebra::Matrix<double, 2, 3> math::coordinateTransform::jacobianAntennaToCosineRange(const linearalgebra::Vector<double, 3>& antennaState)
	{
		// Initialize result
		linearalgebra::Matrix<double, 2, 3> jacobian;

		// Extract components from inputs
		const double x = antennaState.at(0);
		const double y = antennaState.at(1);
		const double z = antennaState.at(2);

		// Define the range and s
		const double range = antennaState.norm();

		// Defensive check
		if(range > math::constants::TOLERANCE)
		{
			// 1st row is the derivatives of cosine w.r.t.x, y, z
			// where cosine = x / range = x component of normalized antennaState
			// (This is done with the quotient rule for partial derivatives)
			const double inverseRange = 1.0 / range;
			const double rangeSquared = range * range;
			jacobian.at(0, 0) = inverseRange * (1.0 - x * x / rangeSquared);
			jacobian.at(0, 1) = inverseRange * (-x * y / rangeSquared);
			jacobian.at(0, 2) = inverseRange * (-x * z / rangeSquared);

			// 2nd row is the derivatives of range w.r.t.x, y, z
			// where range = sqrt(x ^ 2 + y ^ 2 + z ^ 2)
			jacobian.at(1, 0) = x * inverseRange;
			jacobian.at(1, 1) = y * inverseRange;
			jacobian.at(1, 2) = z * inverseRange;
		}
		else
		{
			// Return the Jacobian equal to [1 0 0; 1 0 0]
			jacobian.at(0, 0) = 1.0;
			jacobian.at(1, 0) = 1.0;
		}
		return jacobian;
	}

	// ----------------------------------------------------------------------------
	void math::coordinateTransform::nedToECEFCovariance(linearalgebra::CovarianceMatrix<double, 3>& toUpdateCovariance, const double latitudeRadians,
														const double longitudeRadians)
	{
		// build a rotational matrix for the translation from NED to ECEF
		linearalgebra::Matrix<double, 3, 3> dcm = getNEDToECEFDCMSurface(latitudeRadians, longitudeRadians); // position

		// Multiply the rotational matrix by the ECEF covariance matrix we would like to translate into NED
		linearalgebra::Matrix<double, 3, 3> tempM = dcm * toUpdateCovariance;

		// Multiply the result by the transpose of the rotational matrix
		tempM = tempM * transpose(dcm);

		// Set the matrix to symmetric just in case something went wrong
		// THIS FUNCTION CHECKS IF THE MATRIX IS SYMMETRIC INTERNALLY
		tempM.setToSymmetric();

		// Store the new matrix in the update covariance spot
		toUpdateCovariance = tempM;
	}

	// ----------------------------------------------------------------------------
	void math::coordinateTransform::nedToECEFCovariance(linearalgebra::CovarianceMatrix<double, 6>& toUpdateCovariance,
														const double latitudeRadians, const double longitudeRadians)
	{
		// get the rotational matrix
		linearalgebra::Matrix<double, 6, 6> dcm = getNEDToECEFDCMPositonVelocity(latitudeRadians, longitudeRadians);

		// Multiply the rotational matrix by the ECEF covariance matrix we would like to translate into NED
		linearalgebra::Matrix<double, 6, 6> tempM = dcm * toUpdateCovariance;

		// Multiply the result by the transpose of the rotational matrix
		tempM = tempM * ams::util::math::linearalgebra::transpose(dcm);

		// Set the matrix to symmetric just in case something went wrong
		// THIS FUNCTION CHECKS IF THE MATRIX IS SYMMETRIC INTERNALLY
		tempM.setToSymmetric();

		// Store the new matrix in the update covariance spot
		toUpdateCovariance = tempM;
	}

	// ----------------------------------------------------------------------------
	void math::coordinateTransform::ecefToNEDCovariance(linearalgebra::CovarianceMatrix<double, 3>& toUpdateCovariance, const double latitudeRadians,
														const double longitudeRadians)
	{
		// get the rotational matrix
		linearalgebra::Matrix<double, 3, 3> dcm = getECEFToNEDDCMSurface(latitudeRadians, longitudeRadians);

		// Multiply the rotational matrix by the ECEF covariance matrix we would like to translate into NED
		linearalgebra::Matrix<double, 3, 3> tempM = dcm * toUpdateCovariance;

		// Multiply the result by the transpose of the rotational matrix
		tempM = tempM * ams::util::math::linearalgebra::transpose(dcm);

		// Set the matrix to symmetric just in case something went wrong
		// THIS FUNCTION CHECKS IF THE MATRIX IS SYMMETRIC INTERNALLY
		tempM.setToSymmetric();

		// Store the new matrix in the update covariance spot
		toUpdateCovariance = tempM;
	}

	// ----------------------------------------------------------------------------
	void math::coordinateTransform::ecefToNEDCovariance(linearalgebra::CovarianceMatrix<double, 6>& toUpdateCovariance,
														const double latitudeRadians,
														const double longitudeRadians)
	{
		// We get the latitude and longitude of the entity to allow us to translate from ECEF to NED
		linearalgebra::Matrix<double, 6, 6> dcm =
			ams::util::math::linearalgebra::transpose(getNEDToECEFDCMPositonVelocity(latitudeRadians, longitudeRadians));

		// The matrix math required to translate the covariance matrix from ECEF to NED
		linearalgebra::Matrix<double, 6, 6> tempM = dcm * toUpdateCovariance;
		tempM = tempM * ams::util::math::linearalgebra::transpose(dcm);

		// Set the matrix to symmetric just in case something went wrong
		// THIS FUNCTION CHECKS IF THE MATRIX IS SYMMETRIC INTERNALLY
		tempM.setToSymmetric();

		toUpdateCovariance = tempM;
	}

	// ----------------------------------------------------------------------------
	linearalgebra::Vector<double, 3> math::coordinateTransform::SphericalToECEF(const double azimuthRadians, const double elevationRadians,
																				const double rangeMeters,
																				const linearalgebra::Vector<double, 3>& refECEF)
	{
		// refECEF is the reference to the observer's ECEF Position
		linearalgebra::Vector<double, 3> LLA = ECEFToLLA(refECEF);
		linearalgebra::Vector<double, 3> temp_vector = bearingElevationToUnitVector(azimuthRadians, elevationRadians, LLA);
		// Create placeholder for the result
		linearalgebra::Vector<double, 3> result;

		// Scale unit Line of Sight vector by range
		temp_vector *= rangeMeters;

		// Translate Line of Sight vector by reference point to get the entity's ECEF position
		result = temp_vector + refECEF;

		return result;
	}

	// ----------------------------------------------------------------------------
	linearalgebra::Vector<double, 3> math::coordinateTransform::SphericalToECEF(const double azimuthRadians, const double elevationRadians,
																				const double rangeMeters, const std::vector<double>& LLAofObserver)
	{
		// Create placeholder for the result
		linearalgebra::Vector<double, 3> result;

		// Get unit vector in direction of Line of Sight, in ECEF
		linearalgebra::Vector<double, 3> enuVector;								 // East, North, Up components with R = 1.0.
		enuVector.at(0) = std::cos(elevationRadians) * std::sin(azimuthRadians); // East = R*cos(el)*sin(az)
		enuVector.at(1) = std::cos(elevationRadians) * std::cos(azimuthRadians); // North = R*cos(el)*cos(az)
		enuVector.at(2) = std::sin(elevationRadians);							 // Up = R*sin(el)

		// Get Latitude and Longitude. Altitude isn't needed for this calculation.
		double sin_lat(std::sin(LLAofObserver.at(0))); // sin(phi)
		double cos_lat(std::cos(LLAofObserver.at(0))); // cos(phi)
		double sin_lon(std::sin(LLAofObserver.at(1))); // sin(lambda)
		double cos_lon(std::cos(LLAofObserver.at(1))); // cos(lambda)

		// Build the Direction Cosine Matrix for ENU to ECEF
		linearalgebra::Matrix<double, 3, 3> dcm;
		dcm.buildDCMHelper(sin_lat, cos_lat, sin_lon, cos_lon);

		// multiply the dcm by the vector
		linearalgebra::Vector<double, 3> ECEFLOSVector = dcm * enuVector;

		// Scale unit Line of Sight vector by range
		ECEFLOSVector *= rangeMeters;

		// Transform reference point into ECEF
		linearalgebra::Vector<double, 3> tempLLA;
		tempLLA.at(0) = LLAofObserver.at(0);
		tempLLA.at(1) = LLAofObserver.at(1);
		tempLLA.at(2) = LLAofObserver.at(2);

		linearalgebra::Vector<double, 3> refEcef = LLAToECEF(tempLLA);

		// Translate Line of Sight vector by reference point to get the entity's ECEF position
		result = ECEFLOSVector + refEcef;

		return result;
	}

	//----------------------------------------------------------------------------
	linearalgebra::Vector<double, 6> math::coordinateTransform::SphericalToECEF(const double azimuthRadians, const double elevationRadians,
																				const double rangeMeters, const double azimuthRateRadiansPerSecond,
																				const double elevationRateRadiansPerSecond,
																				const double rangeRateMetersPerSecond,
																				const linearalgebra::Vector<double, 3>& refECEF)
	{
		// Initialize return variable
		linearalgebra::Vector<double, 6> result;

		// Get useful references
		const double cosAz(std::cos(azimuthRadians));
		const double cosEl(std::cos(elevationRadians));
		const double sinAz(std::sin(azimuthRadians));
		const double sinEl(std::sin(elevationRadians));

		linearalgebra::Vector<double, 3> enuVector; // East, North, Up components.
		enuVector.at(0) = rangeRateMetersPerSecond * cosEl * sinAz - rangeMeters * elevationRateRadiansPerSecond * sinEl * sinAz
						  + rangeMeters * azimuthRateRadiansPerSecond * cosEl * cosAz;
		enuVector.at(1) = rangeRateMetersPerSecond * cosEl * cosAz - rangeMeters * elevationRateRadiansPerSecond * sinEl * cosAz
						  - rangeMeters * azimuthRateRadiansPerSecond * cosEl * sinAz;
		enuVector.at(2) = rangeRateMetersPerSecond * sinEl + rangeMeters * elevationRateRadiansPerSecond * cosEl;

		// Get Latitude and Longitude. Altitude isn't needed for this calculation.
		linearalgebra::Vector<double, 3> LLA = ECEFToLLA(refECEF);
		double sin_lat(std::sin(LLA[0])); // sin(phi)
		double cos_lat(std::cos(LLA[0])); // cos(phi)
		double sin_lon(std::sin(LLA[1])); // sin(lambda)
		double cos_lon(std::cos(LLA[1])); // cos(lambda)

		// Converting ENU velocity to ECEF velocity
		const double t(cos_lat * enuVector.at(2) - sin_lat * enuVector.at(1));
		result.at(3) = cos_lon * t - sin_lon * enuVector.at(0);
		result.at(4) = sin_lon * t + cos_lon * enuVector.at(0);
		result.at(5) = sin_lat * enuVector.at(2) + cos_lat * enuVector.at(1);

		// Calling function to convert position
		linearalgebra::Vector<double, 3> tempPos;
		tempPos = SphericalToECEF(azimuthRadians, elevationRadians, rangeMeters, refECEF);
		result.at(0) = tempPos.at(0);
		result.at(1) = tempPos.at(1);
		result.at(2) = tempPos.at(2);

		return result;
	}

	//----------------------------------------------------------------------------
	linearalgebra::CovarianceMatrix<double, 3> math::coordinateTransform::sphericalToECEFcovariance(
		const double azimuthRadians, const double elevationRadians, const double rangeMeters, const double azimuthErrorRadians,
		const double elevationErrorRadians, const linearalgebra::Vector<double, 3>& refECEF)
	{
		// Initialize result to identity matrix
		linearalgebra::CovarianceMatrix<double, 3> result;
		result.setToIdentity();

		// Declare function constant
		static const double defaultAngleError(1e-5); // angle error to use if az or el error is zero

		// If az error = el error != 0, the result will be a scalar multiple of the identity and the rest
		// of the function is unnecessarily complex for determining it. So just populate it manually and return
		if(isNearZero(azimuthErrorRadians - elevationErrorRadians) && !isNearZero(azimuthErrorRadians))
		{
			// All 3 semi-axes will have length R * tan( el error ). In particular, the ellipsoid is spherical
			result *= std::pow(rangeMeters * std::tan(elevationErrorRadians), 2);
		}
		else
		{
			// The lengths of the semi-axes in the az and el directions will be the
			// lengths of the semi-axes of the 2D ellipse formed by the (az,el,r) cone
			// First, default the azimuth error to 1e-5 in case it is zero
			// This will prevent having a semi-axis length of zero (catastrophic!)
			double semiAxisAz = rangeMeters * std::tan(defaultAngleError);
			if(!isNearZero(azimuthErrorRadians))
			{
				semiAxisAz = rangeMeters * std::tan(azimuthErrorRadians); // Length of az semi-axis
			}
			// Same with elevation error
			double semiAxisEl = rangeMeters * std::tan(defaultAngleError);
			if(!isNearZero(elevationErrorRadians))
			{
				semiAxisEl = rangeMeters * std::tan(elevationErrorRadians); // Length of el semi-axis
			}

			// The length of the semi-axis in the range direction will be the max of the other two
			// This is the minimum it must be to capture the necessary covariance information
			const double semiAxisRange(std::max(semiAxisAz, semiAxisEl)); // Length of range semi-axis

			// Compute (unit) vector along LOS, which will orient the ellipsoid in the range direction
			linearalgebra::Vector<double, 3> LLA = ECEFToLLA(refECEF);
			linearalgebra::Vector<double, 3> losVector =
				bearingElevationToUnitVector(azimuthRadians, elevationRadians, LLA); // Orientation of range axis

			// Calculate vectors in the directions of the azimuth and elevation errors
			linearalgebra::Vector<double, 3> azErrorVector(0.0);
			linearalgebra::Vector<double, 3> elErrorVector(0.0);
			// If losVector = (x,y,z) with x = y = 0, set azErrorVector = (1,0,0) and elErrorVector = (0,1,0)
			if(isNearZero(losVector.at(0)) && isNearZero(losVector.at(1)))
			{
				azErrorVector.at(0) = 1.0;
				elErrorVector.at(1) = 1.0;
				// Keep other components at zero
			}
			else // set azErrorVector = (y,-x,0) and elErrorVector equal to their cross product
			{
				azErrorVector.at(0) = losVector.at(1);
				azErrorVector.at(1) = (-1.0) * losVector.at(0); // Orientation of az axis
				// Keep azErrorVector(2) = 0
				elErrorVector = azErrorVector.crossProduct(losVector); // Orientation of el axis
			}

			// Populate the columns of a matrix with the orientations of the axes
			// Note, which vector goes in which column will have no effect on the matrix we return,
			// as long as the order matches the order of the entries of volumeMatrix below
			linearalgebra::CovarianceMatrix<double, 3> orientationMatrix;
			for(int i = 0; i < 3; ++i)
			{
				orientationMatrix.at(i, 0) = azErrorVector.at(i); // Populate 1st column with azErrorVector
				orientationMatrix.at(i, 1) = elErrorVector.at(i); // Populate 2nd column with elErrorVector
				orientationMatrix.at(i, 2) = losVector.at(i);	  // Populate 3rd column with losVector
			}

			// Populate a diagonal matrix with the squares of the lengths of the semi-axes
			linearalgebra::CovarianceMatrix<double, 3> volumeMatrix;
			volumeMatrix.setToZero();
			volumeMatrix.at(0, 0) = semiAxisAz * semiAxisAz;
			volumeMatrix.at(1, 1) = semiAxisEl * semiAxisEl;
			volumeMatrix.at(2, 2) = semiAxisRange * semiAxisRange;

			// Return the matrix representing the ellipsoid with axes lengths and orientations as above
			// Note, the lengths of the vectors we chose to populate orientationMatrix with do not matter,
			// only the orientations, because we are doing the below conjugation, A * B * inverse(A)
			result = orientationMatrix * (volumeMatrix * orientationMatrix.inverse());
		}

		// Set the matrix to symmetric just in case something went wrong
		// THIS FUNCTION CHECKS IF THE MATRIX IS SYMMETRIC INTERNALLY
		result.setToSymmetric();

		return result;
	}

	// ----------------------------------------------------------------------------
	linearalgebra::CovarianceMatrix<double, 3> math::coordinateTransform::getECEFCovarianceFromSpherical(
		const linearalgebra::Vector<double, 3>& AzElRange, const linearalgebra::Vector<double, 3>& refECEF,
		linearalgebra::CovarianceMatrix<double, 3>& covMatrix)
	{
		// Confirm the input is ranged (value is something other than default)
		if(AzElRange.at(2) > math::constants::TOLERANCE)
		{
			// Get the Jacobian given the AzElRange
			const auto jacobianAzElRangeToNED = jacobianAzElRangetoNED(AzElRange);

			// Get the DCM to convert between NED and ECEF (3x3)
			linearalgebra::Vector<double, 3> LLA = ECEFToLLA(refECEF);
			const auto dcmNEDtoECEF = getNEDToECEFDCMSurface(LLA[0], LLA[1]);

			// Transform the covariance matrix from AzElRange to ECEF, and store back in original variable
			auto covMatrixNED = covMatrix.transform(jacobianAzElRangeToNED);
			covMatrix = covMatrixNED.transform(dcmNEDtoECEF);
		}
		else
		{
			std::cerr << "WARNING: Passed unranged vector into function requiring a ranged vector!\n";
			throw std::domain_error("Attempted to divide by zero.");
		}

		// Set the matrix to symmetric just in case something went wrong
		// THIS FUNCTION CHECKS IF THE MATRIX IS SYMMETRIC INTERNALLY
		covMatrix.setToSymmetric();

		return covMatrix;
	}

	// ----------------------------------------------------------------------------
	linearalgebra::CovarianceMatrix<double, 2> math::coordinateTransform::getAzElCovarianceFromECEF(
		const linearalgebra::Vector<double, 3>& observerLLA, const linearalgebra::Vector<double, 3>& stateECEF,
		const linearalgebra::CovarianceMatrix<double, 3>& covarianceECEF)
	{
		// First, get the DCM (Direction Cosine linearalgebra::Matrix) for the ECEF -> NED transformation
		// and use it to transform stateECEF from ECEF to NED with respect to the observer
		linearalgebra::Matrix<double, 3, 3> dcmECEFtoNED = getECEFToNEDDCMSurface(observerLLA.at(0), observerLLA.at(1));
		const linearalgebra::Vector<double, 3> observerECEF = LLAToECEF(observerLLA);

		linearalgebra::Vector<double, 3> stateDiff(stateECEF);
		stateDiff -= observerECEF;
		const linearalgebra::Vector<double, 3> stateNED(dcmECEFtoNED * stateDiff); // stateNED = DCM * ( stateECEF - observerECEF )

		// Now get the Jacobian for the NED -> (az,el) transformation, and use it
		// and the DCM to transform covarianceECEF from ECEF to (az,el)
		const linearalgebra::Matrix<double, 2, 3> jacobian(jacobianNEDtoAzEl(stateNED));
		linearalgebra::CovarianceMatrix<double, 3> covarianceNED = covarianceECEF.transform(dcmECEFtoNED);
		linearalgebra::Matrix<double, 2, 2> covarianceAzElTemp =
			ams::util::math::linearalgebra::multiply(jacobian, (covarianceNED * ams::util::math::linearalgebra::transpose(jacobian)));

		// Convert covarianceAzEl from a Matrix type to a CovarianceMatrix type
		linearalgebra::CovarianceMatrix<double, 2> covarianceAzEl;
		covarianceAzEl.at(0, 0) = covarianceAzElTemp.at(0, 0);
		covarianceAzEl.at(0, 1) = covarianceAzElTemp.at(0, 1);
		covarianceAzEl.at(1, 0) = covarianceAzElTemp.at(1, 0);
		covarianceAzEl.at(1, 1) = covarianceAzElTemp.at(1, 1);

		// Set the matrix to symmetric just in case something went wrong
		// THIS FUNCTION CHECKS IF THE MATRIX IS SYMMETRIC INTERNALLY
		covarianceAzEl.setToSymmetric();

		return covarianceAzEl;
	}

	// ----------------------------------------------------------------------------
	linearalgebra::CovarianceMatrix<double, 6> math::coordinateTransform::getSphericalCovarianceFromECEF(
		const linearalgebra::Vector<double, 6>& observerStateECEF, const linearalgebra::Vector<double, 6>& stateECEF,
		const linearalgebra::CovarianceMatrix<double, 6>& covarianceECEF)
	{
		// First, get the DCM (Direction Cosine linearalgebra::Matrix) for the ECEF -> NED transformation
		// and use it to transform stateECEF from ECEF to NED with respect to the observer
		const linearalgebra::Vector<double, 3> observerPosition(observerStateECEF.at(0), observerStateECEF.at(1), observerStateECEF.at(2));
		const auto observerLLA = ECEFToLLA(observerPosition);

		const linearalgebra::Matrix<double, 6, 6> dcmECEFtoNED =
			ams::util::math::linearalgebra::transpose(getNEDToECEFDCMPositonVelocity(observerLLA.at(0), observerLLA.at(1)));

		linearalgebra::Vector<double, 6> stateDiff(stateECEF);
		stateDiff -= observerStateECEF;
		const linearalgebra::Vector<double, 6> stateNED(
			ams::util::math::linearalgebra::multiply(dcmECEFtoNED, stateDiff)); // stateNED = DCM * ( stateECEF - observerECEF )

		// Now get the Jacobian for the NED -> spherical transformation, and use it
		// and the DCM to transform covarianceECEF from ECEF to (az,el)
		const linearalgebra::Matrix<double, 6, 6> jacobian(jacobianNEDtoSpherical(stateNED));
		const linearalgebra::CovarianceMatrix<double, 6> covarianceNED(covarianceECEF.transform(dcmECEFtoNED));
		linearalgebra::CovarianceMatrix<double, 6> covarianceSpherical(covarianceNED.transform(jacobian));

		// Set the matrix to symmetric just in case something went wrong
		// THIS FUNCTION CHECKS IF THE MATRIX IS SYMMETRIC INTERNALLY
		covarianceSpherical.setToSymmetric();

		return covarianceSpherical;
	}

	//----------------------------------------------------------------------------
	linearalgebra::Vector<double, 6> math::coordinateTransform::ECEFtoSpherical(const linearalgebra::Vector<double, 6>& stateDifferenceECEF,
																				const linearalgebra::Matrix<double, 6, 6>& dcmECEFtoNED)
	{
		// Convert stateDiff to NED
		linearalgebra::Vector<double, 6> stateNED = ams::util::math::linearalgebra::multiply(dcmECEFtoNED, stateDifferenceECEF);

		// Get useful references (positions)
		const double north = stateNED.at(0);
		const double east = stateNED.at(1);
		const double up = (-1.0) * stateNED.at(2);
		const double denominator = std::sqrt(north * north + east * east);
		const double range = std::sqrt(north * north + east * east + up * up);

		// Get useful references (speeds)
		const double northSpeed = stateNED.at(3);
		const double eastSpeed = stateNED.at(4);
		const double upSpeed = (-1.0) * stateNED.at(5);

		// Transform stateNED to (az,el,R,aldot,eldot,Rdot) with respect to the observer
		linearalgebra::Vector<double, 6> stateLOS;

		// Check that any number used in the denominator is non-zero
		if((range * denominator) > math::constants::TOLERANCE)
		{
			stateLOS.at(0) = std::atan2(east, north);
			stateLOS.at(1) = std::atan2(up, denominator);
			stateLOS.at(2) = range;
			stateLOS.at(3) = (north * eastSpeed - east * northSpeed) / denominator / denominator;
			stateLOS.at(4) =
				(east * east * upSpeed + north * north * upSpeed - north * up * northSpeed - east * up * eastSpeed) / range / range / denominator;
			stateLOS.at(5) = (north * northSpeed + east * eastSpeed + up * upSpeed) / range;

			// Ensure we return an azimuth which is within the UCI bounds of 0 to 2pi (atan2 is -pi to pi)
			if(stateLOS.at(0) < 0.0)
			{
				stateLOS.at(0) += math::constants::TWO_PI;
			}
		} // else leave state vector as all zeros and log an error (this shouldn't ever happen)
		else
		{
			std::cerr << "WARNING: Conversion from ECEF to Spherical involves zero range.\n";
			throw std::domain_error("Attempted to divide by zero.");
		}

		return stateLOS;
	}

	// ----------------------------------------------------------------------------
	linearalgebra::Vector<double, 3> math::coordinateTransform::bearingElevationToUnitVector(const double azimuthRadians,
																							 const double elevationRadians,
																							 const linearalgebra::Vector<double, 3>& LLA)
	{
		// get references to azimuth and elevation

		linearalgebra::Vector<double, 3> enuVector;								 // East, North, Up components with R = 1.0.
		enuVector.at(0) = std::cos(elevationRadians) * std::sin(azimuthRadians); // East = R*cos(el)*sin(az)
		enuVector.at(1) = std::cos(elevationRadians) * std::cos(azimuthRadians); // North = R*cos(el)*cos(az)
		enuVector.at(2) = std::sin(elevationRadians);							 // Up = R*sin(el)

		// Get Latitude and Longitude. Altitude isn't needed for this calculation.
		double sin_lat(std::sin(LLA[0])); // sin(phi)
		double cos_lat(std::cos(LLA[0])); // cos(phi)
		double sin_lon(std::sin(LLA[1])); // sin(lambda)
		double cos_lon(std::cos(LLA[1])); // cos(lambda)

		// Build the Direction Cosine Matrix for ENU to ECEF
		linearalgebra::Matrix<double, 3, 3> dcm;
		dcm.buildDCMHelper(sin_lat, cos_lat, sin_lon, cos_lon);

		// multiply the dcm by the vector
		linearalgebra::Vector<double, 3> ECEFLOSVector = dcm * enuVector;

		return ECEFLOSVector;
	}

	//-------------------------------------------------------------------------------------------------------------------------
	linearalgebra::Matrix<double, 6, 6> math::coordinateTransform::getNEDToECEFDCMPositonVelocity(const double latRadians,
																								  const double lonRadians)
	{
		// assign latitude and longitude to sin and cosine to allow for easier reference
		double sin_lat(std::sin(latRadians)); // sin(phi)
		double cos_lat(std::cos(latRadians));
		double sin_lon(std::sin(lonRadians)); // sin(lambda)
		double cos_lon(std::cos(lonRadians));

		// create a rotational matrix
		linearalgebra::Matrix<double, 6, 6> dcm;
		dcm.at(0, 0) = -1.0 * sin_lat * cos_lon;
		dcm.at(0, 1) = -1.0 * sin_lon;
		dcm.at(0, 2) = -1.0 * cos_lat * cos_lon;
		dcm.at(0, 3) = 0.0;
		dcm.at(0, 4) = 0.0;
		dcm.at(0, 5) = 0.0;
		dcm.at(1, 0) = -1.0 * sin_lat * sin_lon;
		dcm.at(1, 1) = cos_lon;
		dcm.at(1, 2) = -1.0 * cos_lat * sin_lon;
		dcm.at(1, 3) = 0.0;
		dcm.at(1, 4) = 0.0;
		dcm.at(1, 5) = 0.0;
		dcm.at(2, 0) = cos_lat;
		dcm.at(2, 1) = 0.0;
		dcm.at(2, 2) = -1.0 * sin_lat;
		dcm.at(2, 3) = 0.0;
		dcm.at(2, 4) = 0.0;
		dcm.at(2, 5) = 0.0;
		dcm.at(3, 0) = 0.0;
		dcm.at(3, 1) = 0.0;
		dcm.at(3, 2) = 0.0;
		dcm.at(3, 3) = -1.0 * sin_lat * cos_lon;
		dcm.at(3, 4) = -1.0 * sin_lon;
		dcm.at(3, 5) = -1.0 * cos_lat * cos_lon;
		dcm.at(4, 0) = 0.0;
		dcm.at(4, 1) = 0.0;
		dcm.at(4, 2) = 0.0;
		dcm.at(4, 3) = -1.0 * sin_lat * sin_lon;
		dcm.at(4, 4) = cos_lon;
		dcm.at(4, 5) = -1.0 * cos_lat * sin_lon;
		dcm.at(5, 0) = 0.0;
		dcm.at(5, 1) = 0.0;
		dcm.at(5, 2) = 0.0;
		dcm.at(5, 3) = cos_lat;
		dcm.at(5, 4) = 0.0;
		dcm.at(5, 5) = -1.0 * sin_lat;

		// return the rotational matrix
		return dcm;
	}

} // namespace ams::util::math
