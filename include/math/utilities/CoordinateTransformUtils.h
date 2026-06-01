/// \file CoordinateTransformUtils.h
/// \brief Contains functions that manipulate coordinate systems
#ifndef COORDINATE_TRANSFORM_UTILS_H
#define COORDINATE_TRANSFORM_UTILS_H

#include <math/linearalgebra/CovarianceMatrix.h>
#include <math/linearalgebra/Matrix.h>
#include <math/linearalgebra/Vector.h>
#include <math/units/Radian.h>
#include <math/utilities/Constants.h>
#include <memory>
#include <utility>
#include <vector>

/// \namespace ams math utils
/// \brief A namespace for Government Reference Architecture Math Utilities.
namespace ams::util::math::coordinateTransform
{
	/// \namespace math
	/// \brief A namespace forcoordinate transforms.

	/// \brief Converts an (az,el,range) position w.r.t. an observer to an ECEF position
	/// Initial units are (radians,radians,meters); final units are (meters,meters,meters)
	/// \param[in] targetAzElRange linearalgebra::Vector representing the (az,el,range) position to be converted
	/// \param[in] observerECEF linearalgebra::Vector representing the ECEF position of the observer
	/// \param[in] dcm The prepopulated linearalgebra::Matrix for NED-to-ECEF conversion w.r.t. this observer
	/// \return linearalgebra::Vector representing the ECEF position of the target
	linearalgebra::Vector<double, 3> AzElRangeToECEF(const linearalgebra::Vector<double, 3>& targetAzElRange,
													 const linearalgebra::Vector<double, 3>& observerECEF,
													 const linearalgebra::Matrix<double, 3, 3>& dcm);

	/// \brief Function to determine the linearalgebra::Matrix needed to rotate a cartesian coordinate system
	/// from its reference coordinate system to a new frame (e.g. body, emitter, etc.)
	/// Performed in a Yaw, Pitch, Roll order
	/// \param[in] yaw Yaw value in radians about the original +Z axis (performed first)
	/// \param[in] pitch Pitch value in radians about the +Y axis after the Yaw rotation
	/// \param[in] roll Roll value in radians about the +X axis after the Pitch rotation
	/// \return Rotation linearalgebra::Matrix that goes from one right-handed Cartesian coordinate system to a new
	/// one \throw Could throw if an argument is +/- infinity
	linearalgebra::Matrix<double, 3, 3> eulerRotationMatrix(const Radian& yaw, const Radian& pitch, const Radian& roll);

	/// \brief Determines yaw, pitch, roll angles corresponding to a given rotation linearalgebra::Matrix,
	/// i.e. the inverse of eulerRotationMatrix
	/// \param[in] rotationMatrix The rotation linearalgebra::Matrix whose Euler angles are to be extracted
	/// \return Pointer to a linearalgebra::Vector of Radians containing the Euler angles in the order (yaw,pitch,roll)
	/// Note, function returns a null pointer if input linearalgebra::Matrix causes isValidAsRotation to return false
	std::shared_ptr<linearalgebra::Vector<Radian, 3>> eulerAngles(const linearalgebra::Matrix<double, 3, 3>& rotationMatrix);

	/// \brief Provides the azimuth and elevation that an antenna needs
	/// to look at, given the platfom's azimuth and elevation (keyed off north)
	/// \param[in] platformAzEl linearalgebra::Vector representing the azimuth and elevation
	/// of the platform keyed off north in radians
	/// \param[in] bodyYPR A 3x1 linearalgebra::Vector that defines the platform's yaw, pitch,
	/// and roll respectively, in radians, relative to true north and local level
	/// \param[in] mountingYPR A 3x1 linearalgebra::Vector that defines how the antenna is mounted to the platform,
	/// given its mounting angles, which are relative to forward/right/down/ platform coordinate system
	/// \return linearalgebra::Vector of the new azmiuth (0 to 2pi) and elevation (-pi/2 to pi/2)
	/// that the antenna needs to look at
	/// \throw Could throw if an argument is +/- infinity
	linearalgebra::Vector<Radian, 2> getAntennaAzElFromPlatform(const linearalgebra::Vector<Radian, 2>& platformAzEl,
																const linearalgebra::Vector<Radian, 3>& bodyYPR,
																const linearalgebra::Vector<Radian, 3>& mountingYPR);

	/// \brief Provides the azimuth and elevation that a platform needs
	/// to look at, given the antenna's azimuth and elevation
	/// \param[in] antennaAzEl linearalgebra::Vector representing the azimuth and elevation
	/// of the antenna keyed off itself in radians
	/// \param[in] mountingYPR A 3x1 linearalgebra::Vector that defines how the antenna is mounted to the platform,
	/// given its mounting angles, which are relative to forward/right/down/ platform coordinate system
	/// \param[in] bodyYPR A 3x1 linearalgebra::Vector that defines the platform's yaw, pitch,
	/// and roll respectively, in radians, relative to true north and local level
	/// \return linearalgebra::Vector of the new azmiuth (0 to 2pi) and elevation (-pi/2 to pi/2)
	/// that the antenna needs to look at
	/// \throw Could throw if an argument is +/- infinity
	linearalgebra::Vector<Radian, 2> getPlatformAzElFromAntenna(const linearalgebra::Vector<Radian, 2>& antennaAzEl,
																const linearalgebra::Vector<Radian, 3>& mountingYPR,
																const linearalgebra::Vector<Radian, 3>& bodyYPR);

	/// \brief Given a conic angle and conic direction, returns a conic angle and direction where the
	/// angle is less than 90 degrees
	/// \param[in] conicAngle The conic angle in Radians
	/// \param[in] conicDirection A linearalgebra::Vector representing the direction of the baseline, in any
	/// coordinate system \return a pair representing the transformed angle and direction
	std::pair<Radian, linearalgebra::Vector<double, 3>> constrainConicToPiOverTwo(const Radian& conicAngle,
																				  const linearalgebra::Vector<double, 3>& conicDirection);

	/// LLA/ECEF/NED Unit Conversions ------------------------------------------------

	/// \brief Takes in a linearalgebra::Vector, fixedPoint, and transforms it from ECEF back to WGS84.
	/// \param ECEF representing thelinearalgebra::Vector
	/// \return linearalgebra::Vector representing the LLA
	linearalgebra::Vector<double, 3> ECEFToLLA(const linearalgebra::Vector<double, 3>& ECEF);

	/// \brief Takes in a linearalgebra::Vector, fixedPoint, and transforms the coordinates from WGS84 to ECEF.
	/// \param LLA representing the linearalgebra::Vector
	/// \return linearalgebra::Vector representing the ECEF
	linearalgebra::Vector<double, 3> LLAToECEF(const linearalgebra::Vector<double, 3>& LLA);

	/// ECEF/NED Covariance Conversions --------------------------------------------

	/// \brief gets the rotational linearalgebra::Matrix(DCM) to be used in the translation of a NED Covariance
	/// linearalgebra::Matrix to a ECEF Covariance linearalgebra::Matrix \param lat Value representing the latitude
	/// of the LLA Vector we are changing to \param lon Value representing the latitude of the LLA Vector we are
	/// changing to \return linearalgebra::Matrix is the surface rotational linearalgebra::Matrix(DCM)
	linearalgebra::Matrix<double, 3, 3> getECEFToNEDDCMSurface(double lat, double lon);

	/// \brief gets the rotational linearalgebra::Matrix(DCM) to be used in the translation of a NED Covariance
	/// linearalgebra::Matrix to a ECEF Covariance linearalgebra::Matrix \param lat Value representing the latitude
	/// of the LLA Vector we are changing from \param lon Value representing the latitude of the LLA Vector we are
	/// changing from \return linearalgebra::Matrix is the surface rotational linearalgebra::Matrix(DCM)
	linearalgebra::Matrix<double, 3, 3> getNEDToECEFDCMSurface(double lat, double lon);

	/// Line of Sight/ECEF State Conversion --------------------------------------------------------------------------------

	/// \brief Converts an ECEF position to an (az,el) position with respect to an observer
	/// \note This function requires the user to pre-populate and pass in the ECEF to NED DCM with the observer's
	/// LLA \param[in] stateDiff linearalgebra::Vector of length 3 which is the result of the subtraction E - O, where E and O are
	/// the ECEF positions of the Entity and of the Observer, respectively \param[in] dcm linearalgebra::Matrix representing the
	/// pre-poluated ECEF to NED DCM \return linearalgebra::Vector representing the (az,el) position with respect to the observer
	linearalgebra::Vector<double, 2> ECEFtoBearingElevation(const linearalgebra::Vector<double, 3>& stateDiff,
															const linearalgebra::Matrix<double, 3, 3>& dcm);

	/// Jacobians  ---------------------------------------------------------

	/// \brief Calculates the Jacobian linearalgebra::Matrix for moving from Azimuth, Elevation, Range to North, East, Down
	/// \param[in] AzElRrange - linearalgebra::Vector containing the azimuth (radians), elevation (radians) and range
	/// (meters) \return A 3x3 linearalgebra::Matrix containing the Jacobian linearalgebra::Matrix
	linearalgebra::Matrix<double, 3, 3> jacobianAzElRangetoNED(const linearalgebra::Vector<double, 3>& AzElRrange);

	/// \brief Calculates the Jacobian linearalgebra::Matrix for moving from North, East, Down to Azimuth, Elevation
	/// \param[in] NED - linearalgebra::Vector containing the North, East, Down components about which the Jacobian
	/// will be linearized \return A 2x3 linearalgebra::Matrix containing the Jacobian linearalgebra::Matrix
	linearalgebra::Matrix<double, 2, 3> jacobianNEDtoAzEl(const linearalgebra::Vector<double, 3>& NED);

	/// \brief Calculates the Jacobian Matrix for moving from North, East, Down, North Speed, East Speed, Down
	/// Speed to Spherical coordinates \param[in] NED - Vector containing the North, East, Down components and
	/// their speeds about which the Jacobian will be linearized \return A 6x6 matrix containing the Jacobian matrix
	linearalgebra::Matrix<double, 6, 6> jacobianNEDtoSpherical(const linearalgebra::Vector<double, 6>& NED);
	/// \brief Calculates the Jacobian linearalgebra::Matrix for moving from Antenna coordinates to a conic angle
	/// \note The baseline (axis about which the conic is revolved) is the +X axis in the Antenna coordinate frame
	/// \param[in] antennaState - linearalgebra::Vector containing the X,Y,Z coordinates of the target in the Antenna coordinate
	/// frame \return A 1x3 linearalgebra::Matrix with the Jacobian transforming from the Cartesian Antenna frame to the conic angle
	linearalgebra::Matrix<double, 1, 3> jacobianAntennaToConic(const linearalgebra::Vector<double, 3>& antennaState);

	/// \brief Calculates the Jacobian linearalgebra::Matrix for moving from Antenna coordinates to a conic angle
	/// \note The baseline (axis about which the conic is revolved) is the +X axis in the Antenna coordinate frame
	/// \param[in] antennaState - linearalgebra::Vector containing the X,Y,Z coordinates of the target in the Antenna coordinate
	/// frame \return A 1x3 linearalgebra::Matrix with the Jacobian transforming from the Cartesian Antenna frame to the conic angle
	linearalgebra::Matrix<double, 1, 3> jacobianAntennaToConic(const linearalgebra::Vector<double, 3>& antennaState);

	/// \brief Calculates the Jacobian linearalgebra::Matrix for moving from Antenna coordinates to a conic angle and range
	/// \note The baseline (axis about which the conic is revolved) is the +X axis in the Antenna coordinate frame
	/// \param[in] antennaState - linearalgebra::Vector containing the X,Y,Z coordinates of the target in the Antenna coordinate frame
	/// \return A 2x3 linearalgebra::Matrix with the Jacobian transforming from the Cartesian Antenna frame to the conic angle and range
	linearalgebra::Matrix<double, 2, 3> jacobianAntennaToConicRange(const linearalgebra::Vector<double, 3>& antennaState);

	/// \brief Calculates the Jacobian linearalgebra::Matrix for moving from Antenna coordinates to a cosine of the conic angle and range
	/// \note The baseline (axis about which the conic is revolved) is the +X axis in the Antenna coordinate frame
	/// \param[in] antennaState - linearalgebra::Vector containing the X,Y,Z coordinates of the target in the Antenna coordinate frame
	/// \return A 2x3 linearalgebra::Matrix with the Jacobian transforming from the Cartesian Antenna frame to the cosine of the conic angle and
	/// range
	linearalgebra::Matrix<double, 2, 3> jacobianAntennaToCosineRange(const linearalgebra::Vector<double, 3>& antennaState);

	/// ECEF/NED Covariance Conversions --------------------------------------------

	/// \brief translates a three-state NED CovarianceMatrix into a ECEF CovarianceMatrix
	/// \param[in,out] toUpdateCovariance is the NED CovarianceMatrix that will be translated into a ECEF CovarianceMatrix
	/// \param[in] latitudeRadians of the covariance matrix we are translating from
	/// \param[in] longitudeRadians of the covariance matrix we are translating from
	void nedToECEFCovariance(linearalgebra::CovarianceMatrix<double, 3>& toUpdateCovariance, const double latitudeRadians,
							 const double longitudeRadians);

	/// \brief translates a six-state NED CovarianceMatrix into a ECEF Covariance matrix
	/// \param[in,out] toUpdateCovariance is the NED CovarianceMatrix that will be translated into a ECEF CovarianceMatrix
	/// \param[in] latitudeRadians of the covariance matrix we are translating from
	/// \param[in] longitudeRadians of the covariance matrix we are translating from
	void nedToECEFCovariance(linearalgebra::CovarianceMatrix<double, 6>& toUpdateCovariance, const double latitudeRadians,
							 const double longitudeRadians);

	/// \brief translates a three-state ECEF CovarianceMatrix into a NED CovarianceMatrix
	/// \param[in,out] toUpdateCovariance is the ECEF Covariance Matrix that will be translated into a NED Covariance Matrix
	/// \param[in] latitudeRadians of the covariance matrix we are translating to
	/// \param[in] longitudeRadians of the covariance matrix we are translating to
	void ecefToNEDCovariance(linearalgebra::CovarianceMatrix<double, 3>& toUpdateCovariance, const double latitudeRadians,
							 const double longitudeRadians);

	/// \brief translates a six-state ECEF CovarianceMatrix into a NED CovarianceMatrix
	/// \param[in,out] toUpdateCovariance is the ECEF Covariance Matrix that will be translated into a NED Covariance Matrix
	/// \param[in] latitudeRadians of the covariance matrix we are translating to
	/// \param[in] longitudeRadians of the covariance matrix we are translating to
	void ecefToNEDCovariance(linearalgebra::CovarianceMatrix<double, 6>& toUpdateCovariance, const double latitudeRadians,
							 const double longitudeRadians);

	/// Spherical/ECEF State Conversion --------------------------------------------------------------------------------

	/// \brief Takes two vectors and a range in local coordinates and gives a point in ECEF that represents the end
	/// point of this vector.
	/// \param[in] azimuthRadians Azimuth of the Line of Sight
	/// \param[in] elevationRadians Elevation of the Line of Sight
	/// \param[in] rangeMeters Distance/Range
	/// \param[in] refECEF Reference to the observer's ECEF position
	/// \return Ecef point of the line of sight with range
	linearalgebra::Vector<double, 3> SphericalToECEF(const double azimuthRadians, const double elevationRadians, const double rangeMeters,
													 const linearalgebra::Vector<double, 3>& refECEF);

	/// \brief Takes a Line of Sight and a range in local coordinates and gives a point in ECEF that represents the
	/// end point of this vector.
	/// \param[in] azimuthRadians Azimuth of the observer relative to the observed
	/// \param[in] elevationRadians elevation of the observer relative to the observed
	/// \param[in] rangeMeters Range from the observer to the observed
	/// \param[in] LLAofObserver The LLA of the observer
	/// \return Ecef point of the line of sight with range
	linearalgebra::Vector<double, 3> SphericalToECEF(const double azimuthRadians, const double elevationRadians, const double rangeMeters,
													 const std::vector<double>& LLAofObserver);

	/// \brief Takes a velocity vector in ENU (or NED) and converts to ECEF
	/// \param[in] azimuthRadians Azimuth of the observer relative to the observed
	/// \param[in] elevationRadians elevation of the observer relative to the observed
	/// \param[in] rangeMeters Range from the observer to the observed
	/// \param[in] azimuthRateRadiansPerSecond Azimuth rate of change
	/// \param[in] elevationRateRadiansPerSecond Elevation rate of change
	/// \param[in] rangeRateMetersPerSecond Range rate of change
	/// \param[in] refECEF Reference to the observer's ECEF position
	/// \return The ECEF position of the entity
	linearalgebra::Vector<double, 6> SphericalToECEF(const double azimuthRadians, const double elevationRadians,
													 const double rangeMeters, const double azimuthRateRadiansPerSecond,
													 const double elevationRateRadiansPerSecond, const double rangeRateMetersPerSecond,
													 const linearalgebra::Vector<double, 3>& refECEF);

	/// \brief Takes a ranged line of sight (az,el,r) and constructs the covariance matrix
	/// representing an ellipsoid around its position in ECEF used for angle-only IPM scoring
	/// \param[in] azimuthRadians Azimuth of the observer relative to the observed
	/// \param[in] elevationRadians elevation of the observer relative to the observed
	/// \param[in] rangeMeters Range from the observer to the observed
	/// \param[in] azimuthErrorRadians Double value representing the standard deviation of the azimuth uncertainty
	/// \param[in] elevationErrorRadians Double value representing the standard deviation of the elevation uncertainty
	/// \return linearalgebra::CovarianceMatrix representing an ECEF position ellipsoid used in angle-only scoring
	linearalgebra::CovarianceMatrix<double, 3> sphericalToECEFcovariance(const double azimuthRadians, const double elevationRadians,
																		 const double rangeMeters, const double azimuthErrorRadians,
																		 const double elevationErrorRadians,
																		 const linearalgebra::Vector<double, 3>& refECEF);

	/// \brief Generates an ECEF covariance matrix for an entity pointed at by a ranged Line of Sight
	/// \param[in] AzElRange Vector containing azimuth, elevation, and range (Line of Sight)
	/// \param[in] refECEF Reference to the observer's ECEF position
	/// \param[in] covMatrix CovarianceMatrix in Spherical to be transformed to ECEF
	/// \return A 3x3 ECEF Covariance Matrix
	linearalgebra::CovarianceMatrix<double, 3> getECEFCovarianceFromSpherical(const linearalgebra::Vector<double, 3>& AzElRange,
																			  const linearalgebra::Vector<double, 3>& refECEF,
																			  linearalgebra::CovarianceMatrix<double, 3>& covMatrix);

	/// \brief Generates an (az,el) covariance matrix for an ECEF entity, with respect to an observer
	/// \param[in] observerLLA - A Vector containing the LLA of the observer
	/// \param[in] stateECEF - A Vector holding the ECEF position of the entity
	/// \param[in] covarianceECEF - A 3x3 Covariance Matrix representing the ECEF position-position covariance of the entity, ideally we would
	/// want this to be const but becuase of how it is called in IPMScoringStrategy it can not be \return A 2x2 (az,el) Covariance Matrix
	linearalgebra::CovarianceMatrix<double, 2> getAzElCovarianceFromECEF(const linearalgebra::Vector<double, 3>& observerLLA,
																		 const linearalgebra::Vector<double, 3>& stateECEF,
																		 const linearalgebra::CovarianceMatrix<double, 3>& covarianceECEF);

	/// \brief Generates an (az,el) covariance matrix for an ECEF entity, with respect to an observer
	/// \param[in] observerStateECEF - A Vector containing the ECEF position/velocity of the observer
	/// \param[in] stateECEF - A Vector holding the ECEF position/velocity of the entity
	/// \param[in] covarianceECEF - A 6x6 Covariance Matrix representing the ECEF covariance of the entity
	/// \return A 6x6 spherical (Az/El/R/Azdot/Eldot/Rdot) Covariance Matrix representing the line of sight covariance
	linearalgebra::CovarianceMatrix<double, 6> getSphericalCovarianceFromECEF(
		const linearalgebra::Vector<double, 6>& observerStateECEF, const linearalgebra::Vector<double, 6>& stateECEF,
		const linearalgebra::CovarianceMatrix<double, 6>& covarianceECEF);

	/// \brief Converts an ECEF position to an (az,el,R,azdot,eldot,Rdot) vector with respect to an observer
	/// \note This function requires the user to pre-populate and pass in the ECEF to NED DCM with the observer's LLA
	/// \param[in] stateDifferenceECEF Vector of length 3 which is the result of the subtraction E - O,
	/// where E and O are the ECEF positions of the Entity and of the Observer, respectively
	/// \param[in] dcmECEFtoNED Matrix representing the pre-poluated ECEF to NED DCM
	/// \return Vector representing the (az,el,R,azdot,eldot,Rdot) position with respect to the observer
	linearalgebra::Vector<double, 6> ECEFtoSpherical(const linearalgebra::Vector<double, 6>& stateDifferenceECEF,
													 const linearalgebra::Matrix<double, 6, 6>& dcmECEFtoNED);

	/// \brief Takes an azimuth, eleveation, and LLA vector and gives a unit vector in ECEF pointing from the
	/// observer to the entity.
	/// \param[in] azimuthRadians of Line of Sight
	/// \param[in] elevationRadians of Line of Sight
	/// \param[in] LLA The LLA representation of the observer associated with the Line of Sight
	/// \return Unit vector of the Line of Sight
	linearalgebra::Vector<double, 3> bearingElevationToUnitVector(const double azimuthRadians, const double elevationRadians,
																  const linearalgebra::Vector<double, 3>& LLA);

	/// \brief gets the rotational matrix(DCM) to be used in the translation of a NED Covariance Matrix to a ECEF Covariance Matrix
	/// \param[in] latRadians Value representing the latitude of the LLAVector we are changing from
	/// \param[in] lonRadians Value representing the latitude of the LLAVector we are changing from
	/// \return Matrix is the air rotational matrix(DCM)
	linearalgebra::Matrix<double, 6, 6> getNEDToECEFDCMPositonVelocity(const double latRadians, const double lonRadians);
} // namespace ams::util::math::coordinateTransform

#endif // COORDINATE_TRANSFORM_UTILS_H
