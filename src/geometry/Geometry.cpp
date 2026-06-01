#include "math/geometry/Geometry.h"
#include <math/units/UnitConversions.h>

// Use 'boost' for as much of the math as possible:

#include <boost/geometry/formulas/vincenty_direct.hpp>
#include <boost/geometry/formulas/vincenty_inverse.hpp>
#include <boost/geometry/srs/spheroid.hpp> // boost 1.67+
#include <cmath>

namespace bg = boost::geometry;
using vincenty_direct_type = bg::formula::vincenty_direct<double>;
using vincenty_inverse_type = bg::formula::vincenty_inverse<double, true, true>;
using SpheroidType = bg::srs::spheroid<double>;

namespace ublas = boost::numeric::ublas;

const SpheroidType spheroid;
static const double EARTH_RADIUS = spheroid.get_radius<1>(); // 6378137.0
constexpr double EARTH_ECC_SQ = 8.1819190842622e-2 * 8.1819190842622e-2;

namespace ams::util::math::geometry
{
	const double DegToRad = bg::math::d2r<double>();
	const double RadToDeg = bg::math::r2d<double>();
	const double PI = bg::math::pi<double>();
	const double TWO_PI = 2.0 * PI;

	// generates ECEF->llfh rotation matrix
	// lat is origin latitude(radians)
	// lon is origin longitude(radians)
	// phi is a 3x3 orthonormal rotation matrix
	Matrix3d ecef_to_llf_rot(double lat, double lon)
	{
		double sin_lat = sin(lat);
		double cos_lat = cos(lat);
		double sin_lon = sin(lon);
		double cos_lon = cos(lon);

		Matrix3d phi_tms;

		phi_tms(0, 0) = -sin_lon;
		phi_tms(0, 1) = cos_lon;
		phi_tms(0, 2) = 0;

		phi_tms(1, 0) = -sin_lat * cos_lon;
		phi_tms(1, 1) = -sin_lat * sin_lon;
		phi_tms(1, 2) = cos_lat;

		phi_tms(2, 0) = cos_lat * cos_lon;
		phi_tms(2, 1) = cos_lat * sin_lon;
		phi_tms(2, 2) = sin_lat;

		return phi_tms;
	}

	// generates ECEF->NED rotation matrix
	// lat is origin latitude(radians)
	// lon is origin longitude(radians)
	// phi is a 3x3 orthonormal rotation matrix ECEF to NED LLF
	Matrix3d ecef_to_ned_rot(double lat, double lon)
	{
		double sin_lat = sin(lat);
		double cos_lat = cos(lat);
		double sin_lon = sin(lon);
		double cos_lon = cos(lon);

		Matrix3d phi_tms;

		phi_tms(0, 0) = -sin_lat * cos_lon;
		phi_tms(0, 1) = -sin_lat * sin_lon;
		phi_tms(0, 2) = cos_lat;

		phi_tms(1, 0) = -sin_lon;
		phi_tms(1, 1) = cos_lon;
		phi_tms(1, 2) = 0;

		phi_tms(2, 0) = -cos_lat * cos_lon;
		phi_tms(2, 1) = -cos_lat * sin_lon;
		phi_tms(2, 2) = -sin_lat;

		return phi_tms;
	}

	// geodetic-to-geocentric conversion:
	EcefPoint lla2ecef(double lat, double lon, double alt)
	{
		double sin_lat = sin(lat);
		double sin_lon = sin(lon);
		double cos_lat = cos(lat);
		double cos_lon = cos(lon);

		double Re = EARTH_RADIUS / sqrt(1.0 - EARTH_ECC_SQ * (sin_lat * sin_lat));

		double partial_calc = (Re + alt) * cos_lat;

		EcefPoint ecef;
		ecef[0] = partial_calc * cos_lon;
		ecef[1] = partial_calc * sin_lon;
		ecef[2] = ((1 - EARTH_ECC_SQ) * Re + alt) * sin_lat;
		return ecef;
	}

	// geocentric-to-geodetic conversion:
	void ecef2lla(const EcefPoint &ecef, double &lat, double &lon, double &alt)
	{
		constexpr double TOL = 4.484e-8;

		double x = ecef[0];
		double y = ecef[1];
		double z = ecef[2];

		double lambda = atan2(y, x);
		double rho = sqrt(x * x + y * y);

		double sin_phi_np1 = 0;
		if(std::abs(z) > TOL)
		{
			sin_phi_np1 = z / sqrt(rho * rho + z * z);
		}

		double sin_phi_n = 0.0;
		double z_0_n = 0.0;

		while(fabs(sin_phi_np1 - sin_phi_n) > TOL)
		{
			sin_phi_n = sin_phi_np1;
			z_0_n = -EARTH_RADIUS * EARTH_ECC_SQ * sin_phi_n / sqrt(1.0 - EARTH_ECC_SQ * sin_phi_n * sin_phi_n);

			if(fabs(rho) < TOL)
			{
				if((z - z_0_n) >= 0)
				{
					sin_phi_np1 = 1.0;
				}
				else
				{
					sin_phi_np1 = -1.0;
				}
			}
			else if(fabs(rho) < fabs(z - z_0_n))
			{
				if((z - z_0_n) >= 0)
				{
					sin_phi_np1 = 1.0 / sqrt(1.0 + (rho / (z - z_0_n)) * (rho / (z - z_0_n)));
				}
				else
				{
					sin_phi_np1 = -1.0 / sqrt(1.0 + (rho / (z - z_0_n)) * (rho / (z - z_0_n)));
				}
			}
			else
			{
				sin_phi_np1 = (z - z_0_n) / sqrt(rho * rho + (z - z_0_n) * (z - z_0_n));
			}
		}

		double phi = asin(sin_phi_np1);
		double h = sqrt(rho * rho + (z - z_0_n) * (z - z_0_n)) - EARTH_RADIUS / sqrt(1.0 - EARTH_ECC_SQ * sin_phi_np1 * sin_phi_np1);

		lat = phi;
		lon = lambda;
		alt = h;
	}

	Vector3d ecef2ned(double lat, double lon, double alt, const EcefPoint &pointEcef)
	{
		Matrix3d phi_rotation = phiRotationMatrixNED(lat, lon);

		auto originECEF = lla2ecef(lat, lon, alt);

		auto ecef = pointEcef - originECEF;

		return ublas::prod(phi_rotation, ecef);
	}

	RangeAzEl ned2rae(const Vector3d &ned)
	{
		double north = ned[0];
		double east = ned[1];
		double down = ned[2];

		double slantRange = sqrt((north * north) + (east * east) + (down * down));
		double azimuth_reln = atan2(east, north);
		double azimuth = wrap_0_2pi(fmod(azimuth_reln, TWO_PI));
		double elevation = asin(-down / slantRange);

		RangeAzEl result;
		result.range = slantRange;
		result.az = azimuth;
		result.el = elevation;
		return result;
	}

	Vector3d rae2ned(const RangeAzEl &rae)
	{
		Vector3d nedResult;
		nedResult[2] = -(rae.range * sin(rae.el));
		double rangeXY = sqrt(sq(rae.range) - sq(nedResult[2]));
		nedResult[1] = sin(rae.az) * rangeXY;
		nedResult[0] = cos(rae.az) * rangeXY;

		return nedResult;
	}

	NedVelocity ecefVel2NedVel(const LLAPoint &refLLA, const EcefVelocity &ecefVel)
	{
		Matrix3d phi = phiRotationMatrixNED(refLLA.getLatitude(), refLLA.getLongitude());
		return ublas::prod(phi, ecefVel);
	}

	Matrix3d phiRotationMatrixNED(double lat, double lon)
	{
		double sin_lat = sin(lat);
		double sin_lon = sin(lon);
		double cos_lat = cos(lat);
		double cos_lon = cos(lon);

		Matrix3d phi_rotation;
		phi_rotation(0, 0) = -sin_lat * cos_lon;
		phi_rotation(0, 1) = -sin_lat * sin_lon;
		phi_rotation(0, 2) = cos_lat;
		phi_rotation(1, 0) = -sin_lon;
		phi_rotation(1, 1) = cos_lon;
		phi_rotation(1, 2) = 0.0;
		phi_rotation(2, 0) = -cos_lat * cos_lon;
		phi_rotation(2, 1) = -cos_lat * sin_lon;
		phi_rotation(2, 2) = -sin_lat;
		return phi_rotation;
	}

	Matrix3d phiRotationMatrixENU(double lat, double lon)
	{
		double sin_lat = sin(lat);
		double sin_lon = sin(lon);
		double cos_lat = cos(lat);
		double cos_lon = cos(lon);

		Matrix3d phi_rotation;
		phi_rotation(0, 0) = -sin_lon;
		phi_rotation(0, 1) = cos_lon;
		phi_rotation(0, 2) = 0.0;
		phi_rotation(1, 0) = -sin_lat * cos_lon;
		phi_rotation(1, 1) = -sin_lat * sin_lon;
		phi_rotation(1, 2) = cos_lat;
		phi_rotation(2, 0) = cos_lat * cos_lon;
		phi_rotation(2, 1) = cos_lat * sin_lon;
		phi_rotation(2, 2) = sin_lat;
		return phi_rotation;
	}

	Matrix3d getEulerRPH(double roll, double pitch, double heading)
	{
#if 1
		Matrix3d temp = ublas::prod(rotY(pitch), rotZ(heading));
		return ublas::prod(rotX(roll), temp);
#else
		double sin_a = sin(roll);
		double sin_b = sin(pitch);
		double sin_c = sin(heading);
		double cos_a = cos(roll);
		double cos_b = cos(pitch);
		double cos_c = cos(heading);

		Matrix3d dcm;
		dcm(0, 0) = cos_a * cos_c - sin_b * sin_a * sin_c;
		dcm(0, 1) = cos_a * sin_c + cos_c * sin_b * sin_a;
		dcm(0, 2) = -cos_b * sin_a;
		dcm(1, 0) = -cos_b * sin_c;
		dcm(1, 1) = cos_b * cos_c;
		dcm(1, 2) = sin_b;
		dcm(2, 0) = cos_c * sin_a + cos_a * sin_b * sin_c;
		dcm(2, 1) = sin_a * sin_c - cos_a * cos_c * sin_b;
		dcm(2, 2) = cos_b * cos_a;
		return dcm;
#endif
	}

	Matrix3d rotX(double phi)
	{
		double s = sin(phi);
		double c = cos(phi);
		Matrix3d dcm;
		dcm(0, 0) = 1;
		dcm(0, 1) = 0;
		dcm(0, 2) = 0;
		dcm(1, 0) = 0;
		dcm(1, 1) = c;
		dcm(1, 2) = -s;
		dcm(2, 0) = 0;
		dcm(2, 1) = s;
		dcm(2, 2) = c;
		return dcm;
	}

	Matrix3d rotY(double theta)
	{
		double s = sin(theta);
		double c = cos(theta);
		Matrix3d dcm;
		dcm(0, 0) = c;
		dcm(0, 1) = 0;
		dcm(0, 2) = s;
		dcm(1, 0) = 0;
		dcm(1, 1) = 1;
		dcm(1, 2) = 0;
		dcm(2, 0) = -s;
		dcm(2, 1) = 0;
		dcm(2, 2) = c;
		return dcm;
	}

	Matrix3d rotZ(double psi)
	{
		double s = sin(psi);
		double c = cos(psi);
		Matrix3d dcm;
		dcm(0, 0) = c;
		dcm(0, 1) = -s;
		dcm(0, 2) = 0;
		dcm(1, 0) = s;
		dcm(1, 1) = c;
		dcm(1, 2) = 0;
		dcm(2, 0) = 0;
		dcm(2, 1) = 0;
		dcm(2, 2) = 1;
		return dcm;
	}

	// Get the Tait-Bryan Pitch Angle (NED) from lat, lon, and DIS provided orientation values for
	// psi (yaw) and theta (roll) -- all values in radians
	double getTaitBryanPitchFromEuler(double lat, double lon, double psi, double theta)
	{
		double sinlat = sin(lat);
		double sinlon = sin(lon);
		double coslon = cos(lon);
		double coslat = cos(lat);
		double cosLatCosLon = coslat * coslon;
		double cosLatSinLon = coslat * sinlon;

		double cosTheta = cos(theta);
		double cosPsi = cos(psi);
		double sinPsi = sin(psi);
		double sinTheta = sin(theta);

		return asin(cosLatCosLon * cosTheta * cosPsi + cosLatSinLon * cosTheta * sinPsi - sinlat * sinTheta);
	}

	// Get the Tait-Bryan Pitch Angle (NED) from lat, lon, and DIS provided orientation values for
	// psi (yaw) and theta (roll) -- all values in radians
	double getTaitBryanYawFromEuler(double lat, double lon, double psi, double theta)
	{
		double sinlat = sin(lat);
		double sinlon = sin(lon);
		double coslon = cos(lon);
		double coslat = cos(lat);
		double sinsin = sinlat * sinlon;

		double cosTheta = cos(theta);
		double cosPsi = cos(psi);
		double sinPsi = sin(psi);
		double sinTheta = sin(theta);

		double cosThetaCosPsi = cosTheta * cosPsi;
		double cosThetaSinPsi = cosTheta * sinPsi;
		double sincos = sinlat * coslon;

		double b11 = -sinlon * cosThetaCosPsi + coslon * cosThetaSinPsi;
		double b12 = -sincos * cosThetaCosPsi - sinsin * cosThetaSinPsi - coslat * sinTheta;

		return atan2(b11, b12); // range is -pi to pi
	}

	// Get the Tait-Bryan Roll Angle (NED) from lat, lon, and DIS provided orientation values for
	// psi (yaw), theta (roll) and phi (roll) -- all values in radians
	double getTaitBryanRollFromEuler(double lat, double lon, double psi, double theta, double phi)
	{
		double sinlat = sin(lat);
		double sinlon = sin(lon);
		double coslon = cos(lon);
		double coslat = cos(lat);
		double cosLatCosLon = coslat * coslon;
		double cosLatSinLon = coslat * sinlon;

		double cosTheta = cos(theta);
		double sinTheta = sin(theta);
		double cosPsi = cos(psi);
		double sinPsi = sin(psi);
		double sinPhi = sin(phi);
		double cosPhi = cos(phi);

		double sinPhiSinTheta = sinPhi * sinTheta;
		double cosPhiSinTheta = cosPhi * sinTheta;

		double b23 = cosLatCosLon * (-cosPhi * sinPsi + sinPhiSinTheta * cosPsi) + cosLatSinLon * (cosPhi * cosPsi + sinPhiSinTheta * sinPsi)
					 + sinlat * (sinPhi * cosTheta);

		double b33 = cosLatCosLon * (sinPhi * sinPsi + cosPhiSinTheta * cosPsi) + cosLatSinLon * (-sinPhi * cosPsi + cosPhiSinTheta * sinPsi)
					 + sinlat * (cosPhi * cosTheta);

		return atan2(-b23, -b33);
	}

	// Gets the Euler Psi (yaw) value (in radians) from position and Tait-Brayn yaw and pitch angles
	// All input and output in radians
	double getPsiYawFromTaitBryanAngles(double lat, double lon, double yaw, double pitch)
	{
		double sinLat = sin(lat);
		double sinLon = sin(lon);
		double cosLon = cos(lon);
		double cosLat = cos(lat);
		double cosLatCosLon = cosLat * cosLon;
		double cosLatSinLon = cosLat * sinLon;
		double sinLatCosLon = sinLat * cosLon;
		double sinLatSinLon = sinLat * sinLon;
		double cosPitch = cos(pitch);
		double sinPitch = sin(pitch);
		double sinYaw = sin(yaw);
		double cosYaw = cos(yaw);

		double a_11 = -sinLon * sinYaw * cosPitch - sinLatCosLon * cosYaw * cosPitch + cosLatCosLon * sinPitch;
		double a_12 = cosLon * sinYaw * cosPitch - sinLatSinLon * cosYaw * cosPitch + cosLatSinLon * sinPitch;

		return atan2(a_12, a_11);
	}

	// Gets the Euler Theta (pitch) value (in radians) from position and Tait-Brayn yaw and pitch angles
	// All input and output in radians
	double getThetaPitchFromTaitBryanAngles(double lat, double yaw, double pitch)
	{
		double sinLat = sin(lat);
		double cosLat = cos(lat);
		double cosPitch = cos(pitch);
		double sinPitch = sin(pitch);
		double cosYaw = cos(yaw);

		return asin(-cosLat * cosYaw * cosPitch - sinLat * sinPitch);
	}

	// Gets the Euler Phi (roll) value (in radians) from position and Tait-Brayn yaw, pitch and roll angles
	// All input and output in radians
	double getPhiRollFromTaitBryanAngles(double lat, double yaw, double pitch, double roll)
	{
		double sinLat = sin(lat);
		double cosLat = cos(lat);
		double cosRoll = cos(roll);
		double sinRoll = sin(roll);
		double cosPitch = cos(pitch);
		double sinPitch = sin(pitch);
		double sinYaw = sin(yaw);
		double cosYaw = cos(yaw);

		double a_23 = cosLat * (-sinYaw * cosRoll + cosYaw * sinPitch * sinRoll) - sinLat * cosPitch * sinRoll;
		double a_33 = cosLat * (sinYaw * sinRoll + cosYaw * sinPitch * cosRoll) - sinLat * cosPitch * cosRoll;

		return atan2(a_23, a_33);
	}

	/**
	 * determineTaitBryanAngles
	 *
	 * @purpose This method takes in lat/lon and returns the tait-bryan NED angles (yaw, pitch and roll)
	 *
	 * @param lat lon, disPhiRoll, disThetaPitch, disPsiYaw
	 * @return Tait-Bryan NED Angles (yaw, pitch and roll)
	 */
	TaitBryanAngles determineTaitBryanAngles(double lat, double lon, double disPhiRoll, double disThetaPitch, double disPsiYaw)
	{
		TaitBryanAngles taitBryanAngles = {};

		taitBryanAngles.yaw = ams::util::math::geometry::getTaitBryanYawFromEuler(lat, lon, disPsiYaw, disThetaPitch);
		taitBryanAngles.pitch = ams::util::math::geometry::getTaitBryanPitchFromEuler(lat, lon, disPsiYaw, disThetaPitch);
		taitBryanAngles.roll = ams::util::math::geometry::getTaitBryanRollFromEuler(lat, lon, disPsiYaw, disThetaPitch, disPhiRoll);

		return taitBryanAngles;
	}

	double earthRadius(double latitude)
	{
		return earthRadius(sin(latitude), cos(latitude));
	}

	double earthRadius(double sinLat, double cosLat) // optimized version of the above
	{
		double a = spheroid.get_radius<1>();		 // 6378137.0 semi-major axis
		double b = spheroid.get_radius<2>();		 // 6356752.3 semi-minor axis
		double numer = sq(sq(a) * cosLat) + (sq(b) * sinLat);
		double denom = sq(a * cosLat) + sq(b * sinLat);
		double r = sqrt(numer / denom);
		return r;
	}

	void projectRangeBearing(double lat, double lon, double range, double bearing, double &projLat, double &projLon)
	{
		auto result = vincenty_direct_type::apply(lon, lat, range, bearing, spheroid);

		projLat = result.lat2;
		projLon = result.lon2;
	}

	void computeRangeBearing(double lat1, double lon1, double lat2, double lon2, double &range, double &bearing)
	{
		auto result = vincenty_inverse_type::apply(lon1, lat1, lon2, lat2, spheroid);

		range = result.distance;
		bearing = result.azimuth;
	}

	void computeAspectAndLeadAngle(const Vector3d &latLonHead1, const Vector3d &latLonHead2, double &range, double &bearing, double &aspectAngle,
								   double &leadAngle)
	{
		computeRangeBearing(latLonHead1[0], latLonHead1[1], latLonHead2[0], latLonHead2[1], range, bearing);

		aspectAngle = std::abs(bearing - latLonHead1[2]);
		if(aspectAngle > (180 * DegToRad))
		{
			aspectAngle = bearing + latLonHead1[2];
		}

		leadAngle = std::abs(bearing - latLonHead2[2]);
		if(leadAngle > (180 * DegToRad))
		{
			leadAngle = bearing + latLonHead2[2];
		}
	}

	void computeAspectAndLeadAngle(double heading1, double heading2, double bearing, double &aspectAngle, double &leadAngle)
	{
		leadAngle = std::abs(bearing - heading2);
		leadAngle = wrap_0_pi(leadAngle);

		bearing = fmod((180 * DegToRad) + bearing, (360 * DegToRad));
		aspectAngle = std::abs(bearing - heading1);
		aspectAngle = wrap_0_pi(aspectAngle);
	}

	double deg_2_rad(double deg)
	{
		return deg * DegToRad;
	}

	double wrap_pi_pi(double rads)
	{
		rads = fmod(rads, TWO_PI); // returns a number in the range of +/- 2*PI

		while(rads < -PI)
		{
			rads += TWO_PI;
		}
		while(rads > PI)
		{
			rads -= TWO_PI;
		}
		return rads;
	}

	double wrap_0_2pi(double rads)
	{
		rads = fmod(rads, TWO_PI); // returns a number in the range of +/- 2*PI

		while(rads < 0)
		{
			rads += TWO_PI;
		}

		return rads;
	}

	double wrap_0_pi(double rads)
	{
		rads = fmod(rads, PI); // returns a number in the range of +/- PI
		while(rads < 0)
		{
			rads += PI;
		}
		while(rads > PI)
		{
			rads -= PI;
		}
		return rads;
	}

	double midpointWrapped(double minValue, double maxValue, double minBound, double maxBound)
	{
		double range = maxBound - minBound;
		// the adjusted values for a1 and a2, accounting for wrapping
		double b1 = minValue;
		double b2 = maxValue;
		// if there is an edge case in which the midpoint crosses the bound loop
		if(minValue > maxValue)
		{
			// determine which side of the bound the midpoint will be found
			// in the case of being on the greater end
			if((maxBound - minValue) > (maxValue - minBound))
			{
				b2 += range;
			}
			else // in the case of being right on the seam or on the lesser side
			{
				b1 -= range;
			}
		}
		return (b1 + b2) / 2;
	}

	double angleMidpoint_0_2pi(double minAngle, double maxAngle)
	{
		return midpointWrapped(minAngle, maxAngle, 0, TWO_PI);
	}

	double angleMidpoint_pi_pi(double minAngle, double maxAngle)
	{
		return midpointWrapped(minAngle, maxAngle, -PI, PI);
	}

	double angleDif_pi_pi(double minAngle, double maxAngle)
	{
		double b1 = minAngle, b2 = maxAngle;
		if(b1 > b2)
		{
			b1 -= TWO_PI;
		}
		return wrap_pi_pi(b2 - b1);
	}
} // namespace ams::util::math::geometry
