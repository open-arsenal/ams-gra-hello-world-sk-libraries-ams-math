#pragma once

#include "Geometry.h"

namespace ams::util::math::geometry
{
	/// @class RefFrame
	///  For a given position and orientation, provides functions to
	///  convert between ECEF / LLA / Reference Frame Coordinates
	/// @brief a class that does the math to change  Reference Frames
	class RefFrame
	{
	public:
		RefFrame() = default;

		[[nodiscard]] const EcefPoint &getEcefPos() const
		{
			return ecefPos;
		}
		[[nodiscard]] const Matrix3d &getDCM() const
		{
			return dcm;
		}
		[[nodiscard]] const Matrix3d &getDCM_T() const
		{
			return dcmT;
		}

		void setEulerAngles(double psi, double theta, double phi); // z, y, x rotations

		void set_ECEF_RPH(const EcefPoint &ecef, double roll, double pitch, double heading);

		void setEcefVel(const EcefVelocity &vel)
		{
			ecefVel = vel;
		}
		[[nodiscard]] EcefVelocity getEcefVel() const
		{
			return ecefVel;
		}

		void set_LLA_RPH(double lat, double lon, double alt, double roll, double pitch, double heading);

		void set_LLA_RPH(const LLAPoint &lla, double roll, double pitch, double heading)
		{
			set_LLA_RPH(lla[0], lla[1], lla[2], roll, pitch, heading);
		}

		[[nodiscard]] Vector3d ecefToRefFrame(const EcefPoint &ecef) const;

		[[nodiscard]] Vector3d llaToRefFrame(double lat, double lon, double alt) const;

		[[nodiscard]] inline Vector3d llaToRefFrame(const LLAPoint &lla) const
		{
			return llaToRefFrame(lla[0], lla[1], lla[2]);
		}

		[[nodiscard]] EcefPoint refFrameToECEF(const Vector3d &x) const;

		[[nodiscard]] Vector3d ecefToNedFrame(const EcefPoint &ecef) const;

		EcefPoint project(const RangeAzEl &rae);

		void computeAzElRange(const EcefPoint &ecef, double &az, double &el, double &range) const;

		[[nodiscard]] RangeAzEl computeAzElRange(const EcefPoint &ecef) const
		{
			RangeAzEl rae;
			computeAzElRange(ecef, rae.az, rae.el, rae.range);
			return rae;
		}

		[[nodiscard]] RangeAzEl computeSensorAzElRange(const Matrix3d &gimbalDCM, const EcefPoint &tgtEcefPos) const;

		[[nodiscard]] Matrix3d getSensorDCM(AzEl azEl) const;

		void compute_NED_AzElRange(const EcefPoint &ecef, double &az, double &el, double &range) const;

		[[nodiscard]] RangeAzEl compute_NED_AzElRange(const EcefPoint &ecef) const
		{
			RangeAzEl rae;
			compute_NED_AzElRange(ecef, rae.az, rae.el, rae.range);
			return rae;
		}

		// Computes az/el/range rates relative to the NED plane
		[[nodiscard]] RangeAzEl computeNedAzElRangeRates(const EcefPoint &tgtEcefPos, const EcefVelocity &tgtEcefVel) const;

		[[nodiscard]] NedVelocity ecefVelToNedVel(const EcefVelocity &v) const;

		[[nodiscard]] NedVelocity getNedVel() const
		{
			return ecefVelToNedVel(this->ecefVel);
		}

		[[nodiscard]] Vector3d ecefVelToRefFrameVel(const EcefVelocity &ecefVelocity) const;

		[[nodiscard]] double computeClosingRangeRate(const EcefPoint &ecefPosition, const EcefVelocity &ecefVelocity) const;

		RangeAzEl computeRangeAzElUncertainty(double lat, double lon, double alt, const Matrix3d &nedPosPosCov);
		RangeAzEl computeRangeAzElUncertainty(const EcefPoint &platLoc, const EcefPoint &tgtPos, const Matrix6d &covNED);

		template <typename PointT>
		inline RangeAzEl computeRangeAzElUncertainty(const PointT &entityLLA, const Matrix3d &nedPosPosCov)
		{
			double altitude = entityLLA.hasAltitude() ? entityLLA.getAltitude() : 0.0;

			return computeRangeAzElUncertainty(entityLLA.getLatitude(), entityLLA.getLongitude(), altitude, nedPosPosCov);
		}

		[[nodiscard]] double getRoll() const
		{
			return RPY[0];
		}
		[[nodiscard]] double getPitch() const
		{
			return RPY[1];
		}
		[[nodiscard]] double getHeading() const
		{
			return RPY[2];
		}

	private:
		EcefPoint ecefPos = boost::numeric::ublas::zero_vector<double>(3);
		EcefVelocity ecefVel = boost::numeric::ublas::zero_vector<double>(3);
		Matrix3d phiRotation = boost::numeric::ublas::zero_matrix<double>(3, 3);
		Matrix3d dcm = boost::numeric::ublas::zero_matrix<double>(3, 3);
		Matrix3d dcmT = boost::numeric::ublas::zero_matrix<double>(3, 3);
		Vector3d RPY = boost::numeric::ublas::zero_vector<double>(3);
	};
} // namespace ams::util::math::geometry
