#include "math/geometry/RefFrame.h"

namespace ublas = boost::numeric::ublas;

namespace ams::util::math::geometry
{
	void RefFrame::set_ECEF_RPH(const EcefPoint &ecef, double roll, double pitch, double heading)
	{
		LLAPoint lla = ams::util::math::geometry::ecef2lla(ecef);
		set_LLA_RPH(lla, roll, pitch, heading);
	}

	void RefFrame::set_LLA_RPH(double lat, double lon, double alt, double roll, double pitch, double heading)
	{
		RPY[0] = roll;
		RPY[1] = pitch;
		RPY[2] = heading;

		this->ecefPos = ams::util::math::geometry::lla2ecef(lat, lon, alt);
		this->phiRotation = ams::util::math::geometry::phiRotationMatrixNED(lat, lon);
		Matrix3d euler = ams::util::math::geometry::getEulerRPH(-roll, -pitch, -heading);
		this->dcm = ublas::prod(euler, this->phiRotation);
		this->dcmT = ublas::trans(this->dcm);
	}

	Vector3d RefFrame::ecefToRefFrame(const EcefPoint &ecef) const
	{
		return ublas::prod(this->dcm, ecef - this->ecefPos);
	}

	Vector3d RefFrame::llaToRefFrame(double lat, double lon, double alt) const
	{
		auto ecef = ams::util::math::geometry::lla2ecef(lat, lon, alt);
		return ecefToRefFrame(ecef);
	}

	EcefPoint RefFrame::refFrameToECEF(const Vector3d &x) const
	{
		return ublas::prod(this->dcmT, x) + this->ecefPos;
	}

	Vector3d RefFrame::ecefToNedFrame(const EcefPoint &ecef) const
	{
		return ublas::prod(this->phiRotation, ecef - this->ecefPos);
	}

	void RefFrame::computeAzElRange(const EcefPoint &ecef, double &az, double &el, double &range) const
	{
		Vector3d x = ecefToRefFrame(ecef);
		range = ublas::norm_2(x);
		az = atan2(x[1], x[0]);
		el = -asin(x[2] / range);
	}

	RangeAzEl RefFrame::computeSensorAzElRange(const Matrix3d &gimbalDCM, const EcefPoint &tgtEcefPos) const
	{
		Vector3d x = ublas::prod(gimbalDCM, tgtEcefPos - this->ecefPos);
		RangeAzEl rae;
		rae.range = magnitude(x);
		rae.az = atan2(x[1], x[0]);
		rae.el = -asin(x[2] / rae.range);
		return rae;
	}

	Matrix3d RefFrame::getSensorDCM(AzEl azEl) const
	{
		Matrix3d euler = ams::util::math::geometry::getEulerRPH(0.0, -azEl.el, -azEl.az);
		return ublas::prod(euler, this->dcm);
	}

	void RefFrame::compute_NED_AzElRange(const EcefPoint &ecef, double &az, double &el, double &range) const
	{
		Vector3d x = ecefToNedFrame(ecef);
		range = ublas::norm_2(x);
		az = atan2(x[1], x[0]);
		el = -asin(x[2] / range);
	}

	// Computes az/el/range rates relative to the NED plane
	RangeAzEl RefFrame::computeNedAzElRangeRates(const EcefPoint &tgtEcefPos, const EcefVelocity &tgtEcefVel) const
	{
		RangeAzEl raeRates;
		raeRates.az = 0;
		raeRates.el = 0;
		raeRates.range = -computeClosingRangeRate(tgtEcefPos, tgtEcefVel);
		return raeRates;
	}

	EcefPoint RefFrame::project(const RangeAzEl &rae)
	{
		Vector3d xSensor = makeVector({rae.range * cos(rae.az) * cos(rae.el), rae.range * sin(rae.az) * cos(rae.el), -rae.range * sin(rae.el)});
		return refFrameToECEF(xSensor);
	}

	NedVelocity RefFrame::ecefVelToNedVel(const EcefVelocity &v) const
	{
		return ublas::prod(this->phiRotation, v);
	}

	Vector3d RefFrame::ecefVelToRefFrameVel(const EcefVelocity &ecefVelocity) const
	{
		return ublas::prod(this->dcm, ecefVelocity);
	}

	double RefFrame::computeClosingRangeRate(const EcefPoint &ecefPosition, const EcefVelocity &ecefVelocity) const
	{
		Vector3d d = this->ecefPos - ecefPosition;
		return ublas::inner_prod(d, ecefVelocity) / ublas::norm_2(d);
	}

	RangeAzEl RefFrame::computeRangeAzElUncertainty(double lat, double lon, double alt,
													const Matrix3d &nedPosPosCov)
	{
		RangeAzEl uncert;

		double distToEntity = dist(ecefPos, lla2ecef(lat, lon, alt));
		double r = sqrt(nedPosPosCov(0, 0) + nedPosPosCov(1, 1) + nedPosPosCov(2, 2));
		uncert.range = r;
		uncert.az = atan(r / distToEntity);
		uncert.el = atan(r / distToEntity);
		return uncert;
	}

	RangeAzEl RefFrame::computeRangeAzElUncertainty(const EcefPoint &platLoc, const EcefPoint &tgtPos,
													const Matrix6d &covNED)
	{
		enum
		{
			lat = 0,
			lon = 1,
			alt = 2
		};

		RangeAzEl uncert;

		const size_t sizeofMatrix6d = 6;
		const size_t sizeofMatrix3d = 3;

		LLAPoint platLLA = ams::util::math::geometry::ecef2lla(platLoc);
		LLAPoint tgtLLA = ams::util::math::geometry::ecef2lla(tgtPos);

		Matrix3d phi_ECEF_to_LLF = ecef_to_llf_rot(platLLA[0], platLLA[1]);

		Matrix3d phi_ECEF_to_NED = ecef_to_ned_rot(tgtLLA[0], tgtLLA[1]);

		const EcefPoint &tgtPosECEF = tgtPos;

		Vector3d tgtPosLLF = ublas::prod(phi_ECEF_to_LLF, (tgtPosECEF - ecefPos));

		Matrix6d PHI_ecef_to_ned;
		Matrix6d PHI_ecef_to_llf;

		for(size_t i = 0; i < sizeofMatrix6d; i++)
		{
			for(size_t j = 0; j < sizeofMatrix6d; j++)
			{
				PHI_ecef_to_ned(i, j) = 0.0;
				PHI_ecef_to_llf(i, j) = 0.0;
			}
		}

		for(size_t i = 0; i < sizeofMatrix3d; i++)
		{
			for(size_t j = 0; j < sizeofMatrix3d; j++)
			{
				PHI_ecef_to_ned(i, j) = phi_ECEF_to_NED(i, j);
				PHI_ecef_to_ned(i + 3, j + 3) = phi_ECEF_to_NED(i, j);

				PHI_ecef_to_llf(i, j) = phi_ECEF_to_LLF(i, j);
				PHI_ecef_to_llf(i + 3, j + 3) = phi_ECEF_to_LLF(i, j);
			}
		}

		double tgtRange = ublas::norm_2(tgtPosLLF);

		// ublas will not allow these to be nested
		Matrix6d temp1 = (ublas::prod(PHI_ecef_to_llf, ublas::trans(PHI_ecef_to_ned)));
		Matrix6d temp2 = ublas::prod(temp1, covNED);
		temp1 = ublas::prod(temp2, PHI_ecef_to_ned);
		Matrix6d covLLF = ublas::prod(temp1, ublas::trans(PHI_ecef_to_llf));

		const size_t rowsofMatrix4x6 = 4;
		const size_t columnofMatrix4x6 = 6;

		Matrix4x6 H;

		for(size_t i = 0; i < rowsofMatrix4x6; i++)
		{
			for(size_t j = 0; j < columnofMatrix4x6; j++)
			{
				H(i, j) = 0.0;
			}
		}

		double RF_SQ = (tgtPosLLF[lat] * tgtPosLLF[lat]) + (tgtPosLLF[lon] * tgtPosLLF[lon]);
		double RF = sqrt(RF_SQ);
		double R_SQ = RF_SQ + (tgtPosLLF[alt] * tgtPosLLF[alt]);

		H(0, 0) = tgtPosLLF[lat] / tgtRange;
		H(0, 1) = tgtPosLLF[lon] / tgtRange;
		H(0, 2) = tgtPosLLF[alt] / tgtRange;

		H(1, 0) = tgtPosLLF[lon] / RF_SQ;
		H(1, 1) = -tgtPosLLF[lat] / RF_SQ;
		H(2, 0) = -(tgtPosLLF[lat] * tgtPosLLF[alt]) / (RF * R_SQ);
		H(2, 1) = -(tgtPosLLF[lon] * tgtPosLLF[alt]) / (RF * R_SQ);
		H(2, 2) = RF / R_SQ;

		H(3, 3) = tgtPosLLF[lat] / tgtRange;
		H(3, 4) = tgtPosLLF[lon] / tgtRange;
		H(3, 5) = tgtPosLLF[alt] / tgtRange;

		Matrix4x6 temp4x6 = (ublas::prod(H, covLLF));
		Matrix4d covRAE = ublas::prod(temp4x6, ublas::trans(H));

		uncert.range = sqrt(covRAE(0, 0));	   // in meters
		uncert.az = sqrt(covRAE(1, 1));		   // in radians
		uncert.el = sqrt(covRAE(2, 2));		   // in radians
		uncert.rangerate = sqrt(covRAE(3, 3)); // in meters / second

		return uncert;
	}

} // namespace ams::util::math::geometry
