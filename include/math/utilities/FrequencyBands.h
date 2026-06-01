#pragma once

#include <math/utilities/MinMax.h>
#include <map>
#include <string>

namespace ams::util::math::constants::oms::frequencybands
{
	// IEEE RF Bands
	extern const MinMax HF_BAND;
	extern const MinMax VHF_BAND;
	extern const MinMax UHF_BAND;
	extern const MinMax L_BAND;
	extern const MinMax S_BAND;
	extern const MinMax C_BAND;
	extern const MinMax X_BAND;
	extern const MinMax KU_BAND;
	extern const MinMax K_BAND;
	extern const MinMax KA_BAND;
	extern const MinMax V_BAND;
	extern const MinMax W_BAND;

	// Light:
	extern const MinMax FULL_SPECTRUM;
	extern const MinMax VISIBLE_SPECTRUM;
	extern const MinMax INFRARED_SPECTRUM;
	extern const MinMax GREEN_VISIBLE_SPECTRUM;
	extern const MinMax BLUE_VISIBLE_SPECTRUM;
	extern const MinMax RED_VISIBLE_SPECTRUM;
	extern const MinMax PANCHROMATIC_VISIBLE_SPECTRUM;
	extern const MinMax NEAR_INFRARED_SPECTRUM;
	extern const MinMax SHORT_WAVE_INFRARED_SPECTRUM;
	extern const MinMax MID_WAVE_INFRARED_SPECTRUM;
	extern const MinMax LONG_WAVE_INFRARED_SPECTRUM;
	extern const MinMax FULL_HYPERSPECTRAL_SPECTRUM;
	extern const MinMax VISIBLE_HYPERSPECTRAL_SPECTRUM;
	extern const MinMax INFRARED_HYPERSPECTRAL_SPECTRUM;

	extern const std::map<std::string, MinMax> BY_NAME;

	/**
	 *   @brief returns an iterator pointing to the desired element.
	 *   @param[in] name : the key to search for.
	 *   @return the iterator pointing to the desired element.
	 *   @note short-hand: use ams::util::math::constants::oms::frequencybands::find(xyz)
	 */
	inline auto find(const std::string &name)
	{
		return BY_NAME.find(name);
	}

	/**
	 *   @brief returns an iterator pointing to the end of the Frequency Bands map.
	 *   @return the iterator pointing to the end of the map.
	 */
	inline auto end()
	{
		return BY_NAME.end();
	}

} // namespace ams::util::math::constants::oms::frequencybands

namespace ams::util::math::constants::oms::wavelengths
{
	extern const MinMax FULL_SPECTRUM;
	extern const MinMax VISIBLE_SPECTRUM;
	extern const MinMax INFRARED_SPECTRUM;
	extern const MinMax GREEN_VISIBLE_SPECTRUM;
	extern const MinMax BLUE_VISIBLE_SPECTRUM;
	extern const MinMax RED_VISIBLE_SPECTRUM;
	extern const MinMax PANCHROMATIC_VISIBLE_SPECTRUM;
	extern const MinMax NEAR_INFRARED_SPECTRUM;
	extern const MinMax SHORT_WAVE_INFRARED_SPECTRUM;
	extern const MinMax MID_WAVE_INFRARED_SPECTRUM;
	extern const MinMax LONG_WAVE_INFRARED_SPECTRUM;
	extern const MinMax FULL_HYPERSPECTRAL_SPECTRUM;
	extern const MinMax VISIBLE_HYPERSPECTRAL_SPECTRUM;
	extern const MinMax INFRARED_HYPERSPECTRAL_SPECTRUM;

	extern const std::map<std::string, MinMax> BY_NAME;

	/**
	 *   @brief returns an iterator pointing to the desired element.
	 *   @param[in] name : the key to search for.
	 *   @return the iterator pointing to the desired element.
	 *   @note short-hand: use ams::util::math::constants::oms::wavelengths::find(xyz)
	 */
	inline auto find(const std::string &name)
	{
		return BY_NAME.find(name);
	}

	/**
	 *   @brief returns an iterator pointing to the end of the Wavelengths map.
	 *   @return the iterator pointing to the end of the map.
	 */
	inline auto end()
	{
		return BY_NAME.end();
	}

} // namespace ams::util::math::constants::oms::wavelengths
