#include <math/utilities/Constants.h>
#include <math/utilities/FrequencyBands.h>
#include <map>
#include <string>

namespace ams::util::math::constants::frequencybands
{
	namespace constants = ams::util::math::constants;
	// IEEE RF Bands
	const MinMax HF_BAND = {3. * constants::MHZ, 30. * constants::MHZ};
	const MinMax VHF_BAND = {30. * constants::MHZ, 300. * constants::MHZ};
	const MinMax UHF_BAND = {300. * constants::MHZ, 1. * constants::GHZ};
	const MinMax L_BAND = {1. * constants::GHZ, 2. * constants::GHZ};
	const MinMax S_BAND = {2. * constants::GHZ, 4. * constants::GHZ};
	const MinMax C_BAND = {4. * constants::GHZ, 8. * constants::GHZ};
	const MinMax X_BAND = {8. * constants::GHZ, 12. * constants::GHZ};
	const MinMax KU_BAND = {12. * constants::GHZ, 18. * constants::GHZ};
	const MinMax K_BAND = {18. * constants::GHZ, 27. * constants::GHZ};
	const MinMax KA_BAND = {27. * constants::GHZ, 40. * constants::GHZ};
	const MinMax V_BAND = {40. * constants::GHZ, 75. * constants::GHZ};
	const MinMax W_BAND = {75. * constants::GHZ, 110. * constants::GHZ};

	// Light:
	const MinMax FULL_SPECTRUM = {430. * constants::THZ, 770. * constants::THZ};
	const MinMax VISIBLE_SPECTRUM = {430. * constants::THZ, 770. * constants::THZ};
	const MinMax INFRARED_SPECTRUM = {300. * constants::GHZ, 375. * constants::THZ};
	const MinMax GREEN_VISIBLE_SPECTRUM = {526. * constants::THZ, 606. * constants::THZ};
	const MinMax BLUE_VISIBLE_SPECTRUM = {606. * constants::THZ, 668. * constants::THZ};
	const MinMax RED_VISIBLE_SPECTRUM = {400. * constants::THZ, 484. * constants::THZ};
	const MinMax PANCHROMATIC_VISIBLE_SPECTRUM = {400. * constants::THZ, 668. * constants::THZ};
	const MinMax NEAR_INFRARED_SPECTRUM = {214. * constants::THZ, 428. * constants::THZ};
	const MinMax SHORT_WAVE_INFRARED_SPECTRUM = {100. * constants::THZ, 214. * constants::THZ};
	const MinMax MID_WAVE_INFRARED_SPECTRUM = {37. * constants::THZ, 100. * constants::THZ};
	const MinMax LONG_WAVE_INFRARED_SPECTRUM = {20. * constants::THZ, 37. * constants::THZ};
	const MinMax FULL_HYPERSPECTRAL_SPECTRUM = {300. * constants::GHZ, 770. * constants::THZ};
	const MinMax VISIBLE_HYPERSPECTRAL_SPECTRUM = {430. * constants::THZ, 770. * constants::THZ};
	const MinMax INFRARED_HYPERSPECTRAL_SPECTRUM = {300. * constants::GHZ, 375. * constants::THZ};

	const std::map<std::string, MinMax, std::less<>> BY_NAME = {
		// IEEE RF Bands
		{"HF_BAND", HF_BAND},
		{"VHF_BAND", VHF_BAND},
		{"UHF_BAND", UHF_BAND},
		{"L_BAND", L_BAND},
		{"S_BAND", S_BAND},
		{"C_BAND", C_BAND},
		{"X_BAND", X_BAND},
		{"KU_BAND", KU_BAND},
		{"K_BAND", K_BAND},
		{"KA_BAND", KA_BAND},
		{"V_BAND", V_BAND},
		{"W_BAND", W_BAND},

		// Light:
		{"FULL_SPECTRUM", FULL_SPECTRUM},
		{"VISIBLE_SPECTRUM", VISIBLE_SPECTRUM},
		{"INFRARED_SPECTRUM", INFRARED_SPECTRUM},
		{"GREEN_VISIBLE_SPECTRUM", GREEN_VISIBLE_SPECTRUM},
		{"BLUE_VISIBLE_SPECTRUM", BLUE_VISIBLE_SPECTRUM},
		{"RED_VISIBLE_SPECTRUM", RED_VISIBLE_SPECTRUM},
		{"PANCHROMATIC_VISIBLE_SPECTRUM", PANCHROMATIC_VISIBLE_SPECTRUM},
		{"NEAR_INFRARED_SPECTRUM", NEAR_INFRARED_SPECTRUM},
		{"SHORT_WAVE_INFRARED_SPECTRUM", SHORT_WAVE_INFRARED_SPECTRUM},
		{"MID_WAVE_INFRARED_SPECTRUM", MID_WAVE_INFRARED_SPECTRUM},
		{"LONG_WAVE_INFRARED_SPECTRUM", LONG_WAVE_INFRARED_SPECTRUM},
		{"FULL_HYPERSPECTRAL_SPECTRUM", FULL_HYPERSPECTRAL_SPECTRUM},
		{"VISIBLE_HYPERSPECTRAL_SPECTRUM", VISIBLE_HYPERSPECTRAL_SPECTRUM},
		{"INFRARED_HYPERSPECTRAL_SPECTRUM", INFRARED_HYPERSPECTRAL_SPECTRUM},
	};
} // namespace ams::util::math::constants::frequencybands

namespace ams::util::math::constants::wavelengths
{
	const MinMax FULL_SPECTRUM = {390. * constants::NANO, 1000. * constants::MICRO};
	const MinMax VISIBLE_SPECTRUM = {390. * constants::NANO, 700. * constants::NANO};
	const MinMax INFRARED_SPECTRUM = {0.8 * constants::MICRO, 1000. * constants::MICRO};
	const MinMax GREEN_VISIBLE_SPECTRUM = {495. * constants::NANO, 570. * constants::NANO};
	const MinMax BLUE_VISIBLE_SPECTRUM = {450. * constants::NANO, 495. * constants::NANO};
	const MinMax RED_VISIBLE_SPECTRUM = {620. * constants::NANO, 750. * constants::NANO};
	const MinMax PANCHROMATIC_VISIBLE_SPECTRUM = {450. * constants::NANO, 750. * constants::NANO};
	const MinMax NEAR_INFRARED_SPECTRUM = {700. * constants::NANO, 1400. * constants::NANO};
	const MinMax SHORT_WAVE_INFRARED_SPECTRUM = {1400. * constants::NANO, 3000. * constants::NANO};
	const MinMax MID_WAVE_INFRARED_SPECTRUM = {3000. * constants::NANO, 8000. * constants::NANO};
	const MinMax LONG_WAVE_INFRARED_SPECTRUM = {8000. * constants::NANO, 15000. * constants::NANO};
	const MinMax FULL_HYPERSPECTRAL_SPECTRUM = {0.8 * constants::MICRO, 700. * constants::NANO};
	const MinMax VISIBLE_HYPERSPECTRAL_SPECTRUM = {390. * constants::NANO, 700. * constants::NANO};
	const MinMax INFRARED_HYPERSPECTRAL_SPECTRUM = {0.8 * constants::MICRO, 1000. * constants::MICRO};

	const std::map<std::string, MinMax, std::less<>> BY_NAME = {
		{"FULL_SPECTRUM", FULL_SPECTRUM},
		{"VISIBLE_SPECTRUM", VISIBLE_SPECTRUM},
		{"INFRARED_SPECTRUM", INFRARED_SPECTRUM},
		{"GREEN_VISIBLE_SPECTRUM", GREEN_VISIBLE_SPECTRUM},
		{"BLUE_VISIBLE_SPECTRUM", BLUE_VISIBLE_SPECTRUM},
		{"RED_VISIBLE_SPECTRUM", RED_VISIBLE_SPECTRUM},
		{"PANCHROMATIC_VISIBLE_SPECTRUM", PANCHROMATIC_VISIBLE_SPECTRUM},
		{"NEAR_INFRARED_SPECTRUM", NEAR_INFRARED_SPECTRUM},
		{"SHORT_WAVE_INFRARED_SPECTRUM", SHORT_WAVE_INFRARED_SPECTRUM},
		{"MID_WAVE_INFRARED_SPECTRUM", MID_WAVE_INFRARED_SPECTRUM},
		{"LONG_WAVE_INFRARED_SPECTRUM", LONG_WAVE_INFRARED_SPECTRUM},
		{"FULL_HYPERSPECTRAL_SPECTRUM", FULL_HYPERSPECTRAL_SPECTRUM},
		{"VISIBLE_HYPERSPECTRAL_SPECTRUM", VISIBLE_HYPERSPECTRAL_SPECTRUM},
		{"INFRARED_HYPERSPECTRAL_SPECTRUM", INFRARED_HYPERSPECTRAL_SPECTRUM},
	};

} // namespace ams::util::math::constants::wavelengths
