#include <iostream>

#include "audio_path.h"

int main()
{
	// The first case fixes neutral gain and filter off, as in the direct DAC
	// branch of ADC0_RESRDY_vect. The Mac executes the same integer audio code.
	int sample;
	while (std::cin >> sample)
	{
		if (sample < 0 || sample >= 2 * AUDIO_ADC_CENTER)
		{
			std::cerr << "ADC code outside the 12-bit range\n";
			return 1;
		}
		std::cout << audioDirectDacValue(static_cast<uint16_t>(sample),
			AUDIO_NEUTRAL_GAIN, true, 0) << '\n';
	}
	return std::cin.eof() ? 0 : 1;
}
