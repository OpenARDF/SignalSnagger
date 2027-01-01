#include <iostream>

#include "audio_path.h"
#include "audio_routing.h"

int main()
{
	// The first case fixes neutral gain and filter off, as in the direct DAC
	// branch of ADC0_RESRDY_vect. The Mac executes the same integer audio code.
	int sample, cue;
	bool program;
	while (std::cin >> sample >> cue >> program)
	{
		if (sample < 0 || sample >= 2 * AUDIO_ADC_CENTER || cue < -256 || cue > 256)
		{
			std::cerr << "Invalid ADC code or cue\n";
			return 1;
		}
		std::cout << audioDirectDacValue(static_cast<uint16_t>(sample),
			AUDIO_NEUTRAL_GAIN, program, audioCue(cue), true) << '\n';
	}
	return std::cin.eof() ? 0 : 1;
}
