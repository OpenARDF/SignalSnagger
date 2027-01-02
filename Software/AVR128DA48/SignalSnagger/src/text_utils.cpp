#include "text_utils.h"

bool only_digits(const char* text)
{
	if (!text)
	{
		return false;
	}

	while (*text)
	{
		if (*text < '0' || *text > '9')
		{
			return false;
		}
		++text;
	}
	return true;
}

bool isDisplayable(const char* text, size_t maximumLength)
{
	if (!text)
	{
		return false;
	}

	for (size_t i = 0; i < maximumLength && text[i]; ++i)
	{
		unsigned char value = (unsigned char)text[i];
		if (value < 32 || value > 126)
		{
			return false;
		}
	}
	return true;
}

const char* clockNoticeRow(bool ready, unsigned row, bool rtcError)
{
	// This screen can replace the startup notification before it is drawn.
	if (rtcError && !ready && row == 0) return "00Si5351+RTC";
	if (rtcError && ready && row == 3) return "3032kCLK err";
	static const char* const fault[] = {
		"00Si5351", "10Failed", "20Press knob", "30to retry"
	};
	static const char* const restored[] = {
		"00Si5351", "10Success", "20Freq held", "30RX ready"
	};
	return row < 4 ? (ready ? restored[row] : fault[row]) : "";
}
