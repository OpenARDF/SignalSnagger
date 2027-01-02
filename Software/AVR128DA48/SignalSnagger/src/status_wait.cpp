#include "status_wait.h"

bool waitForStatusClear(StatusReader readStatus, TimeoutPoll pollTimeout, uint32_t timeoutMs,
	uint8_t failureMask, uint16_t maxReads)
{
	if (!readStatus || !pollTimeout || timeoutMs == 0)
	{
		return false;
	}

	/* The timer helper is stateful, so every independent wait starts clean. */
	pollTimeout(0);
	uint8_t status;
	while ((status = readStatus()) != 0)
	{
		if ((status & failureMask) || (maxReads && --maxReads == 0) ||
			!pollTimeout(timeoutMs)) break;
	}
	pollTimeout(0);
	return status == 0;
}
