/*
 * Platform-neutral bounded polling for peripheral status.
 */

#ifndef STATUS_WAIT_H_
#define STATUS_WAIT_H_

#include <stdint.h>

typedef uint8_t (*StatusReader)(void);
typedef bool (*TimeoutPoll)(uint32_t timeoutMs);

/** Zero means ready. Optional failure bits and a read limit bound bus probes
 * even if the peripheral is missing or the timeout clock stops. */
bool waitForStatusClear(StatusReader readStatus, TimeoutPoll pollTimeout, uint32_t timeoutMs,
	uint8_t failureMask = 0, uint16_t maxReads = 0);

#endif /* STATUS_WAIT_H_ */
