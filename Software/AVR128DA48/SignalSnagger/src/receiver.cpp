/*
 *  MIT License
 *
 *  Copyright (c) 2022 DigitalConfections
 *
 *  Permission is hereby granted, free of charge, to any person obtaining a copy
 *  of this software and associated documentation files (the "Software"), to deal
 *  in the Software without restriction, including without limitation the rights
 *  to use, copy, modify, merge, publish, distribute, sublicense, and/or sell
 *  copies of the Software, and to permit persons to whom the Software is
 *  furnished to do so, subject to the following conditions:
 *
 *  The above copyright notice and this permission notice shall be included in all
 *  copies or substantial portions of the Software.
 *
 *  THE SOFTWARE IS PROVIDED "AS IS", WITHOUT WARRANTY OF ANY KIND, EXPRESS OR
 *  IMPLIED, INCLUDING BUT NOT LIMITED TO THE WARRANTIES OF MERCHANTABILITY,
 *  FITNESS FOR A PARTICULAR PURPOSE AND NONINFRINGEMENT. IN NO EVENT SHALL THE
 *  AUTHORS OR COPYRIGHT HOLDERS BE LIABLE FOR ANY CLAIM, DAMAGES OR OTHER
 *  LIABILITY, WHETHER IN AN ACTION OF CONTRACT, TORT OR OTHERWISE, ARISING FROM,
 *  OUT OF OR IN CONNECTION WITH THE SOFTWARE OR THE USE OR OTHER DEALINGS IN THE
 *  SOFTWARE.
 */


#include "receiver.h"

/* Receiver configuration is owned by foreground code, not an ISR. */
enum class ClockState : uint8_t { Off, Ready, RetryPending, Offline };
static ClockState clockState = ClockState::Off;
Frequency_Hz g_rx_frequency = EEPROM_TX_80M_FREQUENCY_DEFAULT;
Frequency_Hz g_frequency_low = EEPROM_TX_80M_FREQUENCY_DEFAULT;
Frequency_Hz g_frequency_med = EEPROM_TX_80M_FREQUENCY_DEFAULT;
Frequency_Hz g_frequency_hi = EEPROM_TX_80M_FREQUENCY_DEFAULT;
Frequency_Hz g_frequency_beacon = EEPROM_TX_80M_FREQUENCY_DEFAULT;
volatile uint8_t g_cw_offset_setting = CW_OFFSET_DEFAULT_SETTING;
volatile TuningStepSetting g_tuning_step_setting = TUNING_STEP_DEFAULT_SETTING;

Frequency_Hz g_channel_frequency[NUMBER_OF_FREQUENCY_CHANNELS];

// Never accept another requested setting after a partial register write.
// Foreground recovery will use the last committed carrier and CW offset.
static bool failedRetune(Frequency_Hz oscillator)
{
	if (!rxIsInitialized()) return true;
	if (si5351_set_quad_frequency(oscillator) == ERROR_CODE_NO_ERROR) return false;
	clockState = ClockState::RetryPending;
	return true;
}

bool rxSetFrequency(Frequency_Hz *freq, bool leaveClockOff)
{
	/* The released implementation does not yet support leaving clocks off. */
	(void)leaveClockOff;

	Frequency_Hz oscillatorFrequency = 0;
	if(!freq || !receiverOscillatorFrequency(*freq, g_cw_offset_setting,
		&oscillatorFrequency)) return(true);

	if (failedRetune(oscillatorFrequency)) return true;
	g_rx_frequency = *freq;
	return false;
}

bool rxSetCwOffsetSetting(uint8_t setting)
{
	Frequency_Hz oscillatorFrequency = 0;
	if(!receiverOscillatorFrequency(g_rx_frequency, setting,
		&oscillatorFrequency)) return true;
	if (failedRetune(oscillatorFrequency))
	{
		return true;
	}

	/* Commit only after the oscillator accepts the matching hardware state. */
	g_cw_offset_setting = setting;
	return false;
}

void rxCancelCwOffsetPreview(uint8_t original)
{
	if (!cwOffsetSettingIsValid(original)) return;
	// An unplug cancels the preview before saveAllEEPROM. If retuning fails,
	// the receiver stays offline and recovery must use the saved setting.
	if (rxSetCwOffsetSetting(original)) g_cw_offset_setting = original;
}

// The active index drives both the display and EEPROM. Commit it only
// after the same operation that commits the received carrier.
bool rxSelectMemory(uint8_t* active, uint8_t candidate)
{
	if (!active || candidate >= NUMBER_OF_FREQUENCY_CHANNELS) return false;
	if (rxSetFrequency(&g_channel_frequency[candidate], false)) return false;
	*active = candidate;
	return true;
}

bool rxTuneMemoryStep(Frequency_Hz *receiverFrequency,
	Frequency_Hz *memoryFrequency,
	int8_t direction,
	uint32_t stepHz)
{
	if(!receiverFrequency || !memoryFrequency) return false;

	/* The displayed memory is authoritative when entering from VFO mode. */
	Frequency_Hz requestedFrequency = *memoryFrequency;
	if(!receiverFrequencyStep(*memoryFrequency, direction, stepHz, &requestedFrequency)) return false;

	/* Do not save or display a frequency that the clock generator rejected. */
	if(rxSetFrequency(&requestedFrequency, false)) return false;

	*receiverFrequency = requestedFrequency;
	*memoryFrequency = requestedFrequency;
	return true;
}

Frequency_Hz rxGetFrequencty(void)
{
	return(g_rx_frequency);
}

bool rxIsInitialized(void)
{
	return clockState == ClockState::Ready;
}

EC rxSetParameters(void)
{
	return(ERROR_CODE_NO_ERROR);
}

EC shutdown_receiver(void)
{
	clockState = ClockState::Off;
	const EC result = si5351_shutdown();
	si5351_shutdown_comms();
	return result;
}

// Only SYS_INIT matters here. Carry an exhausted transfer separately from
// the chip's status bits so a missing clock can never look ready.
static const uint8_t statusReadFailed = 1;
static uint8_t clockStartupStatus()
{
	uint8_t status;
	if (si5351_read_status(&status) != ERROR_CODE_NO_ERROR) return statusReadFailed;
	return status & SI5351_STATUS_SYS_INIT;
}

EC rxStartClock(TimeoutPoll poll)
{
	clockState = ClockState::Off;
	si5351_start_comms();
	// 3000 status reads at 100 kHz also bound a stalled millisecond timer.
	const EC result = waitForStatusClear(clockStartupStatus, poll, 1000, statusReadFailed, 3000)
		? init_receiver() : ERROR_CODE_CLKGEN_NONRESPONSIVE;
	if (result != ERROR_CODE_NO_ERROR) clockState = ClockState::RetryPending;
	return result;
}

bool rxServiceClock(TimeoutPoll poll, bool manual)
{
	if (clockState != ClockState::RetryPending &&
		!(manual && clockState == ClockState::Offline)) return false;

	// Reset the host peripheral only. I2C0 also serves the audio pots.
	// Do not cycle their rail or touch the running ADC/DAC interrupt path.
	si5351_shutdown_comms();
	if (rxStartClock(poll) != ERROR_CODE_NO_ERROR) clockState = ClockState::Offline;
	return true;
}

EC init_receiver(void)
{
	return init_receiver(g_rx_frequency);
}

EC init_receiver(Frequency_Hz freq)
{
	EC code = ERROR_CODE_NO_ERROR;
	Frequency_Hz oscillatorFrequency = 0;
	clockState = ClockState::Off;

	/* Validate and translate before touching the experimentally established
	 * clock setup. Stored frequencies remain operator-facing carrier values. */
	if(!receiverOscillatorFrequency(freq, g_cw_offset_setting,
		&oscillatorFrequency))
	{
		return(ERROR_CODE_SW_LOGIC_ERROR);
	}

	if(si5351_init(SI5351_CRYSTAL_LOAD_6PF, 0))
	{
		return(ERROR_CODE_RF_OSCILLATOR_ERROR);
	}

	if((code = si5351_drive_strength(SI5351_CLK0, SI5351_DRIVE_8MA)))
	{
		return(code);
	}

	if((code = si5351_clock_enable(SI5351_CLK0, SI5351_CLK_DISABLED)))
	{
		return(code);
	}

	if((code = si5351_drive_strength(SI5351_CLK1, SI5351_DRIVE_8MA)))
	{
		return(code);
	}

	if((code = si5351_clock_enable(SI5351_CLK1, SI5351_CLK_DISABLED)))
	{
		return(code);
	}

	if((code = si5351_init_for_quad(oscillatorFrequency)))
	{
		return(code);
	}

	g_rx_frequency = freq;
	clockState = ClockState::Ready;
	return(ERROR_CODE_NO_ERROR);
}
