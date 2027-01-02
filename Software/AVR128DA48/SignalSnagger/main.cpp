#include "atmel_start.h"
#include <avr/io.h>
#include <avr/interrupt.h>
#include <string.h>
#include <time.h>
#include <stdio.h>
#include <ctype.h>
#include <avr/sleep.h>
#include <avr/wdt.h>
#include <atomic.h>
#include <math.h>

#include "receiver.h"
#include "morse.h"
#include "adc.h"
#include "audio_path.h"
#include "audio_routing.h"
#ifndef SIGNALSNAGGER_AUDIO_BUILD
#define SIGNALSNAGGER_AUDIO_BUILD 0
#endif
#include "i2c.h"
#include "tcb.h"
#include "battery_estimator.h"
#include "Goertzel.h"
#include "util.h"
#include "binio.h"
#include "eeprommanager.h"
#include "binio.h"
#include "leds.h"
#include "CircularStringBuff.h"
#include "CircularFloatBuff.h"
#include "CircularUintBuff.h"
#include "rtc.h"
#include "tca.h"
#include "display.h"
#include "dac0.h"
#include "memory_channels.h"
#include "menu_entry_timeout.h"
#include "periodic_countdown.h"
#include "power_on_clock.h"
#include "receiver_frequency.h"
#include "rf_gain_audio_cue.h"
#include "rstctrl.h"
#include "runtime_liveness.h"
#include "sense_switches.h"
#include "shared_state.h"
#include "signal_score.h"
#include "sound_settings.h"

#include <cpuint.h>
#include <ccp.h>
#include <atomic.h>

static_assert(RECEIVER_FREQUENCY_MIN_HZ == RX_MINIMUM_80M_FREQUENCY,
	"receiver frequency lower bounds must agree");
static_assert(RECEIVER_FREQUENCY_MAX_HZ == RX_MAXIMUM_80M_FREQUENCY,
	"receiver frequency upper bounds must agree");


/***********************************************************************
 * Local Typedefs
 ************************************************************************/

enum WDReset
{
	WD_SW_RESETS,
	WD_HW_RESETS,
	WD_FORCE_RESET,
	WD_DISABLE
};

enum Awakened_t
{
	AWAKENED_INIT,
	POWER_UP_START,
	AWAKENED_BY_CLOCK,
	AWAKENED_BY_ANTENNA,
	AWAKENED_BY_BUTTONPRESS
};

enum HardwareError_t
{
	HARDWARE_OK,
	HARDWARE_NO_RTC = 0x01,
	HARDWARE_NO_SI5351 = 0x02,
	HARDWARE_NO_WIFI = 0x04,
	HARDWARE_NO_12V = 0x08,
	HARDWARE_NO_FET_BIAS = 0x10
};


enum MenuState_t {
	MenuOperational,
	MenuFreqMemories,
	MenuSetMemFreq,
	MenuSetMemName,
	MenuMain,
	MenuBattery,
	MenuSetmAh,
	MenuSetBatThresh,
	MenuClock,
	MenuSounds,
	MenuSetPushbuttonAudioFeedback,
	MenuSetTurnTickAudioFeedback,
	MenuSetGainIndicatorAudioFeedback,
	MenuSettings,
	MenuSetAudioFilter,
	MenuSetCwOffset,
	MenuSetTuningStep,
	MenuAbout,
	MenuInactivityPoweroff,
	MenuNoHeadphones,
	NumberOfMenuStates,
	MenuBackOne,
	MenuGetCurrent
	};
	
enum SwitchAction_t {
	SwitchClosure,
	SwitchRelease,
	SwitchUnchanged
	};

enum PrimaryMenu_t {
	MEMORIES,
	BATTERY,
	CLOCK,
	EVENTS,
	SOUNDS,
	SETTINGS,
	ABOUT, /* Product Name, SW Version, HW Version? */
	NUMBER_OF_MENUS,
	INVALID_MENU
	};

enum SoundsMenu_t {
	SOUND_BEEP,
	SOUND_TURN_TICK,
	SOUND_GAIN_INDICATOR,
#if SIGNALSNAGGER_AUDIO_BUILD
	SOUND_ROUTE,
#endif
	NUMBER_OF_SOUND_MENUS,
	INVALID_SOUND_MENU
};

enum SettingsMenu_t {
	SETTING_AUDIO_FILTER,
	SETTING_CW_OFFSET,
	SETTING_TUNING_STEP,
	NUMBER_OF_SETTINGS_MENUS,
	INVALID_SETTINGS_MENU
};

// #define NUMBER_OF_MENUS 5
const char menuTitle[NUMBER_OF_MENUS][10] = {"MEMORIES", "BATTERY", "CLOCK", "EVENT", "SOUNDS", "SETTINGS", "ABOUT"};
// #define MEMORIES 0
// #define BATTERY 1
#define EMPTY_MEMORY 0
#define INVALID_CHANNEL 0xFF
#define INVALID_FREQUENCY 0
#define MEMORY_DEFAULT_FREQUENCY 3550000
const char clearRow[11] = "          ";

const char channelNames[NUMBER_OF_FREQUENCY_CHANNEL_NAMES][7] = {"???", "FOXES ", "BEACON", "SPEC  ", "SLOW  ", "FAST  ", "FOX-1 ", "FOX-1F", "FOX-2 ", "FOX-2F", "FOX-3 ", "FOX-3F", "FOX-4 ", "FOX-4F", "FOX-5 ", "FOX-5F", "FOX-6 ", "FOX-6F", "FOX   ", "FINISH", "START ", "LOW   ", "MID   ", "HIGH  "};
uint8_t g_channel_name[NUMBER_OF_FREQUENCY_CHANNELS] = {};

#define QUAD_MASK ((1 << ROTARY_A_IN) | (ROTARY_B_IN))

/***********************************************************************
 * Global Variables & String Constants
 *
 * Identify each global with a "g_" prefix
 * Whenever possible limit globals' scope to this file using "static"
 * Use "volatile" for globals shared between ISRs and foreground
 ************************************************************************/

#define TEMPSTR_SIZE 100
static char g_tempStr[TEMPSTR_SIZE] = { '\0' };

/* RTC ISR owns the decrement; foreground accesses this 16-bit value atomically. */
static volatile uint16_t g_powerdown_seconds = INACTIVITY_POWER_DOWN_DELAY_SECONDS;
static volatile bool g_headphones_detected = false;

static uint16_t g_hardware_error = (uint16_t)HARDWARE_OK;

static volatile bool g_rotary_enable = false;
/* ISR-produced multi-byte rotary values are consumed atomically by foreground. */
static volatile int g_rotary_count = 0;
static volatile int g_rotary_edges = 0;
#define ROTARY_SYNC_DELAY 75

static uint8_t g_rf_gain_setting = MAX_PWM_SETTING/2;

extern Frequency_Hz g_rx_frequency;
extern Frequency_Hz g_frequency_low;
extern Frequency_Hz g_frequency_med;
extern Frequency_Hz g_frequency_hi;
extern Frequency_Hz g_frequency_beacon;
extern Frequency_Hz g_channel_frequency[NUMBER_OF_FREQUENCY_CHANNELS];
extern FrequencyMode_t g_frequency_mode;
extern BatteryCapacity_t g_battery_capacity;
extern BatteryWarnThreshold_t g_battery_warning_threshold;
extern uint8_t g_active_memory;

/* The RTC owns increments; foreground reads this multi-byte uptime atomically. */
static volatile uint32_t g_seconds_since_poweron = 0;
volatile uint8_t g_display_active_countdown = false;

extern uint16_t g_clock_calibration;

/* Sleep state is foreground-owned; the dormant button-wake ISR path is disabled. */
static bool g_go_to_sleep_now = false;
static bool g_sleeping = false;
static Awakened_t g_awakenedBy = POWER_UP_START;

#define NUMBER_OF_POLLED_ADC_CHANNELS 1
#define TOTAL_OF_ALL_ADC_CHANNELS 8
static const int16_t g_adcChannel2Slot[TOTAL_OF_ALL_ADC_CHANNELS] = { -1, -1, -1, -1, -1, -1, -1, 0 };
static uint16_t g_lastConversionResult[NUMBER_OF_POLLED_ADC_CHANNELS] = { 0 };

/* Battery-menu sampling is deliberately slower than the foreground loop so
 * ADC noise does not continually redraw the estimated charge. */
static const uint8_t BATTERY_SAMPLE_PERIOD_TICKS = 75; /* 4 Hz at 300 Hz. */
static volatile uint8_t g_battery_sample_countdown = 0;

extern Goertzel g_goertzel;
uint16_t g_goertzel_rssi = 0;
/* Foreground analysis recalibrates after its detector bins move. */
static bool g_signal_analysis_reset_requested = false;

/* These counters are private to TCB0_INT_vect. */
static uint16_t g_leftsense_closed_time = 0;
static uint16_t g_rightsense_closed_time = 0;
static uint16_t g_encoder_closed_time = 0;
static uint16_t g_doublesense_closed_time = 0;

static volatile uint16_t g_handle_counted_leftsense_presses = 0;
static volatile uint16_t g_handle_counted_rightsense_presses = 0;
static volatile uint16_t g_handle_counted_encoder_presses = 0;
static volatile uint16_t g_handle_counted_doublesense_presses = 0;

static uint16_t g_leftsense_presses_count = 0;
static uint16_t g_rightsense_presses_count = 0;
static uint16_t g_encoder_presses_count = 0;
static uint16_t g_doublesense_presses_count = 0;

static volatile bool g_long_leftsense_press = false;
static volatile bool g_long_rightsense_press = false;
static volatile bool g_long_doublesense_press = false;
static volatile bool g_long_encoder_press = false;

static volatile bool g_leftsense_pressed = false;
static volatile bool g_rightsense_pressed = false;
static volatile bool g_doublesense_pressed = false;
static volatile bool g_encoderswitch_pressed = false;
/* The switch ISR publishes the RF paths actually enabled so the foreground
 * LED policy never reports a direction that frequency editing suppresses. */
static volatile bool g_cardioid_front_enabled = false;
static volatile bool g_cardioid_back_enabled = false;
/* Gesture state is ISR-owned; foreground only exchanges the one-byte requests. */
static ClockDisplayGesture g_clock_display_gesture;
static volatile bool g_clock_display_toggle_requested = false;
static volatile bool g_clock_display_gesture_cancel_requested = false;
static volatile MenuEntryTimeoutState g_menu_entry_timeout = {};
/* Foreground owns this flag; the switch ISR reads it to preserve the RF path while editing. */
static volatile bool g_frequency_updates_enabled = false;
/* A long accept press must remain RF-neutral until the physical button is released. */
static volatile bool g_suppress_cardioid_until_side_release = false;

/* Values are 1..10; keeping this byte-sized makes ISR/foreground access atomic. */
volatile uint8_t g_audio_gain = 4;
#if !SIGNALSNAGGER_AUDIO_BUILD
volatile bool g_enable_audio_feedthrough = true;
#endif
volatile AudioFilterMode g_audio_filter_mode = AUDIO_FILTER_DEFAULT_MODE;
/* Foreground restores this snapshot when live filter preview is cancelled. */
static AudioFilterMode g_audio_filter_edit_original = AUDIO_FILTER_DEFAULT_MODE;
static bool g_audio_filter_edit_active = false;
/* Offset previews retune immediately; cancellation restores this coherent
 * oscillator, detector, and filter-center snapshot. */
static uint8_t g_cw_offset_edit_original = CW_OFFSET_DEFAULT_SETTING;
static bool g_cw_offset_edit_active = false;
static TuningStepSetting g_tuning_step_edit_original =
	TUNING_STEP_DEFAULT_SETTING;
static bool g_tuning_step_edit_active = false;
volatile bool g_pushbutton_audio_feedback_enabled =
	PUSHBUTTON_AUDIO_FEEDBACK_DEFAULT;
/* Foreground restores this snapshot when live feedback preview is cancelled. */
static bool g_pushbutton_audio_feedback_edit_original =
	PUSHBUTTON_AUDIO_FEEDBACK_DEFAULT;
static bool g_pushbutton_audio_feedback_edit_active = false;
volatile bool g_turn_tick_audio_feedback_enabled =
	TURN_TICK_AUDIO_FEEDBACK_DEFAULT;
static bool g_turn_tick_audio_feedback_edit_original =
	TURN_TICK_AUDIO_FEEDBACK_DEFAULT;
static bool g_turn_tick_audio_feedback_edit_active = false;
volatile bool g_gain_indicator_audio_feedback_enabled =
	GAIN_INDICATOR_AUDIO_FEEDBACK_DEFAULT;
static bool g_gain_indicator_audio_feedback_edit_original =
	GAIN_INDICATOR_AUDIO_FEEDBACK_DEFAULT;
static bool g_gain_indicator_audio_feedback_edit_active = false;

Display display = Display();
leds LEDS = leds();
CircularStringBuff g_text_buff(TEXT_BUFF_SIZE);

#define NOMINAL_BUFF_SIZE 30
#define HIGH_WATER_BUFF_SIZE 10
static CircularFloatBuff g_nominal_buff(NOMINAL_BUFF_SIZE);
static CircularFloatBuff g_high_water_buff(HIGH_WATER_BUFF_SIZE);
static CircularUintBuff g_rssi_buff(HIGH_WATER_BUFF_SIZE);

EepromManager EEPromMgr;

volatile uint16_t g_rssi_countdown = 100;

volatile bool g_audio_test = false;
static AudioPathProcessor g_audio_path;
static volatile int16_t g_pending_audio_sample = 0;
static volatile bool g_audio_frame_ready = false;
/* Debugger-visible liveness evidence. The ADC owns dropped frames and backlog;
 * each service owns its byte-sized heartbeat. */
static volatile uint16_t g_audio_dropped_frames = 0;
static volatile uint8_t g_audio_consecutive_drops = 0;
static volatile bool g_audio_lockout = false;
static volatile uint8_t g_adc_capture_heartbeat = 0;
static volatile uint8_t g_audio_dsp_heartbeat = 0;
static volatile uint8_t g_switch_service_heartbeat = 0;

struct AudioLockoutEvidence
{
	uint8_t marker;
	uint8_t inverseMarker;
	uint16_t droppedFrames;
};

/* .noinit survives watchdog reset without wearing EEPROM. The marker pair is
 * published last and validated only together with the hardware WDRF flag. */
static AudioLockoutEvidence g_audio_lockout_evidence
	__attribute__((section(".noinit")));
static bool g_startup_watchdog_reset = false;
static bool g_previous_audio_lockout = false;
static uint16_t g_previous_audio_drops = 0;
static RuntimeLivenessGate g_runtime_liveness_gate;

#define AUDIO_LOCKOUT_MARKER UINT8_C(0xA5)
#define AUDIO_LOCKOUT_INVERSE_MARKER UINT8_C(0x5A)

struct AudioControlFrame
{
	int16_t injectedSample;
	uint8_t gain;
	bool feedthrough;
};

/* TCA1 writes the inactive slot completely, then publishes it with one atomic
 * byte store. The higher-priority ADC ISR therefore never sees a torn frame. */
static volatile AudioControlFrame g_audio_control_frames[2] = {
	{0, AUDIO_NEUTRAL_GAIN, true},
	{0, AUDIO_NEUTRAL_GAIN, true}
};
static volatile uint8_t g_audio_control_active = 0;

/* VREF start-up time */
#define VREF_STARTUP_TIME       (50)
/* Number of samples for a sine wave period */
#define SINE_PERIOD_STEPS       (25)
#define MAX_SINE_PERIOD_STEPS   (201)
#define SINE_AMPLITUDE          (256)

static void fillSineWave(int16_t* samples, uint8_t sinePeriodSteps);
static void sineWaveInit(int sine_period_steps);
static void startAudioFlow(void);
static void commitMenuEditsIfActive(void);
static void rollbackMenuEditsIfActive(void);
static void acceptOperationalFrequencyUpdate(uint8_t* displayedMemory,
	Frequency_Hz* displayedFrequency);
static bool tuneReceiverTo(Frequency_Hz carrierFrequency);
static bool tuneActiveMemoryStep(int8_t direction, uint32_t stepHz);
static void configureCwDetector(void);
static bool applyCwOffsetSetting(uint8_t setting);
static uint16_t selectedTuningStepHz(void);
static AudioControlFrame nextAudioControlFrame(void);
static void publishAudioControlFrame(const AudioControlFrame& frame);
static RuntimeLivenessSnapshot captureRuntimeLiveness(void);
static void armRuntimeWatchdog(void);
static void serviceRuntimeWatchdog(bool audioExpected);

/* Buffer to store the sine wave samples */
int16_t sineWave[MAX_SINE_PERIOD_STEPS];
/* Gain cues use a low, fixed pitch so they remain distinct from received CW.
 * A 48-frame period divides every approved tone duration without edge clicks. */
static int16_t g_rf_gain_cue_sine_wave[RF_GAIN_CUE_TONE_PERIOD_FRAMES];
static_assert(AUDIO_DSP_SAMPLE_RATE_HZ ==
	RF_GAIN_CUE_TONE_HZ * RF_GAIN_CUE_TONE_PERIOD_FRAMES,
	"gain cue tone constants must match the DSP sample rate");
static_assert(RF_GAIN_CUE_DOT_FRAMES % RF_GAIN_CUE_TONE_PERIOD_FRAMES == 0 &&
	RF_GAIN_CUE_DASH_FRAMES % RF_GAIN_CUE_TONE_PERIOD_FRAMES == 0 &&
	RF_GAIN_CUE_LONG_FRAMES % RF_GAIN_CUE_TONE_PERIOD_FRAMES == 0,
	"gain cue elements must contain complete tone cycles");
static volatile uint8_t g_sine_period_steps = 25;
static volatile uint16_t g_beep = 0;
static volatile uint8_t g_tick = 0;
static volatile uint8_t g_requested_rf_gain_cue = RF_GAIN_CUE_NO_REQUEST;
static RfGainAudioCue g_rf_gain_audio_cue;

#if SIGNALSNAGGER_AUDIO_BUILD
#if SIGNALSNAGGER_AUDIO_BUILD != 1 && SIGNALSNAGGER_AUDIO_BUILD != 2
#error Select lean (1) or full (2) for the production audio board
#endif

/* One byte communicates the route to the DSP ISR. Only the foreground
 * touches the pots. Never delay or run a bus transaction in an audio ISR. */
static volatile AudioGate g_audio_gate = AUDIO_PARKED;

struct AvrAudioIo
{
	bool write(uint8_t address, uint8_t command, uint8_t data)
	{
		/* The existing TWI driver takes an address byte including R/W. */
		return I2C_0_SendData(address << 1, command, &data, 1) == 1;
	}

	bool read(uint8_t address, uint8_t command, uint8_t* data)
	{
		return I2C_0_GetData(address << 1, command, data, 2) == 2;
	}

	bool route(bool analog, bool stereo)
	{
		const uint8_t mask = PIN5_bm | PIN0_bm;
		const uint8_t pins = (analog ? PIN5_bm : 0) | (stereo ? PIN0_bm : 0);
		PORTB.OUTCLR = mask & ~pins;
		PORTB.OUTSET = pins;
		util_wait_ms(1);
		return (PORTB.IN & mask) == pins;
	}

	void output(AudioGate gate) { g_audio_gate = gate; }
	void wait(uint16_t ms) { util_wait_ms(ms); }
};

static AvrAudioIo g_audio_io;
/* Per-ear calibration offsets in wiper steps. Start with matched channels. */
static AudioRouting<AvrAudioIo> g_routing(g_audio_io, SIGNALSNAGGER_AUDIO_BUILD == 2, 0, 0);

static void beginProductionAudio()
{
	DAC0_init();
	util_wait_ms(10);
	I2C_0_Init();
	g_routing.begin(g_audio_gain);
}

static const char* routeDescription()
{
	if (g_routing.failed()) return "20Restart   ";
	if (g_routing.muted()) return "20Muted     ";
	if (g_routing.route() == ROUTE_IQ) return "20Analog I/Q";
	return g_routing.route() == ROUTE_I ? "20Analog I  " : "20DAC mono  ";
}

static const char* listeningMode()
{
	if (g_routing.failed()) return "FAULT";
	if (g_routing.muted()) return "MUTE";
	return g_routing.route() == ROUTE_IQ ? "I/Q" :
		(g_routing.route() == ROUTE_I ? "I" : "DAC");
}
#endif

static AudioControlFrame baseAudioControl()
{
#if SIGNALSNAGGER_AUDIO_BUILD
	/* Keep gain fixed here. Both DAC and bypass volume use the wipers. */
	return {0, AUDIO_NEUTRAL_GAIN, g_audio_gate == AUDIO_PROGRAM && !g_audio_test};
#else
	return {0, (uint8_t)(g_audio_test ? AUDIO_NEUTRAL_GAIN : g_audio_gain),
		g_enable_audio_feedthrough && !g_audio_test};
#endif
}

static AudioControlFrame nextAudioControlFrame(void)
{
	static uint8_t sineIndex = 0;
	static uint8_t gainCueSineIndex = 0;
	AudioControlFrame frame = baseAudioControl();
#if SIGNALSNAGGER_AUDIO_BUILD
	if (g_audio_gate == AUDIO_PARKED) return frame;
#endif
	const uint8_t requestedRfGainCue = g_requested_rf_gain_cue;
	if (!g_gain_indicator_audio_feedback_enabled)
	{
		g_requested_rf_gain_cue = RF_GAIN_CUE_NO_REQUEST;
		g_rf_gain_audio_cue.Cancel();
	}
	else if (requestedRfGainCue != RF_GAIN_CUE_NO_REQUEST)
	{
		g_requested_rf_gain_cue = RF_GAIN_CUE_NO_REQUEST;
		g_rf_gain_audio_cue.Schedule(requestedRfGainCue);
	}

	if (g_beep && g_sine_period_steps)
	{
		frame.injectedSample = sineWave[sineIndex++];
#if SIGNALSNAGGER_AUDIO_BUILD
		frame.injectedSample = audioCue(frame.injectedSample);
#endif
		if(sineIndex >= g_sine_period_steps) sineIndex = 0;
		g_beep--;
		return frame;
	}

	bool gainCueToneStarted = false;
	if (g_rf_gain_audio_cue.NextFrame(&gainCueToneStarted))
	{
		if (gainCueToneStarted)
		{
			gainCueSineIndex = 0;
		}
		frame.injectedSample = g_rf_gain_cue_sine_wave[gainCueSineIndex++];
#if SIGNALSNAGGER_AUDIO_BUILD
		frame.injectedSample = audioCue(frame.injectedSample);
#endif
		if(gainCueSineIndex >= RF_GAIN_CUE_TONE_PERIOD_FRAMES)
		{
			gainCueSineIndex = 0;
		}
	}
	else if (g_tick)
	{
#if SIGNALSNAGGER_AUDIO_BUILD
		frame.injectedSample = audioTick(AUDIO_TICK_FRAMES - g_tick);
		g_tick--;
#else
		g_tick--;
		frame.feedthrough = false;
#endif
	}
	return frame;
}

static void publishAudioControlFrame(const AudioControlFrame& frame)
{
	const uint8_t inactive = g_audio_control_active ^ 1U;
	g_audio_control_frames[inactive].injectedSample = frame.injectedSample;
	g_audio_control_frames[inactive].gain = frame.gain;
	g_audio_control_frames[inactive].feedthrough = frame.feedthrough;
	/* Publish last; the ADC cannot preempt this byte store and then observe a
	 * partially written inactive slot. */
	g_audio_control_active = inactive;
}

/* User-interface sounds have independent settings; safety alerts remain
 * audible because they use separate feedback paths. */
static void schedulePushbuttonAudioFeedback(void)
{
	if (g_pushbutton_audio_feedback_enabled)
	{
		atomicWriteU16(&g_beep, 1000);
	}
}

static void scheduleTurnTickAudioFeedback(void)
{
	if (g_turn_tick_audio_feedback_enabled)
	{
#if SIGNALSNAGGER_AUDIO_BUILD
		g_tick = AUDIO_TICK_FRAMES;
#else
		g_tick++;
#endif
	}
}

static void scheduleRfGainAudioFeedback(uint8_t displayedGain)
{
	/* RF-gain detents retain the normal tick while the delayed value cue can be
	 * independently silenced for operators who do not need eyes-free feedback. */
	scheduleTurnTickAudioFeedback();
	if (g_gain_indicator_audio_feedback_enabled &&
		displayedGain <= RF_GAIN_CUE_MAX_DISPLAYED_GAIN)
	{
		/* The request is one byte and is consumed only by the audio ISR. A newer
		 * detent safely replaces an older request before it is consumed. */
		g_requested_rf_gain_cue = displayedGain;
	}
}

static void applyReceiverLedColor(ReceiverLedColor color)
{
	switch (color)
	{
		case RECEIVER_LED_RED:
			LEDS.blink(LEDS_RED_ON_CONSTANT, true);
			LEDS.blink(LEDS_GREEN_OFF);
			break;

		case RECEIVER_LED_GREEN:
			LEDS.blink(LEDS_GREEN_ON_CONSTANT, true);
			LEDS.blink(LEDS_RED_OFF);
			break;

		case RECEIVER_LED_OFF:
		default:
			LEDS.blink(LEDS_OFF, true);
			break;
	}
}


/***********************************************************************
 * Private Function Prototypes
 *
 * These functions are available only within this file
 ************************************************************************/
void wdt_init(WDReset resetType);
EC hw_init(void);
char* batteryVoltsString(bool volts, float* value);
char* batteryPercentString(float adcCounts, float* result);
char* batteryTimeLeftString(float* adcCounts);

static void advanceActiveMemory(bool up);
static void browseMemory(bool up);
MenuState_t setMenu(MenuState_t menu);
// char* centerHorizontally(const char* text, uint8_t row);

int repChar(char *str, char orig, char rep);
char *trimwhitespace(char *str);

/* One-second interrupts */
ISR(RTC_CNT_vect)
{
	uint8_t x = RTC.INTFLAGS;
	
    if (x & RTC_OVF_bm )
    {
        system_tick();
		if(g_powerdown_seconds) g_powerdown_seconds--;
		/* Saturating the source counter guarantees the visible clock can never
		 * wrap, even if the receiver remains powered for the lifetime of uint32_t. */
		if(g_seconds_since_poweron < POWER_ON_CLOCK_MAX_TRACKED_SECONDS)
		{
			g_seconds_since_poweron++;
		}
		if(g_seconds_since_poweron == 2) g_rotary_enable = true;
		if(g_display_active_countdown) g_display_active_countdown--;
	}
 
    RTC.INTFLAGS = (RTC_OVF_bm | RTC_CMP_bm);
}

/* ADC sampling timer interrupt */
// ISR(TCA1_OVF_vect)
// {
// 	if(x & TCA_SINGLE_OVF_bm)
// 	{
// 	}
// 
// 	TCA1.SINGLE.INTFLAGS = (TCA_SINGLE_OVF_bm | TCA_SINGLE_CMP0_bm | TCA_SINGLE_CMP1_bm | TCA_SINGLE_CMP2_bm); /* clear all interrupt flags */
// }


/** 
ADC Result Ready Interrupt
*/
ISR(ADC0_RESRDY_vect)
{
	const uint16_t sample = ADC0.RES; /* Reading RES clears RESRDY. */
	g_adc_capture_heartbeat++;
	const uint8_t controlIndex = g_audio_control_active;
	const int16_t injectedSample =
		g_audio_control_frames[controlIndex].injectedSample;
	const uint8_t gain = g_audio_control_frames[controlIndex].gain;
	const bool feedthrough = g_audio_control_frames[controlIndex].feedthrough;
	/* OFF is the direct-listening experiment: preserve the 48 kHz sample stream
	 * while using the corrected signed gain and DAC conversion. The decimated
	 * stream below continues to feed signal analysis and filtered A/B modes. */
	if (g_audio_filter_mode == AUDIO_FILTER_OFF)
	{
		DAC0_setVal(audioDirectDacValue(sample, gain, feedthrough,
			injectedSample, SIGNALSNAGGER_AUDIO_BUILD != 0));
	}

	int16_t decimatedSample = 0;
	if (g_audio_path.CaptureAdcSample(sample, &decimatedSample))
	{
		if (g_audio_frame_ready)
		{
			if (g_audio_dropped_frames != UINT16_MAX)
			{
				g_audio_dropped_frames++;
			}
			g_audio_consecutive_drops = audioBacklogAfterFrame(
				g_audio_consecutive_drops, true);
			if (audioBacklogMustTrip(g_audio_consecutive_drops) &&
				!g_audio_lockout)
			{
				/* Stop the interrupt source immediately. If lower-priority work is
				 * starved, the foreground will no longer feed the watchdog and the
				 * receiver will restart within two seconds. */
				g_audio_lockout = true;
				g_audio_lockout_evidence.marker = 0;
				g_audio_lockout_evidence.droppedFrames =
					g_audio_dropped_frames;
				g_audio_lockout_evidence.inverseMarker =
					AUDIO_LOCKOUT_INVERSE_MARKER;
				g_audio_lockout_evidence.marker = AUDIO_LOCKOUT_MARKER;
				DAC0_setVal(AUDIO_DAC_CENTER);
				ADC0_emergencyStopAudio();
			}
		}
		else
		{
			g_pending_audio_sample = decimatedSample;
			g_audio_frame_ready = true;
			ADC0_scheduleAudioFrame();
		}
	}
}

/* CPUINT level 1 lets the ADC preempt this level-0 ISR without globally
 * enabling same-level UI interrupts, which would add DAC timing jitter. */
ISR(TCA1_CMP0_vect)
{
	ADC0_audioFrameHandled();
	if (!g_audio_frame_ready)
	{
		return;
	}

	const int16_t decimatedSample = g_pending_audio_sample;
	g_audio_frame_ready = false;
	g_audio_consecutive_drops = 0;
	const AudioControlFrame control = nextAudioControlFrame();
	publishAudioControlFrame(control);

	AudioFrame frame;
	const uint8_t cwOffsetSetting = g_cw_offset_setting;
	g_audio_path.ProcessFrame(decimatedSample, control.gain,
		control.feedthrough, control.injectedSample, g_audio_filter_mode,
		cwOffsetSetting, &frame, SIGNALSNAGGER_AUDIO_BUILD != 0);
	if (g_audio_filter_mode != AUDIO_FILTER_OFF)
	{
		DAC0_setVal(frame.dacValue);
	}
	if (cwOffsetSetting != CW_OFFSET_ZERO_SETTING)
	{
		g_goertzel.DataPoint(frame.analysisSample);
	}
	g_audio_dsp_heartbeat++;
}


/**
Periodic tasks not requiring precise timing. Rate = 300 Hz
*/
ISR(TCB0_INT_vect)
{
	static uint8_t switchScanTicksRemaining = 6;
	static uint8_t headphones_filter = 100;
	
	uint8_t x = TCB0.INTFLAGS;
	
    if(x & TCB_CAPT_bm)
    {
		static uint16_t doublesense_closures_count_period = 0, leftsense_closures_count_period = 0, rightsense_closures_count_period = 0, encoder_closures_count_period = 0;
		uint8_t holdSwitch = 0, nowSwitch = 0;
		static SwitchAction_t doublesenseAction = SwitchUnchanged, leftsenseAction = SwitchUnchanged, rightsenseAction = SwitchUnchanged, encoderswitchAction = SwitchUnchanged;
		static uint8_t leftsenseLongPressEnabled = true, rightsenseLongPressEnabled = true, encoderLongPressEnabled = true, doublesenseLongPressEnabled = true;

		static int holdRotaryEdges = 0;
		static uint16_t rotaryNoMotionCountdown = 0;
		
		if(g_rssi_countdown) g_rssi_countdown--;
		if(g_battery_sample_countdown) g_battery_sample_countdown--;
		if(g_clock_display_gesture_cancel_requested)
		{
			g_clock_display_gesture.Cancel();
			g_clock_display_gesture_cancel_requested = false;
		}
		
		if(periodicCountdownTick(&switchScanTicksRemaining, 6))
		{
			tickMenuEntryTimeout(&g_menu_entry_timeout);
			uint8_t switch_bits = ((1 << SENSE_SWITCH_LEFT) | (1 << SENSE_SWITCH_RIGHT) | (1 << ENCODER_SWITCH) | (1 << HEADPHONE_DETECT));

			holdSwitch = portAdebouncedVals() & switch_bits;
			debounce();
			nowSwitch = portAdebouncedVals() & switch_bits;
		
			int8_t leftSense = nowSwitch & (1 << SENSE_SWITCH_LEFT);
			int8_t rightSense = nowSwitch & (1 << SENSE_SWITCH_RIGHT);
			int8_t encoderSwitch = nowSwitch & (1 << ENCODER_SWITCH);
			int8_t headphones = nowSwitch & (1 << HEADPHONE_DETECT);
			
			if(g_headphones_detected != !headphones)
			{
				if(headphones_filter) headphones_filter--;
				
				if(!headphones_filter)
				{
					if(headphones) 
					{				
						g_headphones_detected = false;
					}
					else
					{
						g_headphones_detected = true;
					}
					
					headphones_filter = 50;
				}
			}
			else
			{
				headphones_filter = 50;
			}
			
			if(leftSense && rightSense)
			{
				g_suppress_cardioid_until_side_release = false;
			}

			const SenseSwitchState senseSwitches = resolveSenseSwitches(leftSense,
				rightSense,
				!g_frequency_updates_enabled && !g_suppress_cardioid_until_side_release);
			g_cardioid_front_enabled = senseSwitches.cardioidFrontEnabled;
			g_cardioid_back_enabled = senseSwitches.cardioidBackEnabled;
			PORTA_set_pin_level(CARDIOID_FRONT, senseSwitches.cardioidFrontEnabled ? HIGH : LOW);
			PORTA_set_pin_level(CARDIOID_BACK, senseSwitches.cardioidBackEnabled ? HIGH : LOW);
			
			g_encoderswitch_pressed = !encoderSwitch;
			g_leftsense_pressed = senseSwitches.leftPressed;
			g_rightsense_pressed = senseSwitches.rightPressed;
			g_doublesense_pressed = senseSwitches.bothPressed;
			
			if(holdSwitch != nowSwitch) /* Change detected */
			{
				int8_t changed = nowSwitch ^ holdSwitch;
				
				if(g_headphones_detected)
				{
					g_powerdown_seconds = INACTIVITY_POWER_DOWN_DELAY_SECONDS;
				}
				
				if(changed & (1 << SENSE_SWITCH_LEFT)) // left sense button changed
				{
					if(leftSense) /* Pin in high, so switch must be open */
					{
						leftsenseAction = SwitchRelease;
					}
					else
					{
						leftsenseAction = SwitchClosure;
					}
				}
				else
				{
					leftsenseAction = SwitchUnchanged;
				}
				
				if(changed & (1 << SENSE_SWITCH_RIGHT))
				{
					if(rightSense) /* Pin in high, so switch must be open */
					{
						rightsenseAction = SwitchRelease;
					}
					else 
					{
						rightsenseAction = SwitchClosure;						
					}
				}
				else
				{
					rightsenseAction = SwitchUnchanged;
				}

				const bool encoderClosure =
					(changed & (1 << ENCODER_SWITCH)) && g_encoderswitch_pressed;
				const bool senseClosure = leftsenseAction == SwitchClosure ||
					rightsenseAction == SwitchClosure;
				if(encoderClosure || (senseSwitches.bothPressed && senseClosure))
				{
					g_clock_display_gesture.Cancel();
				}
				else if(leftsenseAction == SwitchClosure)
				{
					g_clock_display_gesture.RecordSensePress(CLOCK_SENSE_LEFT);
				}
				else if(rightsenseAction == SwitchClosure)
				{
					g_clock_display_gesture.RecordSensePress(CLOCK_SENSE_RIGHT);
				}
				
				if(senseSwitches.bothPressed) /* Both sense switches are closed */
				{
					g_doublesense_presses_count++;
					g_leftsense_closed_time = 0;
					g_leftsense_presses_count = 0;
					g_rightsense_closed_time = 0;
					g_rightsense_presses_count = 0;
					doublesenseAction = SwitchClosure;
				}
				else if(g_doublesense_closed_time)
				{
					schedulePushbuttonAudioFeedback();
					g_doublesense_closed_time = 0;
					doublesenseAction = SwitchRelease;
				}
				else
				{
					doublesenseLongPressEnabled = true;

					if(leftsenseAction == SwitchRelease)
					{
						schedulePushbuttonAudioFeedback();
						g_leftsense_closed_time = 0;
						leftsenseLongPressEnabled = true;
					}
					else if(leftsenseAction == SwitchClosure)
					{
						g_leftsense_presses_count++;
					}
					
					if(rightsenseAction == SwitchRelease)
					{
						schedulePushbuttonAudioFeedback();
						g_rightsense_closed_time = 0;
						rightsenseLongPressEnabled = true;
					}
					else if(rightsenseAction == SwitchClosure)
					{
						g_rightsense_presses_count++;
					}
				}
				
				if(changed & (1 << ENCODER_SWITCH))
				{
					if(g_encoderswitch_pressed) 
					{
						/* Any debounced encoder-button closure makes this an intentional
						 * menu session, permanently disarming the entry timeout. */
						cancelMenuEntryTimeout(&g_menu_entry_timeout);
						g_clock_display_gesture.Cancel();
						g_encoder_presses_count++;
						encoderswitchAction = SwitchClosure;
					}
					else
					{
						schedulePushbuttonAudioFeedback();
						g_encoder_closed_time = 0;
 						encoderLongPressEnabled = true;
						encoderswitchAction = SwitchRelease;
					}
				}
			}
			else // no switches have changed
			{
				if(senseSwitches.bothPressed) /* Both sense switches closed and unchanged */
				{
					if(!g_long_doublesense_press && doublesenseLongPressEnabled)
					{
						if(g_doublesense_closed_time < MAX_UINT16) g_doublesense_closed_time++;
						
						if(g_doublesense_closed_time >= 100)
						{
							g_long_doublesense_press = true;
							g_doublesense_closed_time = 0;
							g_doublesense_presses_count = 0;
							doublesenseLongPressEnabled = false;
							
							leftsenseLongPressEnabled = false;
							rightsenseLongPressEnabled = false;
						}
					}
				}
				else
				{
					if(senseSwitches.leftPressed) /* Switch closed and unchanged */
					{
						if(g_leftsense_closed_time < MAX_UINT16) g_leftsense_closed_time++;
							
						if(!g_long_leftsense_press && leftsenseLongPressEnabled)
						{
							if(g_leftsense_closed_time >= 100)
							{
								g_long_leftsense_press = true;
								g_leftsense_presses_count = 0;
								leftsenseLongPressEnabled = false;
							}
						}
					}

					if(senseSwitches.rightPressed) /* Switch closed and unchanged */
					{
						if(g_rightsense_closed_time < MAX_UINT16) g_rightsense_closed_time++;
							
						if(!g_long_rightsense_press && rightsenseLongPressEnabled)
						{
							if(g_rightsense_closed_time >= 100)
							{
								g_long_rightsense_press = true;
								g_rightsense_presses_count = 0;
								rightsenseLongPressEnabled = false;
							}
						}
					}
				}
				
				if(g_encoderswitch_pressed) /* Switch closed and unchanged */
				{
					if(g_encoder_closed_time < MAX_UINT16) g_encoder_closed_time++;
						
					if(!g_long_encoder_press && encoderLongPressEnabled)
					{
						if(g_encoder_closed_time >= 100)
						{
							g_long_encoder_press = true;
							g_encoder_presses_count = 0;
							encoderLongPressEnabled = false;
						}
					}
				}
			}

			/* Resolve after processing this scan so any other button activation
			 * cancels the pending burst before it can dispatch. */
			if(g_clock_display_gesture.Tick())
			{
				g_clock_display_toggle_requested = true;
			}
			
			if(doublesense_closures_count_period)
			{
				doublesense_closures_count_period--;
				
				if(!doublesense_closures_count_period)
				{
					if(g_doublesense_presses_count && (g_doublesense_presses_count < 3))
					{
						g_handle_counted_doublesense_presses = g_doublesense_presses_count;
					}
					
					g_doublesense_presses_count = 0;
				}
			}
			else if(g_doublesense_presses_count == 1 && (doublesenseAction == SwitchRelease))
			{
				doublesense_closures_count_period = 50;
			}
			else if(g_doublesense_presses_count > 2)
			{
				g_doublesense_presses_count = 0;
			}
			
		
			if(leftsense_closures_count_period)
			{
				leftsense_closures_count_period--;
			
				if(!leftsense_closures_count_period)
				{
					if(g_leftsense_presses_count && (g_leftsense_presses_count < 3))
					{
						g_handle_counted_leftsense_presses = g_leftsense_presses_count;
					}
				
					g_leftsense_presses_count = 0;
				}
			}
			else if(g_leftsense_presses_count == 1 && (leftsenseAction == SwitchRelease))
			{
				leftsense_closures_count_period = 50;
			}
			else if(g_leftsense_presses_count > 2)
			{
				g_leftsense_presses_count = 0;
			}
		
			if(rightsense_closures_count_period)
			{
				rightsense_closures_count_period--;
			
				if(!rightsense_closures_count_period)
				{
					if(g_rightsense_presses_count && (g_rightsense_presses_count < 3))
					{
						g_handle_counted_rightsense_presses = g_rightsense_presses_count;
					}
				
					g_rightsense_presses_count = 0;
				}
			}
			else if(g_rightsense_presses_count == 1 && (rightsenseAction == SwitchRelease))
			{
				rightsense_closures_count_period = 50;
			}
			else if(g_rightsense_presses_count > 2)
			{
				g_rightsense_presses_count = 0;
			}
		
			if(encoder_closures_count_period)
			{
				encoder_closures_count_period--;
			
				if(!encoder_closures_count_period)
				{
					if(g_encoder_presses_count && (g_encoder_presses_count < 4))
					{
						g_handle_counted_encoder_presses = g_encoder_presses_count;
					}
				
					g_encoder_presses_count = 0;
				}
			}
			else if(g_encoder_presses_count == 1 && (encoderswitchAction == SwitchRelease))
			{
				encoder_closures_count_period = 50;
			}
			else if(g_encoder_presses_count > 2)
			{
				g_encoder_presses_count = 0;
			}
		}
		
		/**********************
		 * The following code includes a kluge that helps ensure that the rotary encoder count remains
		 * in sync with the encoder's indents. This kluge seems to be necessary because when the encoder 
		 * is turned rapidly (and especially if the direction of turn reverses) a transition can be missed,
		 * causing indents to no longer align. Testing indicates that this re-alignment is rarely needed,
		 * but when it is provided it improves user experience. */
		if(g_rotary_edges)
		{
			bool neg = g_rotary_edges < 0;
			int val = abs(g_rotary_edges);
			
			if(holdRotaryEdges == g_rotary_edges)
			{
				if(rotaryNoMotionCountdown) 
				{
					rotaryNoMotionCountdown--;

					if(!rotaryNoMotionCountdown)
					{
						if(val>1)
						{
							val += 3;
							val = val >> 2;
							val = val << 2;
						}
						else
						{
							val = 0; 
						}
					
						g_rotary_edges = neg ? -val : val;
						holdRotaryEdges = 0;
					}
				}
			}
			else
			{
				holdRotaryEdges = g_rotary_edges;
				
				if(val > 3)
				{
					/* A completed detent is menu activity even when the encoder switch
					 * is also held. Invalid/noisy partial edges do not cancel timeout. */
					cancelMenuEntryTimeout(&g_menu_entry_timeout);
					if(g_encoderswitch_pressed)
					{
						encoderLongPressEnabled = false; /* prevent press activation while turning */
						g_encoder_closed_time = 0;
						g_encoder_presses_count = 0;
					}

					if(neg)
					{
						g_rotary_count--;
					}
					else
					{
						g_rotary_count++;
					}
				
					val -= 4;		
				}
			
				rotaryNoMotionCountdown = ROTARY_SYNC_DELAY;
				g_rotary_edges = neg ? -val : val;
				if(!val) holdRotaryEdges = 0;
			}		
		}
    }

	g_switch_service_heartbeat++;
	TCB0.INTFLAGS = (TCB_CAPT_bm | TCB_OVF_bm); /* clear all interrupt flags */
}

/**
Handle switch closure interrupts
*/
ISR(PORTA_PORT_vect)
{
	uint8_t x = VPORTA.INTFLAGS;

	if(x & ((1 << SENSE_SWITCH_LEFT) | ((1 << SENSE_SWITCH_RIGHT))))
	{
	// 		if(g_sleeping)
	// 		{
	// 			g_go_to_sleep_now = false;
	// 			g_sleeping = false;
	// 			g_awakenedBy = AWAKENED_BY_BUTTONPRESS;
	// 			g_waiting_for_next_event = false; /* Ensure the wifi module does not get shut off prematurely */
	// 		}
	}
	
	VPORTA.INTFLAGS = 0xFF; /* Clear all flags */
}



// Previous state of the encoder (both pins)
/* Encoder state is private to PORTF_PORT_vect. */
static uint8_t prev_state = 0;

/**
PORTF Interrupts
Handle rotary encoder interrupts
*/
ISR(PORTF_PORT_vect)
{
	uint8_t x = VPORTF.INTFLAGS;
	
	if(g_rotary_enable)
	{
		if(x & ((1 << ROTARY_B_IN) | (1 << ROTARY_A_IN)))
		{
			uint8_t curr_state = (PORTF.IN & (PIN3_bm | PIN4_bm)) >> 3;

			// Calculate the state transition
			uint8_t transition = (prev_state << 2) | curr_state;

			// Decode the transition (Quadrature code)
			switch (transition) 
			{
				case 0b0001:
				case 0b0111:
				case 0b1110:
				case 0b1000:
				{
					g_clock_display_gesture.Cancel();
					g_rotary_edges++;
				}
				break;
			
				case 0b0010:
				case 0b0100:
				case 0b1101:
				case 0b1011:
				{
					g_clock_display_gesture.Cancel();
					g_rotary_edges--;
				}
				break;
			
				// Cases 0b0000, 0b0101, 0b1010, 0b1111 represent no valid state change
			}

			// Update the previous state
			prev_state = curr_state;
		}
	}
    // Clear the interrupt flags for PF3 and PF4
    PORTF.INTFLAGS = PIN3_bm | PIN4_bm;
}


static void fillSineWave(int16_t* samples, uint8_t sinePeriodSteps)
{
	for(uint8_t i = 0; i < sinePeriodSteps; i++)
	{
		samples[i] = (int16_t)(SINE_AMPLITUDE *
			sin(2 * M_PI * i / sinePeriodSteps));
	}
}

static void sineWaveInit(int sine_period_steps)
{
	if((sine_period_steps > 10) && (sine_period_steps <= MAX_SINE_PERIOD_STEPS))
	{
		bool hold_at = g_audio_test;
		
		g_audio_test = false;
		g_sine_period_steps = 0;
	
		fillSineWave(sineWave, (uint8_t)sine_period_steps);
	
		g_sine_period_steps = sine_period_steps;
		g_audio_test = hold_at;
	}
}

static bool tuneReceiverTo(Frequency_Hz carrierFrequency)
{
	if (rxSetFrequency(&carrierFrequency, false)) return false;
	/* RF retuning changes the detector input spectrum. Do not compare its first
	 * blocks at the new frequency with thresholds learned at the old frequency. */
	g_signal_analysis_reset_requested = true;
	return true;
}

static bool selectMemory(uint8_t candidate)
{
	if (!rxSelectMemory(&g_active_memory, candidate)) return false;
	g_signal_analysis_reset_requested = true;
	return true;
}

static uint16_t selectedTuningStepHz(void)
{
	const TuningStepSetting setting = g_tuning_step_setting;
	return g_encoderswitch_pressed ? tuningCoarseStepHz(setting)
		: tuningStepHz(setting);
}

static bool tuneActiveMemoryStep(int8_t direction, uint32_t stepHz)
{
	if (!rxTuneMemoryStep(&g_rx_frequency,
		&g_channel_frequency[g_active_memory], direction, stepHz))
	{
		return false;
	}

	/* Memory editing tunes through its shared receiver helper rather than
	 * tuneReceiverTo(), so it must invalidate the same analysis history here. */
	g_signal_analysis_reset_requested = true;
	return true;
}

static void configureCwDetector(void)
{
	const uint16_t centerHz = cwOffsetHz(g_cw_offset_setting);
	g_goertzel_rssi = 0;
	g_signal_analysis_reset_requested = true;
	if (centerHz == 0)
	{
		/* The ISR stops publishing samples before this foreground reset, avoiding
		 * an unusable DC detector and clearing any stale tuning indication. */
		g_goertzel.Flush();
		return;
	}

	/* This test candidate intentionally measures only the filter-center bin so
	 * hardware evaluation can compare it directly with the released three-bin sum. */
	g_goertzel.SetTargetFrequency((float)centerHz);
	/* A completed block may belong to the previous center frequency. Discard it;
	 * the ISR-owned capture buffer can continue safely because it stores raw data. */
	if (g_goertzel.SamplesReady())
	{
		g_goertzel.ReleaseSamples();
	}
}

static bool applyCwOffsetSetting(uint8_t setting)
{
	if (!cwOffsetSettingIsValid(setting) || rxSetCwOffsetSetting(setting))
	{
		return false;
	}
	configureCwDetector();
	return true;
}

static void showClockNotice(bool ready)
{
	// Do not replay a queued detent or a pending menu action after recovery.
	// Only this short snapshot excludes interrupts. LCD and TWI stay outside.
	ENTER_CRITICAL(clock_inputs);
	g_rotary_count = 0;
	g_clock_display_toggle_requested = false;
	g_clock_display_gesture_cancel_requested = true;
	g_handle_counted_encoder_presses = 0;
	g_handle_counted_leftsense_presses = 0;
	g_handle_counted_rightsense_presses = 0;
	g_handle_counted_doublesense_presses = 0;
	g_long_encoder_press = g_long_leftsense_press = false;
	g_long_rightsense_press = g_long_doublesense_press = false;
	EXIT_CRITICAL(clock_inputs);

	g_text_buff.reset();
	display.display(LINES_4);
	display.cls();
	const bool rtcError = (g_hardware_error & HARDWARE_NO_RTC) != 0;
	for (unsigned row = 0; row < 4; ++row)
		g_text_buff.putString(clockNoticeRow(ready, row, rtcError));
	g_display_active_countdown = ready ? (rtcError ? 15 : 2) : 0;
}

static void startAudioFlow(void)
{
	g_audio_frame_ready = false;
	g_audio_dropped_frames = 0;
	g_audio_consecutive_drops = 0;
	g_audio_lockout = false;
	g_requested_rf_gain_cue = RF_GAIN_CUE_NO_REQUEST;
	g_rf_gain_audio_cue.Cancel();
	const AudioControlFrame initialControl = baseAudioControl();
	g_audio_control_active = 0;
	for (uint8_t index = 0; index < 2; ++index)
	{
		g_audio_control_frames[index].injectedSample = initialControl.injectedSample;
		g_audio_control_frames[index].gain = initialControl.gain;
		g_audio_control_frames[index].feedthrough = initialControl.feedthrough;
	}
	g_audio_path.Reset(g_audio_filter_mode, g_cw_offset_setting);
	g_goertzel.Flush();
	ADC0.MUXPOS = ADC_I_AMPED;
	ADC0_SYSTEM_init(ADC12BIT, true);
}

static RuntimeLivenessSnapshot captureRuntimeLiveness(void)
{
	const RuntimeLivenessSnapshot snapshot = {
		g_switch_service_heartbeat,
		g_adc_capture_heartbeat,
		g_audio_dsp_heartbeat
	};
	return snapshot;
}

static void armRuntimeWatchdog(void)
{
	g_runtime_liveness_gate.Reset(captureRuntimeLiveness());
	wdt_init(WD_HW_RESETS);
}

static void serviceRuntimeWatchdog(bool audioExpected)
{
	if (g_runtime_liveness_gate.ShouldFeed(captureRuntimeLiveness(),
		audioExpected, g_audio_lockout))
	{
		wdt_reset();
	}
}

static void acceptOperationalFrequencyUpdate(uint8_t* displayedMemory,
	Frequency_Hz* displayedFrequency)
{
	g_suppress_cardioid_until_side_release = true;
	g_frequency_updates_enabled = false;

	/* EEPROM persistence is serviced one byte at a time from the foreground loop
	 * so acceptance cannot stall the ADC audio interrupt. */
	EEPromMgr.queueTuningPersistence(g_rx_frequency, g_frequency_mode, g_active_memory);

	if(g_frequency_mode == MODE_MEMORY)
	{
		*displayedMemory = INVALID_CHANNEL;
	}
	else
	{
		*displayedFrequency = INVALID_FREQUENCY;
	}
}

void powerdown(void)
{
	/* Power loss is not a normal sense-button exit. Restore all live previews
	 * before the general EEPROM save records the receiver state. */
	rollbackMenuEditsIfActive();
	EEPromMgr.saveAllEEPROM();
#if SIGNALSNAGGER_AUDIO_BUILD
	g_routing.stop();
#endif
	PORTA_set_pin_level(PWR_5V_ENABLE, LOW);	
	PORTA_set_pin_level(POWER_ENABLE, LOW);
	
	int poweroff = 100;
	
	while(poweroff)
	{
		if(g_headphones_detected)
		{
			poweroff--;
		}
		else
		{
			poweroff = 100;
		}
	}
}

MenuState_t setMenu(MenuState_t menu)
{
	static int menuIndex = 0;
	static	MenuState_t menuStateTrace[20];
	
	menuStateTrace[0] = MenuOperational;
	
	if(menu == MenuGetCurrent)
	{
		return(menuStateTrace[menuIndex]);
	}
			
	if(menu == MenuOperational)
	{
		menuIndex = 0;
	}
	else
	{
		if(menu == MenuBackOne)
		{
			if(menuIndex)
			{
				menuIndex--;
			}
		}
		else if(menu != menuStateTrace[menuIndex])
		{
			if(menuIndex < 19)
			{
				menuStateTrace[++menuIndex] = menu;
			}
		}
	}

	return(menuStateTrace[menuIndex]);
}

static void commitMenuEditsIfActive(void)
{
	if (g_audio_filter_edit_active)
	{
		g_audio_filter_edit_original = g_audio_filter_mode;
		uint8_t storedMode = (uint8_t)g_audio_filter_mode;
		EEPromMgr.updateEEPROMVar(Audio_Filter_Mode, &storedMode);
		g_audio_filter_edit_active = false;
	}

	if (g_cw_offset_edit_active)
	{
		g_cw_offset_edit_original = g_cw_offset_setting;
		uint8_t storedSetting = g_cw_offset_setting;
		EEPromMgr.updateEEPROMVar(Cw_Offset_Setting, &storedSetting);
		g_cw_offset_edit_active = false;
	}

	if (g_tuning_step_edit_active)
	{
		g_tuning_step_edit_original = g_tuning_step_setting;
		uint8_t storedSetting = (uint8_t)g_tuning_step_setting;
		EEPromMgr.updateEEPROMVar(Tuning_Step_Setting, &storedSetting);
		g_tuning_step_edit_active = false;
	}

	if (g_pushbutton_audio_feedback_edit_active)
	{
		g_pushbutton_audio_feedback_edit_original =
			g_pushbutton_audio_feedback_enabled;
		uint8_t storedSetting = pushbuttonAudioFeedbackToStored(
			g_pushbutton_audio_feedback_enabled);
		EEPromMgr.updateEEPROMVar(Pushbutton_Audio_Feedback, &storedSetting);
		g_pushbutton_audio_feedback_edit_active = false;
	}

	if (g_turn_tick_audio_feedback_edit_active)
	{
		g_turn_tick_audio_feedback_edit_original =
			g_turn_tick_audio_feedback_enabled;
		uint8_t storedSetting = turnTickAudioFeedbackToStored(
			g_turn_tick_audio_feedback_enabled);
		EEPromMgr.updateEEPROMVar(Turn_Tick_Audio_Feedback, &storedSetting);
		g_turn_tick_audio_feedback_edit_active = false;
	}

	if (g_gain_indicator_audio_feedback_edit_active)
	{
		g_gain_indicator_audio_feedback_edit_original =
			g_gain_indicator_audio_feedback_enabled;
		uint8_t storedSetting = gainIndicatorAudioFeedbackToStored(
			g_gain_indicator_audio_feedback_enabled);
		EEPromMgr.updateEEPROMVar(Gain_Indicator_Audio_Feedback,
			&storedSetting);
		g_gain_indicator_audio_feedback_edit_active = false;
	}
}

static void rollbackMenuEditsIfActive(void)
{
	if (g_audio_filter_edit_active)
	{
		g_audio_filter_mode = g_audio_filter_edit_original;
		g_audio_filter_edit_active = false;
	}

	if (g_cw_offset_edit_active)
	{
		rxCancelCwOffsetPreview(g_cw_offset_edit_original);
		configureCwDetector();
		g_cw_offset_edit_active = false;
	}

	if (g_tuning_step_edit_active)
	{
		g_tuning_step_setting = g_tuning_step_edit_original;
		g_tuning_step_edit_active = false;
	}

	if (g_pushbutton_audio_feedback_edit_active)
	{
		g_pushbutton_audio_feedback_enabled =
			g_pushbutton_audio_feedback_edit_original;
		g_pushbutton_audio_feedback_edit_active = false;
	}

	if (g_turn_tick_audio_feedback_edit_active)
	{
		g_turn_tick_audio_feedback_enabled =
			g_turn_tick_audio_feedback_edit_original;
		g_turn_tick_audio_feedback_edit_active = false;
	}

	if (g_gain_indicator_audio_feedback_edit_active)
	{
		g_gain_indicator_audio_feedback_enabled =
			g_gain_indicator_audio_feedback_edit_original;
		g_gain_indicator_audio_feedback_edit_active = false;
	}
}

int main(void)
{
	/* A watchdog reset can leave the watchdog running. Disable it before any
	 * potentially slow hardware initialization, then preserve and clear the
	 * reset evidence before drivers can alter peripheral state. */
	wdt_reset();
	wdt_disable();
	while (WDT.STATUS & WDT_SYNCBUSY_bm)
	{
	}
	const uint8_t startupResetCause = RSTCTRL_get_reset_cause();
	g_startup_watchdog_reset =
		(startupResetCause & RSTCTRL_WDRF_bm) != 0;
	g_previous_audio_lockout = g_startup_watchdog_reset &&
		g_audio_lockout_evidence.marker == AUDIO_LOCKOUT_MARKER &&
		g_audio_lockout_evidence.inverseMarker ==
			AUDIO_LOCKOUT_INVERSE_MARKER;
	g_previous_audio_drops = g_previous_audio_lockout
		? g_audio_lockout_evidence.droppedFrames : 0;
	g_audio_lockout_evidence.marker = 0;
	g_audio_lockout_evidence.inverseMarker = 0;
	g_audio_lockout_evidence.droppedFrames = 0;
	RSTCTRL_clear_reset_cause();

	sineWaveInit(25);
	fillSineWave(g_rf_gain_cue_sine_wave, RF_GAIN_CUE_TONE_PERIOD_FRAMES);
	
	MenuState_t hold_menuState = MenuOperational;
	uint8_t hold_activeMemory = 0;
	Frequency_Hz hold_activeMemoryFreq = 0;
	
	PrimaryMenu_t hold_menuRow = MEMORIES;
	PrimaryMenu_t menuRow = MEMORIES;
	SoundsMenu_t hold_soundMenuRow = INVALID_SOUND_MENU;
	SoundsMenu_t soundMenuRow = SOUND_BEEP;
	SettingsMenu_t hold_settingsMenuRow = INVALID_SETTINGS_MENU;
	SettingsMenu_t settingsMenuRow = SETTING_AUDIO_FILTER;

	Frequency_Hz hold_rx_frequency = 0;
	uint8_t hold_rf_gain_setting = 255;
//	uint16_t hold_assi_result = 0;
	uint8_t hold_audio_gain = 0;
	AudioFilterMode hold_audio_filter_mode = AUDIO_FILTER_MODE_INVALID;
	uint8_t hold_cw_offset_setting = UINT8_MAX;
	uint8_t hold_tuning_step_setting = UINT8_MAX;
	uint8_t hold_pushbutton_audio_feedback = 0xff;
	uint8_t hold_turn_tick_audio_feedback = 0xff;
	uint8_t hold_gain_indicator_audio_feedback = 0xff;
	char hold_battery_row0[13] = "";
	char hold_battery_row2[13] = "";
	char hold_battery_row3[13] = "";
	float filtered_battery_adc_counts = 0.0f;
	bool battery_filter_initialized = false;
	uint16_t hold_goertzel_rssi = 0;
	uint32_t hold_clock_seconds = UINT32_MAX;
	bool hold_headphone_state = true;
	bool clock_display_active = false;
	bool hold_clock_display_active = false;
	bool clock_display_before_menu_entry = false;
	bool refresh_display = true;
	ReceiverNotice notice = ReceiverNotice::None;
	ReceiverLedColor detectorLedColor = RECEIVER_LED_OFF;
	ReceiverLedColor holdReceiverLedColor = NUMBER_OF_RECEIVER_LED_COLORS;
	bool inhibit_long_encoder_press = false;
	
	float temp_float = 0.;
		
	atmel_start_init();
#if SIGNALSNAGGER_AUDIO_BUILD
	beginProductionAudio();
#endif

	EEPromMgr.initializeEEPROMVars();
	EEPromMgr.readNonVols();
	configureCwDetector();

	/* Switch scanning starts with the system timers, before EEPROM settings are
	 * restored. If the startup debounce pass queued a release beep while the
	 * default was enabled, honor the restored disabled setting by discarding
	 * that stale UI tone. Safety alerts are scheduled later and are unaffected. */
	if (!g_pushbutton_audio_feedback_enabled)
	{
		atomicWriteU16(&g_beep, 0);
	}

#if !SIGNALSNAGGER_AUDIO_BUILD
	DAC0_init();
#endif
	if (rxStartClock(util_delay_ms) != ERROR_CODE_NO_ERROR)
	{
		g_hardware_error |= (int)HARDWARE_NO_SI5351;
	}
		
	bool rtc_initialized = RTC_set_calibration(g_clock_calibration);
					
	/* Check that the RTC is running */
	set_system_time(YEAR_2000_EPOCH);
	time_t now = time(null);
	if(rtc_initialized)
	{
		while((util_delay_ms(2000)) && (now == time(null)));
	}
	
	if(!rtc_initialized || now == time(null))
	{
		g_hardware_error |= (int)HARDWARE_NO_RTC;
		(void)RTC_init_backup();
	}
	
	display.begin(DOGS104);
	
	if(g_hardware_error)
	{
 		LEDS.blink(LEDS_RED_AND_GREEN_BLINK_FAST, true);

		g_text_buff.putString("00Error:");
		if(g_hardware_error & (int)HARDWARE_NO_SI5351)
		{
			g_text_buff.putString("11SI5351");
		}
		
		if(g_hardware_error & (int)HARDWARE_NO_RTC)
		{
			g_text_buff.putString("2132kCLK");
		}
		
		g_display_active_countdown = 15;
	}
	else
	{
		float percent;
		ADC0.MUXPOS = ADCBatteryVoltage;
		uint16_t result = 0;		
		ADC0_SYSTEM_init(ADC12BIT, false);
		
		bool batteryReadingValid = true;
		for(int i=0; i<10; i++)
		{
			ADC0_startConversion();
			if(!ADC0_waitForConversion())
			{
				batteryReadingValid = false;
				break;
			}
			result = ADC0.RES;
			temp_float += result;
		}

		if(batteryReadingValid)
		{
			temp_float /= 10;
			batteryPercentString(temp_float, &percent);

			if(percent <= (float)g_battery_warning_threshold)
			{
				g_text_buff.putString("00BATTERY");
				g_text_buff.putString("10  WARNING!");
				snprintf(g_tempStr, 13, "20%s Volts", batteryVoltsString(true, &temp_float));
				g_text_buff.putString(g_tempStr);
				snprintf(g_tempStr, 13, "30min: %s  ", batteryTimeLeftString(&temp_float));
				atomicWriteU16(&g_beep, 5000);
				g_display_active_countdown = 30;
			}
			else
			{
				g_display_active_countdown = 0;
			}
		}
	}
	
	LEDS.blink(LEDS_OFF);
	g_text_buff.putString(g_tempStr);
	
	/* Start the timer/event-driven audio flow. */
	startAudioFlow();
	armRuntimeWatchdog();

	while (1) 
	{
		bool refreshReceiverLed = false;
		EEPromMgr.serviceQueuedWrites();

		// One automatic attempt per fault. An offline unit accepts a new
		// encoder press to retry, while headphone power and watchdog run.
		const bool clockErrorShown = notice == ReceiverNotice::ClockFailed;
		const bool manualRetry = clockErrorShown && g_headphones_detected &&
			atomicExchangeU16(&g_handle_counted_encoder_presses, 0) == 1;
		const bool attempted = rxServiceClock(util_delay_ms, manualRetry);
		if (attempted)
		{
			// Discard pre-fault RSSI and any detector block collected without a valid LO.
			detectorLedColor = RECEIVER_LED_OFF;
			configureCwDetector();
			if (rxIsInitialized()) g_hardware_error &= ~HARDWARE_NO_SI5351;
			else g_hardware_error |= HARDWARE_NO_SI5351;
		}
		const bool offline = !rxIsInitialized() && g_headphones_detected &&
			setMenu(MenuGetCurrent) != MenuInactivityPoweroff;
		if ((attempted && g_headphones_detected) || (offline && !clockErrorShown))
		{
			notice = rxIsInitialized() ? ReceiverNotice::ClockRecovered : ReceiverNotice::ClockFailed;
			showClockNotice(rxIsInitialized());
			refresh_display = true;
		}

		if(!offline && !g_display_active_countdown)
		{
			notice = ReceiverNotice::None;
			MenuState_t currentMenu = setMenu(MenuGetCurrent);
			if(currentMenu != MenuMain)
			{
				cancelMenuEntryTimeout(&g_menu_entry_timeout);
			}
			else if(takeMenuEntryTimeoutExpired(&g_menu_entry_timeout))
			{
				/* No encoder activity occurred after entry. Discard queued menu text
				 * and restore the exact operational display mode from before entry. */
				rollbackMenuEditsIfActive();
				g_text_buff.reset();
				clock_display_active = clock_display_before_menu_entry;
				setMenu(MenuOperational);
				currentMenu = MenuOperational;
				refresh_display = true;
			}
			if(currentMenu != MenuOperational)
			{
				g_clock_display_gesture_cancel_requested = true;
				if(clock_display_active)
				{
					clock_display_active = false;
					refresh_display = true;
				}
			}
			if(atomicExchangeBool(&g_clock_display_toggle_requested, false))
			{
				if(currentMenu == MenuOperational)
				{
					clock_display_active = !clock_display_active;
					/* Drop queued text from the prior mode before changing LCD geometry. */
					g_text_buff.reset();
					refresh_display = true;
				}
				else
				{
					g_clock_display_gesture_cancel_requested = true;
				}
			}
			
			if(refresh_display || (currentMenu != hold_menuState) ||
				(clock_display_active != hold_clock_display_active))
			{
				refresh_display = false;
				const bool currentIsBatteryMenu =
					(currentMenu == MenuBattery) || (currentMenu == MenuSetmAh) ||
					(currentMenu == MenuSetBatThresh);
				const bool previousWasBatteryMenu =
					(hold_menuState == MenuBattery) || (hold_menuState == MenuSetmAh) ||
					(hold_menuState == MenuSetBatThresh);
				if(currentIsBatteryMenu)
				{
					g_battery_sample_countdown = 0;
					if(!previousWasBatteryMenu)
					{
						battery_filter_initialized = false;
					}
				}
				
				if(previousWasBatteryMenu)
				{
					if((currentMenu != MenuBattery) && (currentMenu != MenuSetmAh) && (currentMenu != MenuSetBatThresh))
					{
						startAudioFlow();
					}
				}
				
				hold_menuState = currentMenu;
				hold_clock_display_active = clock_display_active;
				display.cls();
				hold_clock_seconds = UINT32_MAX; /* force update */
				hold_rx_frequency = 0; /* force update */
				hold_rf_gain_setting = 0xff; /* force update */
				hold_audio_gain = 0xff; /* force update */
				hold_audio_filter_mode = AUDIO_FILTER_MODE_INVALID; /* force update */
				hold_cw_offset_setting = UINT8_MAX; /* force update */
				hold_tuning_step_setting = UINT8_MAX; /* force update */
				hold_pushbutton_audio_feedback = 0xff; /* force update */
				hold_turn_tick_audio_feedback = 0xff; /* force update */
				hold_gain_indicator_audio_feedback = 0xff; /* force update */
				hold_activeMemory = 0xff; /* force update */
				hold_goertzel_rssi = 0; /* force update */
				hold_menuRow = INVALID_MENU; /* force update */
				hold_soundMenuRow = INVALID_SOUND_MENU; /* force update */
				hold_settingsMenuRow = INVALID_SETTINGS_MENU; /* force update */
				hold_battery_row0[0] = '\0'; /* force update */
				hold_battery_row2[0] = '\0'; /* force update */
				hold_battery_row3[0] = '\0'; /* force update */
				
				if(currentMenu == MenuOperational)
				{
					EEPromMgr.saveAllEEPROM();					
					/* In two-line mode, logical rows 0 and 1 each occupy a
					 * double-height pair of physical LCD rows. */
					display.display(clock_display_active ? LINES_2 : LINES_4);
				}
				else if(currentMenu == MenuNoHeadphones)
				{
					display.display(LINES_2);
				}
			}
			
			if(currentMenu == MenuOperational && clock_display_active)
			{
				const uint32_t clockSeconds = atomicReadU32(&g_seconds_since_poweron);
				if(clockSeconds != hold_clock_seconds)
				{
					hold_clock_seconds = clockSeconds;
					char timeRow[POWER_ON_CLOCK_TIME_ROW_SIZE];
					char cycleRow[POWER_ON_CLOCK_CYCLE_ROW_SIZE];
					formatPowerOnClockRows(clockSeconds, timeRow, cycleRow);
					snprintf(g_tempStr, 13, "00%s", timeRow);
					g_text_buff.putString(g_tempStr);
					snprintf(g_tempStr, 13, "10%s", cycleRow);
					g_text_buff.putString(g_tempStr);
				}
			}
			else
			{
				switch(currentMenu)
				{
				case MenuOperational:
				{
					char str[11];
					if(g_frequency_mode == MODE_VFO)
					{	
						if(hold_rx_frequency != g_rx_frequency)
						{
							hold_rx_frequency = g_rx_frequency;
				
							frequencyString(str, hold_rx_frequency);
							snprintf(g_tempStr, 13, "00V%s%s ",
								g_frequency_updates_enabled ? ">":" ", str);
							g_text_buff.putString(g_tempStr);
						}
					}
					else
					{
						if(hold_activeMemory != g_active_memory)
						{
							hold_activeMemory = g_active_memory;
							hold_rx_frequency = g_rx_frequency;
						
							if(g_channel_name[g_active_memory])
							{
								snprintf(g_tempStr, 13, "00M%02d%s%s", hold_activeMemory + 1, g_frequency_updates_enabled ? ">":" ", channelNames[g_channel_name[g_active_memory]]);
							}
							else
							{
								frequencyString(str, hold_rx_frequency);
								snprintf(g_tempStr, 13, "00%02d%s%s", hold_activeMemory + 1,
									g_frequency_updates_enabled ? ">":" ", str);
							}
							
							g_text_buff.putString(g_tempStr);
						}
					}
			
					if(hold_rf_gain_setting != g_rf_gain_setting)
					{
						hold_rf_gain_setting = g_rf_gain_setting;
				
						sprintf(g_tempStr, "10RF=%d  ", MAX_PWM_SETTING - g_rf_gain_setting);
						g_text_buff.putString(g_tempStr);
					}

					if(hold_audio_gain != g_audio_gain)
					{
						hold_audio_gain = g_audio_gain;
#if SIGNALSNAGGER_AUDIO_BUILD
						snprintf(g_tempStr, sizeof(g_tempStr), "20A=%u %-5s",
							(unsigned)hold_audio_gain, listeningMode());
#else
						sprintf(g_tempStr, "20A=%d  ", hold_audio_gain);
#endif
						g_text_buff.putString(g_tempStr);
					}
			
					if(hold_goertzel_rssi != g_goertzel_rssi)
					{
						hold_goertzel_rssi = g_goertzel_rssi;
						snprintf(g_tempStr, 7, "30%u   ", hold_goertzel_rssi);
						g_text_buff.putString(g_tempStr);
					}
				}
				break;
				
				case MenuMain:
				{
					if(hold_menuRow != menuRow)
					{
						hold_menuRow = menuRow;
						
						display.display(LINES_3_3);						

						sprintf(g_tempStr, "00Main Menu");
						g_text_buff.putString(g_tempStr);
						sprintf(g_tempStr, "20%s", clearRow);
						g_text_buff.putString(g_tempStr);
						sprintf(g_tempStr, "20%s", menuTitle[menuRow]);
						g_text_buff.putString(g_tempStr);
					}									
				}
				break;

				case MenuSounds:
				case MenuSetPushbuttonAudioFeedback:
				case MenuSetTurnTickAudioFeedback:
				case MenuSetGainIndicatorAudioFeedback:
				{
#if SIGNALSNAGGER_AUDIO_BUILD
					if (currentMenu == MenuSounds && soundMenuRow == SOUND_ROUTE)
					{
						if (hold_soundMenuRow != soundMenuRow)
						{
							hold_soundMenuRow = soundMenuRow;
							g_text_buff.putString(SIGNALSNAGGER_AUDIO_BUILD == 2
								? "00Route FULL" : "00Route LEAN");
							g_text_buff.putString(g_routing.failed()
								? "10Check pots" : "10Press next");
							g_text_buff.putString(routeDescription());
						}
						break;
					}
#endif
					const bool showGainIndicator =
						currentMenu == MenuSetGainIndicatorAudioFeedback ||
						(currentMenu == MenuSounds &&
							soundMenuRow == SOUND_GAIN_INDICATOR);
					const bool showTurnTick =
						currentMenu == MenuSetTurnTickAudioFeedback ||
						(currentMenu == MenuSounds &&
							soundMenuRow == SOUND_TURN_TICK);
					const uint8_t enabled = showGainIndicator
						? (g_gain_indicator_audio_feedback_enabled ? 1U : 0U)
						: (showTurnTick
							? (g_turn_tick_audio_feedback_enabled ? 1U : 0U)
							: (g_pushbutton_audio_feedback_enabled ? 1U : 0U));
					uint8_t* holdEnabled = showGainIndicator
						? &hold_gain_indicator_audio_feedback
						: (showTurnTick
							? &hold_turn_tick_audio_feedback
							: &hold_pushbutton_audio_feedback);
					if (hold_soundMenuRow != soundMenuRow ||
						*holdEnabled != enabled)
					{
						hold_soundMenuRow = soundMenuRow;
						*holdEnabled = enabled;
						g_text_buff.putString(showGainIndicator
							? "00Gain Indic"
							: (showTurnTick ? "00Turn Tick " : "00Beep      "));
						g_text_buff.putString("10          ");
						const char selection = currentMenu == MenuSounds ? ' ' : '>';
						snprintf(g_tempStr, 13, "20%c%-3s      ", selection,
							enabled ? "ON" : "OFF");
						g_text_buff.putString(g_tempStr);
					}
				}
				break;

				case MenuSettings:
				case MenuSetAudioFilter:
				case MenuSetCwOffset:
				case MenuSetTuningStep:
				{
					const bool showAudioFilter = currentMenu == MenuSetAudioFilter ||
						(currentMenu == MenuSettings &&
							settingsMenuRow == SETTING_AUDIO_FILTER);
					const bool showCwOffset = currentMenu == MenuSetCwOffset ||
						(currentMenu == MenuSettings &&
							settingsMenuRow == SETTING_CW_OFFSET);
					const AudioFilterMode mode = g_audio_filter_mode;
					const uint8_t offsetSetting = g_cw_offset_setting;
					const TuningStepSetting tuningStepSetting =
						g_tuning_step_setting;
					if (hold_settingsMenuRow != settingsMenuRow ||
						hold_audio_filter_mode != mode ||
						hold_cw_offset_setting != offsetSetting ||
						hold_tuning_step_setting != (uint8_t)tuningStepSetting)
					{
						hold_settingsMenuRow = settingsMenuRow;
						hold_audio_filter_mode = mode;
						hold_cw_offset_setting = offsetSetting;
						hold_tuning_step_setting = (uint8_t)tuningStepSetting;
						g_text_buff.putString(showAudioFilter ? "00Audio Filt"
							: (showCwOffset ? "00CW Offset " : "00Tune Step "));
						g_text_buff.putString("10          ");

						const char selection = currentMenu == MenuSettings ? ' ' : '>';
						if (showAudioFilter)
						{
							const uint16_t bandwidth = audioFilterBandwidthHz(mode);
							const uint16_t centerHz = cwOffsetHz(offsetSetting);
							if (bandwidth)
							{
								snprintf(g_tempStr, 13, "20%c%3u Hz   ", selection,
									(unsigned int)bandwidth);
								g_text_buff.putString(g_tempStr);
								if (centerHz)
								{
									snprintf(g_tempStr, 13, "30%u-%uHz ",
										(unsigned int)(centerHz - bandwidth / 2U),
										(unsigned int)(centerHz + bandwidth / 2U));
									g_text_buff.putString(g_tempStr);
								}
								else
								{
									g_text_buff.putString("30ZERO BYP  ");
								}
							}
							else
							{
								snprintf(g_tempStr, 13, "20%cOFF      ", selection);
								g_text_buff.putString(g_tempStr);
								g_text_buff.putString("30BYPASS    ");
							}
						}
						else if (showCwOffset)
						{
							snprintf(g_tempStr, 13, "20%c%4u Hz  ", selection,
								(unsigned int)cwOffsetHz(offsetSetting));
							g_text_buff.putString(g_tempStr);
							g_text_buff.putString(offsetSetting == CW_OFFSET_ZERO_SETTING
								? "30ZERO BEAT " : "30HIGH-SIDE ");
						}
						else
						{
							snprintf(g_tempStr, 13, "20%c%3u Hz   ", selection,
								(unsigned int)tuningStepHz(tuningStepSetting));
							g_text_buff.putString(g_tempStr);
							g_text_buff.putString("30PUSH x10  ");
						}
					}
				}
				break;
				
				case MenuSetBatThresh:
				case MenuSetmAh:
				case MenuBattery:
				{
					uint16_t result = 0;
					if(g_battery_sample_countdown)
					{
						break;
					}
					g_battery_sample_countdown = BATTERY_SAMPLE_PERIOD_TICKS;

					ADC0_startConversion();
					if(!ADC0_waitForConversion())
					{
						break;
					}
					result = ADC0.RES;

					if(!battery_filter_initialized)
					{
						filtered_battery_adc_counts = (float)result;
						battery_filter_initialized = true;
					}
					else
					{
						/* About a one-second smoothing window at the 4 Hz sample rate. */
						filtered_battery_adc_counts =
							(3.0f * filtered_battery_adc_counts + (float)result) / 4.0f;
					}

					snprintf(g_tempStr, 13, "00Bat: %sV",
						batteryVoltsString(true, &filtered_battery_adc_counts));
					if(strcmp(g_tempStr, hold_battery_row0) != 0)
					{
						strcpy(hold_battery_row0, g_tempStr);
						g_text_buff.putString(g_tempStr);
					}
					
					if(currentMenu == MenuBattery)
					{
						snprintf(g_tempStr, 13, "20pcnt: %s  ",
							batteryPercentString(filtered_battery_adc_counts, null));
						if(strcmp(g_tempStr, hold_battery_row2) != 0)
						{
							strcpy(hold_battery_row2, g_tempStr);
							g_text_buff.putString(g_tempStr);
						}
						snprintf(g_tempStr, 13, "30min: %s  ",
							batteryTimeLeftString(&filtered_battery_adc_counts));
					}
					else if(currentMenu == MenuSetmAh)
					{
						snprintf(g_tempStr, 13, "20>%5u mAh",
							(unsigned int)(((uint8_t)g_battery_capacity + 1U) * 50U));
					}
					else
					{
						snprintf(g_tempStr, 13, "20thre>%3u%% ",
							(unsigned int)g_battery_warning_threshold);
					}
					
					if(strcmp(g_tempStr, currentMenu == MenuBattery
						? hold_battery_row3 : hold_battery_row2) != 0)
					{
						char* holdRow = currentMenu == MenuBattery
							? hold_battery_row3 : hold_battery_row2;
						strcpy(holdRow, g_tempStr);
						g_text_buff.putString(g_tempStr);
					}
				}
				break;
				
				case MenuSetMemFreq:
				case MenuFreqMemories:
				case MenuSetMemName:
				{
					if(g_active_memory >= NUMBER_OF_FREQUENCY_CHANNELS)
					{
						g_active_memory = 0;
					}
					
					Frequency_Hz chanF = g_channel_frequency[g_active_memory];
										
					/* Reset any corrupted memory locations */
					if((chanF > RX_MAXIMUM_80M_FREQUENCY) || (chanF < RX_MINIMUM_80M_FREQUENCY))
					{
						g_channel_frequency[g_active_memory] = 0;
						chanF = 0;
					}

					if((hold_activeMemory != g_active_memory) || (hold_activeMemoryFreq != chanF))
					{
						hold_activeMemory = g_active_memory;
						hold_activeMemoryFreq = chanF;
						
						snprintf(g_tempStr, 13, "00Memory %02d", hold_activeMemory + 1);
						g_text_buff.putString(g_tempStr);
						
						char str[11];
						chanF = g_channel_frequency[hold_activeMemory];
						
						if(chanF)
						{
							frequencyString(str, chanF);
							if(currentMenu == MenuFreqMemories)
							{
								snprintf(g_tempStr, 13, "20 %s  ", str);
								g_text_buff.putString(g_tempStr);
								
								if(g_channel_name[g_active_memory])
								{
									snprintf(g_tempStr, 13, "20  %s", channelNames[g_channel_name[g_active_memory]]);
								}
								else
								{
									snprintf(g_tempStr, 13, "20* NAME?? *");
								}
							}
							else
							{
								if(currentMenu == MenuSetMemFreq)
								{
									snprintf(g_tempStr, 13, "20>%s  ", str);
								}
								else
								{
									snprintf(g_tempStr, 13, "20> %s  ", channelNames[g_channel_name[g_active_memory]]);
								}
							}
					
							g_text_buff.putString(g_tempStr);
						}
						else
						{
							snprintf(g_tempStr, 13, "20* EMPTY **");
							g_text_buff.putString(g_tempStr);
						}
					}
				}
				break;
				
				case MenuInactivityPoweroff:
				{
					sprintf(g_tempStr, "12UNPLUG");
					g_text_buff.putString(g_tempStr);
					sprintf(g_tempStr, "20HEADPHONES");
					g_text_buff.putString(g_tempStr);
				}
				break;
				
				case MenuNoHeadphones:
				{
					sprintf(g_tempStr, "00HEADPHONES");
					g_text_buff.putString(g_tempStr);
					sprintf(g_tempStr, "10    %u ", atomicReadU16(&g_powerdown_seconds));
					g_text_buff.putString(g_tempStr);
				}
				break;
				
				case MenuAbout:
				{
					if(hold_menuRow != menuRow)
					{
						hold_menuRow = menuRow;
						/* About is entered from the three-line Main Menu. Restore all
						 * four physical rows before writing the diagnostic row. */
						display.display(LINES_4);
						g_text_buff.putString("00Signal");
						g_text_buff.putString("12Snagger!");
						/* The display row has ten visible columns. Keep suffixed test
						 * versions visible instead of truncating the final character. */
						snprintf(g_tempStr, sizeof(g_tempStr), "20V:%s", SW_REVISION);
						g_text_buff.putString(g_tempStr);
						const uint16_t droppedFrames = MIN(
							g_previous_audio_lockout ? g_previous_audio_drops :
								atomicReadU16(&g_audio_dropped_frames), 999U);
						snprintf(g_tempStr, sizeof(g_tempStr), "30D%u W%uL%u",
							(unsigned int)droppedFrames,
							g_startup_watchdog_reset ? 1U : 0U,
							g_previous_audio_lockout ? 1U : 0U);
						g_text_buff.putString(g_tempStr);
					}
				}
				break;
				
				default:
				{
				}
				break;
				}
			}
		}
			
		/* Send text to the display */
		if(g_text_buff.size())
		{
			EC err;
			size_t s;
			g_text_buff.getString(g_tempStr, sizeof(g_tempStr), &s);
			
			while(s > 2)
			{
				char r = g_tempStr[0];
				char c = g_tempStr[1];
				uint8_t row = CLAMP(0, r - '0', 3);
				uint8_t col = CLAMP(0, c - '0', 9);
				
				if(isDisplayable(g_tempStr, s))
				{
					display.locate(row, col);
					s -= 2;
					err = display.sendBuffer((uint8_t*)&g_tempStr[2], s);
				
					if(err != ERROR_CODE_NO_ERROR)
					{
 						display.reset();
	// 					I2C_0_Shutdown();
	// 					display.begin(DOGS104);
	// 					display.reset();
	// 					display.init();
	// 					refresh_display = true;
					}
				}
				
				g_text_buff.getString(g_tempStr, sizeof(g_tempStr), &s);
			}
		}
		
		
		if(hold_headphone_state != g_headphones_detected)
		{
			hold_headphone_state = g_headphones_detected;
			
			if(!hold_headphone_state)
			{
				rollbackMenuEditsIfActive();
				if(setMenu(MenuGetCurrent) != MenuNoHeadphones)
				{
					setMenu(MenuNoHeadphones);
				}
				
				atomicWriteU16(&g_powerdown_seconds, 60);
			}
			else
			{
				if(setMenu(MenuGetCurrent) != MenuOperational)
				{
					setMenu(MenuOperational);
				}
				
				atomicWriteU16(&g_powerdown_seconds, INACTIVITY_POWER_DOWN_DELAY_SECONDS);
			}
		}
		
		if(!atomicReadU16(&g_powerdown_seconds))
		{
			if(g_headphones_detected) /* Inactivity power down */
			{
				if(setMenu(MenuGetCurrent) != MenuInactivityPoweroff)
				{
					rollbackMenuEditsIfActive();
					setMenu(MenuInactivityPoweroff);
				}
				else if(!g_text_buff.size())
				{
					powerdown();
					g_go_to_sleep_now = true; /* wait for processor reset */
				}
			}
			else
			{
				powerdown();
				/* Reach here if headphones are plugged back in before total power off occurs */
				
				if(g_headphones_detected)
				{
					PORTA_set_pin_level(PWR_5V_ENABLE, HIGH);  /* Enable 5V power regulator */
					PORTA_set_pin_level(POWER_ENABLE, HIGH);
#if SIGNALSNAGGER_AUDIO_BUILD
					beginProductionAudio();
#endif
					rxStartClock(util_delay_ms);
					notice = ReceiverNotice::None;
					refresh_display = true;
				}
			}
		}
		
		/*************************************************************************************
		USER INPUT - Handing button presses and rotary encoder turns
		**************************************************************************************/
		
		if(hold_headphone_state && rxIsInitialized() && !attempted)
		{
			/* Both sense switches pressed simultaneously */
			uint16_t doublesense_presses = atomicExchangeU16(&g_handle_counted_doublesense_presses, 0);
			if(doublesense_presses)
			{
				if(doublesense_presses == 1)
				{
				}
				else if(doublesense_presses == 2)
				{
				}
			}
		
			if(atomicExchangeBool(&g_long_doublesense_press, false))
			{
				g_clock_display_gesture_cancel_requested = true;
				if(setMenu(MenuGetCurrent) == MenuOperational) 
				{
					clock_display_before_menu_entry = clock_display_active;
					clock_display_active = false;
					refresh_display = true;
					setMenu(MenuMain);
					startMenuEntryTimeout(&g_menu_entry_timeout);
					if(g_encoderswitch_pressed)
					{
						cancelMenuEntryTimeout(&g_menu_entry_timeout);
					}
				}
				else
				{
					cancelMenuEntryTimeout(&g_menu_entry_timeout);
					commitMenuEditsIfActive();
					setMenu(MenuOperational);
				}
			}


			/*********************************
			* Left sense switch pressed 
			*********************************/
			uint16_t leftsense_presses = atomicExchangeU16(&g_handle_counted_leftsense_presses, 0);
			if(leftsense_presses)
			{
				if(leftsense_presses == 1)
				{
				}
				else if (leftsense_presses == 2)
				{
				}
			
				if(g_display_active_countdown) g_display_active_countdown = 0;
			
				if(setMenu(MenuGetCurrent) != MenuOperational)
				{
					if(g_frequency_updates_enabled)
					{
						acceptOperationalFrequencyUpdate(&hold_activeMemory, &hold_rx_frequency);
					}

					if(g_channel_frequency[g_active_memory] == EMPTY_MEMORY)
					{
						advanceActiveMemory(UP);
					}
				
					commitMenuEditsIfActive();
					setMenu(MenuBackOne);
				}
				else
				{
					if(g_frequency_updates_enabled)
					{
						acceptOperationalFrequencyUpdate(&hold_activeMemory, &hold_rx_frequency);
					}
				}
			
			}
		
	// 		if(g_leftsense_closed_time >= 200)
	// 		{
	// 			g_audio_test = false;
	// 		}
		
			if(atomicExchangeBool(&g_long_leftsense_press, false))
			{
				if(setMenu(MenuGetCurrent) != MenuOperational)
				{
					if(g_frequency_updates_enabled)
					{
						acceptOperationalFrequencyUpdate(&hold_activeMemory, &hold_rx_frequency);
					}

					if(g_channel_frequency[g_active_memory] == EMPTY_MEMORY)
					{
						advanceActiveMemory(UP);
					}
				
					commitMenuEditsIfActive();
					setMenu(MenuOperational);
				}
				else
				{
					if(g_frequency_updates_enabled)
					{
						acceptOperationalFrequencyUpdate(&hold_activeMemory, &hold_rx_frequency);
					}
				}
			
			}
		
			/*********************************
			* Right sense switch pressed 
			*********************************/
			uint16_t rightsense_presses = atomicExchangeU16(&g_handle_counted_rightsense_presses, 0);
			if(rightsense_presses)
			{
				if (rightsense_presses == 2)
				{
					if(g_encoderswitch_pressed)
					{
#if SIGNALSNAGGER_AUDIO_BUILD
						g_routing.mute(!g_routing.muted(), g_audio_gain);
						refresh_display = true;
#else
						g_enable_audio_feedthrough = !g_enable_audio_feedthrough;
#endif
					}
				}
			
				if(g_display_active_countdown) g_display_active_countdown = 0;
			
				if(setMenu(MenuGetCurrent) != MenuOperational)
				{
					if(g_frequency_updates_enabled)
					{
						acceptOperationalFrequencyUpdate(&hold_activeMemory, &hold_rx_frequency);
					}

					if(g_channel_frequency[g_active_memory] == EMPTY_MEMORY)
					{
						advanceActiveMemory(UP);
					}
				
					commitMenuEditsIfActive();
					setMenu(MenuBackOne);
				}
				else
				{
					if(g_frequency_updates_enabled)
					{
						acceptOperationalFrequencyUpdate(&hold_activeMemory, &hold_rx_frequency);
					}
				}
			
			}
		
	// 		if(g_rightsense_closed_time >= 200)
	// 		{
	// 			g_audio_test = true;
	// 		}
		
			if(atomicExchangeBool(&g_long_rightsense_press, false))
			{
				if(setMenu(MenuGetCurrent) != MenuOperational)
				{
					if(g_frequency_updates_enabled)
					{
						acceptOperationalFrequencyUpdate(&hold_activeMemory, &hold_rx_frequency);
					}

					if(g_channel_frequency[g_active_memory] == EMPTY_MEMORY)
					{
						advanceActiveMemory(UP);
					}
				
					commitMenuEditsIfActive();
					setMenu(MenuOperational);
				}
				else
				{
					if(g_frequency_updates_enabled)
					{
						acceptOperationalFrequencyUpdate(&hold_activeMemory, &hold_rx_frequency);
					}
				}
			
			}
		
			/*********************************
			* Encoder switch pressed 
			*********************************/
			uint16_t encoder_presses = atomicExchangeU16(&g_handle_counted_encoder_presses, 0);
			if(encoder_presses)
			{
				/* Also cancel here in case the closure was queued just before menu
				 * entry and its counted action arrived just afterward. */
				cancelMenuEntryTimeout(&g_menu_entry_timeout);
				if(encoder_presses == 1)
				{
					/* Receiver-mode selection belongs only to the normal operational
					 * display; menu and clock screens must retain their current state. */
					if((setMenu(MenuGetCurrent) == MenuOperational) && !clock_display_active)
					{
						if(g_frequency_mode == MODE_VFO)
						{
							const uint8_t selectedMemory = findCurrentOrNextActiveMemory(
								g_channel_frequency,
								NUMBER_OF_FREQUENCY_CHANNELS,
								g_active_memory,
								INVALID_CHANNEL);
							if(selectedMemory != INVALID_CHANNEL)
							{
								if (selectMemory(selectedMemory))
								{
									g_frequency_mode = MODE_MEMORY;
								}
							}
						}
						else
						{
							g_frequency_mode = MODE_VFO;
						}
				
						refresh_display = true;
					}
				}
				else if (encoder_presses == 2)
				{
					switch(setMenu(MenuGetCurrent))
					{
						case MenuOperational:
						{
							g_frequency_updates_enabled = true;
							refresh_display = true;
						}
						break;
					
						case MenuMain:
						{
							if(menuRow == MEMORIES)
							{
								setMenu(MenuFreqMemories);
							}
							else if(menuRow == BATTERY)
							{
								ADC0_SYSTEM_init(ADC12BIT, false);
								ADC0.MUXPOS = ADCBatteryVoltage;
								setMenu(MenuBattery);
							}
							else if(menuRow == SOUNDS)
							{
								setMenu(MenuSounds);
							}
							else if(menuRow == ABOUT)
							{
								setMenu(MenuAbout);
							}
							else if(menuRow == SETTINGS)
							{
								setMenu(MenuSettings);
							}
						}
						break;

						case MenuSounds:
						{
#if SIGNALSNAGGER_AUDIO_BUILD
							if (soundMenuRow == SOUND_ROUTE)
							{
								g_routing.next(g_audio_gain);
								hold_soundMenuRow = INVALID_SOUND_MENU;
								break;
							}
#endif
							if (soundMenuRow == SOUND_GAIN_INDICATOR)
							{
								g_gain_indicator_audio_feedback_edit_original =
									g_gain_indicator_audio_feedback_enabled;
								g_gain_indicator_audio_feedback_edit_active = true;
								setMenu(MenuSetGainIndicatorAudioFeedback);
							}
							else if (soundMenuRow == SOUND_TURN_TICK)
							{
								g_turn_tick_audio_feedback_edit_original =
									g_turn_tick_audio_feedback_enabled;
								g_turn_tick_audio_feedback_edit_active = true;
								setMenu(MenuSetTurnTickAudioFeedback);
							}
							else
							{
								g_pushbutton_audio_feedback_edit_original =
									g_pushbutton_audio_feedback_enabled;
								g_pushbutton_audio_feedback_edit_active = true;
								setMenu(MenuSetPushbuttonAudioFeedback);
							}
						}
						break;

						case MenuSetPushbuttonAudioFeedback:
						case MenuSetTurnTickAudioFeedback:
						case MenuSetGainIndicatorAudioFeedback:
						{
							/* Encoder and sense-button navigation are deliberate menu
							 * exits, so both retain the value already being previewed. */
							commitMenuEditsIfActive();
							setMenu(MenuBackOne);
						}
						break;

						case MenuSettings:
						{
							if (settingsMenuRow == SETTING_CW_OFFSET)
							{
								g_cw_offset_edit_original = g_cw_offset_setting;
								g_cw_offset_edit_active = true;
								setMenu(MenuSetCwOffset);
							}
							else if (settingsMenuRow == SETTING_TUNING_STEP)
							{
								g_tuning_step_edit_original = g_tuning_step_setting;
								g_tuning_step_edit_active = true;
								setMenu(MenuSetTuningStep);
							}
							else
							{
								g_audio_filter_edit_original = g_audio_filter_mode;
								g_audio_filter_edit_active = true;
								setMenu(MenuSetAudioFilter);
							}
						}
						break;

						case MenuSetAudioFilter:
						case MenuSetCwOffset:
						case MenuSetTuningStep:
						{
							commitMenuEditsIfActive();
							setMenu(MenuBackOne);
						}
						break;
					
						case MenuBattery:
						{
							setMenu(MenuSetmAh);
						}
						break;
					
						case MenuSetmAh:
						{
							setMenu(MenuSetBatThresh);
						}
						break;
					
						case MenuSetBatThresh:
						{
							setMenu(MenuBackOne);
						}
						break;
					
						case MenuFreqMemories:
						{
							setMenu(MenuSetMemFreq);
						
							if(g_channel_frequency[g_active_memory] == EMPTY_MEMORY)
							{
								if((g_rx_frequency > RX_MAXIMUM_80M_FREQUENCY) || (g_rx_frequency < RX_MINIMUM_80M_FREQUENCY))
								{
									if (!tuneReceiverTo(MEMORY_DEFAULT_FREQUENCY)) break;
								}
							
								g_channel_frequency[g_active_memory] = g_rx_frequency;
							}
						}
						break;
					
						case MenuSetMemFreq:
						{
							setMenu(MenuSetMemName);
						}
						break;
					
						case MenuSetMemName:
						{
							setMenu(MenuBackOne);
						}
						break;
					
						default:
						break;
					}
				}
				else if (encoder_presses == 3)
				{
					if(setMenu(MenuGetCurrent) == MenuSetMemFreq)
					{
						g_channel_frequency[g_active_memory] = 0;
						g_channel_name[g_active_memory] = 0;
						setMenu(MenuBackOne);
					}
				}
			
			}
		
			if(atomicExchangeBool(&g_long_encoder_press, false))
			{
				cancelMenuEntryTimeout(&g_menu_entry_timeout);
				if(!inhibit_long_encoder_press)
				{
				}
			}
		
			/*********************************
			* Handle Rotary Encoder Turns
			*********************************/
			if(!g_encoderswitch_pressed) inhibit_long_encoder_press = false;
		
			int rotary_step = atomicConsumeIntStep(&g_rotary_count);
			if(rotary_step)
			{
				/* Recheck in the foreground so a detent queued just before menu
				 * entry still disarms the newly started timeout. */
				cancelMenuEntryTimeout(&g_menu_entry_timeout);
				uint8_t pwm = g_rf_gain_setting;
			
				atomicWriteU16(&g_powerdown_seconds, INACTIVITY_POWER_DOWN_DELAY_SECONDS);
				inhibit_long_encoder_press = g_encoderswitch_pressed;
			
				if(rotary_step < 0)
				{
					switch(setMenu(MenuGetCurrent))
					{
						case MenuOperational:
						{
							if(g_audio_test)
							{
								sineWaveInit(g_sine_period_steps + 5);
							}
							else if(g_frequency_updates_enabled)
							{
								if(g_frequency_mode == MODE_VFO)
								{
									Frequency_Hz requested_frequency = g_rx_frequency;
									uint32_t step_hz = selectedTuningStepHz();
									if(receiverFrequencyStep(g_rx_frequency, 1, step_hz, &requested_frequency))
									{
									(void)tuneReceiverTo(requested_frequency);
									}
								}
								else
								{
									advanceActiveMemory(UP);
								}

								scheduleTurnTickAudioFeedback();
							}
							else if(g_leftsense_pressed)
							{
								if(g_audio_gain < 10) 
								{
									g_audio_gain++;
#if SIGNALSNAGGER_AUDIO_BUILD
									g_routing.volume(g_audio_gain);
#endif
									scheduleTurnTickAudioFeedback();
								}
							}
							else
							{
								if(pwm)
								{
									setPWM(--pwm);
								}
								scheduleRfGainAudioFeedback(
									MAX_PWM_SETTING - getPWM());
							}
						
							g_rf_gain_setting = getPWM();
						}
						break;
					
						case MenuFreqMemories:
						{
							browseMemory(true);
							refresh_display = true;
						}
						break;
					
						case MenuSetMemFreq:
						{
							uint32_t step_hz = selectedTuningStepHz();
							(void)tuneActiveMemoryStep(1, step_hz);
						}
						break;
					
						case MenuSetMemName:
						{
							uint8_t n = g_channel_name[g_active_memory];
						
							if(++n >= NUMBER_OF_FREQUENCY_CHANNEL_NAMES)
							{
								n = 0;
							}
						
							g_channel_name[g_active_memory] = n;
							hold_activeMemoryFreq = INVALID_FREQUENCY;
						}
						break;
					
						case MenuSetmAh:
						{
							uint8_t m = (uint8_t) g_battery_capacity;
						
							if(++m >= NUMBER_OF_BATTERY_CAPACITY_VALUES)
							{
								m = 0;
							}
						
							g_battery_capacity = (BatteryCapacity_t)m;
						}
						break;
					
						case MenuSetBatThresh:
						{
							uint8_t t = g_battery_warning_threshold;
						
							if(++t > 99)
							{
								t = 99;
							}
						
							g_battery_warning_threshold = t;
						}
						break;

						case MenuSetAudioFilter:
						{
							g_audio_filter_mode = nextAudioFilterMode(
								g_audio_filter_mode, true);
						}
						break;

						case MenuSetCwOffset:
						{
							const uint8_t nextSetting = nextCwOffsetSetting(
								g_cw_offset_setting, true);
							if (nextSetting != g_cw_offset_setting)
							{
								(void)applyCwOffsetSetting(nextSetting);
							}
						}
						break;

						case MenuSetTuningStep:
						{
							g_tuning_step_setting = nextTuningStepSetting(
								g_tuning_step_setting, true);
						}
						break;

						case MenuSettings:
						{
							settingsMenuRow = (SettingsMenu_t)(
								(uint8_t)settingsMenuRow + 1);
							if (settingsMenuRow == NUMBER_OF_SETTINGS_MENUS)
							{
								settingsMenuRow = SETTING_AUDIO_FILTER;
							}
						}
						break;

						case MenuSounds:
						{
							soundMenuRow = (SoundsMenu_t)((uint8_t)soundMenuRow + 1);
							if (soundMenuRow == NUMBER_OF_SOUND_MENUS)
							{
								soundMenuRow = SOUND_BEEP;
							}
						}
						break;

						case MenuSetPushbuttonAudioFeedback:
						{
							g_pushbutton_audio_feedback_enabled =
								!g_pushbutton_audio_feedback_enabled;
						}
						break;

						case MenuSetTurnTickAudioFeedback:
						{
							g_turn_tick_audio_feedback_enabled =
								!g_turn_tick_audio_feedback_enabled;
						}
						break;

						case MenuSetGainIndicatorAudioFeedback:
						{
							g_gain_indicator_audio_feedback_enabled =
								!g_gain_indicator_audio_feedback_enabled;
						}
						break;
					
						case MenuMain:
						{
							menuRow = (PrimaryMenu_t)((uint8_t)menuRow + 1);
							if(menuRow == NUMBER_OF_MENUS) menuRow = MEMORIES;
						}
						break;
					
						default:
						break;
					}
				
				}
				else
				{
					switch(setMenu(MenuGetCurrent))
					{
						case MenuOperational:
						{
							if(g_audio_test)
							{
								sineWaveInit(g_sine_period_steps - 5);
							}
							else if(g_frequency_updates_enabled)
							{
								if(g_frequency_mode == MODE_VFO)
								{
									Frequency_Hz requested_frequency = g_rx_frequency;
									uint32_t step_hz = selectedTuningStepHz();
									if(receiverFrequencyStep(g_rx_frequency, -1, step_hz, &requested_frequency))
									{
									(void)tuneReceiverTo(requested_frequency);
									}
								}
								else
								{
									advanceActiveMemory(!UP);
								}

								scheduleTurnTickAudioFeedback();
							}
							else if(g_leftsense_pressed)
							{
								if(g_audio_gain > 1) 
								{
									g_audio_gain--;
#if SIGNALSNAGGER_AUDIO_BUILD
									g_routing.volume(g_audio_gain);
#endif
									scheduleTurnTickAudioFeedback();
								}
							}
							else
							{
								if(pwm < MAX_PWM_SETTING) 
								{
									setPWM(++pwm);
								}
								scheduleRfGainAudioFeedback(
									MAX_PWM_SETTING - getPWM());
							}
						
							g_rf_gain_setting = getPWM();
						}
						break;
					
						case MenuFreqMemories:
						{
							browseMemory(false);
							refresh_display = true;
						}
						break;				
					
						case MenuSetMemFreq:
						{
							uint32_t step_hz = selectedTuningStepHz();
							(void)tuneActiveMemoryStep(-1, step_hz);
						}
						break;
					
						case MenuSetMemName:
						{
							uint8_t n = g_channel_name[g_active_memory];
						
							if(n)
							{
								n--;
							}
							else
							{
								n = NUMBER_OF_FREQUENCY_CHANNEL_NAMES - 1;
							}
						
							g_channel_name[g_active_memory] = n;
							hold_activeMemoryFreq = INVALID_FREQUENCY;
						}
						break;
					
						case MenuSetmAh:
						{
							uint8_t m = (uint8_t) g_battery_capacity;
						
							if(m)
							{
								m--;
							}
							else
							{
								m = NUMBER_OF_BATTERY_CAPACITY_VALUES - 1;
							}
						
							g_battery_capacity = (BatteryCapacity_t)m;
						}
						break;
					
						case MenuSetBatThresh:
						{
							uint8_t t = g_battery_warning_threshold;
						
							if(t)
							{
								t--;
							}
						
							g_battery_warning_threshold = t;
						}
						break;

						case MenuSetAudioFilter:
						{
							g_audio_filter_mode = nextAudioFilterMode(
								g_audio_filter_mode, false);
						}
						break;

						case MenuSetCwOffset:
						{
							const uint8_t nextSetting = nextCwOffsetSetting(
								g_cw_offset_setting, false);
							if (nextSetting != g_cw_offset_setting)
							{
								(void)applyCwOffsetSetting(nextSetting);
							}
						}
						break;

						case MenuSetTuningStep:
						{
							g_tuning_step_setting = nextTuningStepSetting(
								g_tuning_step_setting, false);
						}
						break;

						case MenuSettings:
						{
							if (settingsMenuRow == SETTING_AUDIO_FILTER)
							{
								settingsMenuRow = SETTING_TUNING_STEP;
							}
							else
							{
								settingsMenuRow = (SettingsMenu_t)(
									(uint8_t)settingsMenuRow - 1);
							}
						}
						break;

						case MenuSounds:
						{
							if (soundMenuRow == SOUND_BEEP)
							{
								soundMenuRow = (SoundsMenu_t)(NUMBER_OF_SOUND_MENUS - 1);
							}
							else
							{
								soundMenuRow = (SoundsMenu_t)((uint8_t)soundMenuRow - 1);
							}
						}
						break;

						case MenuSetPushbuttonAudioFeedback:
						{
							g_pushbutton_audio_feedback_enabled =
								!g_pushbutton_audio_feedback_enabled;
						}
						break;

						case MenuSetTurnTickAudioFeedback:
						{
							g_turn_tick_audio_feedback_enabled =
								!g_turn_tick_audio_feedback_enabled;
						}
						break;

						case MenuSetGainIndicatorAudioFeedback:
						{
							g_gain_indicator_audio_feedback_enabled =
								!g_gain_indicator_audio_feedback_enabled;
						}
						break;
					
						case MenuMain:
						{
							uint8_t m = (uint8_t)menuRow;
						
							if(m) 
							{
								m--;
							}
							else
							{
								m = (unsigned int)NUMBER_OF_MENUS - 1;
							}
						
							menuRow = (PrimaryMenu_t)m;
						}
						break;

						default:
						break;
					}

				}		
			}
		}
		
//======================================================		
		if(rxIsInitialized() && g_cw_offset_setting != CW_OFFSET_ZERO_SETTING &&
			g_goertzel.SamplesReady() && !atomicReadU16(&g_rssi_countdown))
		{
			static uint8_t init = NOMINAL_BUFF_SIZE;
			float level;
			static float highSigDetectThreshold = 0.;
			static float low_water = 999999.;
			static float nominal = 0., high_water = 0.;
			uint16_t signal_to_noise = 0.;
			static uint16_t consecutiveDetect=0, consecutiveNoise=0;
			static uint8_t holdPWM = 255;
			static SignalDetectorStability detectorStability;
			bool sigDetected = false;

			if (g_signal_analysis_reset_requested)
			{
				/* Levels from different detector centers are not comparable. */
				g_nominal_buff.reset();
				g_high_water_buff.reset();
				g_rssi_buff.reset();
				init = NOMINAL_BUFF_SIZE;
				highSigDetectThreshold = 0.0f;
				low_water = 999999.0f;
				nominal = 0.0f;
				high_water = 0.0f;
				consecutiveDetect = 0;
				consecutiveNoise = 0;
				holdPWM = 255;
				detectorStability.Reset();
				g_signal_analysis_reset_requested = false;
			}
								
			atomicWriteU16(&g_rssi_countdown, 5);

			int clipCount = 0;

			level = g_goertzel.Magnitude2(&clipCount);
			g_goertzel.ReleaseSamples();

			if(1)
			{		
				if(holdPWM != getPWM())
				{
					holdPWM = getPWM();
					high_water = 0.;
					low_water = 999999.;
					nominal = 0.;
					init = 20;
					detectorStability.Reset();
				}

				level = detectorStability.Smooth(level);
				
				if(init)
				{
					init--;
					
					if(level > highSigDetectThreshold) 
					{
						high_water = level;
						g_high_water_buff.put(level);
					}
					
					if(level < low_water) 
					{
						low_water = level;
					}
					
					g_nominal_buff.put(level);
				}
				else
				{
					if(level > nominal) 
					{
						high_water = ((9. * high_water + level) / 10.);
						g_high_water_buff.put(high_water);
						highSigDetectThreshold = nominal + (g_high_water_buff.olympic() / 4.);
						
					}
					else // if(level < (nominal - 100.)) 
					{
						low_water = ((9. * low_water + level) / 10.);
						g_nominal_buff.put(low_water);
					}

					/* A lower release threshold prevents one noisy block from breaking
					 * a valid tone while retaining the established acquisition level. */
					sigDetected = detectorStability.Update(level, nominal,
						highSigDetectThreshold);
										
					g_rssi_buff.put(receiverSignalScore(highSigDetectThreshold, nominal));
					signal_to_noise = g_rssi_buff.olympic();

					if(sigDetected)
					{										
						consecutiveDetect++;
						
						if(consecutiveDetect > 1)
						{
							if(signal_to_noise > 13)
							{
								detectorLedColor = RECEIVER_LED_GREEN;
								refreshReceiverLed = true;
							}
							
							consecutiveNoise = 0;	
							
							/* Determine RSSI. Capture maximum if a sense button is pressed */
							if(g_leftsense_pressed || g_rightsense_pressed)
							{								
								if(signal_to_noise > g_goertzel_rssi)
								{
									g_goertzel_rssi++;
									atomicWriteU16(&g_rssi_countdown, 0);
								}
							}				
							else
							{
								g_goertzel_rssi = signal_to_noise;
							}
						}	
					}
					else 
					{
						consecutiveNoise++;
						consecutiveDetect = 0;

						if(consecutiveNoise > 2)
						{
							detectorLedColor = RECEIVER_LED_RED;
							refreshReceiverLed = true;
						}
					}									
				}
				
				if(signal_to_noise < 20)
				{
					nominal = MIN((high_water + low_water) / 2., highSigDetectThreshold);				
					g_nominal_buff.put(nominal);
					nominal = g_nominal_buff.olympic();
				}
			}
		}

		/* Normal direction and detector indications resume when the clock
		 * notice leaves the display. */
		const ReceiverLedColor receiverLedColor = resolveReceiverLedColor(
			g_cardioid_front_enabled,
			g_cardioid_back_enabled,
			detectorLedColor, notice);
		if(refreshReceiverLed || receiverLedColor != holdReceiverLedColor)
		{
			applyReceiverLedColor(receiverLedColor);
			holdReceiverLedColor = receiverLedColor;
		}
		
		
		
//======================================================= 
				
		const MenuState_t watchdogMenu = setMenu(MenuGetCurrent);
		const bool audioExpected = watchdogMenu != MenuBattery &&
			watchdogMenu != MenuSetmAh && watchdogMenu != MenuSetBatThresh;
		serviceRuntimeWatchdog(audioExpected);

		/********************************
		 * Handle sleep
		 ******************************/
		if(g_go_to_sleep_now)
		{
			wdt_init(WD_DISABLE);
			LEDS.deactivate();
#if SIGNALSNAGGER_AUDIO_BUILD
			g_routing.stop();
#endif
			// Even if disabling the outputs fails, continue to remove power.
			(void)shutdown_receiver();
			PORTA_set_pin_level(PWR_5V_ENABLE, LOW);	
			system_sleep_settings();
			
			SLPCTRL_set_sleep_mode(SLPCTRL_SMODE_STDBY_gc);		
			g_sleeping = true;
			g_awakenedBy = AWAKENED_INIT;
			
			/* Disable BOD? */
			
 			while(g_go_to_sleep_now)
 			{
				set_sleep_mode(SLEEP_MODE_STANDBY);
//					set_sleep_mode(SLEEP_MODE_PWR_DOWN);
				DISABLE_INTERRUPTS();
				sleep_enable();
				ENABLE_INTERRUPTS();
				sleep_cpu();  /* Sleep occurs here */
				sleep_disable();
 			}
 
			/* Re-enable BOD? */
			
			g_sleeping = false;
			atmel_start_init();
			PORTA_set_pin_level(PWR_5V_ENABLE, HIGH);  /* Enable 5V power regulator */
#if SIGNALSNAGGER_AUDIO_BUILD
			beginProductionAudio();
			display.begin(DOGS104);
			refresh_display = true;
#endif
#if !SIGNALSNAGGER_AUDIO_BUILD
			DAC0_init();
#endif
			notice = ReceiverNotice::None;
			rxStartClock(util_delay_ms);
			startAudioFlow();
			armRuntimeWatchdog();
			
			if(g_awakenedBy == AWAKENED_BY_BUTTONPRESS)
			{	
			}
		}
	}
}


/***********************************************************************
 * Private Function Prototypes
 *
 * These functions are available only within this file
 ************************************************************************/

void wdt_init(WDReset resetType)
{
	wdt_reset();
	while (WDT.STATUS & WDT_SYNCBUSY_bm)
	{
	}

	uint8_t period = WDT_PERIOD_2KCLK_gc;
	if (resetType == WD_DISABLE)
	{
		period = WDT_PERIOD_OFF_gc;
	}
	else if (resetType == WD_FORCE_RESET)
	{
		period = WDT_PERIOD_8CLK_gc;
	}

	ccp_write_io((void*)&WDT.CTRLA, period);
	while (WDT.STATUS & WDT_SYNCBUSY_bm)
	{
	}
}

EC hw_init()
{
	return ERROR_CODE_NO_ERROR;
}

char* batteryTimeLeftString(float* adcCounts)
{
	static char str[7] = "?";
	char* pstr = str;
	float bat;
	
	if(adcCounts)
	{
		bat = *adcCounts;
	}
	else
	{
		bat = (float)g_lastConversionResult[g_adcChannel2Slot[ADCBatteryVoltage]];
	}
	
	bat = batteryChargePercentFromVoltage(batteryVoltageFromAdcCounts(bat));
	
	bat = 60. * bat * (((uint8_t)g_battery_capacity + 1)*50) / 5000.; /* Example: 50 mA average current */
	
	dtostrf(bat, 3, 0, str);
	str[4] = '\0';
	pstr = trimwhitespace(str);
				
	return pstr;
}


char* batteryPercentString(float adcCounts, float* result)
{
	static char str[7] = "?";
	char* pstr = str;
	float pct;
	
	pct = batteryChargePercentFromVoltage(batteryVoltageFromAdcCounts(adcCounts));
	
	if(result) *result = pct;

	dtostrf((float)batteryPercentForDisplay(pct), 2, 0, str);
	str[3] = '\0';
	pstr = trimwhitespace(str);
				
	return pstr;
}


// Returns a pointer to a string of length 7.
char* batteryVoltsString(bool volts, float* value)
{
	static char str[7] = "?";
	char* pstr = str;
	float bat;
	
	if(value)
	{
		bat = *value;
	}
	else
	{
		bat = (float)g_lastConversionResult[g_adcChannel2Slot[ADCBatteryVoltage]];
	}
	
	bat = batteryVoltageFromAdcCounts(bat);
	
	if((bat >= 0.0f) && (bat <= 18.0f))
	{
		const uint16_t tenths = batteryVoltageTenthsForDisplay(bat);
		if(volts)
		{
			snprintf(str, sizeof(str), "%u.%u",
				(unsigned int)(tenths / 10U), (unsigned int)(tenths % 10U));
		}
		else
		{
			snprintf(str, sizeof(str), "%u", (unsigned int)tenths);
		}
		pstr = trimwhitespace(str);
		return pstr;
	}
				
	return str;
}



/** 
The repChar() function replaces all occurences of \orig with \rep in the passed
character array str.

\returns The repChar() function returns the number of replaced characters. */
int repChar(char *str, char orig, char rep) 
{
	char *p = str;
	int n = 0;
	while((p = strchr(p, orig)) != NULL) 
	{
		*p++ = rep;
		n++;
	}
	return n;
}

char *trimwhitespace(char *str)
{
  char *end;

  // Trim leading space
  while(isspace((unsigned char)*str)) str++;

  if(*str == '\0')  // All spaces?
    return str;

  // Trim trailing space
  end = str + strlen(str) - 1;
  while(end > str && isspace((unsigned char)*end)) end--;

  // Write new null terminator character
  end[1] = '\0';

  return str;
}

static void advanceActiveMemory(bool up)
{
	const uint8_t next = findNextActiveMemory(g_channel_frequency,
		NUMBER_OF_FREQUENCY_CHANNELS, g_active_memory, up, INVALID_CHANNEL);
	if (next == INVALID_CHANNEL)
	{
		g_frequency_mode = MODE_VFO;
		g_active_memory = 0;
	}
	else if (g_frequency_mode == MODE_MEMORY)
	{
		// A bus fault is not an empty memory list. Keep the prior selection.
		selectMemory(next);
	}
	else
	{
		g_active_memory = next;
	}
}

static void browseMemory(bool up)
{
	const uint8_t count = NUMBER_OF_FREQUENCY_CHANNELS;
	const uint8_t candidate = up ? (g_active_memory + 1) % count :
		(g_active_memory ? g_active_memory - 1 : count - 1);
	// Empty slots are editable without moving the LO. Occupied slots must
	// tune successfully before the display can move to their memory number.
	if (receiverFrequencyIsSupported(g_channel_frequency[candidate]))
		selectMemory(candidate);
	else
		g_active_memory = candidate;
}
