// The real receiver and synthesizer run against a byte-addressed bus.
// An operation is the entire I2C transfer, including all its retry attempts.
#include <cstdio>
#include <cstdlib>
#include <cstring>
#include <string>

#include "receiver.h"
#include "include/i2c.h"

extern Frequency_Hz g_channel_frequency[NUMBER_OF_FREQUENCY_CHANNELS];
namespace {
const Frequency_Hz carrier = 3600000;
uint8_t registers[256];
unsigned calls, firstFault, failures, rejected, errors;
bool shortWrite;
unsigned busyReads;
std::string trace;

#define CHECK(condition) do { if (!(condition)) { \
	std::fprintf(stderr, "Si5351 line %d, fault at %u: %s\n", \
		__LINE__, firstFault, #condition); ++errors; } } while (0)

void bus(unsigned position = 0, unsigned count = 5)
{
	calls = rejected = busyReads = 0;
	shortWrite = false;
	firstFault = position;
	failures = count;
	trace.clear();
}

bool reject(uint8_t address)
{
	CHECK(address == 0xc0);
	++calls;
	if (firstFault && calls >= firstFault && rejected < failures)
	{
		++rejected;
		return true;
	}
	return false;
}

void record(char op, uint8_t reg, const uint8_t* data, uint8_t len)
{
	char prefix[12];
	std::snprintf(prefix, sizeof(prefix), "%c%u=", op, unsigned(reg));
	trace += prefix;
	const char digits[] = "0123456789abcdef";
	for (unsigned i = 0; i < len; ++i)
	{
		trace += digits[data[i] >> 4];
		trace += digits[data[i] & 15];
	}
	trace += ' ';
}

// Captured from cb0189d with the default 800 Hz CW offset. Keep these bytes
// independent of the implementation, including P3, phase 126 and final reset.
std::string sequence(const char* pll)
{
	return std::string(
		"W3=ff W16=cc W17=cc W18=cc W183=52 R16=cc W16=cf R3=ff W3=ff "
		"R17=cc W17=cf R3=ff W3=ff W3=ff W16=8c W17=8c W18=8c W19=8c "
		"W20=8c W21=8c W22=8c W23=8c R16=8c W16=8c R17=8c W17=8c "
		"W42=0000003d00000000 W50=0000003d00000000 W26=") + pll +
		" R16=8c W16=8c R17=8c W17=8c W166=7e W3=fc W16=0c W17=0c R177=00 W177=20 ";
}

void checkSequence(Frequency_Hz hz, const char* initial, const char* tuned)
{
	std::memset(registers, 0, sizeof(registers));
	bus();
	CHECK(init_receiver(hz) == ERROR_CODE_NO_ERROR);
	CHECK(rxIsInitialized() && calls == 39 && trace == sequence(initial));
	CHECK(si5351_get_frequency(SI5351_CLK0) == hz + 800);
	CHECK(si5351_get_frequency(SI5351_CLK1) == hz + 800);
	hz = hz == 4000000 ? hz - 100 : hz + 100;
	bus();
	CHECK(!rxSetFrequency(&hz, false));
	CHECK(calls == 1 && trace == std::string("W26=") + tuned + " ");
}

void checkRetries()
{
	for (unsigned operation = 1; operation <= 39; ++operation)
	{
		std::memset(registers, 0, sizeof(registers));
		bus(operation, 4);
		CHECK(init_receiver(carrier) == ERROR_CODE_NO_ERROR);
		CHECK(rejected == 4 && calls == 43 && trace == sequence("3d090007120039de"));

		bus(operation);
		const EC result = init_receiver(carrier);
		CHECK(calls == operation + 4);
		CHECK(rejected == 5 && result != ERROR_CODE_NO_ERROR && !rxIsInitialized());
		CHECK(si5351_get_frequency(SI5351_CLK0) == 0);
		CHECK(si5351_get_frequency(SI5351_CLK1) == 0);
	}
}

void checkShutdown()
{
	for (unsigned operation = 1; operation <= 9; ++operation)
	{
		bus();
		CHECK(init_receiver(carrier) == ERROR_CODE_NO_ERROR);
		bus(operation);
		CHECK(shutdown_receiver() != ERROR_CODE_NO_ERROR);
		CHECK(rejected == 5 && calls == operation + 4 && !rxIsInitialized());
		CHECK(si5351_get_frequency(SI5351_CLK0) == 0);
		CHECK(si5351_get_frequency(SI5351_CLK1) == 0);
	}
}

void checkMemorySelection()
{
	uint8_t active = 2;
	g_channel_frequency[active] = carrier;
	g_channel_frequency[3] = carrier + 100;
	bus();
	CHECK(init_receiver(carrier) == ERROR_CODE_NO_ERROR);
	bus(1);
	CHECK(!rxSelectMemory(&active, 3));
	CHECK(active == 2 && rxGetFrequencty() == carrier);
	bus();
	CHECK(init_receiver(carrier) == ERROR_CODE_NO_ERROR);
	CHECK(rxSelectMemory(&active, 3));
	CHECK(active == 3 && rxGetFrequencty() == carrier + 100);
	bus();
	CHECK(!rxSelectMemory(&active, NUMBER_OF_FREQUENCY_CHANNELS));
	CHECK(!rxSelectMemory(&active, 4));
	CHECK(active == 3 && !calls);
}

void checkTuneFailure()
{
	bus();
	CHECK(init_receiver(carrier) == ERROR_CODE_NO_ERROR);
	Frequency_Hz current = carrier, memory = carrier;
	bus(1);
	CHECK(!rxTuneMemoryStep(&current, &memory, 1, 100));
	CHECK(calls == 5 && current == carrier && memory == carrier);
	CHECK(!rxIsInitialized() && si5351_get_frequency(SI5351_CLK0) == 0);
	bus();
	CHECK(!rxTuneMemoryStep(&current, &memory, 1, 100));
	CHECK(!calls && current == carrier && memory == carrier);
	CHECK(rxSetCwOffsetSetting(6) && g_cw_offset_setting == CW_OFFSET_DEFAULT_SETTING);

	bus();
	CHECK(init_receiver(carrier) == ERROR_CODE_NO_ERROR);
	shutdown_receiver();
	bus(1);
	CHECK(init_receiver(carrier + 100) != ERROR_CODE_NO_ERROR);
	CHECK(!rxIsInitialized() && rxGetFrequencty() == carrier);
	bus();
	CHECK(si5351_set_quad_frequency(carrier) != ERROR_CODE_NO_ERROR);
	CHECK(si5351_init_for_quad(carrier) != ERROR_CODE_NO_ERROR);
	CHECK(!calls);
}
unsigned polls;
bool timeout(uint32_t ms)
{
	if (!ms) polls = 0;
	return ++polls <= 4;
}
bool stuckTimer(uint32_t) { return true; }

void checkCanceledPreview()
{
	bus();
	CHECK(init_receiver(carrier) == ERROR_CODE_NO_ERROR);
	CHECK(!rxSetCwOffsetSetting(6) && g_cw_offset_setting == 6);
	// A power-down save uses this value even if the bus fails during cancel.
	bus(1);
	rxCancelCwOffsetPreview(CW_OFFSET_DEFAULT_SETTING);
	CHECK(!rxIsInitialized() && g_cw_offset_setting == CW_OFFSET_DEFAULT_SETTING);
	bus();
	CHECK(rxServiceClock(timeout) && rxIsInitialized());
	CHECK(si5351_get_frequency(SI5351_CLK1) == carrier + 800);
}

void checkRecovery()
{
	// Startup polling is separate from the 39 programming transactions.
	bus(1);
	CHECK(rxStartClock(timeout) != ERROR_CODE_NO_ERROR);
	CHECK(!rxIsInitialized() && calls == 5);
	bus();
	CHECK(rxServiceClock(timeout));
	CHECK(rxIsInitialized() && calls == 40);
	CHECK(!rxServiceClock(timeout) && calls == 40);

	// Recovery restores the last committed LO, never a failed user request.
	Frequency_Hz requested = carrier + 100;
	bus(1);
	CHECK(rxSetFrequency(&requested, false));
	CHECK(rxGetFrequencty() == carrier);
	bus();
	CHECK(rxServiceClock(timeout) && rxIsInitialized());
	CHECK(si5351_get_frequency(SI5351_CLK0) == carrier + 800);

	bus(1);
	CHECK(rxSetCwOffsetSetting(6));
	bus(1, 1000);
	CHECK(rxServiceClock(timeout) && !rxIsInitialized());
	for (int i = 0; i < 50; ++i)
	{
		CHECK(!rxServiceClock(timeout));
		CHECK(rxSetFrequency(&requested, false));
	}
	CHECK(calls == 5 && g_cw_offset_setting == CW_OFFSET_DEFAULT_SETTING);
	bus();
	CHECK(rxServiceClock(timeout, true) && rxIsInitialized());
	CHECK(!rxServiceClock(timeout, true) && calls == 40);

	registers[0] = 0x80;
	bus();
	CHECK(rxStartClock(timeout) != ERROR_CODE_NO_ERROR && calls > 0 && calls < 8);
	CHECK(si5351_get_frequency(SI5351_CLK0) == 0);
	bus();
	CHECK(rxServiceClock(stuckTimer) && !rxIsInitialized());
	CHECK(calls && calls <= 3000 && !rxServiceClock(timeout));
	registers[0] = 0;
	bus(1, 4);
	CHECK(rxStartClock(timeout) == ERROR_CODE_NO_ERROR && calls == 44);
	CHECK(!rxServiceClock(timeout));

	// SYS_INIT can clear while unrelated status bits remain asserted.
	bus();
	busyReads = 2;
	registers[0] = 0x01;
	CHECK(rxStartClock(timeout) == ERROR_CODE_NO_ERROR && calls == 42);
	registers[0] = 0;

	// Simulate seven of eight PLL bytes reaching the chip on every try.
	bus(1);
	shortWrite = true;
	CHECK(rxSetFrequency(&requested, false) && calls == 5);
	CHECK(!rxIsInitialized() && rxGetFrequencty() == carrier);
	bus(35); // status plus the 34th programming operation (CLK1 phase)
	CHECK(rxServiceClock(timeout) && !rxIsInitialized() && rejected == 5);
	bus(40); // final PLL reset during a manual attempt
	CHECK(rxServiceClock(timeout, true) && !rxIsInitialized() && rejected == 5);
	CHECK(!rxServiceClock(timeout) && calls == 44);
	bus();
	registers[177] = 0;
	CHECK(rxServiceClock(timeout, true) && rxIsInitialized());
	CHECK(trace == "R0=00 " + sequence("3d090007120039de"));

	// Sleep cancels any pending automatic recovery. Recheck on wake.
	bus(1);
	CHECK(rxSetFrequency(&requested, false));
	shutdown_receiver();
	bus();
	CHECK(!rxServiceClock(timeout) && !rxIsInitialized() && !calls);
	CHECK(rxStartClock(timeout) == ERROR_CODE_NO_ERROR);
}
} // namespace

void I2C_0_Init() {}
void I2C_0_Shutdown() {}

uint8_t I2C_0_GetData(uint8_t address, uint8_t reg, uint8_t* data, uint8_t len)
{
	if (reject(address)) return 0xff;
	std::memcpy(data, registers + reg, len);
	if (reg == 0 && busyReads)
	{
		--busyReads;
		data[0] |= 0x80;
	}
	record('R', reg, data, len);
	return len;
}

uint8_t I2C_0_SendData(uint8_t address, uint8_t reg, uint8_t* data, uint8_t len)
{
	if (reject(address))
	{
		if (!shortWrite || len == 0) return 0xff;
		--len;
	}
	std::memcpy(registers + reg, data, len);
	record('W', reg, data, len);
	return len;
}

int main()
{
	checkSequence(3500000, "3d090006d2001a9e", "e8480006d210f470");
	checkSequence(3600000, "3d090007120039de", "e848000713100628");
	checkSequence(4000000, "3d09000814003ccc", "e84800081411c6e0");
	checkRetries();
	checkMemorySelection();
	checkTuneFailure();
	bus(1);
	uint8_t status = 0;
	CHECK(si5351_read_status(&status) == ERROR_CODE_CLKGEN_NONRESPONSIVE);
	bus();
	CHECK(init_receiver(carrier) == ERROR_CODE_NO_ERROR);
	checkShutdown();
	checkRecovery();
	checkCanceledPreview();
	if (errors) return EXIT_FAILURE;
	std::puts("Si5351 passed golden traces, 39 retry successes and 39 exhausted transfers");
}
