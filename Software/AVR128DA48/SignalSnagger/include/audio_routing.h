#ifndef AUDIO_ROUTING_H_
#define AUDIO_ROUTING_H_

#include <stdint.h>

/* The assembly is provisioned explicitly. Never infer it from a missing ACK. */
enum AudioRoute : uint8_t { ROUTE_DAC, ROUTE_I, ROUTE_IQ };
enum AudioGate : uint8_t { AUDIO_PARKED, AUDIO_CUES, AUDIO_PROGRAM };
enum : uint8_t { I_POT = 0x2f, Q_POT = 0x2e, AUDIO_TICK_FRAMES = 48 };

inline int16_t audioCue(int16_t amplitude)
{
	/* ADC-domain amplitude 32 becomes eight signed DAC steps (16 mV peak). */
	/* Round symmetrically to a whole DAC step. Truncation turns a
	 * one-LSB sine table difference into an even harmonic. */
	return (amplitude + (amplitude < 0 ? -16 : 16)) / 32 * 4;
}

inline int16_t audioTick(uint8_t index)
{
	/* Four cycles at 1 kHz and 12 ksps. Half-level outer cycles shape
	 * the edges without suppressing any samples from the receiver. */
	static const int8_t wave[] = {0,16,28,32,28,16,0,-16,-28,-32,-28,-16};
	if (index >= AUDIO_TICK_FRAMES) return 0;
	const int16_t value = wave[index % 12];
	if (index == 1 || index == 47) return 0;
	return index < 12 || index >= 36 ? value / 2 : value;
}

inline uint8_t audioWiper(uint8_t volume, int8_t trim)
{
	/* The bottom stop is electrical mute, independent of channel trim. */
	static const uint8_t codes[] = {0, 4, 8, 12, 16, 23, 32, 45, 64, 90, 128};
	if (!volume) return 0;
	const int16_t adjusted = codes[volume > 10 ? 10 : volume] + trim;
	return adjusted < 1 ? 1 : (adjusted > 128 ? 128 : adjusted);
}

/* Foreground only. The adapter owns all AVR registers, bus transfers and
 * delays. Route changes ramp both pots to zero before moving either switch. */
template<class Io>
class AudioRouting
{
public:
	AudioRouting(Io& io, bool full, int8_t iTrim = 0, int8_t qTrim = 0)
		: io_(io), full_(full), iTrim_(iTrim), qTrim_(qTrim),
		  route_(ROUTE_DAC), i_(0), q_(0), muted_(false), failed_(true) {}

	bool begin(uint8_t level)
	{
		io_.output(AUDIO_PARKED);
		/* MCP4531 volatile wiper 0. The command nibble is 00 for
		 * writes and 0C for a two-byte read with repeated START. */
		if (!io_.route(false, false) || !program(I_POT, 0)) return fail();
		uint8_t bytes[2];
		if (full_ ? !program(Q_POT, 0) : io_.read(Q_POT, 0x0c, bytes))
			return fail();
		i_ = q_ = 0;
		failed_ = false;
		io_.wait(1200); // Five time constants of 5 kOhm times 47 uF.
		return apply(level);
	}

	bool next(uint8_t level)
	{
		if (failed_) return false;
		route_ = route_ == ROUTE_DAC ? ROUTE_I :
			(route_ == ROUTE_I && full_ ? ROUTE_IQ : ROUTE_DAC);
		muted_ = false;
		return apply(level);
	}

	bool mute(bool muted, uint8_t level)
	{
		if (failed_) return false;
		muted_ = muted;
		return apply(level);
	}

	bool volume(uint8_t level)
	{
		if (failed_) return false;
		const uint8_t left = audioWiper(level, iTrim_);
		const uint8_t right = full_ ? audioWiper(level, qTrim_) : 0;
		while (left != i_ || right != q_)
		{
			if (!advance(I_POT, i_, left) || !advance(Q_POT, q_, right))
				return fail();
			io_.wait(2);
		}
		return true;
	}

	void stop()
	{
		if (!failed_) volume(0);
		io_.output(AUDIO_PARKED);
		io_.route(false, false);
		failed_ = true;
	}

	AudioRoute route() const { return route_; }
	bool muted() const { return muted_; }
	bool failed() const { return failed_; }

private:
	bool program(uint8_t addr, uint8_t code)
	{
		uint8_t data[2];
		return io_.write(addr, 0, code) && io_.read(addr, 0x0c, data)
			&& !(data[0] & 1) && data[1] == code;
	}

	bool advance(uint8_t addr, uint8_t& current, uint8_t target)
	{
		if (current == target) return true;
		const int16_t delta = target - current;
		current = delta > 4 ? current + 4 : (delta < -4 ? current - 4 : target);
		return program(addr, current);
	}

	bool apply(uint8_t level)
	{
		if (!volume(0)) return false;
		io_.output(AUDIO_PARKED);
		io_.wait(2);
		if (!io_.route(!muted_ && route_ != ROUTE_DAC, !muted_ && route_ == ROUTE_IQ))
			return fail();
		io_.wait(5);
		io_.output(!muted_ && route_ == ROUTE_DAC ? AUDIO_PROGRAM : AUDIO_CUES);
		return volume(level);
	}

	bool fail()
	{
		/* A disconnected bus may also prevent a wiper write. Remove
		 * program and cues at their sources before best-effort parking. */
		failed_ = true;
		io_.output(AUDIO_PARKED);
		io_.route(false, false);
		io_.write(I_POT, 0, 0);
		io_.write(Q_POT, 0, 0);
		return false;
	}

	Io& io_;
	const bool full_;
	const int8_t iTrim_, qTrim_;
	AudioRoute route_;
	uint8_t i_, q_;
	bool muted_, failed_;
};
#endif
