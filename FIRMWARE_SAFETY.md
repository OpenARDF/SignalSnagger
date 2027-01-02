# SignalSnagger firmware safety invariants

## Interrupt-shared state

`volatile` prevents compiler caching; it does not make a multi-byte AVR access
atomic. The firmware uses these ownership rules:

| ISR | Shared state | Foreground rule |
| --- | --- | --- |
| `RTC_CNT_vect` | `g_powerdown_seconds` | Use `atomicReadU16` and `atomicWriteU16`. |
| `ADC0_RESRDY_vect` | direct DAC output, pending 12 kHz sample, dropped-frame/backlog counters, ADC heartbeat | Publish the pending sample before setting `g_audio_frame_ready`. Saturate the dropped-frame counter. After 64 consecutive drops, center the DAC and stop the ADC event/interrupt source before returning. |
| `TCA1_CMP0_vect` | `g_beep`, audio-cue state, audio-control slots, Goertzel sample state, DSP heartbeat | Copy the pending sample before clearing `g_audio_frame_ready`. Clear consecutive backlog only when consuming a frame. Write the inactive control slot completely before publishing its byte-sized index. Use `atomicWriteU16` for non-owner beep updates. Goertzel owns its double-buffer handoff. |
| `TCB0_INT_vect` | button events, `g_rotary_count`, `g_rssi_countdown`, headphone state, switch-service heartbeat | Exchange multi-byte events atomically; byte-sized flags may be read directly. Publish the heartbeat only after completing the ISR body. |
| `PORTF_PORT_vect` | `g_rotary_edges` | Consumed only by `TCB0_INT_vect`; same-level AVR ISRs do not nest. |
| `TCB1_INT_vect` | utility millisecond counter | Access only through the atomic helper in `tcb.cpp`. |
| `TCB2_INT_vect` | I2C timeout ticks | The ticks are byte-sized and therefore atomic on AVR. |
| `TCB3_INT_vect` | LED timeout and blink state | Access the 32-bit timeout atomically. `leds::blink` disables TCB3 while replacing 16-bit periods and counters. |

Foreground-only receiver frequencies and configuration values must not be
declared `volatile`. If a future ISR begins accessing one, add an explicit
atomic accessor or transfer event rather than relying on `volatile`.

## Production audio

The foreground owns I2C, the PB5/PB0 selectors and all settling delays.
It publishes a byte-sized audio gate to the DSP interrupt. The DSP then
publishes gain, feedthrough and signed cue data together in the existing
frame slots. A parked path supplies a centered DAC value. Analog bypass
continues acquisition while gating both the incoming program and any
residual filter output. See the [assembly guide](Docs/production-audio.md)
for fault containment, image selection and bench checks.

## Runtime lockup containment

The hardware watchdog uses a two-second period. Foreground code may execute
`wdr` only after the 300 Hz switch service has advanced and, whenever audio is
expected, both ADC capture and 12 kHz DSP have advanced since the previous
feed. A foreground stall, UI/switch stall, ADC stall, or DSP stall therefore
leaves the watchdog unfed.

Sustained audio backlog has a faster circuit breaker. Sixty-four consecutive
unconsumed DSP frames center the DAC and stop the level-1 ADC source. The
resulting missing audio heartbeat deliberately causes a complete watchdog
reset rather than attempting partial recovery from interrupt context.

The lockout marker and dropped-frame count use a validated `.noinit` record so
they survive a watchdog reset without EEPROM wear. About diagnostics show
`D<drops> W<watchdog-reset>L<audio-lockout>`. The hardware reset flag must
accompany a valid marker pair before the lockout evidence is trusted.

Disable the watchdog only during startup initialization and intentional
standby. Re-arm it immediately after normal audio flow starts or resumes.

## Bounded hardware waits

Hardware polling must have a finite timeout and propagate failure to the
caller. `waitForStatusClear` is the shared foreground helper for byte-sized
peripheral status registers. Its timeout callback depends on timer interrupts,
so it must not be used with global interrupts disabled or from an ISR.

## Receiver clock boundary

All receiver entry points use `receiverFrequencyIsSupported`; 3.500000 MHz and
4.000000 MHz are valid inclusive limits. The experimentally established Si5351
quadrature function and register sequence are a protected hardware boundary.

Only foreground code starts or recovers the receiver. On boot, wake and
recovery, poll `SYS_INIT` with a one-second timeout and a 3,000-read ceiling.
An unreadable status is a failure. Each I²C transfer has five attempts.
Exhausting them invalidates both cached clock frequencies. A partial write
can leave either output running at an unknown frequency.

Keep the last accepted carrier, memory selection and CW offset. On a clock
fault, restart the host I²C peripheral once and replay the complete setup at
that carrier plus offset. Leave the shared audio supply and watchdog alone.
If recovery fails, the display shows `Si5351` and `Failed` with a red LED.
Restore communication and press the encoder once to retry. A successful
recovery shows `Success` and `Freq held` with a green LED before normal
indications resume. Unplugging cancels an uncommitted CW preview before
EEPROM is saved. The prototype LCD shares the clock bus, so a physically
stuck bus can also prevent the message from appearing.

`just test` injects failures into the real receiver and driver through a
simulated bus. It checks the original programming bytes at 3.5, 3.6 and
4.0 MHz, including divider 126, both MultiSynth P3 values, CLK1 phase 126
and the final PLLA reset. Normal retuning still writes only PLLA parameters.

Before a firmware release, scope CLK0 and CLK1 at those carriers. Verify
frequency and quadrature after power-up, tuning, sleep and recovery. Use
an I²C fault injector to interrupt tuning and then keep the Si5351 offline
through the automatic retry. Confirm the message, single-press recovery,
original frequency and memory after restart, headphone power-down, audio
and watchdog behavior on the target hardware.

## Hardware smoke-test menu

`RELEASE_WORKFLOW.md` defines which checks are required according to release
maturity and change risk. The complete functional smoke test is:

1. No 32 kHz or Si5351 startup error is displayed.
2. Startup and signal LEDs behave as in the released 0.38 firmware.
3. Tuning, gain, audio, and quadrature reception remain normal.
4. While editing a memory frequency, each upward and downward encoder step
   changes the received frequency before the menu is exited.
5. Removing headphones shows the full 60-second countdown and then powers down.
6. Reconnecting headphones starts the receiver normally.

For pre-1.0 development firmware, always test boot/version and the behavior
directly affected by the change; document every omitted item as not performed.
For versions `1.0.0` and later, complete every applicable item unless an
explicit waiver is recorded. Follow `RELEASE_WORKFLOW.md` for memory backup,
programming, and independent flash/configuration readback requirements.
