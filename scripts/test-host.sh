#!/usr/bin/env bash

set -euo pipefail

repo_root="$(cd "$(dirname "${BASH_SOURCE[0]}")/.." && pwd)"
firmware_root="$repo_root/Software/AVR128DA48/SignalSnagger"
work="$(mktemp -d "${TMPDIR:-/tmp}/signalsnagger-host-tests.XXXXXX")"
trap 'rm -rf "$work"' EXIT
test_binary="$work/host-tests"

"${CXX:-c++}" \
	-std=c++11 \
	-Wall \
	-Wextra \
	-Werror \
	-pedantic \
	-I"$repo_root/tests/host/stubs" \
	-I"$firmware_root/include" \
	"$repo_root/tests/host/test_main.cpp" \
	"$repo_root/tests/host/receiver_test_stubs.cpp" \
	"$firmware_root/src/audio_path.cpp" \
	"$firmware_root/src/battery_estimator.cpp" \
	"$firmware_root/src/CircularFloatBuff.cpp" \
	"$firmware_root/src/CircularStringBuff.cpp" \
	"$firmware_root/src/CircularUintBuff.cpp" \
	"$firmware_root/src/Goertzel.cpp" \
	"$firmware_root/src/datetime_utils.cpp" \
	"$firmware_root/src/memory_channels.cpp" \
	"$firmware_root/src/periodic_countdown.cpp" \
	"$firmware_root/src/power_on_clock.cpp" \
	"$firmware_root/src/receiver.cpp" \
	"$firmware_root/src/receiver_frequency.cpp" \
	"$firmware_root/src/rf_gain_audio_cue.cpp" \
	"$firmware_root/src/sense_switches.cpp" \
	"$firmware_root/src/si5351_fraction.cpp" \
	"$firmware_root/src/signal_score.cpp" \
	"$firmware_root/src/status_wait.cpp" \
	"$firmware_root/src/text_utils.cpp" \
	-o "$test_binary"

"$test_binary"

# Link the actual Si5351 driver separately from the receiver API stubs.
# Substitute only the AVR headers and physical I/O. Use stdint's host widths.
mkdir -p "$work/avr" "$work/util"
touch "$work/avr/io.h" "$work/avr/interrupt.h" "$work/util/twi.h"
"${CXX:-c++}" -std=c++11 -Wall -Wextra -Werror \
	-Duint16_t_defined -Duint32_t_defined -Dunit8_t_defined \
	-I"$work" -I"$firmware_root" -I"$firmware_root/include" \
	"$repo_root/tests/host/test_si5351.cpp" \
	"$firmware_root/src/si5351.cpp" "$firmware_root/src/si5351_fraction.cpp" \
	"$firmware_root/src/receiver.cpp" "$firmware_root/src/receiver_frequency.cpp" \
	"$firmware_root/src/status_wait.cpp" -o "$work/clock-tests"
"$work/clock-tests"
