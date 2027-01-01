#!/usr/bin/env bash
set -euo pipefail

repo_root=$(cd "$(dirname "${BASH_SOURCE[0]}")/.." && pwd)
model_library="$repo_root/KiCad/SignalSnagger/spice/signalsnagger-stage1.lib"

tmp_dir=$(mktemp -d "${TMPDIR:-/tmp}/signalsnagger-spice.XXXXXX")
trap 'rm -rf "$tmp_dir"' EXIT
netlist="$tmp_dir/signalsnagger.cir"
python3 "$repo_root/scripts/kicad_check.py" --export "$netlist"

# Match the exported instance and model together so a valid model elsewhere
# in the circuit cannot mask an assignment regression.
while read -r ref model; do
	if ! grep -q -E "^[.]SUBCKT[[:space:]]+$model([[:space:]]|$)" "$model_library"; then
		echo "error: missing .SUBCKT $model in model library" >&2
		exit 1
	fi
	if ! grep -q -E "^X${ref}[[:space:]]+.*[[:space:]]$model([[:space:]]|$)" "$netlist"; then
		echo "error: KiCad netlist does not assign $model to $ref" >&2
		exit 1
	fi
done <<'MODELS'
Q101 SS_SMMBT2222ALT1G
Q102 SS_SMMBT2222ALT1G
Q103 SS_SMMBT2222ALT1G
Q104 SS_SMMBFJ310LT3G
T101 SS_PWB_4_CLC
U101 SS_MIC6211_BIAS
U102 SS_PI5C3253
U103 SS_REF4132B25
U104 SS_DG9422E
U105 SS_DG9422E
U106 SS_MCP4726_FIXED
U201 SS_AVR128DA48_PASS_44K1
U202 SS_SI5351_QSD
U301 SS_TMUX1133
U302 SS_TS912_DUAL
U303 SS_MCP4531
U304 SS_LM386_1
U305 SS_TLV9001
U306 SS_PCA9306
U901 SS_TS912_DUAL
U902 SS_LM386_1
U903 SS_MCP4531
RV101 SS_POT_10K
D301 SS_MSS1P4_M3
MODELS

# The legacy symbol interchanged drain and source. Check the exported
# subcircuit order against the switch, antenna and source-bias networks.
if ! grep -Fxq 'XQ104 Net-_JP105-B_ Net-_Q101-B_ Net-_Q104-S_ SS_SMMBFJ310LT3G' "$netlist"; then
	echo "error: review Q104 drain, gate and source connections" >&2
	exit 1
fi

echo "Rev 0.4.11 SPICE model assignments verified for 24 references."
placeholder_count=$(grep -c -E '__[[:alnum:]_+-]+' "$netlist" || true)
echo "Full-schematic export contains $placeholder_count placeholders outside the selected simulation path; see the Stage 2 roadmap."
