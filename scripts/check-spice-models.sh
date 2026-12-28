#!/usr/bin/env bash
set -euo pipefail

repo_root=$(cd "$(dirname "${BASH_SOURCE[0]}")/.." && pwd)
schematic="$repo_root/KiCad/SignalSnagger/SignalSnagger.kicad_sch"
model_library="$repo_root/KiCad/SignalSnagger/spice/signalsnagger-stage1.lib"

if [[ -n "${KICAD_CLI:-}" ]]; then
	kicad_cli=$KICAD_CLI
elif command -v kicad-cli >/dev/null 2>&1; then
	kicad_cli=$(command -v kicad-cli)
elif [[ -x /Applications/KiCad/KiCad.app/Contents/MacOS/kicad-cli ]]; then
	kicad_cli=/Applications/KiCad/KiCad.app/Contents/MacOS/kicad-cli
else
	echo "error: kicad-cli is required (or set KICAD_CLI)" >&2
	exit 1
fi

tmp_dir=$(mktemp -d "${TMPDIR:-/tmp}/signalsnagger-spice.XXXXXX")
trap 'rm -rf "$tmp_dir"' EXIT
netlist="$tmp_dir/signalsnagger.cir"
kicad_stderr="$tmp_dir/kicad-stderr.log"
mkdir -p "$tmp_dir/cache"

if ! XDG_CACHE_HOME="$tmp_dir/cache" "$kicad_cli" sch export netlist --format spice -o "$netlist" "$schematic" 2>"$kicad_stderr"; then
	cat "$kicad_stderr" >&2
	exit 1
fi

# KiCad's bundled Fontconfig currently warns while reading newer Homebrew
# configuration keys during a non-rendering netlist export.  Waive only that
# known host diagnostic; any other stderr remains a check failure.
if [[ -s "$kicad_stderr" ]]; then
	if grep -v -E '^Fontconfig warning:' "$kicad_stderr" | grep -q .; then
		cat "$kicad_stderr" >&2
		exit 1
	fi
	echo "note: waived known KiCad/Homebrew Fontconfig warnings during non-rendering export" >&2
fi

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
T101 SS_PWB_4_CLC
U101 SS_MIC6211_BIAS
U102 SS_PI5C3253
U103 SS_REF4132B25
U104 SS_DG9422E
U105 SS_DG9422E
U106 SS_MCP4726_FIXED
U201 SS_AVR128DA48_PASS_44K1
U202 SS_SI5351_QSD
U301 SS_DG9422E
U302 SS_TS912_DUAL
U303 SS_MCP4018_50K
U304 SS_LM386_1
U901 SS_TS912_DUAL
U902 SS_LM386_1
U903 SS_MCP4018_50K
RV101 SS_POT_10K
D301 SS_MSS1P4_M3
MODELS

echo "Rev 0.4.1 SPICE model assignments verified for 21 references."
placeholder_count=$(grep -c -E '__[[:alnum:]_+-]+' "$netlist" || true)
echo "Full-schematic export contains $placeholder_count placeholders outside the selected simulation path; see the Stage 2 roadmap."
