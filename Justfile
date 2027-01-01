set shell := ["bash", "-uc"]
repo_root := justfile_directory()
kicad_exclusion := ":(top,exclude)KiCad/**"

# Show the available repository recipes.
default:
    @just --list

# Show the current branch and concise repository status.
status:
    git status --short --branch

# Review all worktrees, outstanding branches, PRs and high priority issues.
integration-status options="":
    ./scripts/integration-status.sh {{quote(options)}}

# Check that a topic contains the current Development1 tip.
branch-route-check collector="Development1":
    git fetch --prune origin main "{{collector}}"
    ./scripts/check-branch-workflow.sh "{{collector}}"

# Verify that a synchronization topic joins the exact remote collector and main tips.
collector-sync-check collector="Development1":
    git fetch --prune origin main "{{collector}}"
    ./scripts/check-branch-workflow.sh "{{collector}}" --sync

# Verify collector routing, repository gates, and secrets before promotion.
collector-preflight collector="Development1":
    git fetch --prune origin main "{{collector}}"
    ./scripts/check-branch-workflow.sh "{{collector}}" --promotion
    just check
    just kicad-release-check
    just secrets

# Prove branch routing rejects stale collectors and malformed synchronization topics.
branch-workflow-regression:
    ./scripts/test-branch-workflow.sh

# Verify host tools and the pinned AVR compiler/device pack.
doctor:
    ./scripts/repository-doctor.sh

# Verify repository-local Markdown links.
docs-check:
    python3 ./scripts/check-markdown-links.py

# Verify ignore rules, attributes, version policy, project sources, and diff hygiene.
policy-check:
    ./scripts/check-repository-policy.sh

# Fast, platform-neutral regression tests.
test:
    ./scripts/test-host.sh

# Verify receiver-path SPICE model definitions and KiCad assignments.
spice-check:
    ./scripts/check-spice-models.sh

# Exercise the warning policy without a KiCad installation.
kicad-regression:
    python3 ./scripts/test-kicad.py

# Verify audio gain, ADC sample hold, Q104 transfer and sense null calculations.
spice-regression:
    python3 ./scripts/test-spice.py
    python3 ./scripts/test-sense-null.py

# Check assembly options and generate both audio placement lists.
audio-variants:
    python3 ./scripts/audio_variants.py

# Verify both loaded audio channels at the nominal supply and headphone load.
audio-check:
    python3 ./scripts/audio-sim.py --nominal
    python3 ./scripts/test-audio-routing.py

# Sweep the loaded audio paths at three supplies and four resistive loads.
audio-sim:
    python3 ./scripts/audio-sim.py

# Check the schematic, board and simulations for Development1.
kicad-check: spice-check spice-regression audio-variants audio-check
    python3 ./scripts/kicad_check.py

# Require zero warnings for promotion and publication.
kicad-release-check: spice-check spice-regression audio-variants audio-check
    python3 ./scripts/kicad_check.py --release

# Run the 0.4.11 RF-to-headphone case with standalone ngspice.
receiver-sim rf_peak_uv="10" rail_v="7.4" load_ohms="32":
    python3 ./scripts/receiver-sim.py --rf-peak-uv {{quote(rf_peak_uv)}} --rail-v {{quote(rail_v)}} --load-ohms {{quote(load_ohms)}}

# Verify the two I/Q recordings in a receiver-sim output directory.
receiver-capture-check directory:
    python3 ./scripts/check-receiver-captures.py {{quote(directory)}}

# Compare Q101 and Q104 bias and RF winding currents for the two sense builds.
sense-sim:
    python3 ./scripts/sense-sim.py

# Optimize front-to-back discrimination with coupled windings and a loaded pickup.
sense-null:
    python3 ./scripts/sense_null.py

# Compare I-channel coupling, input impedance and divider noise with the 0.4 baseline.
adc-bias-check:
    python3 ./scripts/adc-bias.py

# Reproducible firmware build using the pinned released toolchain inputs.
avr-build:
    ./scripts/avr-build.sh

# Keep the two 0.4.11 images separate from the prototype release path.
avr-audio-builds:
    ./scripts/avr-build.sh lean
    ./scripts/avr-build.sh full

# Build twice and require byte-identical ELF and HEX artifacts.
avr-repeatability:
    ./scripts/check-avr-build-repeatability.sh
    ./scripts/check-avr-build-repeatability.sh lean
    ./scripts/check-avr-build-repeatability.sh full

# Build the deterministic single-target GitHub release package.
release-package:
    python3 ./scripts/package-avr-release.py

# Independently validate a generated release package directory.
release-package-validate package_dir:
    python3 ./scripts/validate-avr-release-package.py --package-dir "{{package_dir}}" --require-clean

# Build the complete release package twice and require byte-identical files.
release-package-repeatability:
    python3 ./scripts/check-avr-release-package-repeatability.py

# Prove malformed, incomplete, and corrupted release packages are rejected.
release-package-regression:
    python3 ./scripts/test-avr-release-package.py

# Verify a published GitHub release by fresh download and remote readback.
release-published-verify version:
    python3 ./scripts/verify-published-release.py --version "{{version}}"

# Validate every durable post-publication evidence record.
release-evidence-check:
    python3 ./scripts/validate-release-evidence.py

# Prove invalid or overstated release evidence is rejected.
release-evidence-regression:
    python3 ./scripts/test-release-evidence.py

# Scan the repository and history for secrets.
secrets:
    gitleaks detect --source "{{repo_root}}" --no-banner --redact

# Blocking local gate for repository and firmware changes.
check: doctor docs-check policy-check branch-workflow-regression kicad-regression release-evidence-check release-evidence-regression test avr-build avr-audio-builds

# Complete deterministic release-candidate gate; hardware validation remains separate.
release-preflight: check kicad-release-check secrets avr-repeatability release-package-repeatability release-package-regression

# Preview every non-KiCad path that the staging helper would add.
stage-preview:
    git diff --cached --quiet -- KiCad
    git add --dry-run -A -- . "{{kicad_exclusion}}"

# Stage all non-KiCad changes and run staged safety checks.
stage-non-kicad:
    git diff --cached --quiet -- KiCad
    git add -A -- . "{{kicad_exclusion}}"
    git diff --cached --quiet -- KiCad
    git diff --cached --check
    gitleaks git --staged --no-banner --redact
    git status --short

# Stage non-KiCad changes, commit them, and push the current upstream branch.
commit-push message: stage-non-kicad
    git commit -m {{quote(message)}}
    git push

# Rebuild the Rev 0.4 mechanical models, offline viewer and illustrated briefs.
enclosure-study:
    python3 Docs/enclosure-study/source/rebuild.py

# Check the 38 R2 STEP parts, isolated backup, native solids, meshes and installed fits.
step-check:
    #!/usr/bin/env bash
    set -euo pipefail
    if [[ -z "${FREECAD_PYTHON:-}" && -x /Applications/FreeCAD.app/Contents/Resources/bin/python ]]; then
        export PYTHONPATH="/Applications/FreeCAD.app/Contents/Resources/lib${PYTHONPATH:+:$PYTHONPATH}"
        FREECAD_PYTHON=/Applications/FreeCAD.app/Contents/Resources/bin/python
    fi
    "${FREECAD_PYTHON:-python3}" scripts/step_geometry/check.py
