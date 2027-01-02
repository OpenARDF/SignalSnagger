# SignalSnagger Release Workflow

## Branch and version policy

- `Development1` collects firmware, software, tests, FreeCAD, KiCad, receiver
  simulations, documentation and release work. Use short-lived topics and
  [the daily integration routine](CODEX_WORKFLOW.md). Preserve ancestry with
  merge commits into `Development1`.
- `main` is the fully passing release branch. Promote the complete reviewed
  `Development1` candidate through a single squash or rebase PR for linear
  history. Run `just collector-preflight` on clean, synchronized `Development1`
  and require the full release gate and applicable hardware evidence before
  merging. Both gates require zero KiCad warnings.
- After promotion, create a sync topic from the exact `origin/Development1`
  tip, merge the fetched `origin/main` with `--no-ff`, and run
  `just collector-sync-check`. Merge that reviewed PR with a merge commit
  before starting the next topic. Preserve both exact parents.
- The legacy deployed version string `0.38` is retained while reproducing the
  baseline. New stable versions use `x.y.z`; test builds append letters, such as
  `0.38.1a`, `0.38.1b`, through `0.38.1z`, then `0.38.1aa`.
- Versions whose major field is `0` are development releases, including plain
  numeric versions such as `0.38.1`. They use the risk-based hardware policy
  below rather than the comprehensive `1.0.0`-and-later qualification policy.
- A normal deployment increments the patch field. Starting a new numeric base
  resets the test suffix to `a`; a full release removes the suffix.
- `Software/AVR128DA48/SignalSnagger/defs.h` is the canonical version source.
  Do not tag or publish a release whose visible version differs from its tag or
  asset names.

## Common release gate

1. Begin from a clean, synchronized `Development1` and announce the branch.
2. Review the complete hardware and software diff and all warning issues.
3. Complete versioned notes at `release-notes/vX.Y.Z.md`, separating user-visible
   changes from stability/reliability work.
4. Run `just release-preflight`.
5. Require byte-identical repeated ELF and HEX builds, zero warnings,
   and expected flash/RAM size.
6. Whenever a target is programmed, back up flash, EEPROM, fuses, lock bits,
   and user row. For AVR128DA48 UPDI programming, prefer a device-supported
   isolated flash erase. Never assume that writing an Intel HEX file erases
   flash, and prove by readback that EEPROM and configuration memories are
   unchanged.
7. Freeze the exact clean source commit used for the qualified build.

### Pending before the next firmware release

- [ ] Before promoting `Development1` to `main`, complete the
  [Si5351 bench checks](FIRMWARE_SAFETY.md#receiver-clock-boundary) for
  [PR #95](https://github.com/OpenARDF/SignalSnagger/pull/95) on the prototype,
  lean and full assemblies. The simulated I²C tests passed. Physical CLK0/CLK1
  frequency and quadrature, fault recovery and retained settings still need
  verification. Record the firmware revision and results for each assembly in
  the release notes, then close the [roadmap item](Docs/feature-roadmap.md#near-term).

## Pre-1.0 development releases

- Use a risk-based hardware test plan for every `0.x.y` development release.
  Firmware changes require at least a representative-device boot/version check
  and focused testing of the hardware behavior directly affected by the change.
- Treat changes to the Si5351 quadrature strategy, power sequencing, EEPROM or
  configuration persistence, clocks, interrupts, peripheral drivers, and
  programming workflow as high-risk. Test each affected path on hardware before
  release; a test suffix does not reduce this requirement.
- Perform the remaining applicable smoke checks in `FIRMWARE_SAFETY.md` when
  practical. Scoped omissions are normal for development releases and do not
  require an exceptional-release process, but the reviewed release notes must
  list each omitted check and its reason so the release owner knowingly accepts
  it.
- Do not waive all hardware validation for a firmware-bearing development
  release. Documentation-only or workflow-only releases do not require device
  testing when they cannot alter the built artifact.
- An unsuffixed pre-1.0 release may inherit hardware evidence from its
  immediately preceding suffixed candidate when the only changed firmware input
  is the canonical version string. The final artifact must pass the common gate,
  its embedded version must be verified statically, and the release notes must
  identify both the inherited evidence and final-image checks not performed.
  Any other firmware-input change invalidates this promotion exception.
- Keep passed, failed, and not-performed checks distinct. A skipped or waived
  check must never be reported as passed.

## 1.0.0 and later releases

- Complete the full applicable hardware smoke test in `FIRMWARE_SAFETY.md` on
  representative hardware, including tuning, sensitivity, gain, display,
  controls, LED behavior, Si5351 quadrature reception, the headphone-removal
  60-second countdown, power-down, and restart.
- A hardware-test omission is exceptional and requires an explicit,
  user-approved waiver recorded in the release notes with its reason and risk.
- Keep passed, failed, and waived checks distinct; never present a waived check
  as passing evidence.

## Mandatory GitHub release sequence

Every SignalSnagger GitHub release must complete this sequence in order. A
successful upload alone is not a completed release.

1. Prepare the unsuffixed version, release notes, and any release-workflow
   changes on focused branches based on `Development1`. Run the applicable
   gates and integrate those topics into `Development1`.
2. Run `just collector-preflight Development1`, review the complete cumulative
   diff, and promote `Development1` to `main` through one pull request once
   the common release gate passes. Synchronize a clean `main` after the merge.
3. On that exact clean `main` commit, run `just release-preflight`, then `just
   release-package`. Run `just release-package-validate
   build/release-packages/SignalSnagger-X.Y.Z` and require the release-info JSON
   to name `HEAD` with `sourceTreeDirty` set to `false`.
4. Confirm that the firmware checksum, full-flash checksum, embedded version,
   flash/RAM budgets, hardware evidence, and all not-performed or waived checks
   agree with the reviewed release notes.
5. After explicit authorization, create and push an annotated `vX.Y.Z` tag at
   that exact release commit. A published tag is immutable and must never be
   moved to include evidence or later documentation.
6. Create a non-draft, non-prerelease GitHub release named `SignalSnagger
   vX.Y.Z`. Use `release-notes/vX.Y.Z.md` verbatim as its body and publish
   exactly two public assets:
   - `SignalSnagger-vX.Y.Z.hex`
   - `SignalSnagger-vX.Y.Z-Release-Files.zip`
7. Run `just release-published-verify X.Y.Z`. This must freshly download both
   assets, verify GitHub's asset metadata and SHA-256 digests, compare the
   standalone HEX with the ZIP member, validate the ZIP's exact members and
   clean-source metadata, confirm the annotated tag target, compare the release
   body byte-for-byte, and verify the embedded version.
8. Synchronize `Development1` with the exact release commit as described above.
   Add `release-evidence/vX.Y.Z.json` on a new topic branch based on
   `Development1`, run `just check`, and integrate it into `Development1`.
   Because publication evidence cannot exist before the release, promote this
   evidence afterward in a separate evidence-only pull request to `main`; this
   is the explicit exception to the single pre-release promotion pull request.
   Leave the release tag fixed at the earlier release commit. Run `just
   release-published-verify X.Y.Z` again from synchronized `main`, then
   synchronize `Development1` through an ancestry-preserving merge PR
   and delete safely integrated topic branches.

SignalSnagger publishes one AVR128DA48 firmware image. The ZIP contains that
same firmware HEX plus release-info JSON, SHA-256 checksums, and a README. It
does not contain SignalSlinger bootloader, updater, first-install, provisioning,
or second-hardware-variant files that SignalSnagger cannot use.

## Post-publication evidence

Post-publication evidence is mandatory. Each `release-evidence/vX.Y.Z.json`
record must identify the immutable tag and peeled commit, GitHub release URL and
publication time, checked release-notes digest, both public asset names, sizes,
and SHA-256 digests, and the fresh-download verification results.

Evidence must keep passed, failed, waived, inherited, and not-performed checks
distinct. In particular, `exactReleaseImageProgrammedOnHardware` must remain
`false` when hardware testing used an immediately preceding suffixed candidate;
the accompanying `hardwareEvidence` text must identify that inheritance. Run
`just release-evidence-check` to validate all checked records and `just
release-evidence-regression` to confirm that invalid or overstated evidence is
rejected.

## Intentional differences from SignalSlinger

SignalSnagger has one firmware target and no resident bootloader, serial
updater, fuse-provisioning workflow, or multiple hardware images. Those
SignalSlinger gates apply only if the capabilities are introduced and tested.
