# Codex Workflow

## Branch discipline

- Announce the current branch before editing. `Development1` is the only integration branch
  for firmware, software, FreeCAD, KiCad, simulations, tests and documentation.
  `main` is the fully passing release branch. The old `Development1-KiCad` branch
  is retired. Do not base new work on it.
- Start each focused `codex/<topic>` from a clean, synchronized `Development1`.
  Run `just branch-route-check` before work and again before merge. If the
  base advanced, merge the latest `origin/Development1` and repeat the checks.
- Leave commits, pushes and merges to the maintainer unless authorized.
  Use `just stage-preview` before `just stage-non-kicad` or `just commit-push`.
  Stage intended KiCad paths explicitly and check the full staged diff and secrets.
- `Development1` accepts merge commits through reviewed PRs to preserve topic
  ancestry. Never reset, rebase or force-push the integration branch.
  Follow [release and synchronization checks](RELEASE_WORKFLOW.md) for `main`.

## End of each session and weekday review

1. Run `just integration-status` at handoff and review the queue each workday.
   It needs GitHub CLI access. Check linked worktrees, stashes, branches outside
   the integration history, all open PR bases and high priority issues.
   Use `just integration-status --full` for ignored design file paths.
   Compare actual contents when a squash merge or archived experiment appears.
2. Before cleaning a workspace, put intended sources and handoff files in
   tracked project folders. Check ignored build outputs, temporary CAD studies
   and local snapshots for unique work. Review private details before staging.
   Verify the rod set with `(cd FreeCAD/rod-antenna && shasum -a 256 -c SHA256SUMS)`.
3. Open a focused PR to `Development1` the same session when authorized.
   Report local-only work explicitly. For unfinished work use a draft with
   a named blocker, next action and owner. Revisit stalled PRs the next workday.
4. Require `just check`, `just secrets`, a clean diff check, relevant design
   checks and review of the exact head. Run `just kicad-check` for hardware
   or simulation changes, plus `just receiver-sim` for receiver-path changes.
   Resolve review findings and merge approved work promptly. Never infer
   approval from age, an empty checks list or an open PR.
5. Fetch again and run `git merge-base --is-ancestor <reviewed-sha> origin/Development1`.
   Check the actual deliverables on GitHub before marking the work integrated
   or cleaning up its topic. Report any outstanding files or PRs at handoff.

## Warning policy

- Every known warning needs an open GitHub issue labeled **priority: high**.
  Include how to reproduce it, affected files, impact, count and a clean
  rerun as the acceptance criterion. Link it in the PR and prioritize cleanup.
  A ticket alone never authorizes a waiver.
- Errors, disconnected items, schematic differences and new warnings block
  integration. Only the [listed KiCad findings](KiCad/SignalSnagger/README.md)
  may remain on `Development1` temporarily. Remove resolved item IDs from
  [the exception list](scripts/kicad-warnings.json) in the fix PR. Never
  increase the list to pass checks. Close the issue after a clean rerun
  for that category. No warning exception applies to `main`.

## Hardware versioning

- Use the KiCad schematic as the source of truth for component values, BOM
  fields, footprint assignments, and net connectivity when updating the PCB.
- Increment the SignalSnagger hardware revision for each new design version
  that is committed and pushed. For a small change in the 0.4 family, increment
  the third field, for example from the archived 0.4 baseline to 0.4.1.
- The 0.4 family starts with the RF amplifier bias redesign from PWM control
  to a DAC and bias amplifier.
- Record the hardware revision in the root and hierarchical schematic title
  blocks and in the PCB title block for the corresponding layout. Track the
  firmware version independently.

## Build and verification

- Start with `just --list` and use repository recipes instead of reconstructing
  build commands.
- Add a failing host regression test before changing platform-neutral behavior.
- Run `just test` after each behavior slice and `just check` before handoff.
- Run `just avr-repeatability` for deterministic-build evidence, and
  `just release-preflight` for a release candidate.
- Treat all compiler, linter, documentation, policy, and build warnings as
  failures. Apply only the KiCad exception above.

## Enclosure print verification checklist

Use this checklist for each SignalSnagger enclosure handoff, including
revisions and printer changes. Copy it into the handoff notes and record
the results for the files the recipient will receive. Label incomplete
packages **design review only** and identify the outstanding checks.

- [ ] **Match the hardware.** Identify the enclosure revision, PCB revision
  and layout, sense switch positions, encoder bushing and shaft length.
  Check the wheel and cover against the actual parts. Flag any differences
  between the test hardware and the design.
- [ ] **Confirm the printer.** Record the printer model, nozzle diameter,
  usable build volume, sheet, filament and slicer version. Confirm the
  selected printer preset matches the recipient's machine.
- [ ] **Bundle the matching files.** Include the FreeCAD assembly, drawings,
  slice specifications and configured 3MF projects for every print job.
  Verify the actual attachments or download contents against the file list
  and quantities. Include the files referenced by the instructions and
  tell the recipient to open each 3MF as a project.
- [ ] **Reopen and slice each delivered 3MF.** Open it as a project in a
  fresh slicer session. Verify scale, bed face, orientation, first and
  subsequent layer heights, infill, brim, supports and local modifiers.
  Resolve slicer errors and unwaived warnings before handoff.
- [ ] **Check the complete print envelope.** Inspect the first layer and
  full preview. Check bed contact, lifting risks, unsupported spans and
  support removal. Confirm the part, skirt, brim and supports fit the bed
  and the complete job stays within the machine's travel limits.
- [ ] **Measure the sliced fit.** Check all PCB seat pairs against the board
  thickness, switch alignment, encoder clearance, mating seams, latch and
  drain openings. Record those results with the job estimates and list
  physical tests still pending. Repeat affected checks after changes.

See the [2S handoff findings](Docs/enclosure-study/rod-receiver-2V.md#lessons-from-the-2s-handoff)
and [enclosure roadmap](Docs/enclosure-study/ROADMAP.md) for the rod receiver.

## Firmware boundaries

- Put platform-neutral validation and state logic in small modules exercised by
  the host regression suite. Keep register and interrupt code in the AVR layer.
- Treat Microchip START output, `Config/`, `utils/`, generated makefiles,
  `SignalSnagger.cppproj`, and component metadata as generated or
  vendor-managed. Make only targeted edits and preserve license blocks.
- The orphaned LinkBus import was removed because it had no matching interface
  and was never part of the firmware build. Restore that feature only from
  history as a deliberate, tested implementation.
- The Si5351 quadrature configuration is an experimentally validated strategy,
  not a sequence derived from Si5351 documentation. Preserve its feedback
  divider, phase relationship, `P3` values, register-write order, and reset
  behavior unless focused regression tests and representative hardware
  measurements justify a change.
- Explain non-obvious ISR, concurrency, persistence, hardware, and register
  invariants in source comments. Avoid comments that only restate code.

## Release boundary

- Follow [RELEASE_WORKFLOW.md](RELEASE_WORKFLOW.md) for versions, release notes,
  clean-source requirements, deterministic builds, hardware evidence, tags,
  assets, and post-publication verification.
- Treat the workflow's ordered GitHub release sequence as mandatory. Do not
  omit fresh-download verification or post-tag evidence, and never move a
  published tag to include later evidence.
- Use `just release-published-verify X.Y.Z` after publication and `just
  release-evidence-check` before integrating the evidence record.
- SignalSnagger has one AVR128DA48 target and no checked-in SignalSlinger-style
  bootloader/update bundle. Do not claim dual-target, bootloader,
  interrupted-update, or recovery evidence that does not exist.
