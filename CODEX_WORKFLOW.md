# Codex Workflow

## Branch discipline

- Announce the current branch before editing.
- `main` is the deployed, release-ready branch. Development work reaches it
  only through a reviewed collector promotion pull request.
- `Development1` is the firmware and software integration branch. Create
  focused firmware, test, documentation, and general workflow topic branches
  from a clean, synchronized `Development1`, and return them there after their
  applicable gates pass.
- `Development1-KiCad` is the separate KiCad and receiver-simulation
  integration branch. Create schematic, PCB, footprint, symbol, and SPICE-model
  topics from that branch and never merge pending KiCad work into
  `Development1` merely to simplify promotion.
- Start implementation on a focused `codex/<topic>` branch from a clean,
  synchronized collector branch unless the user explicitly requests otherwise.
- Use `just branch-route-check Development1` or `just branch-route-check
  Development1-KiCad` before topic work. Before promotion, use `just
  collector-preflight <collector>` on the collector itself; the KiCad collector
  preflight also runs the repository's `spice-check` gate.
- Leave changes uncommitted and unpushed unless the user explicitly authorizes
  those actions. Use reviewed pull requests for normal topic integration.
- Collect all approved firmware/software topics in `Development1`, then use one
  cumulative `Development1` pull request to promote that set to `main`. Collect
  KiCad/simulation topics in `Development1-KiCad` and promote them through a
  separate pull request. Do not combine the two pending change sets.
- `main` accepts squash or rebase pull requests and keeps a linear release
  history. Collectors accept merge commits only: their integration history must
  preserve topic ancestry and the exact `main` baseline instead of reproducing
  equivalent file content under unrelated commits.
- After either collector is promoted, fetch `origin`, create a focused sync
  topic from each exact remote collector tip, and merge exact `origin/main`
  into it with `--no-ff`. Run `just collector-sync-check <collector>`, then
  merge the sync pull request with a merge commit. Do not rebase, squash, reset,
  or force-push collectors. Finish both synchronizations before starting
  another topic so their common baseline stays current.
- Keep unrelated KiCad changes outside firmware commits. Use `just
  stage-preview` before `just stage-non-kicad` or `just commit-push`.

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
  failures unless a narrow waiver is documented.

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
