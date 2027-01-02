# SignalSnagger feature roadmap

## Near term

- [ ] Bench-test [Si5351 fault recovery](../FIRMWARE_SAFETY.md#receiver-clock-boundary)
  on prototype, lean and full assemblies before release. Check the LCD, LED,
  encoder retry, retained settings and CLK0/CLK1 phase across the 80m band.
- Add an independent enabled state for each memory location so a memory can be
  excluded from the operating-screen memory rotation without clearing its
  stored frequency or name.
- Add automatic memory sorting that orders populated memory locations by
  frequency and moves all unused memory locations to the high-numbered end of
  the memory range. Keep each frequency, name, and enabled state together while
  sorting.
