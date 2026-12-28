# Modular rod housing comparison

**Layout B is the leading candidate.** Review the printed parts before choosing the joint or replacing the [integrated 2W reference](../README.md). Layout A keeps the battery box on the grip. Layout B lets the grip, battery box and antenna housing sit separately on the print bed.

- [Study drawings and matched comparison](SignalSnagger-2W-Modular-Antenna-Comparison.pdf) cover the grip, battery box, cover, antenna lid and encoder splash collar.
- [PrusaSlicer estimates](SignalSnagger-2W-Slice-Estimates.csv) include the individual jobs and the 80, 101 and 140 mm rod trials. For the 101 mm trial, support estimates fell from 62.94 g for integrated 2W to 2.00 g for B before adding joints. The estimates exclude unchanged accessories.

The comparison records the temporary A and B models. No editable modular assembly or production joint is included.

## Review Robert's printed parts

Download the [three-page inspection checklist](SignalSnagger-2W-Robert-Parts-Review.pdf) to print or fill in locally. Save a copy for each set. Robert's V1 is the original integrated 2W print. His V2 separates the battery box but keeps the rod housing on the grip. It can show how the separate box prints and fits. The proposed joint between the rod housing and grip still needs its own test.

- [ ] **With Robert, page 1.** Compare finish, warping, closure and battery lid draw-down. Record trimming, reprints and hands-on time per usable set. Photograph defects with a scale before cleanup.
- [ ] **Empty V2 shells, page 2.** Inspect the locked pins and measure the cavity at both ends. Use a soft dummy and stop at first contact. Leave the ferrite and shield out and never use screw pressure to close a gap.
- [ ] **At the bench, page 3.** Check the board seats, switch closure and return, wheel, battery leads, sense wire, jack and drains with matching hardware. Mark missing checks as untested. Record the results and layout choice in the [enclosure roadmap](../../../../Docs/enclosure-study/ROADMAP.md).

## V2 antenna clearance

**The raised floor leaves too little room for the original soft end caps even away from the pins.** Moving the pins alone would leave this conflict. These are CAD predictions pending measurements of the printed parts.

The comparison aligns Robert's V2 STEP assembly with the [populated 2W model](../SignalSnagger-2W-Dual-Lock.FCStd) using the unchanged battery lid and tape clamp. The section follows the 101 mm rod axis at Y = 80.204 mm in 2W coordinates. The letters match the inspection map on page 2.

| Area | CAD finding | What to check |
| --- | --- | --- |
| A · Cap pins nearest the tape | The floor-to-head gap is 13.72 mm for a 14.00 mm trial winding, a 0.28 mm shortfall. | Check both heads and the highest point of the insulated winding. |
| B · Outer battery box pins | Both pins and their raised mounts intrude into the space for the rod, PET liner and open copper shield. | Inspect both pads and pin tips for contact along the shield path. |
| C · Both rod ends | At X = ±46 mm the floor rises from Z = −8.567 to −6.500 mm. The ceiling stays at Z = 10.319 mm. This 2.07 mm rise leaves 16.82 mm for a 17.60 mm uncompressed cap. | Measure both ends. The nominal shortfall is **0.78 mm before the liner and foil**. Check the actual cap height and folded material thickness. |

For either layout, verify the full rod assembly with the liner, open shield and end supports in place in CAD before printing a revised housing. Keep the joint and its fasteners clear of that space. Do not assume the soft caps will absorb the shortfall.
