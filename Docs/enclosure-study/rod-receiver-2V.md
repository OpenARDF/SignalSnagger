# SignalSnagger 80m rod receiver | Industrial design record 2V

[FreeCAD assembly](../../output/rod-receiver/2V/SignalSnagger-2V-Populated.FCStd) · [Slice specifications](../../output/rod-receiver/2V/SignalSnagger-2V-Slice-Specifications.pdf) · [Print sequence and study files](../../output/rod-receiver/README.md)

## Rain protection and drainage

The receiver is a serviceable PETG prototype for outdoor use. Rain performance remains untested.

### Why drain the case
A moving shaft, an open jack and removable joints all admit moisture. The Bourns PEC12R encoder carries an IP40 rating, which includes no water protection. The Switchcraft jack is unsealed. Retaining these affordable parts makes splash deflection, drainage and drying more practical than attempting an immersion seal. Drainage removes liquid when gravity permits. Humid air can still condense inside, and the holes can admit splash.

### Four outlets at the jack end
Assembly coordinates are in millimeters. X runs across the grip, +Y points toward the antenna and +Z faces the display. Viewed into the jack with the wheel uppermost, part 01 has the lower pair of Ø2.00 mm drains at Z -4.00 and part 02 has the upper pair at Z +6.20. Both pairs use X ±21.10. All four exit toward -Y. The 00 control WeepDiameter sets their common size. The case outline, mounting screws, PCB position and wheel outlet stay unchanged.

### Why four corners
An early location pointed toward C322 and C320. Moving to the corners improved drainage on a tilt. The diagonal pair in 2U still left one side of the board with only an uphill outlet. In 2V each side has a downhill exit for either direction of sideways tilt. Water need not cross the PCB edge or escape around the headphone plug. Two extra openings can also admit splash, so test with the receiver in use.

### Keep J301 open
Leave the bore and annular gap free of sealant and grease. The proposed masking plug, silicone ring, retaining recess and backing washer are retired concepts. Stop any case seam bead before the jack and drains. A Ø5.0 barrel in a Ø6.9 opening gives about 0.95 mm per side. Its face is recessed about 0.8 mm. Verify the plug seats fully and check both the socket and the cable for water after use.

### Keep splash out at the top
Retain the wheel skirts, integral printed guards and the 3.20 mm opening in the outer guard toward the jack. That opening empties the recess under the wheel. It cannot empty the PCB chamber. The inner guard stays continuous. Keep the shaft, its push travel and all outlets free of sealant. Evaluate a static bushing seal only if tests show a benefit without binding the wheel or loading its PCB anchors.

### Optional barriers
For wet use, try a small removable bead along the closed portions of the case seam, a continuous LCD adhesive border, grease in the battery-door channel and flexible tape over the sense buttons. Check release and service access. Test sealant adhesion on printed PETG first. No sealant formulation, waterproof rating or field reliability has been established.

## Enclosure and antenna construction

The printed version preserves the PolyCase grip and mounting pattern while integrating the rod compartment.

### From adapter to integrated enclosure
The mechanical references were Jerry Boyd's New-Rod-square-loop.FCStd and the PolyCase KT-70XXT0. The separate adapter would require a permanent connection to a stock case. Option 2 uses a single printed rear and a single front shared by the grip and antenna. The gap and intervening partition were removed. Round exposed edges on the antenna chamber, battery box and lid reduce sharp corners. The battery door remains independent.

### Upper joint and four fasteners
The two extra antenna screws were dropped to allow a 2.40 mm wall. The 100.6 mm hooked joint resists cover lift. The tongue and trough resist bowing away from the cover. Nominal hook clearance is 0.25 mm. With screws and wheel removed, hold the buttons outward 0.25 mm, engage the top at 30° and swing down by hand. Inspect the full width for binding. Use the four case screws only after the seam seats. Add the wheel last.

### Rod and shield without a partition
Two compliant nonconductive end caps support the Ø12.8 × 101 mm ferrite on bare ends. Flexible end bonds restrain it. The folded PET liner and open copper shield use the chamber floor and far wall for support. Preserve the shield gap so it cannot form a closed turn. The Ø14 × 48 mm winding is a trial envelope. It clears the copper by about 0.50 mm. The cap-to-liner gap can be about 0.06 mm. Check folds, winding peaks, adhesive buildup and movement.

### Curved steel tape
The separate clamp gives the screws flat seats. The hollow face of the blade faces the clamp. An 18 mm chord comes from Jerry's flat reference. The 1.50 mm rise and 0.20 mm thickness are assumptions, giving a 27.75 mm seat radius. The contact width is 16 mm. Measure the relaxed blade before printing. A previous 12.7 mm trial used a 1.00 mm rise. Rebuild the matched rear and clamp if the profile changes.

### Battery door and latch
Keep the 56 × 31 × 11 mm pack envelope and external box size. The single 29 mm latch has a 1.80 mm backing wall in place of two thin local seats. Start 1.80 mm toward the screw, then slide toward the latch. The last 1.30 mm takes up 0.20 mm of lift with zero designed preload. The 0.90 × 0.30 mm grease channel follows the rim inside the screw. Clear the slot roof and inspect the grease witness mark after cycling.

### Service and production limits
The trial pack clears its opening by 1.30 mm and the closed door by about 2.31 mm. Confirm actual pack, lead exits and strain relief. Check latch wear, printed insert pockets, screw engagement and warping before assuming repeatability. The early geometry and half-inch studies are comparison material. Use the matching 2V parts for this build.

## Controls and the hand grip

The Rev 0.4 layout sets both switch locations. Mechanical stops and return force still need bench checks.

### Captive sense buttons
Use the SW201 and SW202 locations on the Rev 0.4 board at KiCad X 107.00. In the enclosure the hole centers are Y 36.940 and Z 0.501. A Ø5.95 sliding barrel runs in a Ø6.35 opening. A Ø2.4 bump rises 0.50 for tactile location. An internal Ø8.0 flange in a Ø8.8 well prevents the button falling out. Install both from inside the front before fitting the board.

### Stop travel at the PCB edge
A Ø3.80 recess 0.15 deep receives the actuator. The surrounding rim transfers excess load to the board edge after roughly 0.31 mm of straight travel in the button study. Check electrical closure before the stop, off-center pressure, solder and burr clearance, and immediate release. The stop geometry remains provisional. Finger compliance and the switch spring alone do not establish a safe overload limit.

### Sidewall deflection and rain tape
Finger pressure flexed the earlier test case. Split internal stiffeners replace loose wedges, leaving 0.05 mm nominal clearance per board edge. A 0.50 mm higher rear lip over 26 mm near each button narrows the seam to 0.084 mm in CAD and about 0.10 after slicing. The minimum estimated guide clearance is 0.123 mm radially. Try low-tension electrical tape over clean dry buttons for rain. Check return with tape and after removing it.

### Wheel and splash guards
The Ø50.8 wheel reaches both grip edges and has 48 scallops. It fits the 25 mm D-shaft of SW203, PEC12R-4225F-S0024. The Ø6.08 socket has only 0.04 nominal radial allowance. Clean the socket and verify retention, rotation, press and release. The Ø10.30 cover bore allows evaluation of an M9 threaded alternative. The shorter 22.5 mm shaft requires the matching wheel and a separate height check.

### Rotation and push
The smooth Ø8.50 fixed nose leaves 0.90 mm radially at the bore. Two printed rings and two skirts shield the shaft with no separate splash collar. The earlier wheel study found 0.85 mm minimum moving clearance at rest and 0.59 mm at 0.80 mm push. Check tilted thumb pressure and the entire rotation with real parts. A rubbing seal could impede the push switch or increase turning force.

### What the hand studies established
The screen stayed visible in small, medium and large simulated grips. With the fingers fixed and the thumb on the front rim, estimated strokes were 16°, 26° and 33° respectively. At mid-rim they were 12°, 21° and 29°. A 24-detent wheel needs 15° per click. The small-hand result falls to 13° with extra reach reserve. Check both hands, gloves and wet grip in person. The studies estimated reach only.

## PCB, wiring and fit

The assembly contains 187 fitted PCB references. The six programming lands at P201 remain bare.

### Board and copper
The assembly uses a recovered Rev 0.4 layout. The model identifier `917fed24e289` is the start of the PCB file's SHA-256 digest. The full digest is `917fed24e2890b2d0eb447ca1b56ba0804786704a0d6086ef326e53f60fbb96a`. The board in the Development1 tree at `64be34f` differs. The assembly embeds the modeled board. Before substituting a different board, recheck the mounting holes, switch locations, jack, encoder, display, components and lead routes.

The 1.605 mm finished board includes 0.035 mm copper on each face. Revision 2T recessed the modeled pads flush to correct double counting. Board faces sit at Z -2.0237 and -0.4187. Four pairs of equally adjusted bosses give 1.625 mm in CAD and 1.640 mm in the supplied slice, leaving 0.020 and 0.035 mm respectively. Measure all four actual seats.

### Display and light pipes
The LCD face at Z 7.7453 is 0.8171 mm behind the inner window at Z 8.5624. The assembly uses the modeled 0.95 mm lens and 0.13 mm adhesive. The right light pipe is 0.70 mm from the estimated display socket. Confirm the socket stack and push on the window to check deflection. Preserve the lens border and check around both light pipes. This assembly identifies a Rev B lens. Confirm the actual lens before ordering.

### Jack swing
A round hole cleared the installed jack but caught its barrel when closing. The 2T cover removed two small corners inside the lip to create a 6.00 mm passage. The 2V toolpaths give 5.999 mm. The 30° swing check found about 0.50 mm per side in motion. Closed gaps are about 0.795 mm to the front and 0.964 mm to the rear. Keep the barrel and solder joints unloaded during assembly.

### Battery leads
The earlier bulge and enclosed route were removed. Both Ø2.0 leads pass through the shared opening. Guide the negative lead 0.60 mm rearward near Q101 and Q104 with two gentle bends. It clears them by 0.61 and 0.54 mm. The nearest rear boss is about 0.38 mm away. The positive lead clears C109 by 0.64 mm. The leads have 0.42 mm between them. Verify solder joints, lead movement and strain relief with the actual battery.

### Sense lead
The Ø1.2 wire runs from the blade through the battery bay, behind the pack in an accessible 2.4 × 2.0 mm groove. Use the separate centered Ø4.0 hole to reach J108. Keep it separate from the battery slot. Nominal gaps are 0.34 mm at the bend, 1.70 mm to the pack and 2.71 mm to C101. Inspect for pinch marks after removing and replacing the battery.

### Population and modeling limits
The clearance register covers 187 fitted, 21 optional and one alternate reference. J304, J909 and J910 would hit the rear. J304 also crosses the negative lead and J108 hardware conflicts with the sense wire. Leave these fittings out. T901 replaces T101 if chosen. Some sockets, J102, J104, RV101, T101 and X901 are approximate. Wires omit stripped ends and solder fillets. Model clearance cannot establish production tolerances.

## Verification and prototype trials

Use the 2V slice specifications and matched 3MF files. Printed fit and real drainage need physical checks.

### Lessons from the 2S handoff

The December 20, 2026 review package included the 2S FreeCAD assembly and two PDFs. Page 2 of the print guide referred to configured projects that were absent from the package. The recipient loaded an STL in PrusaSlicer 2.9.8. An STL carries geometry alone. [Opening a saved 3MF as a project](https://help.prusa3d.com/article/saving-projects-as-3mf_1773?product=mk3) restores the layout, settings and modifiers together.

| Observation | Finding for future deliveries |
| --- | --- |
| The rear measured 107.00 × 212.17 mm on a [250 × 210 mm MK3 bed](https://blog.prusa3d.com/how-to-print-maps-terrains-and-landscapes-on-a-3d-printer_29117/). PrusaSlicer reported an object outside the print area. | The long axis exceeded Y travel by 2.17 mm. A 45° turn in the bed plane reproduced the corrected 172.73 × 172.59 mm footprint at 100% scale. The error cleared before supports or brim were enabled. Keep the battery rim down and the long axis along X in the supplied project. No scaling or chassis redesign was needed. |
| The initial preview had supports off and no brim. The final slice used supports everywhere and a brim to reduce edge lift. | The screenshots show one explicit error and a successful slice. They do not establish a successful print. The modified MK3 0.15 mm Quality preset with 15% infill gave 111.59 g and 10 h 51 min for 2S. The screenshots do not give the final layer schedule or brim width. |
| An earlier printed cover section left a gap of about 2 mm with the threaded encoder installed. A contact mark located the interference at the bore lip. Relieving it let the cover seat and the wheel turn and click. | Check the installed bushing height and diameter as well as the encoder body. The [2V cover and wheel](#wheel-and-splash-guards) still need a fit test with the chosen shaft and bushing. |
| Photos of the older test board placed its sense switches roughly 15 mm closer to the jack than the openings in the earlier print. | Identify the board before judging the case. Keep the [Rev 0.4 switch locations](#captive-sense-buttons) for 2V and compare them with the physical board before printing a full set. |

The [2V rear project](../../output/rod-receiver/2V/Print/01-Integrated-rear.3mf) already places the 212.17 mm length along X. Its [MK3S slice](../../output/rod-receiver/2V/Print/Slice-results.csv) spans 229.23 × 128.48 mm including skirt, brim and supports. It uses a 0.20 mm first layer, 0.10 mm subsequent layers, 20% infill, a 5 mm brim and automatic supports everywhere at a 20° threshold. Preserve the two drain blockers on each shell and recheck all four [PCB seat gaps](#board-and-copper) after changing profiles. Follow the [enclosure print verification checklist](../../CODEX_WORKFLOW.md#enclosure-print-verification-checklist) before delivery.

### Preliminary MK3 comparison

The [2V MK3 study](../../output/rod-receiver/studies/2V-MK3-review/README.md) repeated the six MK3S jobs using the Original Prusa i3 MK3 preset and a 0.4 mm nozzle. PrusaSlicer 2.9.8 produced identical motion and extrusion commands with a different printer-model check. All four PCB seat gaps measured 1.640 mm in the slices. Support stayed out of the four drain bores. The [roadmap](ROADMAP.md) tracks printer identification, board and encoder fit, and physical trials. The MK3 package remains **design review only**.

### Rear chassis print orientation
The [rear support study](../../output/rod-receiver/studies/2V-rear-support/README.md) compares the specified print with flat Snug supports and two 25° alternatives. The flat 5 mm trial preserves the shell toolpaths and saves an estimated 13.41 g per rear. The [enclosure roadmap](ROADMAP.md) tracks the physical checks needed before changing the slice specifications.

### Sideways tilt comparison
Tilt-check.csv compares the 2U and 2V openings on each side of the PCB. At each bore-center Z, sample the inner wall across X at 0.01 mm spacing. At 15° of tilt, the uphill 2U opening sat about 10.42 mm above that section’s low point. At 30° it was about 20.3 mm high. At 10°, 15°, 20°, 30° and 45° either way, the downhill opening in each 2V pair spans the local low point.

### What the geometry can establish
With the antenna upright, the openings start about 0.04 mm above the low region in each section. At 5° of tilt, the downhill offset is at most 0.01 mm. These elevations do not predict water depth. Pitch, surface tension and printed texture affect flow. Projecting all four bores to Y -58 gives minimum gaps of 0.98 mm to the PCB and 1.24 mm to the screws. No fitted component obstructs the paths.

### CAD and print checks
The standalone shells match the complete assembly. The component checks found no overlap with the installed shells or three leads for the fitted parts. The cover swing cleared the 198 checked shapes with buttons withdrawn. All six meshes are manifold. Each case 3MF has two support blockers. Restore both if starting from its STL. Check the bore roofs for bridge sag. Finish to size only with empty shells.

### Conformal coating trial
A typical 0.025 to 0.075 mm acrylic film on each side can exceed the 0.035 mm total sliced play. Mask all eight PCB contact lands under the four boss pairs, the button stop edges, encoder, switches, jack, connector contacts, LCD sockets, adjustment points and P201 lands. Use a clean dry test board. Confirm coating compatibility, cure and coverage. Recheck antenna tuning, sensitivity, programming access and switch action afterward.

### Rain test before powered use
Use an empty housing with a dummy board and representative hardware. Put separate witness strips beside the shaft and stationary bushing, near J301, behind the LCD, under the pack and on both PCB faces. Apply light spray while turning and pressing the wheel and buttons. Test upright and tilted each way, with and without a plug. Observe each outlet separately. Record pooling, drying time and any ingress along wires. Check that the battery bay stays dry.

### Release criteria
Measure printed openings, switch travel, retention, rod support, latch wear and cable clearance on real samples. Check that all four drains pass water with the plug installed, the wheel and buttons return immediately, and the screw seats close without bowing the PCB. After complete drying, verify encoder counts and audio. If moisture persists, isolate the entry route and retest. This remains a prototype pending these checks.

## Supporting material

The 2V package contains SignalSnagger-2V-Populated.FCStd, the individual parts, the slice specifications, the six print projects, Tilt-check.csv, the component clearance register and the slicer estimates. Historical inputs include the 2B support study, the 2S grip and wheel studies, the recessed button and tape trials, the 2T fit review and the 2U diagonal drain trial. Only the 2V package defines this configuration.

- [Bourns encoder](https://www.bourns.com/docs/Product-Datasheets/PEC12R.pdf)
- [Switchcraft jack](https://www.switchcraft.com/3-5mm-smt-jack-narrow-body-2b-double-open-circuit-/35rasmt2bhsntrx/)
- [IEC ingress ratings](https://www.iec.ch/ip-ratings)
- [Electrolube HPA coating](https://electrolube.com/app/uploads/2019/11/HPA_abmnqn.pdf)
