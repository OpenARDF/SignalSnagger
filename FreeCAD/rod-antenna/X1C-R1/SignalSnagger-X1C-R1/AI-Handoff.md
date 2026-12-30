# SignalSnagger · 80m rod receiver · engineering handoff R1

**Status — Design review only.** This is a self-contained brief for Robert and a second reviewer such as Claude. The immediate task is an X1 Carbon fit trial. The full receiver awaits the results. R1 identifies this print package, not a PCB revision. The starting point is the populated 7½-inch Layout B receiver with the flat rear, separate antenna lid, closed skirt and integral front cup. This review produced section cuts and print projects. The source receiver geometry remains unchanged.

## Request to the reviewer

Review this arrangement against the requirements below. Start with the latch ramp and the encoder. For each finding, give the affected part IDs, physical symptom, evidence, smallest useful experiment and a pass or stop criterion. Separate CAD geometry, sliced predictions, earlier V2 observations and new measurements. If you have only this text, say which checks require the files or hardware. Report uncertainties and conflicting evidence. Keep the reference intact. Propose changes separately with dimensions and explain any effect on neighboring fits, print orientation, serviceability or water paths.

## Which data to trust

- Primary assembly in 10-Reference-only is SignalSnagger-7p5in-Threaded-Cup.FCStd. FreeCAD 26.3, 00 Inspection → Explode = 0 for measurements and up to 100 for identification. The rod length control changes the insert in a fixed shell. Use a matched new rear and lid to change shell width. Internal model numbers and bench job IDs are separate. Use the filenames in Print-register.csv to locate the parts.
- SignalSnagger-7p5in-Smooth-Cup.FCStd shows the smooth encoder option. SignalSnagger-Cup-Fit-Sample.FCStd shows the common local stack and removable locator. Installed-PETG-T.step shows only the 19 installed rigid prints together for Fusion. These files are reference assemblies. Never send the assembly to the printer.
- Individual STEP files use millimetres and the intended bed face down, independently centered. They have lost their relative assembly positions by design. A matching 3MF contains each meshed part with the saved process. START-Track-pair.3mf combines A01 and A02. Use those singles only for reprints. The internal .stl object names describe embedded meshes. Nothing external is required. For this package use the supplied X1C projects even if a legacy FreeCAD property mentions MK3S.
- The paired samples and first-layer drawings are in START-HERE.html and Plates.html. Verification.md records methods, limitations and settings. Print-register.csv contains all projects, orientations, quantities, estimates and cut coordinates. Bench-results.csv is blank for actual measurements. A print is only physically verified after a successful test.

## Operating requirements and why the design changed

### 1. Structure, grip and antenna

The handheld receiver must tolerate a running grip without a creaking seam, let the operator reach the wheel and opposite sense buttons, and preserve the PolyCase KT-70-derived board and screw locations. Keep the front display, LEDs and wheel visible and usable together. The control board is Rev 0.4, finished thickness 1.605 mm including copper. The programming header remains unpopulated. An older board can put switches roughly 15 mm away from these openings. Check the physical board before judging fit.

The original integrated shell needed extensive printing support. Robert’s V2 prints showed much better surface finish, solid pin joints and little noticeable warp. The extra assembly work seemed acceptable. The V2 comparison also showed a 2.07 mm raised floor at the rod ends, an uncompressed end-cap shortfall of 0.78 mm even before liner and foil, and two lid pin heads overlapping the trial winding by 0.28 mm. Those observations apply to V2. Preserve its clean print faces and fastener principle while restoring space.

C01 combines the rear grip, antenna chamber and sense mast in a single print with a common flat back. No rear rectangular opening, loose grip pins or glued-on antenna housing. The battery module moved back 2.20 mm. Use this matching B01 with deeper outer seats. The earlier B8 box is incompatible. The design evolved beyond the earlier detachable antenna-module study.

C02 prints separately, outside down. Engage the upper hook, swing the lid shut, then lower C03 straight over its hidden 41 mm tongue. Four existing #4-24 × 5/8 inch case screws through the rear retain the front and trap the tongue. Lift the front first when opening. No exposed antenna cover fasteners. The full-width lid still requires checks for end lift, twist, bow and water entry. The grip lands extend the narrow joint near the sense buttons, about 0.084 mm in CAD. At the skirt, two 1.08 mm lands meet with nominal zero separation, a 1.5494 mm lap and 0.15 mm lateral relief. Do not close the jack or drains.

The compact maximum is a 190.50 × 12.70 mm Amidon type 61 rod. The shell is 203 mm outside, 200 mm inside with 18.886 mm floor-to-lid depth on the rod axis. Keep the extra 1 mm of interior length even for shorter versions. The present rule is design rod length + 9.50 mm inside, leaving 4.75 mm each end before caps and foam. Shorter rods need matching winding, saddle and spacer checks. The trial winding envelope is Ø14 mm. Support the wound rod and open copper shield with the formed PET liner, compliant saddles, end caps and axial foam. Avoid a rigid separating wall, a shorted turn in the shield or any point load on ferrite. Trim soft parts to actual measurements. The 198 mm liner and 197.4 mm open shield stay clear of pin tips. Confirm fit first with a soft dummy.

Use C05 with the bowed steel measuring tape and the curved mast. The model uses an 18 mm wide trial blade. Measure real width, crown and hole positions. Do not assume a flat strip or flatten the blade with the flat screw seats. Two M3 × 10 screws and matching bushings are modeled. The sense lead enters the battery space, follows the back and uses its own exit into the PCB bay. Keep the power leads clear of the latch, cover edges and components. Validate routing with real insulated wire and strain relief.

### 2. Serviceable battery

Four recessed split pins and four locking strips adapted from Robert’s design replace glued dowels and projecting hardware. A08 and A09 are common to all four locations. Outer tips are 0.433 mm below the rod floor on the nominal model. Mast orientation differs by 90 degrees. Test one outer pair in A10/A11 and the mast in A21/A22 before using four fresh pairs. Insert pins from the empty battery side, check the shoulders have seated, then fit the keys. Verify the parts can flex during insertion, survive vibration and resist withdrawal. No adhesive is intended for these joints.

B01, B02 and B03 retain both door ends without a screw. A long tapered hook and two short hooks carry lift loads. Sliding the lid home draws it down roughly 0.20 mm. A rectangular opening, concealed locking pockets and a stepped captive button replace the older screw, separate glued guide and experimental molded spring. A replaceable stainless compression spring avoids relying on sustained PETG preload. The working spring target is 304 stainless, Ø3 mm OD, 10 mm free length, Ø0.30 wire, about 0.50 N/mm and at most USD 1 each. Confirm the supplier, rate, cost and magnetic effect. No spring is included.

Spring length is 9.50 seated and 8.30 fully pressed. Nominal locked reverse travel is 0.25. Press the pad flush through 1.20, slide the door 1.80 toward the button, release and lift. Check wear, accidental opening, preload, return, grease imprint and warm-storage creep. Use an empty bay then a dummy 56 × 31 × 11 mm pack with representative leads before fitting a real pack. Check the cell can be removed. Check the lid on a loose battery box before attaching that box to the receiver.

### 3. Controls, splash protection and drainage

Maintain the four matched opposing boss pairs. They were adjusted equally at each location to give a 1.625 mm design gap. The reference slices predict 1.600 mm at all four positions. Compare with measured stock at each seat. Keep coatings and glue off the seats, board edge stops and control contacts. No assumed compliance or screw torque may substitute for a flat board and free controls.

SW201 left and SW202 right use the higher Rev 0.4 locations. Model Y 36.940, Z 0.501, viewed from the front with antenna up. Near-flush Ø5.95 PETG barrels, tactile bumps, internal Ø8 retaining flanges, Ø6.35 guides and local wall ribs replace loose wedges. The Ø3.80 × 0.15 recess centers the switch actuator. Its surrounding rim should reach the board edge just after closure. Straight CAD motion reaches that edge at about 0.30–0.31. The 0.20 first layer may effectively deepen the recess to 0.20. Check continuity before the hard stop, rocking under grip loads and immediate return under the switch’s own weak spring. Try low-tension protective tape only after dry testing. These stops are provisional.

Keep the stationary encoder cup in the front panel. It transfers the nut load to the threaded shoulder and avoids a second structural joint at the encoder. A separate double-wall guard A05 needs no pin holes through the panel. The earlier bridge and extra holes raised concerns about press travel and water paths. The guard-as-cup experiment was set aside. A06 is a removable centering arbor. Point the 3.20 outlet down toward the jack. A blind annular channel at radius 11.50 is 1.20 wide at the face and 0.49 deep with a narrow 0.16 root. The root may round over in printing. Keep the alignment and sealant function, a 0.10 nominal bond allowance and clear outlets. Determine adhesive compatibility on scrap before bonding.

The common cup has a Ø9.90 bore, Ø17.80 recess 3.20 deep and 2.102 floor. A03/C03 use removable local support with the exterior down. A04/C04 keep the same cup and add only a 0.20 sacrificial web. They require a separate bridge trial and careful opening to Ø9.90. Never run the plain bore unsupported. The wheel diameter was reduced from 50.8 to 46.8 for this iteration. Preserve the stepped grip, underside water path and full push travel.

| SW203 trial | T, primary | S, alternate |
| --- | --- | --- |
| Encoder reference | PEC12R-3222F-S0024 | PEC12R-4225F-S0024 |
| Shaft and wheel | 22.5 mm D, A07 | 25 mm D, D01 |
| Bushing | M9 × 0.75, 7 mm modeled thread | Ø8.5 smooth nose |
| Shoulder height above PCB | 6.75 assumed, measure actual | 6.10 modeled, 0.65 gap |
| Retention | Ø14 × 9.3 × 0.50 washer and M9 nut, 12 across flats × 2.50 | No washer or nut |

The threaded model uses a reported 6.75 mm shoulder. Earlier drawing review gave 6.60 mm nominal. The slice suggests approximately 6.72 mm available. Measure the installed unit, D flat, shaft depth and bushing before drawing conclusions. If low, investigate a measured annular spacer. If high, correct the seat before tightening. The trial tool envelope is Ø17 mm and the thread projection past the nut is 1.90 mm. Seat the shells first. Remove the wheel and nut before separating them. Confirm free rotation, switch closure and return at several angles with center and rim presses. A 0.80 mm CAD press leaves roughly 0.50 mm between wheel and guard.

The receiver manages splash and condensation. There is no waterproof rating. The shaft and unsealed headphone interface remain potential water paths. The lower skirt shelters the jack and four nominal Ø2 mm drains, one per bottom corner on both sides of the PCB. Keep all four open even with a plug fitted and when tilted. Evaluate a removable seam bead, LCD perimeter bond, grease in the battery lid channel and tape over the buttons after dry validation. Test with paper witnesses in an empty housing, then allow complete drying. Keep liquids away from electronics and the cell. Conformal coating is a separate electronics decision.

### 4. Optional compass

D02–D04 are a separate held study. A flat rimless platform below the display carries different compass sizes on hook-and-loop. It must sit horizontal with a normal grip, preserve display and LED sight lines, lock positively open and closed and resist running vibration. Remove a thick compass for folding. Vary Dual Lock area at the receiver/backplate to tune breakaway force before risking the receiver. Keep hinge hardware nonmagnetic. Confirm deflection with realistic receiver current, the steel tape, battery spring and wires. Verify folded clearance to the current guard, press wheel and display, latch fatigue, release force and fall behavior before field use. The modeled hinge, pins, spring, adhesive pads and compass are illustrative where not identified as separate prints.

## Test order and response

1. START only. Check the long 29 mm track and hook on two 34 mm sections. Preserve the 0.70 mm line and 15 mm/s outer-wall trial. Record ten dry cycles and photos of the ramps before cleanup.
2. A03, A05–A07 for the cup and wheel. A08–A11 and A21–A22 for the two fastener depths. A16–A20 and A23–A24 for boss, skirt, hook and rod depth. A12–A14 left, A25/A26 with A15 right for the buttons. C05 is a small blade trial. Run independent tests as hardware and time permit.
3. B01–B03 only after the long track passes. Use B03’s 0.10 mm layers after the 0.20 first layer. Other projects use 0.08 after 0.20. Reference printer is Bambu X1 Carbon, 0.4 nozzle, Bambu PETG Basic, textured PEI, Studio 2.9.2.65. Retain four walls, six top and bottom, 30% grid, zero brim or raft. Re-preview any change. No machine code is supplied.
4. Hold C01/C02/C03 pending review of the above results. A04, C04 and D01 are alternatives. Keep D02–D04 out of the initial request. No production run.
5. Return the actual 3MF, measured dimensions, settings changes, photos before correction, failed layer or first contact, pass/fail and untested items. After assembly, verify RF tuning, null direction, noise and sensitivity with actual leads, spring and fasteners. Verify handling and magnetic effects on the optional compass separately.

