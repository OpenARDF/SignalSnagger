# Layout B · design studies and rod lengths

Use [R1](../../X1C-R1/README.md) for the current X1 Carbon fit trials. This directory records design alternatives and the complete family of integral-cup drawings. Download HTML files before opening them locally. The historical projects have different plates, part numbers or mating surfaces.

## Closed skirt and front encoder cup

The [interactive section](Cup-and-skirt/SignalSnagger-Cup-Review.html) shows both wheels through the push stroke. Use the [fit sample](Cup-and-skirt/SignalSnagger-Cup-Fit-Sample.FCStd) to inspect the removable guard locator. The [eight STEP studies](Cup-and-skirt/Fit-parts/) use assembly coordinates and the numbering in the [study notes](Cup-and-skirt/Read-me.txt). The R1 print register uses separate job IDs and bed orientations.

| Design rod | Inside / outside width | Threaded T · 22.5 mm shaft | Smooth S · 25 mm shaft |
| --- | --- | --- | --- |
| 4 in · 101.6 mm | 111.1 / 114.1 mm | [FreeCAD](Cup-and-skirt/SignalSnagger-4in-Threaded-Cup.FCStd) | [FreeCAD](Cup-and-skirt/SignalSnagger-4in-Smooth-Cup.FCStd) |
| 6 in · 152.4 mm | 161.9 / 164.9 mm | [FreeCAD](Cup-and-skirt/SignalSnagger-6in-Threaded-Cup.FCStd) | [FreeCAD](Cup-and-skirt/SignalSnagger-6in-Smooth-Cup.FCStd) |
| 7½ in · 190.5 mm | 200.0 / 203.0 mm | [FreeCAD](Cup-and-skirt/SignalSnagger-7p5in-Threaded-Cup.FCStd) | [FreeCAD](Cup-and-skirt/SignalSnagger-7p5in-Smooth-Cup.FCStd) |

Internal width is design rod length plus 9.50 mm, including the extra 0.50 mm at each end. Match the rear, antenna lid, shield and liner to the length. Changing **Rod Length** in the inspection control only changes the insert in the selected shell. Set **Explode** to zero for measurements. The two 7½-inch models and cup sample match the R1 files byte for byte. Only that size is in Robert’s package.

## Backup only · Front encoder funnel

The [backup drawings and slice comparison](Funnel-backup/README.md) cover all three rod lengths with both encoders. The front carries the taper. A [separate ring under the washer](Funnel-backup/SignalSnagger-Funnel-Threaded-Section.FCStd) restores the flat seat for T. S omits the ring. Both use a [shortened alignment tool](Funnel-backup/SignalSnagger-Funnel-Locator.FCStd). This option is on hold outside the R1 print plan.

## Why the joints changed

These studies supplement the [B1–B8 assembly, fit and slice records](../../2W/modular-antenna/README.md).

| Design question | Earlier drawings | Decision |
| --- | --- | --- |
| How can the battery door release without a screw? | [B2 movement](b2-battery-lid.html) · [B3 PETG spring](b3-integral-spring.html) · [B4 fingertip and support access](b4-fingertip-and-wells.html) · [B6 lid comparison](B6-lid-comparison.png) | A separate stainless spring returns a captive stepped button. B7 conceals the stops behind a rectangular opening. Test free play, release and wear on R1. |
| How should the box attach? | [B5 joint](SignalSnagger-B5-Battery-Joint-Study.FCStd) and [view](SignalSnagger-B5-Battery-Joint.png) · [recessed pins](SignalSnagger-B5-Recessed-Split-Pins.FCStd) and [view](SignalSnagger-B5-Recessed-Split-Pins.png) · [internal seats](SignalSnagger-B5-Internal-Pin-Study.FCStd) and [view](SignalSnagger-B5-Internal-Pin-Study.png) | Retain Robert’s split pin and key principle. Recess the catches and keep the liner path clear. R1 changes the seat depth again for the flat rear. |
| Does the grip need a pinned joint? | [B7 proposal](B7-antenna-joint-study.png) · [detail](SignalSnagger-B7-Grip-Joint-Detail.FCStd) · [preview](SignalSnagger-B7-Grip-Joint-Preview.FCStd) · [installed positions](SignalSnagger-B7-Complete-Receiver-Pin-Locations.FCStd) · [map](SignalSnagger-B7-Fastener-Map.png) · [shoulder sections](SignalSnagger-B7-Shoulder-Views.png) | Printing the rear grip and chamber together removed the joint and its fastening and sealing steps. |
| Should the front and antenna lid still print together? | [B8 one-piece front](SignalSnagger-B8-One-Piece-Front-Study.FCStd) · [shoulders](B8-Shoulders.png) · [flat rear and split lid study](SignalSnagger-Flat-Rear-Study.zip) | The separate lid allows flatter bed faces. The front traps the lid tongue after the upper hook has engaged. |
| Can the track, guard and shells print cleanly? | [MK3S battery trials](SignalSnagger-Battery-box-MK3S-study.zip) · [guard alignment study](SignalSnagger-Guard-Study.zip) · [pre-cup X1C preview](SignalSnagger-X1C-Support-Check.html) | The front cup changed the support requirement. Use the [R1 verification results](../../X1C-R1/SignalSnagger-X1C-R1/Verification.md) for Robert’s projects. Keep the earlier Prusa settings with their respective parts. |
| Would moving the cup into the guard eliminate support? | [Tapered joint test](SignalSnagger-Tapered-Guard-Test.zip) · [section](Cup-guard-section.png) | Retain the structural cup in the front to carry the washer load. The tapered guard requires a different opening. Test local support first, then the optional removable web if needed. |
