# MINI P5 chassis

Share the [battery holder print package](BalanceBot-MINI-P5-Battery-Holders-Print.zip) for the revised holders. For all three positions, print **eight pieces total**, two lower and two upper holders from each ZIP folder. Install one matching set of four at a time.

Use the [released P5 print package](../Sources/Released%20P5%20Chassis/BalanceBot_MINI_P5_Print_Package.zip) for the side frames, trays, brace, and bumper. It also records the original holder geometry used to build the revisions.

| Printed part | Qty | Role |
|---|---:|---|
| [SideFrame](SideFrame/README.md) | 2 | Motor ring, side frame and rear bumper arch |
| [BatteryRail](BatteryRail/README.md) | 2 | Lower cradle rail |
| [UpperBatteryRail](UpperBatteryRail/README.md) | 2 | Removable upper retaining rail |
| [TopBrace](TopBrace/README.md) | 1 | Upper cross brace |
| [DriverTray](DriverTray/README.md) | 1 | Driver-carrier mounting tray |
| [LogicTray](LogicTray/README.md) | 1 | Nano and IMU tray |
| [RearBumper](RearBumper/README.md) | 1 | Rear crossbar below the electronics |

The revised holders use two adjacent holes at each end to resist rotation. For Low or Mid, print two lower and two upper holders from the **Low–Mid** files. For High, use the **High** files, which place the second fastener below the primary row. Rotate the rear holder in each pair 180° about the vertical axis during assembly. The STL files sit on their outboard faces. Check the horizontal insert bores in the slicer preview.

| Battery position | Lower holder rows above axle (mm) | Upper holder rows above axle (mm) |
|---|---|---|
| Low | 28.5 and 40.5 | 150.9 and 162.9 |
| Mid | 40.5 and 52.5 | 162.9 and 174.9 |
| High | 52.5 and 40.5 | 174.9 and 162.9 |

The battery seat gap is **109.55 mm** for the measured **107.55 mm** pack and **1.00 mm of compressed insulating pad at each end**. The released gap was 112.00 mm. The upper retaining lips extend **9.3 mm** down from the seating face and overlap the pack by **8.3 mm** with the compressed pad in place. The side and end returns allow 0.35 mm per side across pack thickness and 0.50 mm per side across pack width. Dry-fit the wrapped pack and pads.

The four holders take **16 M3 × 4 mm heat-set inserts and 16 M3 × 10 mm screws**. With a **5.00 mm** side frame and the screw length measured under the head, each screw projects **5.00 mm** into the holder. The Ø4.00 mm insert recess is **4.15 mm** deep, followed by a Ø3.40 mm screw-tip cavity to **6.40 mm** total depth. The CAD stack leaves **1.40 mm** beyond the screw tip. Seat the inserts flush, with the holder face touching the frame, and verify the fit before tightening.

The existing brace, driver tray, logic tray, and bumper side-frame joints also clear a 4 mm insert and the 5 mm screw projection in CAD. That check covers their side-frame joints. The motor and PCB fasteners have their own mounting geometry.

Use the [complete assembly](../CAD/README.md#complete-assembly) or [HTML viewer](../CAD/BalanceBot-Assembly-Viewer.html) to select a battery height and inspect the revised holders. The switch leads pass inboard of the added mounting ears.
