# Ramu Stage 1 — PLA vs PETG print list

All STLs are in `cad/stl_stage1/`. Every part fits a 220 × 220 mm bed. Regenerate with `python3 cad/ramu_stage1_base.py`.

PLA can start now (two spools already on hand). PETG waits on the Numakers Pitch Black spool.

Slice PETG at 4 walls and 40% gyroid. Slice PLA at 3 walls and 20% gyroid. 0.2 mm layers, 0.4 mm nozzle.

## Do not print

These were removed. The laptop stays on the desk, and the OnePlus Nord is the only dock camera.

- `PETG_Laptop_Cradle_Rail_L` / `R`
- `PETG_Rear_DockCam_Mount`

## PLA — print now

| STL | Qty | Notes |
|---|---:|---|
| `PLA_Center_Floor_Tile.stl` | 1 | Flat on the bed. |
| `PLA_Front_Electronics_Deck.stl` | 1 | Flat on the bed. |
| `PLA_Phone_Clamp_Base.stl` | 1 | |
| `PLA_Phone_Clamp_Jaw.stl` | 1 | |
| `PLA_Front_Bumper_Bar.stl` | 1 | |
| `PLA_Front_Sensor_Bay.stl` | 1 | Ears down. |
| `PLA_Side_ToF_Pod_L.stl` | 2 | Print a second copy and mirror it for the right pod. |
| `PLA_Dock_Housing.stl` | 1 | Front dock faceplate (40 × 200 × 190 mm, single-color PLA). Back face on the bed. Includes a support-free 45° top-loading dovetail slot on the upper front face for `PLA_Dock_ArUco_Tile`. Bolts flush onto `PLA_Dock_RearBay` with 4× M5×20. |
| `PLA_Dock_ArUco_Tile.stl` | 1 | Swappable slide-in `DICT_4X4_50` ID `0` ArUco tile (3.2 × 65.5 × 61.6 mm). Flat on the bed (`0.2 mm` layers): `0.0..2.8 mm` **White PLA**, 1 filament swap at `2.8 mm` → **Black PLA** (`0.4 mm` raised cells). Slides down from the top of `PLA_Dock_Housing`. |
| `PLA_Dock_RearBay.stl` | 1 | Flush rear charger + relay enclosure (80 × 200 × 190 mm). Back wall on the bed. Dual-side cooling vents and AC cord notches (no mirroring needed). |
| `PLA_Dock_VFunnel_L.stl` | 1 | Bolt to the housing's left side with 2× M4. |
| `PLA_Dock_VFunnel_R.stl` | 1 | Mirror of the left funnel. |

## PETG — print when the spool arrives

| STL | Qty | Notes |
|---|---:|---|
| `PETG_Mast_BaseSaddle.stl` | 1 | Frame square. Stays for Stage 2. |
| `PETG_Stage1_Camera_Post.stl` | 1 | 212 mm tall. Stands on end. |
| `PETG_MotorPod_M1_FrontLeft.stl` | 2 | Second copy mirrored for the front-right pod. |
| `PETG_MotorPod_M3_Rear.stl` | 1 | |
| `PETG_RearCorner_EStop_L.stl` | 1 | |
| `PETG_RearCorner_Buck_R.stl` | 1 | |
| `PETG_Battery_Ballast_Tray.stl` | 1 | |
| `PETG_Robot_ChargePad_Block.stl` | 1 | Blind magnet pocket is Ø8.4 × 3.5 mm. Glue the 8×3 mm N52 in so it sits 0.5 mm below the fin face. |
| `PETG_Dock_SpringPlunger.stl` | 2 | Same part both sides. |

## Dock assembly

The housing front face is the face toward the robot.

1. Thread one M6 dome nut and one M6 hex nut onto the SS304 rod before cutting. Both must spin on freely. Slide the 8×25 mm spring into the Ø9.2 bore from the flange side, push the rod through the spring and the Ø6.6 sliding bore, and screw the dome nut onto the robot-facing end.
2. Behind the flat back face of the plunger, sandwich an M6 ring crimp lug (crimped to your 2.5 sq.mm wire) between two jam-nutted M6 nuts — tighten the two nuts against each other so they never vibrate loose while letting the rod + lug slide freely backward into the open rear cavity on compression.
3. Measure the dome nut. Leave about 6 mm between the back of that nut and the flange so the spring can compress. If the nut is 12 mm tall, the positive tip sits 18 mm past the flange.
4. On the ground plunger, set that same tip 6 mm further out. If the positive tip is 18 mm past the flange, the ground tip sits 24 mm past it. That rod mates first and breaks last. Trim each rod so about 2 mm shows past the rear nuts.
5. Push each cartridge into a Ø16.4 socket (Y = ±39.5 mm, Z = 121 mm) and fasten the flange with 2× M3.
6. Seat the SS-5GL in the center pocket so its lever tip is 4 mm behind the positive dome. It must click only after the springs have compressed 4 mm. The MC-38 reed sits in the slot just above it, in series with the switch.
7. Bolt the two funnels on with 2× M4 each. They open at ±124 mm and close to ±84 mm, which is 4 mm outside the charge block.
8. Slide `PLA_Dock_ArUco_Tile` (45 × 45 mm `DICT_4X4_50` ID `0`, White + Black PLA) straight down from the top into the 45° dovetail slot on `PLA_Dock_Housing`. Swappable anytime with zero screws or glue.
9. Screw `PLA_Dock_RearBay` to the wall through its four M6 back-wall holes and drop four M5 nuts into its front corner pockets.
10. Slide the 145 × 96 × 70 mm charger horizontally into the lower vented bay (route its AC cord out either left or right bottom-rear notch) and place the 12 V 30 A relay and L7812 in the upper wiring bay.
11. Route the plunger, SS-5GL, and MC-38 wires through the rear pass-through window of `PLA_Dock_Housing`, then bolt `PLA_Dock_Housing` flush onto the front of `PLA_Dock_RearBay` with 4× M5×20 bolts through the four counterbored corners. All wiring stays hidden inside one 120 × 200 × 190 mm unit.
