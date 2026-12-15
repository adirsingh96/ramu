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
| `PLA_Dock_Housing.stl` | 1 | Back face on the bed (the 200 × 190 mm face). |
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

1. Drop an M6 nut into the hex pocket at the back of each plunger. The pocket is 10.6 mm across flats.
2. Slide the 8×25 mm spring into the Ø9.2 bore from the flange side, then the M6 brass dome bolt through the spring.
3. Thread the nut until the dome tip is 12 mm past the flange on the positive plunger.
4. On the ground plunger, set that same tip 6 mm further out (18 mm past the flange). That bolt mates first and breaks last.
5. Push each cartridge into a Ø16.4 socket (Y = ±39.5 mm, Z = 121 mm) and fasten the flange with 2× M3.
6. Seat the SS-5GL in the center pocket so its lever tip is 4 mm behind the positive dome. It must click only after the springs have compressed 4 mm. The MC-38 reed sits in the slot just above it, in series with the switch.
7. Bolt the two funnels on with 2× M4 each. They open at ±124 mm and close to ±84 mm, which is 4 mm outside the charge block.
8. Hang the 100 mm ArUco card on the two M4 holes at the top of the housing. The card itself is paper, not a printed part.
9. Four M6 clearance holes (Y = ±80 mm) take the wall screws.
