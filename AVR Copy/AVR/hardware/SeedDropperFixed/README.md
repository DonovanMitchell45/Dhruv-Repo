# Seed Dropper (original design, fixed)

This is Jake's original Seed Dropper: the same 4 parts, the 120 mm body, the micro servo in the deck, one metering hole in the rotor, and 3 tubes at r = 40 mm. Every dimension was measured from the original's STEP export, and only fixes 1 to 6 below were changed. The design is rebuilt by a Fusion script, so every size is a number in the SETTINGS block of `SeedDropperFixed.py`.

**Your original "Seed Dropper" design is never opened or changed.** The build always goes into a new design called "Seed Dropper Fixed".

## How it runs (no Shift+S)

The `SeedDropperFixed_AutoRun` add-in is installed in Fusion's add-ins folder. The next time Fusion starts, it builds the design once, exports the STLs and STEP to `export/` in this folder, and saves the result as **Seed Dropper Fixed** in your active project. To build it again (for example after changing `SEED_D`), delete `built_once.txt` in `%APPDATA%\Autodesk\Autodesk Fusion 360\API\AddIns\SeedDropperFixed_AutoRun\` and restart Fusion.

## The fixes

| # | Problem in the original | Fix |
|---|---|---|
| 1 | The empty metering hole reaches the 90° tube by passing under the 45° tube, so it picks up a seed of the wrong colour. | Tube angles kept: RED −45°, GREEN +45°, BLUE +90°. BLUE only passes GREEN's tube, which is harmless once GREEN's tube is empty, so **drop all 7 GREEN before any BLUE**. RED can be dropped at any time. |
| 2 | Rotor sat flat on the floor (0 mm gap), dragging across its whole 112 mm face. | Rotor rides 0.5 mm up on a 16 mm thrust ring around the centre post. There is 1 mm below the deck. |
| 3 | Rotor was a near-solid 159 cm³ disc. | Full height only for the rim, hub, metering-hole collar and 4 spokes, under a 3 mm top skin (the shear face). The rotor is now **73 cm³ (−54%)**. |
| 4 | Outlet spout was only 8 mm long. | **70 mm nozzle** under the floor, 2 mm wider than the hole to allow some servo-angle error. Print it in a bright colour. |
| 5 | Tubes were 21.5 mm wide (7/8" seeds didn't fit) but as tall as 7/8" seeds need. | Tubes, the metering hole and the nozzle are all sized from `SEED_D`. Any legal seed (5/8" to 7/8", 15.9 to 22.2 mm, manual p.41/69) works, and each tube holds exactly 7. |
| 6 | The mount plate plugged into the tube tops, so loading meant unbolting. | Tubes stop 26 mm below the mount plate, which sits on 4 hollow 10 mm posts (M3 into the post tops), so you **load from the side with the dropper on the drone**. |

Unchanged from the original: M3 heat-set inserts (4.0 × 8 mm) in the base lugs, M3 clearance holes in the deck lugs, the 100 × 85.8 mm M3 mount ears, and the micro servo cutout with its M2 holes and horn recess.

## Seed size

`SEED_D = 19.05` (3/4"), because the original's 19.5 mm metering hole was made for 3/4" seeds. The manual allows any size from 5/8" to 7/8". The metering hole must be about one seed deep, or the next seed hangs into it and jams, so **set `SEED_D` to the seeds you actually use** and rebuild. The script refuses any size outside the legal range.

## Servo positions (positional 180° servo, home 90)

| Colour | Servo angle | Rotor turn |
|---|---|---|
| RED | 45 | −45° |
| GREEN | 135 | +45° |
| BLUE | 180 | +90° (only after all GREEN are out) |

To drop one seed: go to the colour's angle, wait about 0.3 s for the hole to fill, then go back to 90 and the seed falls out of the nozzle. If your servo turns the other way, swap the signs.

## Sizes (3/4" seeds)

- Body 120 mm across (130 mm over the lugs).
- Mount plate to nozzle tip: 265 mm. The original was about 203 mm. The nozzle adds 62 mm and the loading gap 26 mm, while shorter tubes take off 26 mm.
- Plastic: 359 cm³ in total, down from 425 cm³.

## Check before flying

- Measure the DEXI-10 frame. I couldn't confirm that the original's 100 × 85.8 mm mount pattern matches it.
- Check ground clearance with a 70 mm nozzle. If it's too long, shorten `NOZZLE_L`.
- Bench test with props off: 7 drops per colour, exactly one seed each time, GREEN fully emptied before BLUE, and nothing should fall at home.
