# AVR hardware

Printed and mechanical parts for the AVR drone. Each design is a Fusion 360 script in its own folder, so the geometry is generated from numbers you can edit.

| Folder | What it is |
|---|---|
| [`SeedDropperV2/`](SeedDropperV2/README.md) | Pocket-rotor seed dropper: one positional 180° servo, all M3 hardware, 84 mm body, 70 mm bright nozzle |

## Running a Fusion script from this folder

The scripts are portable: no hardcoded paths, everything is relative to the script's own folder, and exports land in an `export/` folder beside the script.

1. Open Fusion 360 (and the design you want to change, if any).
2. Press **Shift+S**, click **+** next to **My Scripts**, choose *Script or add-in from device*, and pick the script's folder (for example `SeedDropperV2`).
3. Select the script and press **Run**.
4. Press **Ctrl+S** to save the design.

Fusion only lists a script if the folder, the `.py` and the `.manifest` all share one name.
