# Hardware

Everything physical: parts list, circuits, wiring and dimensions.

| File | What it is |
|---|---|
| [`BOM.md`](BOM.md) / [`bom.csv`](bom.csv) | Bill of materials for the robot and the dock (edit the CSV, it is the source) |
| [`circuits/dock_circuit.svg`](circuits/dock_circuit.svg) | Dock charging circuit: charger, LM2596, 5 V relay, STM32 Blue Pill, ADC sense divider, plug |
| [`circuits/robot_wiring.svg`](circuits/robot_wiring.svg) | Robot signal wiring: Pi GPIO pins to the motor driver and hall encoders, lidar, battery, female port |
| [`mechanical/docking_geometry.svg`](mechanical/docking_geometry.svg) | Top view with the distances the docking code uses |
| [`mechanical/dimensions.md`](mechanical/dimensions.md) | Robot, plate and dock dimensions, and the config key each one maps to |

## Dock circuit in one paragraph
The charger feeds a 5 V relay through its COM and NO contacts and then the dock's male plug. An LM2596 steps the charger output down to 5 V for the Blue Pill and the relay. The plug's `+` pin is also read by the Blue Pill ADC through a 47 k / 10 k divider. With nothing plugged in the ADC reads 0 V and the relay stays off. When the plug mates with the robot's female port (wired to the battery) the battery voltage appears on the `+` pin; when it is in range the Blue Pill pulls the relay input low (open-drain, the module triggers on a low level) and the charger is connected.

## Open items (not in the code or the notes, so not drawn)
- Blue Pill pin numbers: they are in the Arduino sketch, which is not in this repo yet. Add it under `firmware/dock_mcu/` and write the pin numbers into `circuits/dock_circuit.svg`.
- How the Raspberry Pi and the driver's logic side are powered.
- Battery capacity, motor part number, driver model, supplier links and prices for the BOM.
- CAD: the SolidWorks files / STLs of the dock and the plate.
