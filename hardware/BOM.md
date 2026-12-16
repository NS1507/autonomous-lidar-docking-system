# Bill of materials

Built from the project notes and the code. Prices and supplier links were not recorded; add them in `bom.csv` (this table is generated from it).

| ID | Subsystem | Item | Specification | Qty | Notes |
|---|---|---|---|---|---|
| R1 | Robot | Chassis | Pre-assembled CROBOT, 415 x 310 mm, 13 kg fully loaded | 1 | Crobot Technologies; axle at mid-length |
| R2 | Robot | DC gear motor with hall encoder | ~165-175 rpm no load (software caps at 150 rpm); 376.42 / 375.91 encoder counts per wheel rev (left/right) | 2 | Differential drive |
| R3 | Robot | Drive wheel | 100 mm diameter x 32 mm wide, mounted outside the chassis | 2 | Wheel centre to centre 0.342 m |
| R4 | Robot | Swivel castor | - | 2 | Battery and heavy mass sit slightly toward the rear |
| R5 | Robot | Motor driver | Custom L298N board (PWM 350 Hz) | 1 | Pins: see hardware/circuits/robot_wiring.svg |
| R6 | Robot | Raspberry Pi 4B | 4 GB; Ubuntu 22.04 + ROS 2 Humble | 1 | Runs every node; no microcontroller on the robot |
| R7 | Robot | 2D lidar | RPLidar A1M8 (sllidar_ros2 driver; USB serial 115200) | 1 | Mounted 70 mm in front of the wheel axle |
| R8 | Robot | Battery | 12 V LiFePO4 | 1 | Capacity not recorded |
| R9 | Robot | Front docking plate | 202 mm wide x 2 mm thick, 100 mm arm from chassis front | 1 | Carries the female port |
| R10 | Robot | Female charging port | IEC C14-style inlet, 2 x (+) and 2 x (-) pins, wired directly to the battery | 1 | Port sits 120 mm behind the plate front face |
| R11 | Robot | Plate bearings | Ride on the dock guide rails | 2 | At the lower corners of the plate |
| D1 | Dock | Dock body | 3D printed, about 350 x 500 x 500 mm | 1 | Proof of concept: printed parts do not bear a heavy robot |
| D2 | Dock | V marker plates | 120 deg included angle, wings 260 mm, opening 450 mm, 250 mm tall | 2 | Seen by the lidar |
| D3 | Dock | Guide rails | Flared, about 20 cm long, 17 deg | 2 | Capture +/-7 cm at the mouth |
| D4 | Dock | Male plug | IEC male, 1 x (+), 1 x (-) | 1 | Floats on springs and linear bearings |
| D5 | Dock | Linear bearing block + springs | Borrowed from a lab | 1 set | Lets the plug float |
| E1 | Dock electronics | Battery charger | Neenjas NEV-150WP-LX-12 LFP charger; label 14.6 V max, 5 A max, 73 W | 1 | Output lead ends in an IEC 3-pin male |
| E2 | Dock electronics | Microcontroller | STM32F103C8T6 Blue Pill | 1 | Programmed from Arduino IDE (STM32 core 3.1.0) |
| E3 | Dock electronics | Programmer | ST-Link V2 | 1 | Tool; not permanently on the dock |
| E4 | Dock electronics | Buck converter | LM2596 module set to 5 V | 1 | Powers the Blue Pill and the relay |
| E5 | Dock electronics | Relay module | 5 V, fixed low-level trigger (ON when IN is LOW), contacts 25 V 10 A | 1 | Driven open-drain by the Blue Pill |
| E6 | Dock electronics | Resistor R1 | 47 kOhm | 1 | Sense divider top |
| E7 | Dock electronics | Resistor R2 | 10 kOhm | 1 | Sense divider bottom |
| E8 | Dock electronics | Perfboard | - | 1 | Circuit is built on perfboard |
| E9 | Dock electronics | LED indicator | Shows relay closed / charging path enabled | 1 | Planned for the demo instead of charging |

Not fitted: no fuse and no reverse-polarity diode in the dock circuit.
