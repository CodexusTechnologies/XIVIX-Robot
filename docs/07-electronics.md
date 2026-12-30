# Brain board Rev A

52 × 58 mm, 6 layers, parts on both sides. The ESP32 antenna overhangs the top edge.

| Block | Parts |
|---|---|
| Control | STM32F446RE, LSM6DS3TR-C balance sensor |
| Network | ESP32-S3-WROOM-1-N16R8, USB-C, camera connector, microphone, 3 W amplifier |
| Input | XT30, 15 A fuse, reverse-polarity FET, surge clamp |
| Servo rails | 2 × TPS568215, 5 V, 8 A, 400 kHz |
| Logic | 5 V and 3.3 V, from battery or USB |
| Monitoring | 3 × INA226: battery, legs, arms and head |
| Buses | 2 × half-duplex servo bus, CAN, I²C, 2 × foot sensor connector |

Layers: signals, ground, signals, motor power, ground, power and signals.

## Emergency stop

A normally-closed button feeds one of two transistors in series; the STM32 drives the other. Both must be on to connect the battery to the servo rails. When the loop opens, a discharge circuit empties the rails.

| Case (ngspice) | Rail below 3.0 V | Rail below 0.5 V |
|---|--:|--:|
| Walking, 1.5 A | 0.6 ms | 0.9 ms |
| Idle, 0.4 A | 1.8 ms | 3.1 ms |
| Nothing connected | 45 ms | 53 ms |

## How it is made

`design.py` is the source. `build_sch.py` draws the schematic and compares its netlist with the design. `build_pcb.py place`, `route` and `finish` build the board; the router is `router.cpp`. `export.py` writes `fabrication/`.

KiCad's design-rule check reports no open connections and no clearance, drill or short errors. What it still lists: the five servo connectors stand 0.3 mm apart, closer than their courtyards; silkscreen overlaps; and footprint-library notices from the build machine.

## Before you order

This layout was made by software and has not been reviewed by an electronics engineer or built.

1. Have an engineer review the two servo converters: input loop, copper width, heat.
2. Check every part's stock and the FH12 camera cable direction.
3. Check the FET, sensor and connector footprints against the makers' drawings.
4. Order five boards, assemble one, and follow the [bring-up steps](08-test-plan.md#board-bring-up).
