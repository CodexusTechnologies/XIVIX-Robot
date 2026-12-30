# Tests

## Done in software

| What | How | Result |
|---|---|---|
| Control core | 32 tests on the real C code: kinematics, protocols, faults, limits | pass |
| Closed loop | MuJoCo with noise, delay and motor limits, all sizes | pass |
| Second opinion | Webots, all sizes | pass |
| STM32 program | Real binary booted in Renode: 20 Hz link, commands, safe fault state | pass |
| ESP32 program | Compiled for the ESP32-S3 | builds; not run |
| Cloud | 8 tests with a real database and TLS broker, including isolation between robots | pass |
| Power section | ngspice: e-stop, ripple, reverse battery | pass |
| Board | KiCad rule check, netlist comparison | no electrical errors |
| Voice | Synthetic speakers not used in training | 89 % |
| Wear warning | Simulated seizing knee | found at 9 % added friction |

Run them with `python -m pytest tests cloud/api/tests`, `simulation/webots/run.sh`, `python firmware/stm32/renode/boot_test.py` and `python electronics/simulation/run_spice.py`.

## Safety checklist before every power-up

- E-stop pressed and within reach. Test it first, every time.
- Battery not swollen, warm or below 9.9 V. Charge only with a balance charger, on a fireproof surface, never alone.
- No loose wires or tools near joints. Fingers out of the joints. Eye protection for the first runs.
- Robot on the stand until it holds itself. Clear 1 m around it.

## Board bring-up

1. Look: solder bridges, orientation of U1, U2, Q1, Q2.
2. Bench supply 11.1 V, limit 0.1 A, no servos, e-stop open. Expect 5.0 V and 3.3 V. Servo rails at 0 V.
3. Flash the STM32. Close the e-stop loop. Rails must stay off until the firmware enables them.
4. Limit 1 A. Check both servo rails at 5.0 V. Open the loop and time the fall with a scope: under 100 ms.
5. Load each rail with 2, 4 and 6 A. Watch temperature and ripple.
6. Swap battery polarity at 0.1 A. Nothing may turn on.
7. Connect one servo, then one leg, then the rest.

## Robot tests

| Test | Pass |
|---|---|
| Joint directions and zero positions, each joint alone | match the joint map |
| Measured current against the simulation, five poses | within 30 % |
| Stand 10 min | no help |
| Gentle push, 8 directions | no fall |
| Walk 3 m, 10 times | 8 or more |
| Battery to cut-off while active | 30 min or more |
| 45 min soak at 35 °C | no joint above 72 °C |
| Wi-Fi off for 5 min | history complete afterwards |
| Pull the battery during an update | old firmware still starts |
| 200 falls onto foam from standing | list broken parts, improve |
