# Requirements

## Who it is for

| Person | Needs |
|---|---|
| Nimali, STEM teacher | A robot pupils can program and open, that survives a class |
| Kasun, hotel events manager | A greeter that says ayubowan on cue and never falls into guests |
| Dilini, robotics student | Real gait, sensor and CAD files she can change |
| Ruwan, workshop owner | Parts he can print and motors he can buy |

Main uses: greet visitors, perform a gesture on request, walk under remote control, follow a face with the head, take voice commands, teach joint control, show live sensor data, warn before a joint fails, update over the air, stop at once in an emergency.

## Functional

| ID | Requirement | Checked by |
|---|---|---|
| F1 | 24 joints: legs 6+6, arms 5+5 with wrists, head 2 | `tests/test_simulation.py` |
| F2 | Stand, balance, walk in all directions, turn, stop | simulation, two physics engines |
| F3 | Eight gestures, all stable on two feet | `test_gestures_are_stable` |
| F4 | Notice a fall, tuck, go limp, get up again | `test_hard_shove_triggers_safe_fall` |
| F5 | Remote control and live view over TLS | `cloud/api/tests` |
| F6 | Keep telemetry while offline and send it later | `test_telemetry_alerts_and_history` |
| F7 | Voice commands on the robot in English, Sinhala, Tamil | `ai/voice/report.json` |
| F8 | Firmware updates for both processors, hash-checked, refused while standing | `test_firmware` |
| F9 | Dashboard in English, Sinhala, Tamil | `dashboard/src/i18n.ts` |
| F11 | Run, jump, leap, turn in the air, get up, carry a box; each only on sizes that passed 29 of 30 varied trials | `tests/test_athletics.py`, [skills](15-skills.md) |
| F10 | Warn of joint wear | `ai/maintenance/evaluate.py` |

## Performance targets

| Target | Goal | Simulation | Hardware |
|---|---|---|---|
| Height, Mini | about 34 cm | 43 cm | not built |
| Mass, Mini | 1.0 kg or less | 0.93 kg | not built |
| Stand unaided | 10 min | 10 min, all sizes | to test |
| Straight walk | 3 m, 8 of 10 | 30 of 30, all sizes | to test |
| Runtime | 30 min | 71 min | to test |
| E-stop removes power | under 100 ms | 53 ms worst case (ngspice) | to test |
| Telemetry delivered | 99 % | no frame lost in the local end-to-end test | to test over Wi-Fi |
| Dashboard delay | under 1 s | under 1 s, 99th percentile | to test over Wi-Fi |
| Shared firmware between sizes | over 90 % | checked by a test | same code |

The Mini is quarter scale, 43 cm, instead of the planned 34 cm. All three sizes share one body, and the smallest suitable servos do not fit inside its arms and shins below that size.

## Safety

- S1. The e-stop is a hardware loop. No software can keep the motors powered when it is open.
- S2. Releasing the e-stop never restarts motion. A person has to clear it and command a stand.
- S3. The robot stops by itself 1.5 s after the last walk command.
- S4. Over-current, over-temperature, low battery, lost joint and lost balance sensor all cut motor power.
- S7. Jumping and running are refused with a low battery, a hot joint or a box in the hands. A fallen robot gets up by itself at most three times; this can be switched off, and never happens after a motor, sensor or battery fault or an e-stop.
- S5. Rounded shells, no gap that opens and closes on a finger between 4 and 12 mm. Review on the first print.
- S6. A toy edition must be tested against EN 71 and IEC 62115 by an accredited laboratory before sale. This design has not been tested.

## Environment

Indoors, 10 to 40 °C, flat hard floor. Not water-resistant. 2.4 GHz Wi-Fi.
