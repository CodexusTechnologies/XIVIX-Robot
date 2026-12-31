# Architecture

```mermaid
flowchart LR
  subgraph Robot
    S[24 joints<br/>IMU, foot force,<br/>current, temperature] <--> M[STM32F446<br/>balance, walking, safety<br/>500 Hz]
    M <-->|UART 921600| E[ESP32-S3<br/>Wi-Fi, BLE, camera, voice]
    X[E-stop loop] -->|hardware| P[Motor power]
    M --> P
  end
  E <-->|MQTT over TLS| B[Mosquitto]
  B <--> A[FastAPI]
  A <--> D[(TimescaleDB)]
  A <-->|REST and WebSocket| W[Dashboard<br/>React, three.js]
```

## Decisions

| Decision | Why |
|---|---|
| One parameter file, `config/xivix.yaml` | CAD, URDF, simulators, firmware constants and reports cannot disagree |
| One exterior for every size, `mechanical/skin.py` | Mini, Junior and Human are the same solids times 0.25, 0.5 and 1. Motors were placed to suit the body, not the other way round |
| Hip-roll motors in the thighs, ankle motors in the calves, elbow motors in the upper arms, wrist motors in the forearms, driven by rods | Slim limbs, a clean back, less weight at the foot |
| Belt or rod reductions in the Junior's legs, 1:1 belts in the Human's | Full-size round modules do not fit on every joint axis inside the shared limbs |
| Control core in plain C with no hardware access | The same code runs on the STM32, in MuJoCo, in Webots and in the tests |
| Two processors | Wi-Fi trouble can never delay balance. The STM32 is safe on its own |
| STM32F446RE | 180 MHz with FPU, two CAN, enough fast UARTs, 64 pins |
| ZMP preview control of an inverted pendulum | Understandable, light enough for 500 Hz, scales with size by theory |
| DYNAMIXEL XL330 and XC330 in the Mini | Smallest serial servos with enough torque and current feedback |
| CAN joint modules in Junior and Human | Same message set at any torque |
| Two 5 V, 8 A rails | One shorted leg cannot take down the head and arms |
| Per-robot MQTT accounts | A stolen robot can only ever speak for itself |

## Firmware states

```mermaid
stateDiagram-v2
  boot --> calibrating --> ready
  ready --> rising: stand
  rising --> stand
  stand --> walk: walk
  walk --> stand: stop, or 1.5 s silence
  stand --> gesture --> stand
  stand --> lowering: rest
  lowering --> ready
  walk --> falling: tilt over 35°
  stand --> falling
  falling --> fallen
  fallen --> calibrating: clear
  fallen --> getup: get up
  ready --> getup: get up, when lying
  getup --> stand
  stand --> jump
  jump --> stand
  stand --> run
  run --> stand: stop
  fault --> calibrating: clear
  estop --> calibrating: clear
```

Any state goes to `fault` on a serious fault and to `estop` when the loop opens.

## One size to another

Lengths scale with s, times with the square root of s. Three things change between sizes: the generated constants, the actuator bus driver, and the parts that must fit real motors. The last group is listed openly under `fit` in the parameter file.
