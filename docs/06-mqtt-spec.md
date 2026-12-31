# MQTT and data

Broker: port 8883, TLS 1.2 or newer, one account per robot. Base topic: `xivix/v1/<robot id>/`.

| Topic | From | QoS | Rate | Content |
|---|---|:-:|---|---|
| `telemetry` | robot | 0 | 10 Hz | frame below |
| `backlog` | robot | 1 | after an outage | frames stored at 1 Hz, original time stamps, up to 10 min |
| `event` | robot | 1 | on change | `{ts, type, detail}` |
| `status` | robot | 1, retained | on connect, last will | `{online, fw}` |
| `ack` | robot | 1 | per command | `{id, ok, reason}` |
| `cmd` | cloud | 1 | on demand | `{id, ts, cmd, ...}` |
| `ota` | cloud | 1 | on demand | `{target, version, path, sha256, bytes}` |

Commands: `stand`, `rest`, `walk {vx, vy, wz}`, `stop`, `gesture {name}`, `head {yaw, pitch}`, `run {vx, wz}`, `jump {name}` with name `jump`, `leap`, `turn180` or `turn360`, `getup`, `autoup {on}`, `pick {width, height}`, `place {width, height}`, `clear`, `estop`. Units are m/s, rad/s and rad. A command older than 3 s is refused, except `stop` and `estop`. Repeat `walk` and `run` at least every 1.5 s. `width` is the outside width of the box and `height` its centre above the floor, in metres. A robot answers `refused` to any skill its size has not passed, see [skills](15-skills.md).

## Telemetry frame

```json
{"v":1,"ts":1798617600000,"state":"walk","faults":0,"bat":82,"vbat":11.7,"ibat":0.62,
 "rpy":[0.01,0.02,0.4],"foot":[4.2,4.7],"vx":0.06,"steps":128,"falls":0,"tof":900,"rssi":-52,
 "alt":0.0,"hold":0,"q":[24 numbers],"load":[24],"temp":[24],"drag":[24]}
```

`alt` is the height of the feet above the floor during a jump or a running step, in metres. `hold` is 1 while the hands hold a box. `q` in rad, `load` as a fraction of stall torque, `temp` in °C, `drag` is the share of torque that opposes motion, used to spot wear. Joint order is in the [joint map](05-joint-map.md).

Fault bits: 0 over-current, 1 over-temperature, 2 battery low, 3 battery empty, 4 IMU, 5 joint lost, 6 fall, 7 e-stop, 8 command timeout, 9 temperature warning.

## Joint-node messages (CAN, 1 Mbit/s)

Identifier = message × 64 + joint ID. Message 2 is a command: position 16 bit, speed 12, stiffness 12, damping 12, torque 12. Message 4 is status: position, speed, torque 16 bit each, temperature, flags. Encoding is in `firmware/core/src/xv_wire.c`. Commercial joint modules use their own protocol, so each maker needs a small translation in the driver.
