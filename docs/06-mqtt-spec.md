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

Commands: `stand`, `rest`, `walk {vx, vy, wz}`, `stop`, `gesture {name}`, `head {yaw, pitch}`, `clear`, `estop`. Units are m/s, rad/s and rad. A command older than 3 s is refused, except `stop` and `estop`. Repeat `walk` at least every 1.5 s.

## Telemetry frame

```json
{"v":1,"ts":1798617600000,"state":"walk","faults":0,"bat":82,"vbat":11.7,"ibat":0.62,
 "rpy":[0.01,0.02,0.4],"foot":[4.2,4.7],"vx":0.06,"steps":128,"falls":0,"tof":900,"rssi":-52,
 "q":[24 numbers],"load":[24],"temp":[24],"drag":[24]}
```

`q` in rad, `load` as a fraction of stall torque, `temp` in °C, `drag` is the share of torque that opposes motion, used to spot wear. Joint order is in the [joint map](05-joint-map.md).

Fault bits: 0 over-current, 1 over-temperature, 2 battery low, 3 battery empty, 4 IMU, 5 joint lost, 6 fall, 7 e-stop, 8 command timeout, 9 temperature warning.

## Joint-node messages (CAN, 1 Mbit/s)

Identifier = message × 64 + joint ID. Message 2 is a command: position 16 bit, speed 12, stiffness 12, damping 12, torque 12. Message 4 is status: position, speed, torque 16 bit each, temperature, flags. Encoding is in `firmware/core/src/xv_wire.c`. Commercial joint modules use their own protocol, so each maker needs a small translation in the driver.
