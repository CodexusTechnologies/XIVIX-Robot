# XIVIX Robot

**One design. Every size.** An open humanoid robot platform by Codexus Technologies, designed in Sri Lanka.

![XIVIX Mini, Junior and Human side by side, true to scale](docs/images/xivix_lineup.png)

One body, three scales: a 43 cm Mini (1:4), an 85 cm Junior (1:2) and a 1.7 m Human (1:1). They look exactly alike; only the size and the motors inside change. All three walk in simulation with the same control code that runs on the robot's processor.

> **Status: designed and tested in simulation. Not built yet.** Have an engineer review the circuit board before you order it. See [project status](docs/14-status.md).

| | Mini | Junior | Human |
|---|--:|--:|--:|
| Height | 43 cm | 85 cm | 170 cm |
| Mass | 0.93 kg | 9.0 kg | 41.3 kg |
| Joints | 24 | 24 | 24 |
| Walking time per charge | 71 min | 103 min | 167 min |
| Randomised walks finished | 30 of 30 | 30 of 30 | 30 of 30 |
| Carries a box between tables | 100 g | 1 kg | 5 kg |
| Jumps | yes | also leaps and half turns | also leaps, half turns and a backflip |
| Runs | no | no | 1.7 m/s |
| Gets up by itself after a fall | no | no | yes |
| Parts, development unit | about USD 1,270 | about USD 4,900 | about USD 11,300 |

![The Human size does a backflip, in physics simulation](docs/images/xivix_backflip.gif) ![and runs](docs/images/xivix_run.gif)

What each size can do, how it was tested and where the limits are: [skills](docs/15-skills.md).

![The Mini greets with ayubowan and walks, in simulation](docs/images/xivix_mini_walk.gif)

## Try it

Watch the robot walk (Python 3.11 or newer and gcc):

```sh
pip install -r requirements.txt
python -m pytest tests
cd python && python -m xivix.study --quick
python -m xivix.workcell human      # carry a box from one table to another
```

Run the cloud and dashboard (Docker):

```sh
cd cloud && ./setup.sh you@example.com localhost && docker compose up -d --build
```

Open https://localhost and sign in with the password in `cloud/.env`. Add a robot, download its setup file, and connect a virtual one:

```sh
cd python && python -m xivix.virtual_robot --config ../robot.json --demo
```

![Live digital twin in the dashboard](docs/images/dashboard_twin.png)

## What is here

| Folder | Content |
|---|---|
| `config/` | The parameters everything is made from |
| `mechanical/` | FreeCAD master model, STEP, print files, stress and fit checks |
| `simulation/` | URDF, MuJoCo and Webots models, reports |
| `electronics/` | Brain board: schematic, layout, Gerbers, parts list, circuit simulation |
| `firmware/` | Control core in C, STM32 and ESP32-S3 programs |
| `cloud/` | MQTT broker, API, database |
| `dashboard/` | Web app with the live twin, in English, Sinhala and Tamil |
| `ai/` | Voice commands, vision, wear detection |
| `python/xivix/` | Model, simulator, exporters, virtual robot |

To change the robot, edit `config/xivix.yaml` and run `./regenerate.sh` (needs FreeCAD 1.0).

## Documents

[Requirements](docs/01-requirements.md) · [Comparable robots](docs/02-market.md) · [Architecture](docs/03-architecture.md) · [Scaling and results](docs/04-scaling-and-results.md) · [Joint map](docs/05-joint-map.md) · [MQTT](docs/06-mqtt-spec.md) · [Electronics](docs/07-electronics.md) · [Tests and bring-up](docs/08-test-plan.md) · [Parts cost](docs/09-bom.md) · [Assembly](docs/10-assembly.md) · [User manual](docs/11-user-manual.md) · [Risks](docs/12-risks.md) · [Licences](docs/13-licences.md) · [Status](docs/14-status.md) · [Skills](docs/15-skills.md)

## Safety

Lithium batteries burn and motors pinch. Read the [checklist](docs/08-test-plan.md#safety-checklist-before-every-power-up) first and keep the e-stop within reach. This is not a certified toy.

MIT licence. © 2026 Codexus Technologies.
