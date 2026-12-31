# Risks

| Risk | Chance | Effect | What we do |
|---|:-:|:-:|---|
| Real walking differs from simulation | high | high | Randomised tests, two engines, 2x torque margin. Stand first, then shift weight, step, walk |
| Printed joints flex | high | medium | Test print, measure play, solid brackets, metal horns |
| First board has a fault | medium | medium | Engineer review, staged bring-up, U2D2 and dev boards as backup |
| Servo cost above budget | high | medium | Servos are most of the parts cost. Get distributor quotes, simpler servos in arms and head |
| Battery fire | low | high | Fuse, protected pack, voltage cut-off, checklist |
| Child injury | low | high | Low power, rounded shells, pinch review, laboratory tests before sale |
| Voice fails with real speakers | high | low | Trained on synthetic speech only. Record at least 50 people, retrain |
| Human size underpowered | medium | medium | Margins are only just 2x and the motor data are estimates. Concept only |
| Rods and belts add play | medium | medium | Ball links without slack, belt tensioners, measure play on the first leg |
| Part supply | medium | medium | Second source per part before ordering |
| Security breach | low | high | TLS, per-robot accounts, hash-checked updates. Signed firmware is still to do |
| A jump, backflip or fast get-up breaks a gearbox or hurts someone | medium | high | Drop-rig tests first, tether and mats on the first real tries, clear zone, skills only on sizes that passed, get-up can be switched off |
