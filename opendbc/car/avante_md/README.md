# Avante MD (2012) port

Steers by sending the VSM1 torque request to the MDPS in place of the ESC, and slows for a lead by pressing the stock
(non-adaptive) cruise buttons: SET- and CANCEL lower the speed, SET takes the speed the driver's pedal reached. RES is
never sent: the ECM answers it with a kickdown, and panda safety rejects it.
openpilot's side of the fork is `mdpilot/` in the openpilot repo.

## Buses

The harness splits a sub bus (bus 2) off the car's C-CAN, the main bus (bus 0), and panda relays between the two.
The MDPS and the cluster are on the sub bus; with the cluster on the main bus, panda never allows controls.

openpilot replaces two relayed messages with one copy of each stock frame that changes only its own bits: the ESC's
VSM1 (steering torque) and the cluster's CLU1 (cruise buttons). panda holds the stock frame back while the copies keep
coming, VSM1's also only while the steering prerequisites hold, and forwards it again otherwise. Outside those
prerequisites openpilot cannot steer, press SET or switch the cruise on, but it can still switch the cruise off: CANCEL,
and MAIN pressed while the ECM shows the cruise main on. Outside this car's safety mode, as while booting or unplugged,
the harness joins the two buses and the car is stock.

When a prerequisite is lost, the stock cruise keeps its speed. Lost time adds up, and time with every prerequisite in
place takes it away again. Reaching `PRECOND_GRACE_NANOS`, or `PRECOND_URGENT_NANOS` of the parking brake, a gear out of
D/S or the ESC stabilizing the car, switches the cruise off with CANCEL and then MAIN, and the screen names the lost
prerequisite if the car state shows it. A brake still ends the cruise at once, as it always does.

The ESC's VSM1 or the ECM's EMS6 heard on the sub bus means the harness joined the buses. Until neither has been
heard for a moment, panda relays and sends nothing and controls are not allowed, so the car runs on its own wiring; it
carries on by itself once the harness splits the buses again. If panda's firmware hangs, the harness keeps the buses
split until the comma device restarts.

The port reads the steering prerequisites from the same messages as panda and with the same time limits (a tighter one
for VSM1), joined buses included, so openpilot disengages with a chime when panda stops the torque.

## Upstream registration points

Everything else is in this directory, `dbc/hyundai_avante_2012.dbc`, `safety/modes/avante_md.h` and
`safety/tests/test_avante_md.py`.

| File | Line |
|---|---|
| `car/values.py` | import and `AVANTE_MD` in `Platform` |
| `car/fingerprints.py` | `HYUNDAI_AVANTE_2012` migration entry |
| `car/torque_data/override.toml` | `AVANTE_MD_2012` |
| `car/tests/routes.py` | `AVANTE_MD_2012` in `non_tested_cars` |
| `car/tests/test_fw_fingerprint.py` | `avante_md` query time and the total |
| `car/car.capnp` | `avanteMd @16` |
| `safety/safety.h` | include and registry entry |

## Safety model number

`avanteMd` takes the retired `toyotaIpas @16` slot; `SAFETY_AVANTE_MD 16U` is defined in `avante_md.h`. Appending a new
number collides as soon as upstream adds a brand, so do not append to `SafetyModel`. Logs recorded before the move
carry 35: replay them through panda safety with `--mode 16`.

## Following upstream

opendbc updates its in-tree ports in the same commit that changes an API; this port does not get that. On each sync,
read what upstream changed in `car/hyundai/`, `car/interfaces.py`, `car/structs.py`, `car/car.capnp`,
`car/fw_query_definitions.py` and `safety/declarations.h`, and make the same change here.

## Tests

| Test | Guards |
|---|---|
| `test_registration.py` | safety number matches between capnp and C, unused upstream, accepted by panda |
| `test_safety_agreement.py` | the port and panda safety agree on gear, doors, seatbelt, parking brake, MDPS faults, SAS state, the ESC's idle state, driver torque, wheel speed and the cruise main lamp, and on when a quiet message or joined buses end steering |
| `test_steer_contract.py` | panda safety passes every VSM1 copy the car controller sends, also while the driver turns against full torque and while steering is withheld |
| `test_tx_contract.py` | panda safety passes every CLU1 copy the cruise buttons produce in the follow scenarios and while a prerequisite is lost, with messages fed every control frame and at the bus rates measured on the car in both cluster phases, and the powertrain hears each cluster frame once after the relay starts and every release before the next press |

## Known issue

Only panda checks the alive counters, and the checksums of messages other than VSM1. If nothing but one of those stays
bad, the torque stops before openpilot disengages, which it does within about two seconds with a controls mismatch. One
that is bad only now and then can cut the torque again and again without a disengagement.
