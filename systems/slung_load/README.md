# Four aircraft, one load

Four multirotors carry a load on cables, one at each corner, through a vertical loop, as a system of Hypha nodes in C++.
The world is MuJoCo. No node that flies reads its truth: they have noisy sensors, there is wind, the rotors lag, and the
vehicle is not quite the one in the parameter file.

```bash
cmake -S systems/slung_load -B build/slung_load -DCMAKE_PREFIX_PATH=$PWD/.sdk -DCMAKE_BUILD_TYPE=Release
cmake --build build/slung_load --parallel     # the first time also MuJoCo and acados
systems/slung_load/launch/launch.sh up        # hover, the loop, hover, back, and again
systems/slung_load/launch/launch.sh whole     # the same with one controller of the whole machine, see below
systems/slung_load/launch/launch.sh down
```

Foxglove: connect to `ws://localhost:8767` and import `launch/foxglove_layout.json`.

## The nodes

| Node | Rate | Does |
|---|---|---|
| `slung_load_sim` | 1 kHz | the world, `/clock`, the sensors and, under `/truth`, the truth; holds everything still until all four aircraft send speeds |
| `slung_load_mission` | 10 Hz | says which plan is flown and since when, or where to hover |
| `formation_mpc` | 20 Hz | the paths of all four hooks for the next 2 s |
| `flight_supervisor` | 50 Hz | says whether a plan may begin: it watches the sensors, the estimates, the cables, the MPC and the wind |
| `uav_estimator`, four times | 500 Hz | where one aircraft is, from its IMU and its position fixes, and what its cable pulls, unless the load cell lies |
| `load_estimator` | 250 Hz | how the load hangs, how heavy it is and the wind it is in |
| `uav_controller`, four times | 500 Hz | one aircraft: from the path of its hook to the speeds of its rotors |
| `slung_load_view` | 30 Hz | transforms, the model and the load's trail, for Foxglove |

An aircraft knows itself, the pull of its own cable, its own path and the plans, and nothing of the other three. The load has an IMU,
a radio that measures how far each aircraft's hook is, and what the aircraft tell it. `/truth` is for the view and for
whoever judges a flight; a test keeps it so. The launch runs in
the open loop: the simulator keeps to the wall clock and waits for nobody. Without `HYPHA_OPEN_LOOP=1` it waits for all,
which the closed-loop test uses.

## Why it flies

- **The MPC moves the load, the aircraft move themselves.** The MPC's model is a load on four taut cables. An aircraft is not
  a point at the end of one: it has to tilt before it pulls. Each works out the motion of its whole body from its path.
- **A solve is late.** It is made for 50 ms after its measurement, with the state predicted to there, and the last path is
  flown until then.
- **A measured tension counts for little in the MPC.** A cable is a stiff spring that rings faster than 20 Hz. With the whole
  of it in the solve the formation shakes itself apart; the aircraft pull with the planned force at 500 Hz and
  give way along the cable instead. The load cell tells them how hard the cable turns them.
- **A slack cable needs no mode of its own.** The MPC takes all for taut, and the cable is taut again when its aircraft is back
  on its path. What loses a load is an aircraft that turns over on the way there: the force it wants stays within 80
  degrees of upright, with 10 N up at least.
- **A load cell is not taken at its word.** What pulls on an aircraft is also its mass times what its accelerometer says, less
  the thrust of its rotors. Where the two differ for some milliseconds the cell lies, and its aircraft passes nothing on, for a
  cell that is silent does little harm.
- **The nose is free.** Rotors make so little torque about their own axis that holding a heading through the top of the loop
  would ask more of them than the loop does. It is only damped, and brought back once the aircraft is upright.

- **What is not known is estimated.** The load's estimator finds its mass and the wind, and the MPC plans with both. Each
  aircraft learns from its accelerometer how strong its rotors are and how the wind pushes. Without the first two the load
  is up to 34 cm off its path; with them all, 15 cm at worst in the loops of 40 seeds.

## What goes wrong on purpose

Each has a switch in `[effects]` of `config/slung_load_sim.toml`, and `seed` draws everything that is random.

| | |
|---|---|
| `rotor_lag` | a rotor follows its command with a time constant of 30 ms |
| `drag`, `wind` | air drag on the load and the aircraft; a mean wind of 2 m/s with gusts |
| `noise` | noise of the sensors and biases of the IMUs, as large as `[sensors]` of `config/vehicle.toml` says; the counted rotor speeds are exact |
| `mismatch` | each cable off by up to 1 cm, the load's mass by up to 5 %, the strength of each aircraft's rotors by up to 5 %, each cable up to twice as stiff |

```bash
build/slung_load/fly_seeds lag,noise,mismatch,wind,sensed 1 10        # ten loops in one process, without the bus
```

`[effects.push]`, `[effects.gust]`, `[effects.knock]` and `[effects.cell]` add a push on the load, a gust, a knock on aircraft 1
and a lie of its load cell. With the name of a fault (`test/flight.h` has them)
`fly_seeds` flies with it:

```bash
build/slung_load/fly_seeds lag,noise,mismatch,wind,sensed 1 10 loop mpc_loop      # the MPC falls silent at the bottom of the loop
build/slung_load/fly_seeds lag,noise,mismatch,wind,sensed,wind=6 1 10             # a mean wind of 6 m/s
```

## When something fails

There is no place in a loop to stop at, so nothing has to be decided when something fails there. Each aircraft has the plans
and hears which one is flown. When no path has come for 0.5 s it goes over, within 1.4 s, from its last path to its own part
of the plan, and hovers where that ends. It does so whether the MPC, the load's estimator, a load cell or the radio is at
fault. When paths come again it follows them, unless they are old; an MPC that has been silent that long begins anew from
the plan.

What does need a decision is made before: a plan begins only while the supervisor is content, and one that is announced is
taken back, until 0.5 s before its start: all have to hear it in time. A plan that has begun is finished, and an order that
would make the formation jump is refused; a mission that starts again in the middle of a loop does no harm.

Survived, with every effect on, each alone, and with a hover at the end. `test_flight` flies the faults, with two seeds each;
they, the wind, the mismatch and the 95 % were flown with `fly_seeds`, seeds 1 to 10. With taut cables:

| | |
|---|---|
| for good, in the loop | the MPC, the load's estimator, a load cell, the load's IMU, or an aircraft that the load no longer hears |
| in the loop | an MPC, a load cell or an aircraft that is silent for a while and comes back; 95 % of the paths lost; what the aircraft say 20 ms late |
| in hover and on the way back | 10 N on the load for 0.5 s; a gust of 5 m/s; no MPC any more |
| the whole loop | a mean wind of 6 m/s, though with nearly slack cables (0.2 N); rotors up to 15 % off |
| in hover and in the loop, for good | the load cell of an aircraft that says 0, twice as much or 8 N more |

With cables that go slack and are taut again. The MPC flies on, but for a load cell that is not believed: then there is no
formation, and each aircraft flies alone. A knock on an aircraft looks like that too, until 0.5 s after it:

| | |
|---|---|
| in hover and on the way back | a knock of 40 N on one aircraft for 0.3 s: its cable is slack once, for 0.6 s, and the load at most 25 cm off; 35 N up on the load for 0.4 s: all four are slack, for up to 1.1 s, and the load falls 1.4 m |
| the whole loop | a mean wind of 9 m/s, 1.3 m off at most; a load up to 40 % lighter or heavier than in the file, 0.8 m; three times the mismatch above; a load cell that says half or is stuck at 10 N, 0.6 m |

**Not survived:**

- a mean wind of 10 m/s in the loop (the supervisor begins none above 5), or a load 50 % off: 2 loops of 10 do not end where
  they should. In such a wind honest load cells are doubted, and without all four there is no formation for the MPC to fly;
- 50 N up on the load for 0.4 s, which throws it above the aircraft: 6 of 10 are lost in hover;
- a load cell that is off by a little. Less than 4 N in the loop is not noticed: with 2 N the load flies 25 cm beside its path
  and cables go slack, 3 N lose 1 loop of 10. One that drifts is noticed at about 6 N, and one that lies from the start is
  believed, though its pull then looks like wind and the supervisor begins no plan;
- rotors that grow 8 % weaker in flight: their aircraft flies on, but its load cell is doubted for good, so no plan begins;
- an aircraft without position fixes for more than 3 s. Its IMU alone drifts away, and it pulls the load with it;
- an estimator or a controller of an aircraft that crashes: it flies on neither;
- what the aircraft say more than 20 ms late: from 30 ms on a cable may go slack, and at 50 ms the loop may be lost.

## One controller of the whole machine

`launch.sh whole` flies without the MPC and the estimators. One node hears every sample of every sensor and says 1000 times a second what
all sixteen rotors do. The loop is `data/loop_free_plan.csv`, in a formation that no angle was given for, and 2 s shorter.

| Node | Rate | Does |
|---|---|---|
| `formation_controller` | 1 kHz | one filter over the aircraft, the load, the cables and the air, 500 times a second, and one gain over all of them, looked up along the plan |
| `uav_onboard`, four times | 1 kHz | passes on what its rotors are told; says where the aircraft is; without a command for 20 ms it flies its own part of the plan, as `uav_controller` does |

The simulator, the supervisor, the mission and the view are the same programs with other files (`config/*_whole.toml`).

- **The gains are made before the flight.** Nine for each plan: one for four aircraft, and one for each cable that can break and each aircraft
  that can die. They take two to three minutes for the two plans, once, and 290 MB in `~/.cache/slung_load`; `launch.sh whole` makes them
  if they are not there (`whole_designs` does it alone). Another vehicle, plan or weight gets files of its own.
- **Three go on.** A broken cable is found within about 50 ms, and the other three finish the loop. The supervisor begins no other plan then,
  unless `slack_s` in `config/flight_supervisor_whole.toml` says so.
- **What it knows is moved on to now** with the model and the same gain, so some milliseconds between a sample and a rotor do no harm.
- **When it dies** the aircraft finish the plan by themselves. When it is back it waits until all has hung still for 3 s, and takes over.

`harsh = true` in `config/slung_load_sim_whole.toml` makes the world as rough as a real one is thought to be: stiff cables, jets of the
rotors, late commands, fixes that wander. `[effects.cut]` there breaks a cable, `[effects.dead]` stops the rotors of an aircraft.

Seen live on a laptop (macOS, which promises no times), the load off its plan:

| | |
|---|---|
| five loops with every effect on | 0.8 to 1.1 cm RMS, 2.5 cm at most (the MPC in its own loop: 3.3 and 9) |
| the harsh world | 2 to 4 cm RMS, 12 cm at most |
| the harsh world, and a cable breaks in the loop | 49 cm at most, 3 cm at the end |
| the controller is killed in the loop | 3.5 cm at most until its end; back 7.5 s later |

There were 990 commands a second, 1 of 100 later than 2.5 ms after the one before it, with samples that were mostly 0 or 1 ms old. A step takes
0.11 ms of the processor when the filter runs, 0.19 at most, and 0.006 when it does not; `/formation_controller/step_ms` and
`step_cpu_ms` say it live, where a laptop that has little to do takes twice as long.

It does not go on after a second loss, nor alone after a first one: when the controller dies with a cable broken, the aircraft fly on as if it was
whole. How it compares with other laws is in `lab/`.

## The files

| | |
|---|---|
| `config/vehicle.toml` | every physical value and limit |
| `data/` | the plans: states and inputs every 0.05 s (`loop_guess.csv` is where the planner of the loop starts) |
| `lab/` | the bench on which control laws are compared; not built by default |
| `solver/` | the MPC as C that acados generated; not edited by hand |
| `tools/` | the model, the planner, the MPC and their tests, in Python; nothing that is built or flown needs them |

```bash
cd systems/slung_load/tools
./setup.sh                                   # once: a virtual environment and acados, both outside git
eval "$(./setup.sh)"
python -m slung_load.plan check              # can rotors fly the loop, and is it one
python -m slung_load.closed_loop loop        # the MPC flies it, with a load 5 % too heavy
python -m slung_load.plan loop               # find the loop again, about 5 minutes
python -m slung_load.plan back_free          # the way back from the end of loop_free_plan.csv
python -m slung_load.export                  # write solver/ again, after a change to the MPC or the vehicle
python -m slung_load.flight flight.mcap      # was a recorded flight good (its docstring has the topics)
pytest
```
