# Four aircraft, one load

Four multirotors carry a load on cables, one at each corner, through a vertical loop, as a system of Hypha nodes in C++.
The world is MuJoCo. So far every node reads the simulator's truth: there are no sensors, no wind and no rotor lag yet.

```bash
cmake -S systems/slung_load -B build/slung_load -DCMAKE_PREFIX_PATH=$PWD/.sdk -DCMAKE_BUILD_TYPE=Release
cmake --build build/slung_load --parallel     # the first time also MuJoCo and acados
systems/slung_load/launch/launch.sh up        # hover, the loop, hover, back, and again
systems/slung_load/launch/launch.sh down
```

Foxglove: connect to `ws://localhost:8767` and import `launch/foxglove_layout.json`.

## The nodes

| Node | Rate | Does |
|---|---|---|
| `slung_load_sim` | 1 kHz | the world, `/clock` and the truth; holds everything still until all four aircraft send speeds |
| `slung_load_mission` | 10 Hz | says which plan is flown and since when, or where to hover |
| `formation_mpc` | 20 Hz | the paths of all four hooks for the next 2 s |
| `uav_controller`, four times | 500 Hz | one aircraft: from the path of its hook to the speeds of its rotors |
| `slung_load_view` | 30 Hz | transforms, the model and the load's trail, for Foxglove |

An aircraft knows itself, the pull of its own cable and its own path, and nothing of the other three. The launch runs in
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
- **The nose is free.** Rotors make so little torque about their own axis that holding a heading through the top of the loop
  would ask more of them than the loop does. It is only damped, and brought back once the aircraft is upright.

## The files

| | |
|---|---|
| `config/vehicle.toml` | every physical value and limit |
| `data/` | the plans: states and inputs every 0.05 s (`loop_guess.csv` is where the planner of the loop starts) |
| `solver/` | the MPC as C that acados generated; not edited by hand |
| `tools/` | the model, the planner, the MPC and their tests, in Python; nothing that is built or flown needs them |

```bash
cd systems/slung_load/tools
./setup.sh                                   # once: a virtual environment and acados, both outside git
eval "$(./setup.sh)"
python -m slung_load.plan check              # can rotors fly the loop, and is it one
python -m slung_load.closed_loop loop        # the MPC flies it, with a load 5 % too heavy
python -m slung_load.plan loop               # find the loop again, about 5 minutes
python -m slung_load.export                  # write solver/ again, after a change to the MPC or the vehicle
python -m slung_load.flight flight.mcap      # was a recorded flight good (its docstring has the topics)
pytest
```
