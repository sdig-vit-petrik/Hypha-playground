# Four aircraft, one load

Four multirotors carry a load on cables, one at each corner, through a vertical loop. The plan is a system of Hypha nodes; so
far there is only what has to be true before they are worth writing: a model, a loop that real rotors can fly, and an MPC that
follows it. No aircraft that has to be stabilised, no sensors and no wind are in here yet.

| | |
|---|---|
| `config/vehicle.toml` | every physical value and limit |
| `data/loop_plan.csv` | the loop: states and inputs every 0.05 s |
| `data/loop_guess.csv` | where the planner starts: the load and the cables of a run recorded for the thesis |
| `tools/` | the model, the planner, the MPC and their tests, in Python; nothing that is built or flown needs them |

```bash
cd systems/slung_load/tools
./setup.sh                                   # once: a virtual environment and acados, both outside git
eval "$(./setup.sh)"
python -m slung_load.plan check              # can rotors fly the loop, and is it one
python -m slung_load.closed_loop loop        # the MPC flies it, with a load 5 % too heavy
python -m slung_load.plan loop               # find the loop again, about 5 minutes
pytest
```

The nose of an aircraft is not planned: rotors make so little torque about their own axis that holding a heading through
the top of the loop would ask more of them than the loop does.
