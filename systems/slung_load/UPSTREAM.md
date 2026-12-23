# Upstream: none (a thesis, and the libraries it is built with)

`slung_load` is written here. The problem, the values of `config/vehicle.toml` that it says are the thesis's, and the
manoeuvre come from Vít Petřík, *Autonomous Control of a Suspended Spotlight Using Multi-UAV System*, master's thesis,
Czech Technical University in Prague, 2026.

`data/loop_guess.csv` is data of the thesis: the load's pose and the directions of the cables in its recorded run of the
loop (`loop_sqp_sim.npz`), rounded. No code of it is copied. The model, the planner and the MPC are new: the split between a
central MPC on a taut-cable model and a controller on each aircraft follows S. Sun et al., *Agile and Cooperative Aerial
Manipulation of a Cable-Suspended Load*, Science Robotics 10 (107), 2025.

## What the nodes are built with

CMake fetches both; nothing of them is committed but the C in `solver/`, which acados v0.6.2 generated from
`tools/slung_load/mpc.py` with CasADi 3.7.2.

| What | Where from | Licence |
|---|---|---|
| MuJoCo | https://github.com/google-deepmind/mujoco, tag `4.0.1` | Apache-2.0 |
| acados, HPIPM, BLASFEO | as below | BSD-2-Clause |

## What the tools use

Nothing below is committed: `tools/setup.sh` fetches it.

| What | Where from | Licence |
|---|---|---|
| acados | https://github.com/acados/acados, tag `v0.6.2` (`87c18f18fbcbf86527eb264de4898fb735f7929b`) | BSD-2-Clause |
| HPIPM, BLASFEO | the submodules of that tag | BSD-2-Clause |
| CasADi, with IPOPT and MUMPS in its wheel | PyPI, `casadi` 3.7.2 | LGPL-3.0-or-later; IPOPT EPL-2.0, MUMPS CeCILL-C |
| MuJoCo, NumPy, SciPy, Matplotlib (which acados imports), pytest | PyPI, `tools/requirements.txt` | Apache-2.0, BSD-3-Clause, BSD-3-Clause, PSF-based, MIT |
| mcap, mcap-ros1-support | PyPI, `tools/requirements.txt` | MIT |
