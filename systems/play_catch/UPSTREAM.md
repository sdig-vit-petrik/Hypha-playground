# Upstream: none

`play_catch` is written here. That three quadrocopters can throw and catch a ball with a net was shown by R. Ritz, M. W. Müller,
M. Hehn and R. D'Andrea, *Cooperative Quadrocopter Ball Throwing and Catching*, IROS 2012; no code or data of theirs is used.

What a single aircraft needs (its vehicle, filter and messages) comes from `systems/slung_load`, by its `aircraft.cmake`.

CMake fetches what follows; nothing of it is committed.

| What | Where from | Licence |
|---|---|---|
| MuJoCo | https://github.com/google-deepmind/mujoco, tag `4.0.1` | Apache-2.0 |
