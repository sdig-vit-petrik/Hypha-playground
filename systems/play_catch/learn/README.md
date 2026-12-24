# How the network learnt it

```bash
python3 -m venv build/learn_venv && build/learn_venv/bin/pip install torch numpy
build/learn_venv/bin/python systems/play_catch/learn/train.py --library build/play_catch/libplay_catch_learn.* --out build/learnt --hours 6
cp build/learnt/best.weights systems/play_catch/config/flow.weights
build/play_catch/play_tosses systems/play_catch/config/flow.weights 1 100      # how good it is; also: teacher, classical
```

On a laptop with 10 cores (M1 Pro) the imitation takes some minutes and the rest the 6 hours that it is given. It was still getting a little better at their end.

The games are played in C++ on all cores, by the same planner, tracker and controllers that the nodes run (`learn.cpp`). Python only does the
learning, and nothing of it is needed to play: `src/network.cpp` reads the weights.

1. **A motion is searched for** (`search_motion`): 28 numbers that say through which three poses the net goes while it catches and throws, placed by where
   the ball comes down. They are in `teacher.toml`; the search need not be run again.
2. **The network imitates it.** It sees what the planner knows, and never the truth. From round to round it flies more of the throws itself, and the
   teacher only says what it would have done.
3. **It improves by trial** (PPO): for a ball that comes back near the kid's chest, against time in the net, contacts and an aircraft near the kid. Only the
   critic, which is thrown away afterwards, sees the truth.

Seeds 1 to 1000 are for measuring and were neither searched nor trained with.
