# How the network learnt it

```bash
python3 -m venv build/learn_venv && build/learn_venv/bin/pip install torch numpy
learn="build/learn_venv/bin/python systems/play_catch/learn/train.py --library $(ls build/play_catch/libplay_catch_learn.*)"
$learn --out build/one_world --hours 6 --memory 0 --strength 0                             # in the world of the file
$learn --out build/learnt --hours 5 --begin build/one_world/best.weights                   # on from there: in many worlds, with a memory
cp build/learnt/best.weights systems/play_catch/config/flow.weights
build/play_catch/play_tosses systems/play_catch/config/flow.weights 1 100 10 1             # how good it is in other worlds; also: teacher, classical
```

The hours are what it was given on a laptop with 10 cores (M1 Pro). In both it got better slowly, and nearly to the end. The first of the two was run with an earlier version of the script, without the recorded games and the last miss among its inputs.

The games are played in C++ on all cores, by the same planner, tracker and controllers that the nodes run (`learn.cpp`). Python only does the
learning, and nothing of it is needed to play: `src/network.cpp` reads the weights.

1. **A motion is searched for** (`search_motion`): 28 numbers that say through which three poses the net goes while it catches and throws, placed by where
   the ball comes down. They are in `teacher.toml`; the search need not be run again.
2. **The network imitates it.** It sees what the planner knows, and never the truth. From round to round it flies more of the throws itself, and the
   teacher only says what it would have done.
3. **It improves by trial** (PPO): for a ball that comes back near the kid's chest, against time in the net, contacts and an aircraft near the kid. Only the
   critic, which is thrown away afterwards, sees the truth.
4. **It gets a memory and other worlds.** Three games of four are played in a world in which thirteen values that nobody has measured are off
   (`worlds.h`). First the memory alone learns, from 1200 recorded games, to tell those values from what it sees: after one throw it can tell some four
   fifths of how far off the thrust is, and two fifths of the ball's mass. From fewer games it only learns them by heart. Then the whole goes on as in 3, over games of four throws.

Seeds 1 to 1000 are for measuring and were neither searched nor trained with.

## The guide of the stroke

`config/stroke.toml` was not learnt by a network. Its motion was searched for as the teacher's was, then improved by a fit: of a thousand throws whose values were
all a little off at random, a linear fit says at once what each of its values does to the miss, its scatter and the climb. The guide is fitted to throws that are
pushed at random (`explore_throws.cpp`, `fit_guide.py`), first without a guide, then with the one that came of it, and again after every change of the machine or
of the motion:

```bash
stroke=systems/play_catch/config/stroke.toml
build/play_catch/explore_throws $stroke 1 60 12 0 0.12 build/a.bin        # in the world of the file. Without [[aim.steps]] in the file nobody guides
build/play_catch/explore_throws $stroke 1 60 12 1 0.12 build/b.bin        # and in other worlds
python systems/play_catch/learn/fit_guide.py $stroke build/a.bin build/b.bin
build/play_catch/explore_throws $stroke 1 60 7 0 0.12 build/c.bin         # guided by what was fitted
build/play_catch/explore_throws $stroke 1 60 9 1 0.12 build/d.bin
python systems/play_catch/learn/fit_guide.py $stroke build/a.bin build/b.bin build/c.bin build/d.bin
```

What a push does is told by the part of it that was drawn. A guide pushes against the miss that it foresees, so whoever fits its pushes as well finds that they do less than they do.

That is an hour on a laptop. All of it was played with seeds 1 to 60.
