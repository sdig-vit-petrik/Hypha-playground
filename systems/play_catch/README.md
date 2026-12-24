# A kid, a ball and three aircraft with a net

A kid throws a ball, three small multirotors with a triangular net between them catch it and throw it back, and the kid throws
again: a simulated game, as a system of Hypha nodes in C++. No throw is planned beforehand. Each is drawn at random, and what
flies knows of the ball only what a radio and an accelerometer in it say.

```bash
cmake -S systems/play_catch -B build/play_catch -DCMAKE_PREFIX_PATH=$PWD/.sdk -DCMAKE_BUILD_TYPE=Release
cmake --build build/play_catch --parallel     # the first time also MuJoCo
systems/play_catch/launch/launch.sh up        # the kid plays on and on
systems/play_catch/launch/launch.sh flow      # the same, but a neural network catches and throws back in one motion
systems/play_catch/launch/launch.sh throw     # the next ball at once; `throw wide`: one that nobody gets to
systems/play_catch/launch/launch.sh down
```

Foxglove: connect to `ws://localhost:8768` and import `launch/foxglove_layout.json`. With `kid_plays_alone = false`
in `config/catch_sim.toml` the kid throws only when it is told to.

## The nodes

| Node | Rate | Does |
|---|---|---|
| `catch_sim` | 1 kHz | the world, the kid, `/clock`, the sensors and, under `/truth`, the truth; holds everything still until all three aircraft send speeds |
| `ball_tracker` | 50 Hz | where the ball is, where and when it will come down, and how sure that is |
| `catch_planner` | 50 Hz | how the net is held: it waits, catches, lets the ball come to rest, throws; a path for each aircraft |
| `catch_planner_flow` | 50 Hz | the same in one motion, in its place with `launch.sh flow` |
| `aircraft_estimator`, three times | 500 Hz | where one aircraft is, by slung_load's filter |
| `aircraft_controller`, three times | 500 Hz | one aircraft: from its path to the speeds of its rotors |
| `catch_view` | 30 Hz | transforms, the model, the net, the ball's trail and its predicted flight, the score, for Foxglove |

What flies never reads `/truth`, the kid or its button; a test keeps it so. The launch runs in the open loop: the simulator keeps
to the wall clock and waits for nobody.

## How it plays

- **The ball is tracked by radio.** Four UWB stations on the ground measure their distance to it 50 times a second, 50 ms late, and
  each is wrong by up to some 20 cm, always by the same. The tracker learns by how much. That the ball flies it knows from the
  accelerometer: nothing pushes it then. How a kid throws it knows beforehand, though not the throw: each flight that starts near the
  kid is first taken for a middling one at the net.
- **The net goes where the ball will come down**, and the path is made anew every 20 ms as the prediction gets better, until 0.3 s
  before the ball is there. The net leans towards the ball and goes with it a little, and closes around it.
- **The ball has to lie still before it is thrown.** So the planner waits 2 s. There the aircraft also know where the ball
  is, and the tracker learns from that.
- **The throw is one swing**, forward, up and over, while the net is drawn tight. A search in the simulator found it. It is the same each
  time but for its strength and its direction, which the planner corrects by where its last throws went.
- **After the swing the net is the danger.** It is light and flies on up into the rotors. So the aircraft stay apart, brake for 1.3 s
  and lean back meanwhile.

## In one motion

With `launch.sh flow` the ball does not come to rest: the net gives way under it and is on its way back up when the ball has reached its bottom.

- **A small network says every 20 ms how the net is to be accelerated**: its middle, its two leans and how wide it is, from the kid's release until
  the ball has left again. It sees 54 numbers, all of them from what the aircraft, the tracker and the planner know: how the net moves, and where
  the ball is, will come down and how sure that is.
- **The limits are not the network's.** What it asks for is flown only if the net can still be stopped afterwards without an aircraft coming too near to
  the kid, to another or to the ground, and only if the rotors can do it. Else the last path that was found good is flown to its end. The tests put pilots
  that say nonsense in its place.
- **It learnt from a searched motion and then by trial and error** in the simulator, a night on a laptop: [learn/README.md](learn/README.md).

The other planner corrects its throw by where the last ones went. The network does not.

## How well

A hundred rallies of ten throws, with noise, rotor lag, mismatch, the wash of the rotors and a draught, seeds 1 to 100:

| | |
|---|---|
| caught | 1000 of 1000 |
| came back to within 0.5 m of the kid's chest | 998 of 1000 |
| net or string touched an aircraft (nearer than 10 cm to its middle) | 3 of 1000 |
| nearest that an aircraft came to the kid, and to another | 2.57 m, 1.22 m |
| fastest that the ball came back | 6.6 m/s |

```bash
build/play_catch/play_rallies 1 100       # the same, in one process, without the bus: some minutes
```

Before the air acted on the net these numbers were 998 caught, 973 back and 10 touched, and they were worth little: the swing that made them
brought none of 100 back, about a metre short, as soon as the net had drag and the rotors blew at it. The swing was searched for anew in
the new air. That it then became better than before is the drag's doing: it calms the net after the swing. It also shows how much
all of this hangs on values that nobody has measured.

The same throws, a thousand each:

| | at rest first (`up`) | searched motion | network (`flow`) |
|---|---|---|---|
| caught | 1000 | 999 | 1000 |
| came back | 998 | 907 | 975 |
| net or string touched an aircraft | 3 | 71 | 57 |
| time in the net, median | 5.8 s | 1.16 s | 1.15 s |
| off the kid's chest, median of those that came back | 0.09 m | 0.22 m | 0.18 m |
| nearest that an aircraft came to the kid | 2.57 m | 2.50 m | 2.60 m |

```bash
build/play_catch/play_tosses systems/play_catch/config/flow.weights 1 100   # or: teacher, classical
```

So the network is five times as quick and better than the motion it learnt from, and the slow way is still the more reliable one. Most of all **something
touches an aircraft in every 17th throw**. The simulator only counts that; a real aircraft may well fall from it.
On a finer net, 14 edges instead of the 12 it learnt with, it plays the same within chance: of 300 throws 293 came back and 26 ended with a touch,
against 291 and 19.

## What is not real

- Every value of the aircraft, the net and the ball is a guess or from a data sheet (`config/world.toml`), and nothing was measured.
- The air is simple. Each point of the net has drag, the wash of an aircraft is a round jet that widens and keeps its momentum, and a draught of at most
  0.5 m/s stays the same for a rally. The wash is there at once, however far below; it is not bent or held up by the net; an aircraft loses no
  thrust in the wash of another; and there are no gusts.
- The net is cloth sewn with a pocket 20 cm deep, as a lacrosse stick has. A flat one let the ball roll out. It is computed as a grid with 12 edges
  along each side. With 8 the ball lay on a facet somewhere and one throw in ten went wrong; before it had drag, 14 and 16 played as 12 does.
- The kid stands still, catches whatever comes within its arms, and does not run. Nothing here is safe to fly near a person: the
  2.5 m are a number that the planner's tuning keeps, not something that is watched in flight.
- A ball thrown out of reach may hit an aircraft. None of them dodges.
