# A kid, a ball and three aircraft with a net

A kid throws a ball, three small multirotors with a triangular net between them catch it and throw it back, and the kid throws
again: a simulated game, as a system of Hypha nodes in C++. No throw is planned beforehand. Each is drawn at random, and what
flies knows of the ball only what a radio and an accelerometer in it say.

```bash
cmake -S systems/play_catch -B build/play_catch -DCMAKE_PREFIX_PATH=$PWD/.sdk -DCMAKE_BUILD_TYPE=Release
cmake --build build/play_catch --parallel     # the first time also MuJoCo
systems/play_catch/launch/launch.sh up        # the kid plays on and on
systems/play_catch/launch/launch.sh flow      # the same, but a neural network catches and throws back in one motion
systems/play_catch/launch/launch.sh stroke    # the same, but it throws in a high arc, and a stroke that is guided takes the place of the network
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
| `catch_planner` | 50 Hz | how the net is held: it waits, catches, lets the ball come to rest, throws, or does it all in one motion; a path for each aircraft |
| `aircraft_estimator`, three times | 1 kHz | where one aircraft is, by slung_load's filter |
| `aircraft_controller`, three times | 1 kHz | one aircraft: from its path to the speeds of its rotors, and what the net pulls at it |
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
  the ball has left again. It sees 57 numbers, all of them from what the aircraft, the tracker and the planner know: how the net moves, where
  the ball is, will come down and how sure that is, and where its last throw passed the kid.
- **The limits are not the network's.** What it asks for is flown only if the net can still be stopped afterwards without an aircraft coming too near to
  the kid, to another or to the ground, and only if the rotors can do it. Else the last path that was found good is flown to its end. The tests put pilots
  that say nonsense in its place.
- **It has a memory of 32 numbers**, which it keeps over a rally, and learnt in worlds that were each a little different: the mass and drag of the ball and
  the net, the thrust, the wash, the wind and more. It is not told in which it is.
- **It learnt from a searched motion and then by trial and error** in the simulator, eleven hours on a laptop: [learn/README.md](learn/README.md).

## A throw that is one

With `launch.sh stroke` the aircraft close in under the ball, go up with it and fly apart: the net snaps tight and throws the ball, which climbs a metre
more after it has left.

- **The motion is a chain of quintics through three poses** (`config/stroke.toml`), placed by where the ball comes down. It can be drawn anew at any
  moment, and what is left of it stays the same path. So it can be changed while it is flown.
- **It is guided as a missile is: by how far it would miss if nobody steered any more.** Six times while the ball is in the net `Guide` foretells where this
  throw will pass the kid, and has the net go faster or slower, forward and sideways, for it to pass at the chest. It goes by the tracker, by how far each
  aircraft is off its path, and by how the strings pull: that tells where in the net the ball lies. Both the forecast and what a push does are linear, and
  were [fitted](learn/README.md) to throws that had been pushed at random. No network is in it.
- **It learns its habit.** What all throws of a rally have in common, too far or too far to the left, a Kalman filter learns from one to the next, also from a
  throw that nobody caught.
- **It feels how much the air slows the ball** before it has thrown it once: the ball's accelerometer measures nothing else while it flies. A ball that the air
  slows by half as much again would fall some 0.3 m short.
- **It does not go for what cannot be.** In the first tenths of a second the stations may say that the ball comes down 2.5 m away. The kid throws to within
  its reach, and that counts for more the less has been seen yet. Before that was so, the aircraft set off for such places and had to tilt by 60 degrees to come
  back in time; that was most of the contacts.
- **The strings stay out of the rotors.** An aircraft that tilts towards its own string by more than 31 degrees above it has it in the rotors. The
  strings' and the rotors' directions follow from the course, so that is known before it is flown: the net goes along with the ball less where it must, and
  brakes long, though it stops to climb sooner, so that it does not go up beside the ball. On the way back it sinks no faster than 1.3 m/s: at 1.9 a net floats, and comes up into the rotors. A longer
  string hangs at the same angle, and that the net waits looser was not seen to help.
- **It is another machine by 2 cm**: for the stroke the string is tied to a peg 6 cm below the middle of the aircraft (`config/world_peg.toml`), for the other planners at 4 cm, where
  those 31 degrees are 22. At 9 cm the aircraft tipped over: the string's pull at that lever is more than their rotors can hold. The planner that waits until the ball lies still
  brought only 83 of 100 back with the peg, and came nearer than 2.5 m to the kid 18 times: its swing was searched for without.
- **What no aircraft can do is not flown**, and the limits towards the kid are those of the network's planner.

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

Both planners again and three more, a thousand throws each and the same for all. In the world of `config/world.toml`, which the planners take for the real
one, and in others, where thirteen of its values are off by up to 5 to 100 % (`learn/worlds.h`) and nobody who flies is told:

| | at rest first (`up`) | searched motion | network, learnt in one world | network, learnt in many | the same with a memory (`flow`) |
|---|---|---|---|---|---|
| time in the net, median | 5.8 s | 1.16 s | 1.15 s | 1.15 s | 1.15 s |
| **world of the file:** came back | 998 | 907 | 979 | 968 | 983 |
| something touched an aircraft | 3 | 71 | 55 | 93 | 62 |
| nearest to the kid | 2.57 m | 2.50 m | 2.59 m | 2.55 m | 2.59 m |
| **other worlds:** came back | 888 | 827 | 894 | 928 | 944 |
| something touched an aircraft | 28 | 154 | 143 | 152 | 144 |
| nearest to the kid | 1.99 m | 2.58 m | 2.53 m | 2.49 m | 2.57 m |

```bash
build/play_catch/play_tosses systems/play_catch/config/flow.weights 1 100 10     # or: teacher, classical
build/play_catch/play_tosses systems/play_catch/config/flow.weights 1 100 10 1   # in other worlds
```

- **Where the guesses are right the slow way is the best one. Where they are wrong the network brings more balls back**, and five times as quickly.
- **Something touches an aircraft in every 16th throw**, in other worlds in every 7th. The simulator only counts that; a real aircraft may well fall from
  it. Learning in many worlds did not help there.
- **What the memory is good for is only partly known.** On 2000 more throws in other worlds the network with a memory brought 3.6 % more back than the one
  without (95 % sure: 2.4 to 5.0). But with its memory wiped before each throw it lost only 0.9 % of them (0.1 to 1.8). So little of it is learnt from one throw for
  the next. The rest is what it feels within a throw, or luck: each was trained only once.
- **The 2.5 m to the kid do not quite hold in other worlds**: in 2 of those 2000 throws an aircraft came nearer, to 2.44 m. The slow planner, which does not check
  its paths, came to 1.99 m.
- On a finer net, 14 edges instead of the 12 it learnt with, it plays the same within chance: of 300 throws 296 came back and 28 ended with a touch,
  against 294 and 19.

The guided stroke (`stroke`) throws the ball, which the planners above only tip out of the net: with them it climbs 0.1 to 0.2 m. A thousand throws, seeds 201 to 300, with
none of which anything was tuned; in brackets where it may lie, 95 % sure:

| | world of the file | other worlds |
|---|---|---|
| came back | 964 (952 to 975) | 903 (883 to 922) |
| something touched an aircraft | 2 (0 to 5) | 4 (1 to 8) |
| did not touch the net | 0 | 0 |
| climbed from the net, median | 0.98 m | 0.94 m |
| time in the net, median | 1.01 s | 1.02 s |
| nearest to the kid | 2.63 m | 2.61 m |

```bash
build/play_catch/play_tosses stroke 201 100 10        # with a 1 behind it in other worlds
```

- **The table before this one was measured when the net was not yet pulled beyond taut.** Since it is, `flow` plays worse, until its network is trained anew: of 300 throws,
  seeds 101 to 130, 245 came back and 32 ended with a touch. The slow planner (`up`) plays as before: 297 back, no touch.
- **The slow way still brings the most balls back.** One that climbs a metre is in the air for longer, and goes astray farther.
- **What is left is mostly chance.** Those that do not come back mostly fall a little short of the kid's arms: they scatter by 0.22 m along the way and 0.17 m across it, in other
  worlds by 0.28 and 0.19 m. Of that a model that is not linear foresees nothing more. Of a thousand balls 4 are lost in the net, in other worlds 14: they roll
  out over the hem behind them.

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
