## Notes on the differences (written by hand; an experiment outside `compare-ros.sh`)

Measured on the paced run of the report of 2026-11-26, Hypha commit `f8572bf6302a`. Not
repeated by the script.

The two nodes differ by up to about 2e-5 in the orientation on the paced run, where neither
node lost a sample. To see where that comes from, the same input file went through a 30 line
program (not in this repository) that calls the filter classes of each side directly: the
node's start (`StatelessOrientation::computeOrientation` of the first sample, `setOrientation`),
`dt` from the stamps, `madgwickAHRSupdate` for every row, orientation printed with 17 digits.
The upstream sources (`.upstream/imu_filter_madgwick`, the ROS 1 `imu_filter.cpp` and
`stateless_orientation.cpp`) were built in the ROS image with g++ 9.4.0, the port's copies
(`ports/imu_filter_madgwick`, `imu_filter.cpp` and `stateless_orientation.cpp` as ported) in the
Hypha builder with g++ 15.2.0, each with `-O2`, `-O2 -ffp-contract=off` and, for the port, `-O3`.
Largest absolute difference of the orientation over the 300 stamps of the paced run:

| compared | largest difference |
|---|---|
| ROS 1 node vs program, upstream source, g++ 9.4 `-O2` | 0 (bit for bit) |
| Hypha node vs program, port source, g++ 15.2 `-O3` (the port's Release build) | 0 (bit for bit) |
| ROS 1 node vs Hypha node | 2.104e-05 |
| upstream g++ 9.4 vs port g++ 15.2, both `-O2 -ffp-contract=off` | 0 (bit for bit) |
| upstream g++ 9.4 vs port g++ 15.2, both `-O2` | 1.391e-06 |
| port g++ 15.2 `-O2` vs `-O3` | 1.965e-05 |
| port g++ 15.2 `-O2` vs `-O2 -ffp-contract=off` | 9.989e-06 |

So on this input the node's start, its `dt` and the filter classes agree in logic, and the
difference of the two nodes is produced by how the unchanged filter source was compiled
(floating-point contraction and optimisation level of the two toolchains): the filter amplifies
rounding differences to this size. The program covers the filter only, not the node's pairing of
the magnetometer message, the output messages or the transport; the orientation of each node
equals the program's bit for bit, so on this input none of them changes the value.
