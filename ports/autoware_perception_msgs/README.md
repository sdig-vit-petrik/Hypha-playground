# autoware_perception_msgs

Not a port (no CMakeLists.txt): the messages of `autoware_perception_msgs` (`autoware_msgs` 1.13.0, Apache License 2.0) that the perception ports
use (`DetectedObject`, `DetectedObjectKinematics`, `DetectedObjects`, `ObjectClassification`, `Shape`, and the tracks `TrackedObject`,
`TrackedObjectKinematics`, `TrackedObjects`), as they are. The ports declare the package from here
because one build (`systems/autoware`) holds several of them and `hypha_generate_messages` takes a package from one directory only.
