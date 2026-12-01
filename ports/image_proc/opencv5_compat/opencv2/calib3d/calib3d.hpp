#pragma once
// OpenCV 5 has no <opencv2/calib3d/calib3d.hpp> (calib3d is split into calib and 3d): upstream's include of it, for a build against 5.x
// (the Homebrew of a developer's Mac; the builder image has 4.10).
#include <opencv2/calib3d.hpp>
