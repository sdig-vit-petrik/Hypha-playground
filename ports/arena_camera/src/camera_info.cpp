#include "arena_camera/camera_info.h"

#include <hypha/hypha.h>

HYPHA_LOG_MODULE_INIT("arena_camera")

namespace arena_camera {

sensor_msgs::CameraInfo uncalibratedCameraInfo(const std::string& frame_id, uint32_t width, uint32_t height)
{
    sensor_msgs::CameraInfo cam_info_msg;
    cam_info_msg.header.frame_id = frame_id;

    // The image dimensions with which the camera was calibrated. Normally
    // this will be the full camera resolution in pixels. They remain fix, even
    // if binning is applied
    // rows and colums
    cam_info_msg.height = height;
    cam_info_msg.width = width;

    // The distortion model used. Supported models are listed in
    // sensor_msgs/distortion_models.h. For most cameras, "plumb_bob" - a
    // simple model of radial and tangential distortion - is sufficient.
    // Empty D and distortion_model indicate that the CameraInfo cannot be used
    // to rectify points or images, either because the camera is not calibrated
    // or because the rectified image was produced using an unsupported
    // distortion model, e.g. the proprietary one used by Bumblebee cameras
    // [http://www.ros.org/reps/rep-0104.html].
    cam_info_msg.distortion_model = "";

    // The distortion parameters, size depending on the distortion model.
    // For "plumb_bob", the 5 parameters are: (k1, k2, t1, t2, k3) -> float64[] D.
    cam_info_msg.D = std::vector<double>(5, 0.);

    // Intrinsic camera matrix for the raw (distorted) images.
    //     [fx  0 cx]
    // K = [ 0 fy cy]  --> 3x3 row-major matrix
    //     [ 0  0  1]
    // Projects 3D points in the camera coordinate frame to 2D pixel coordinates
    // using the focal lengths (fx, fy) and principal point (cx, cy).
    cam_info_msg.K.fill(0.0);

    // Rectification matrix (stereo cameras only)
    // A rotation matrix aligning the camera coordinate system to the ideal
    // stereo image plane so that epipolar lines in both stereo images are
    // parallel.
    cam_info_msg.R.fill(0.0);

    // Projection/camera matrix
    //     [fx'  0  cx' Tx]
    // P = [ 0  fy' cy' Ty]  --> # 3x4 row-major matrix
    //     [ 0   0   1   0]
    // By convention, this matrix specifies the intrinsic (camera) matrix of the
    // processed (rectified) image. That is, the left 3x3 portion is the normal
    // camera intrinsic matrix for the rectified image. It projects 3D points
    // in the camera coordinate frame to 2D pixel coordinates using the focal
    // lengths (fx', fy') and principal point (cx', cy') - these may differ from
    // the values in K. For monocular cameras, Tx = Ty = 0. Normally, monocular
    // cameras will also have R = the identity and P[1:3,1:3] = K.
    // For a stereo pair, the fourth column [Tx Ty 0]' is related to the
    // position of the optical center of the second camera in the first
    // camera's frame. We assume Tz = 0 so both cameras are in the same
    // stereo image plane. The first camera always has Tx = Ty = 0.
    // For the right (second) camera of a horizontal stereo pair,
    // Ty = 0 and Tx = -fx' * B, where B is the baseline between the cameras.
    // Given a 3D point [X Y Z]', the projection (x, y) of the point onto the
    // rectified image is given by:
    // [u v w]' = P * [X Y Z 1]'
    //        x = u / w
    //        y = v / w
    //  This holds for both images of a stereo pair.
    cam_info_msg.P.fill(0.0);

    // Binning refers here to any camera setting which combines rectangular
    // neighborhoods of pixels into larger "super-pixels." It reduces the
    // resolution of the output image to (width / binning_x) x (height /
    // binning_y). The default values binning_x = binning_y = 0 is considered the
    // same as binning_x = binning_y = 1 (no subsampling).

    // Region of interest (subwindow of full camera resolution), given in full
    // resolution (unbinned) image coordinates. A particular ROI always denotes
    // the same window of pixels on the camera sensor, regardless of binning
    // settings. The default setting of roi (all values 0) is considered the same
    // as full resolution (roi.width = width, roi.height = height).
    cam_info_msg.roi.x_offset = cam_info_msg.roi.y_offset = 0;
    cam_info_msg.roi.height = cam_info_msg.roi.width = 0;
    return cam_info_msg;
}

namespace {

constexpr int kMaxImageSide = 1 << 20;

// A matrix of the camera info file: its rows and columns, and its data in row-major order.
template <size_t Rows, size_t Columns>
std::array<double, Rows * Columns> readMatrix(const std::string& name)
{
    const hypha::ConfigView table = hypha::config("calibration." + name);
    table.required<int64_t>("rows", hypha::constraints::range(Rows, Rows));
    table.required<int64_t>("cols", hypha::constraints::range(Columns, Columns));
    return table.requiredArray<double, Rows * Columns>("data");
}

std::vector<double> readDistortionCoefficients()
{
    const hypha::ConfigView table = hypha::config("calibration.distortion_coefficients");
    table.required<int64_t>("rows", hypha::constraints::range(1, 1));
    const int64_t columns = table.required<int64_t>("cols", hypha::constraints::range(1, 32));
    std::vector<double> coefficients = table.requiredArray<double>("data");
    if (static_cast<int64_t>(coefficients.size()) != columns) {
        throw hypha::ParameterError(
            "hypha: parameter 'calibration.distortion_coefficients.data': expected " + std::to_string(columns) +
            " elements, found " + std::to_string(coefficients.size()));
    }
    return coefficients;
}

}  // namespace

std::optional<sensor_msgs::CameraInfo> readCalibration()
{
    const hypha::ConfigView calibration = hypha::config("calibration");
    const std::optional<uint32_t> width = calibration.optional<uint32_t>("image_width", hypha::constraints::range(1, kMaxImageSide));
    if (!width) {
        return std::nullopt;
    }
    sensor_msgs::CameraInfo info;
    info.width = *width;
    info.height = calibration.required<uint32_t>("image_height", hypha::constraints::range(1, kMaxImageSide));
    info.distortion_model = calibration.required<std::string>("distortion_model", hypha::constraints::nonempty());
    info.D = readDistortionCoefficients();
    info.K = readMatrix<3, 3>("camera_matrix");
    info.R = readMatrix<3, 3>("rectification_matrix");
    info.P = readMatrix<3, 4>("projection_matrix");
    HYPHA_LOG_INFO("Calibration of camera '{}'", calibration.optional<std::string>("camera_name", ""));
    return info;
}

}  // namespace arena_camera
