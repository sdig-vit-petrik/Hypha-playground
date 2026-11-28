#include "arena_camera/camera_info.h"

#include <hypha/camera_info.h>
#include <hypha/hypha.h>

#include <filesystem>
#include <format>
#include <fstream>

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

// The numbers of a matrix as a flow sequence on one line; a double is written as the shortest text that
// reads back as the same double.
template <typename Range>
std::string sequence(const Range& values)
{
    std::string text = "[";
    for (const double value : values) {
        text += (text.size() > 1 ? ", " : "") + std::format("{}", value);
    }
    return text + "]";
}

template <typename Range>
void matrix(std::string& out, const char* name, size_t rows, size_t columns, const Range& values)
{
    out += std::format("{}:\n  rows: {}\n  cols: {}\n  data: {}\n", name, rows, columns, sequence(values));
}

}  // namespace

std::string cameraInfoPath()
{
    const hypha::ConfigView settings = hypha::config();
    return settings.optional<std::string>("camera_info_url", "").empty() ? std::string{} : settings.path("camera_info_url");
}

std::optional<Calibration> readCalibration()
{
    const std::string path = cameraInfoPath();
    if (path.empty()) {
        return std::nullopt;
    }
    // camera_info_manager runs on without a calibration when its file is not there yet (set_camera_info
    // creates it); a file that is there and is no calibration stops the node.
    if (!std::filesystem::exists(path)) {
        HYPHA_LOG_WARN("Camera calibration file {} not found: the camera is not calibrated", path);
        return std::nullopt;
    }
    Calibration calibration;
    calibration.info = hypha::readCameraInfo(path, &calibration.camera_name);
    HYPHA_LOG_INFO("Calibration of camera '{}' from {}", calibration.camera_name, path);
    return calibration;
}

std::string writeCameraInfo(const std::string& path, const sensor_msgs::CameraInfo& info, const std::string& camera_name)
{
    std::string text = std::format("image_width: {}\nimage_height: {}\ncamera_name: {}\n", info.width, info.height,
                                   camera_name.empty() ? "camera" : camera_name);
    matrix(text, "camera_matrix", 3, 3, info.K);
    text += std::format("distortion_model: {}\n", info.distortion_model);
    matrix(text, "distortion_coefficients", 1, info.D.size(), info.D);
    matrix(text, "rectification_matrix", 3, 3, info.R);
    matrix(text, "projection_matrix", 3, 4, info.P);
    if (info.binning_x != 0 || info.binning_y != 0) {
        text += std::format("binning_x: {}\nbinning_y: {}\n", info.binning_x, info.binning_y);
    }
    if (info.roi.width != 0 || info.roi.height != 0 || info.roi.x_offset != 0 || info.roi.y_offset != 0) {
        text += std::format("roi:\n  x_offset: {}\n  y_offset: {}\n  height: {}\n  width: {}\n  do_rectify: {}\n",
                            info.roi.x_offset, info.roi.y_offset, info.roi.height, info.roi.width,
                            info.roi.do_rectify ? "true" : "false");
    }

    // What is written must read back, or the file would stop the node at its next start.
    try {
        hypha::parseCameraInfo(text, path);
    } catch (const hypha::ConfigError& error) {
        return error.what();
    }
    const std::string temporary = path + ".tmp";
    {
        std::ofstream file(temporary, std::ios::trunc);
        file << text;
        file.flush();
        if (!file) {
            return "cannot write " + temporary;
        }
    }
    std::error_code error;
    std::filesystem::rename(temporary, path, error);
    if (error) {
        std::filesystem::remove(temporary, error);
        return "cannot replace " + path;
    }
    return {};
}

}  // namespace arena_camera
