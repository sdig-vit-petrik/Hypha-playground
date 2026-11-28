/******************************************************************************
 * Software License Agreement (BSD License)
 *
 * Copyright (C) 2016, Magazino GmbH. All rights reserved.
 *
 * Redistribution and use in source and binary forms, with or without
 * modification, are permitted provided that the following conditions are met:
 *   * Redistributions of source code must retain the above copyright notice,
 *     this list of conditions and the following disclaimer.
 *   * Redistributions in binary form must reproduce the above copyright
 *     notice, this list of conditions and the following disclaimer in the
 *     documentation and/or other materials provided with the distribution.
 *   * Neither the names of Magazino GmbH nor the names of its
 *     contributors may be used to endorse or promote products derived from
 *     this software without specific prior written permission.
 *
 * THIS SOFTWARE IS PROVIDED BY THE COPYRIGHT HOLDERS AND CONTRIBUTORS "AS IS"
 * AND ANY EXPRESS OR IMPLIED WARRANTIES, INCLUDING, BUT NOT LIMITED TO, THE
 * IMPLIED WARRANTIES OF MERCHANTABILITY AND FITNESS FOR A PARTICULAR PURPOSE
 * ARE DISCLAIMED. IN NO EVENT SHALL THE COPYRIGHT OWNER OR CONTRIBUTORS BE
 * LIABLE FOR ANY DIRECT, INDIRECT, INCIDENTAL, SPECIAL, EXEMPLARY, OR
 * CONSEQUENTIAL DAMAGES (INCLUDING, BUT NOT LIMITED TO, PROCUREMENT OF
 * SUBSTITUTE GOODS OR SERVICES; LOSS OF USE, DATA, OR PROFITS; OR BUSINESS
 * INTERRUPTION) HOWEVER CAUSED AND ON ANY THEORY OF LIABILITY, WHETHER IN
 * CONTRACT, STRICT LIABILITY, OR TORT (INCLUDING NEGLIGENCE OR OTHERWISE)
 * ARISING IN ANY WAY OUT OF THE USE OF THIS SOFTWARE, EVEN IF ADVISED OF THE
 * POSSIBILITY OF SUCH DAMAGE.
 *****************************************************************************/

// arena_camera_node.cpp of arena_camera_ros v1.5, without its ROS node: createDevice,
// startGrabbing, grabImage, the setters and the current* functions, on the members of one
// object in place of the globals. The edits of the logic are listed in UPSTREAM.md.

#include "arena_camera/arena_device.h"

#include <hypha/hypha.h>

#include <ArenaApi.h>
#include <GenApi/GenApi.h>
#include <GenApiCustom.h>

#include <algorithm>
#include <cmath>
#include <cstring>
#include <limits>
#include <numeric>
#include <sstream>
#include <stdexcept>

#include "arena_camera/encoding_conversions.h"
#include "arena_camera/stop_sleep.h"

HYPHA_LOG_MODULE_INIT("arena_camera")

namespace arena_camera {

namespace {

// The longest that the camera is waited for in one call, so that a stop is seen within it.
constexpr std::chrono::milliseconds kWaitSlice{100};

// The SDK's buffer into the message, for a caller that keeps its frame in a message.
void copyPixels(const uint8_t* pixels, sensor_msgs::Image& image)
{
    image.data.resize(image.height * image.step);
    memcpy(&image.data[0], pixels, image.height * image.step);
}

// calcCurrentBrightness of upstream: the mean over every byte of the image. Upstream took a mono
// image's mean over sampling_indices_, which nothing ever fills, so that it measured 0.
float meanBrightness(const sensor_msgs::Image& image)
{
    if (image.data.empty()) {
        return 0.0F;
    }
    const uint64_t sum = std::accumulate(image.data.begin(), image.data.end(), uint64_t{0});
    return static_cast<float>(static_cast<double>(sum) / static_cast<double>(image.data.size()));
}

}  // namespace

ArenaDevice::ArenaDevice(std::stop_token stop, std::chrono::milliseconds grab_timeout)
    : stop_(std::move(stop)), grab_timeout_(grab_timeout)
{
}

ArenaDevice::~ArenaDevice()
{
    close();
}

bool ArenaDevice::open(const std::string& device_user_id_to_open)
{
    pSystem_ = Arena::OpenSystem();
    pSystem_->UpdateDevices(100);
    std::vector<Arena::DeviceInfo> deviceInfos = pSystem_->GetDevices();

    if (deviceInfos.size() == 0) {
        Arena::CloseSystem(pSystem_);
        pSystem_ = nullptr;
        return false;
    } else {
        if (device_user_id_to_open.empty()) {
            pDevice_ = pSystem_->CreateDevice(deviceInfos[0]);
            return true;
        } else {
            std::vector<Arena::DeviceInfo>::iterator it;
            bool found_desired_device = false;

            for (it = deviceInfos.begin(); it != deviceInfos.end(); ++it) {
                std::string device_user_id_found(it->UserDefinedName());
                if ((0 == device_user_id_to_open.compare(device_user_id_found)) ||
                    (device_user_id_to_open.length() < device_user_id_found.length() &&
                     (0 ==
                      device_user_id_found.compare(device_user_id_found.length() - device_user_id_to_open.length(),
                                                   device_user_id_to_open.length(), device_user_id_to_open)))) {
                    found_desired_device = true;
                    break;
                }
            }
            if (found_desired_device) {
                HYPHA_LOG_INFO("Found the desired camera with DeviceUserID {}: ", device_user_id_to_open);

                pDevice_ = pSystem_->CreateDevice(*it);
                return true;
            } else {
                HYPHA_LOG_ERROR("Couldn't find the camera that matches the given DeviceUserID: {}! "
                                "Either the ID is wrong or the cam is not yet connected",
                                device_user_id_to_open);
                Arena::CloseSystem(pSystem_);
                pSystem_ = nullptr;
                return false;
            }
        }
    }
}

bool ArenaDevice::isConnected()
{
    return pDevice_->IsConnected();
}

void ArenaDevice::close()
{
    if (pDevice_ != nullptr) {
        pSystem_->DestroyDevice(pDevice_);
        pDevice_ = nullptr;
    }
    if (pSystem_ != nullptr) {
        Arena::CloseSystem(pSystem_);
        pSystem_ = nullptr;
    }
}

float ArenaDevice::currentGamma()
{
    GenApi::CFloatPtr pGamma = pDevice_->GetNodeMap()->GetNode("Gamma");

    if (!pGamma || !GenApi::IsReadable(pGamma)) {
        HYPHA_LOG_WARN("No gamma value, returning -1");
        return -1.;
    } else {
        float gammaValue = pGamma->GetValue();
        return gammaValue;
    }
}

int64_t ArenaDevice::currentBinningX()
{
    GenApi::CIntegerPtr BinningHorizontal = pDevice_->GetNodeMap()->GetNode("BinningHorizontal");

    if (!BinningHorizontal || !GenApi::IsReadable(BinningHorizontal)) {
        HYPHA_LOG_WARN("No binningX value, returning -1");
        return -1;
    } else {
        float binningXValue = BinningHorizontal->GetValue();
        return binningXValue;
    }
}

int64_t ArenaDevice::currentBinningY()
{
    GenApi::CIntegerPtr BinningVertical = pDevice_->GetNodeMap()->GetNode("BinningVertical");

    if (!BinningVertical || !GenApi::IsReadable(BinningVertical)) {
        HYPHA_LOG_WARN("No binningY value, returning -1");
        return -1;
    } else {
        float binningYValue = BinningVertical->GetValue();
        return binningYValue;
    }
}

float ArenaDevice::currentGain()
{
    GenApi::CFloatPtr pGain = pDevice_->GetNodeMap()->GetNode("Gain");

    if (!pGain || !GenApi::IsReadable(pGain)) {
        HYPHA_LOG_WARN("No gain value");
        return -1.;
    } else {
        float gainValue = pGain->GetValue();
        return gainValue;
    }
}

float ArenaDevice::currentExposure()
{
    GenApi::CFloatPtr pExposureTime = pDevice_->GetNodeMap()->GetNode("ExposureTime");

    if (!pExposureTime || !GenApi::IsReadable(pExposureTime)) {
        HYPHA_LOG_WARN("No exposure time value, returning -1");
        return -1.;
    } else {
        float exposureValue = pExposureTime->GetValue();
        return exposureValue;
    }
}

std::string ArenaDevice::currentROSEncoding()
{
    std::string gen_api_encoding(Arena::GetNodeValue<GenICam::gcstring>(pDevice_->GetNodeMap(), "PixelFormat"));
    std::string ros_encoding("");
    if (!encoding_conversions::genAPI2Ros(gen_api_encoding, ros_encoding)) {
        std::stringstream ss;
        ss << "No ROS equivalent to GenApi encoding '" << gen_api_encoding << "' found! This is bad because this case "
                                                                              "should never occur!";
        throw std::runtime_error(ss.str());
    }
    return ros_encoding;
}

bool ArenaDevice::setImageEncoding(const std::string& ros_encoding)
{
    std::string gen_api_encoding;
    bool conversion_found = encoding_conversions::ros2GenAPI(ros_encoding, gen_api_encoding);
    if (!conversion_found) {
        return false;
    }
    try {
        GenApi::CEnumerationPtr pPixelFormat = pDevice_->GetNodeMap()->GetNode("PixelFormat");
        if (GenApi::IsWritable(pPixelFormat)) {
            Arena::SetNodeValue<GenICam::gcstring>(pDevice_->GetNodeMap(), "PixelFormat", gen_api_encoding.c_str());
            if (currentROSEncoding() == "16UC3" || currentROSEncoding() == "16UC4")
                HYPHA_LOG_WARN("ROS grabbing image data from 3D pixel format, unable to display in image viewer");
        }
    } catch (const GenICam::GenericException& e) {
        HYPHA_LOG_ERROR("An exception while setting target image encoding to '{}' occurred: {}", ros_encoding,
                        e.GetDescription());
        return false;
    }
    return true;
}

std::optional<Stream> ArenaDevice::startGrabbing(CameraParameter& parameter)
{
    auto pNodeMap = pDevice_->GetNodeMap();
    Stream stream;

    try {
        //
        // Arena device prior streaming settings
        //

        //
        // PIXELFORMAT
        //
        setImageEncoding(parameter.image_encoding);

        //
        // TRIGGER MODE
        //
        GenApi::CStringPtr pTriggerMode = pNodeMap->GetNode("TriggerMode");
        if (GenApi::IsWritable(pTriggerMode)) {
            Arena::SetNodeValue<GenICam::gcstring>(pNodeMap, "TriggerMode", "On");
            Arena::SetNodeValue<GenICam::gcstring>(pNodeMap, "TriggerSource", "Software");
        }

        //
        // FRAMERATE
        //
        auto cmdlnParamFrameRate = parameter.frame_rate;
        auto maximumFrameRate = GenApi::CFloatPtr(pNodeMap->GetNode("AcquisitionFrameRate"))->GetMax();

        // requested framerate larger than device max so we trancate it
        if (cmdlnParamFrameRate >= maximumFrameRate) {
            parameter.frame_rate = maximumFrameRate;

            HYPHA_LOG_WARN("Desired framerate {:.2f} Hz (rounded) is higher than max possible. Will limit "
                           "framerate device max : {:.2f} Hz (rounded)",
                           cmdlnParamFrameRate, maximumFrameRate);
        } else if (cmdlnParamFrameRate == -1) {  // speacial for max frame rate available
            parameter.frame_rate = maximumFrameRate;

            HYPHA_LOG_WARN("Framerate is set to device max : {:.2f} Hz", maximumFrameRate);
        } else {
            // requested framerate is valid so we set it to the device
            Arena::SetNodeValue<bool>(pNodeMap, "AcquisitionFrameRateEnable", true);
            Arena::SetNodeValue<double>(pNodeMap, "AcquisitionFrameRate", cmdlnParamFrameRate);
            HYPHA_LOG_INFO("Framerate is set to: {:.2f} Hz", cmdlnParamFrameRate);
        }

        //
        // EXPOSURE AUTO & EXPOSURE
        //

        // exposure_auto is already false if the exposure is given:
        // readCameraParameter solved the priority between them
        if (parameter.exposure_auto) {
            Arena::SetNodeValue<GenICam::gcstring>(pNodeMap, "ExposureAuto", "Continuous");
            HYPHA_LOG_INFO("Settings Exposure to auto/Continuous");
        } else {
            Arena::SetNodeValue<GenICam::gcstring>(pNodeMap, "ExposureAuto", "Off");
            HYPHA_LOG_INFO("Settings Exposure to off/false");
        }

        if (parameter.exposure) {
            float reached_exposure;
            if (setExposure(*parameter.exposure, reached_exposure)) {
                HYPHA_LOG_INFO("Setting exposure to {}, reached: {}", *parameter.exposure, reached_exposure);
            }
        }

        //
        // GAIN
        //

        // gain_auto is already false if the gain is given
        if (parameter.gain_auto) {
            Arena::SetNodeValue<GenICam::gcstring>(pNodeMap, "GainAuto", "Continuous");
            HYPHA_LOG_INFO("Settings Gain to auto/Continuous");
        } else {
            Arena::SetNodeValue<GenICam::gcstring>(pNodeMap, "GainAuto", "Off");
            HYPHA_LOG_INFO("Settings Gain to off/false");
        }

        if (parameter.gain) {
            float reached_gain;
            if (setGain(*parameter.gain, reached_gain)) {
                HYPHA_LOG_INFO("Setting gain to: {}, reached: {}", *parameter.gain, reached_gain);
            }
        }

        //
        // GAMMA
        //
        if (parameter.gamma) {
            float reached_gamma;
            if (setGamma(*parameter.gamma, reached_gamma)) {
                HYPHA_LOG_INFO("Setting gamma to {}, reached: {}", *parameter.gamma, reached_gamma);
            }
        }

        // ------------------------------------------------------------------------

        // The CameraInfo has the size of the camera's window as it is here, before the binning
        // below: the size that a calibration is made for stays when binning is applied.
        stream.info_height = Arena::GetNodeValue<int64_t>(pNodeMap, "Height");
        stream.info_width = Arena::GetNodeValue<int64_t>(pNodeMap, "Width");

        if (parameter.binning_x) {
            size_t reached_binning_x;
            if (setBinningX(*parameter.binning_x, reached_binning_x)) {
                HYPHA_LOG_INFO("Setting horizontal binning_x to {}", *parameter.binning_x);
                HYPHA_LOG_WARN("The image width of the camera_info-msg is the width before binning, "
                               "and its binning_x stays 0");
            }
        }

        if (parameter.binning_y) {
            size_t reached_binning_y;
            if (setBinningY(*parameter.binning_y, reached_binning_y)) {
                HYPHA_LOG_INFO("Setting vertical binning_y to {}", *parameter.binning_y);
                HYPHA_LOG_WARN("The image height of the camera_info-msg is the height before binning, "
                               "and its binning_y stays 0");
            }
        }

        Arena::SetNodeValue<GenICam::gcstring>(pDevice_->GetTLStreamNodeMap(), "StreamBufferHandlingMode", "NewestOnly");

        //
        // Trigger Image
        //

        pDevice_->StartStream();

        if (GenApi::IsWritable(pTriggerMode)) {
            if (!waitUntilTriggerArmed()) {
                return std::nullopt;
            }
            Arena::ExecuteNode(pNodeMap, "TriggerSoftware");
        }

        pImage_ = getImage();
    } catch (GenICam::GenericException& e) {
        HYPHA_LOG_ERROR("Error while grabbing first image occurred: \r\n{}", e.GetDescription());
        return std::nullopt;
    }

    // --------------------------------------------------------------------------

    // Encoding of pixels -- channel meaning, ordering, size
    // taken from the list of strings in include/sensor_msgs/image_encodings.h
    stream.image.encoding = currentROSEncoding();
    stream.image.height = pImage_->GetHeight();
    stream.image.width = pImage_->GetWidth();
    // step = full row length in bytes, img_size = (step * rows), imagePixelDepth
    // already contains the number of channels
    stream.image.step = stream.image.width * (pImage_->GetBitsPerPixel() / 8);

    HYPHA_LOG_INFO("Startup settings: encoding = '{}', binning = [{}, {}], exposure = {}, gain = {}, gamma = {}",
                   currentROSEncoding(), currentBinningX(), currentBinningY(), currentExposure(), currentGain(),
                   currentGamma());

    pDevice_->RequeueBuffer(pImage_);
    return stream;
}

bool ArenaDevice::grabImage(sensor_msgs::Image& image)
{
    return this->grabImage(image, [&image](const uint8_t* pixels) { copyPixels(pixels, image); });
}

bool ArenaDevice::grabImage(sensor_msgs::Image& image, std::span<std::byte> slot)
{
    const size_t bytes = static_cast<size_t>(image.height) * image.step;
    if (slot.size() != bytes) {
        return false;
    }
    return this->grabImage(image, [slot, bytes](const uint8_t* pixels) { memcpy(slot.data(), pixels, bytes); });
}

bool ArenaDevice::grabImage(sensor_msgs::Image& image, const std::function<void(const uint8_t*)>& store)
{
    try {
        GenApi::CStringPtr pTriggerMode = pDevice_->GetNodeMap()->GetNode("TriggerMode");
        if (GenApi::IsWritable(pTriggerMode)) {
            if (!waitUntilTriggerArmed()) {
                return false;
            }
            Arena::ExecuteNode(pDevice_->GetNodeMap(), "TriggerSoftware");
        }
        pImage_ = getImage();

        store(pImage_->GetData());

        image.header.stamp = hypha::toRosTime(hypha::now());

        pDevice_->RequeueBuffer(pImage_);
        return true;
    } catch (GenICam::GenericException& e) {
        return false;
    }
}

// The trigger is armed when the camera has finished the last frame: upstream polled it
// without a pause and without an end.
bool ArenaDevice::waitUntilTriggerArmed()
{
    bool isTriggerArmed = false;

    do {
        if (stop_.stop_requested()) {
            return false;
        }
        isTriggerArmed = Arena::GetNodeValue<bool>(pDevice_->GetNodeMap(), "TriggerArmed");
    } while (isTriggerArmed == false);
    return true;
}

// GetImage(5000) of upstream, in slices: a timeout of a slice is a wait that goes on, until
// the grab timeout is over or the stop is requested; then it is the timeout of upstream.
Arena::IImage* ArenaDevice::getImage()
{
    const auto deadline = std::chrono::steady_clock::now() + grab_timeout_;
    for (;;) {
        try {
            return pDevice_->GetImage(kWaitSlice.count());
        } catch (const GenICam::TimeoutException&) {
            if (stop_.stop_requested() || std::chrono::steady_clock::now() >= deadline) {
                throw;
            }
        }
    }
}

// The loop of the setters that tries again every 10 Hz until the camera
// has taken the value or the timeout is over.
bool ArenaDevice::retry(std::chrono::seconds timeout, const std::function<bool()>& attempt)
{
    const auto deadline = std::chrono::steady_clock::now() + timeout;
    while (!attempt()) {
        const bool timedOut = std::chrono::steady_clock::now() > deadline;
        if (timedOut || !sleepFor(stop_, std::chrono::milliseconds(100))) {
            return false;
        }
    }
    return true;
}

bool ArenaDevice::setBinningXValue(const size_t& target_binning_x, size_t& reached_binning_x)
{
    try {
        GenApi::CIntegerPtr pBinningHorizontal = pDevice_->GetNodeMap()->GetNode("BinningHorizontal");
        if (GenApi::IsWritable(pBinningHorizontal)) {
            size_t binning_x_to_set = target_binning_x;
            if (binning_x_to_set < pBinningHorizontal->GetMin()) {
                HYPHA_LOG_WARN("Desired horizontal binning_x factor({}) unreachable! Setting to lower limit: {}",
                               binning_x_to_set, pBinningHorizontal->GetMin());
                binning_x_to_set = pBinningHorizontal->GetMin();
            } else if (binning_x_to_set > pBinningHorizontal->GetMax()) {
                HYPHA_LOG_WARN("Desired horizontal binning_x factor({}) unreachable! Setting to upper limit: {}",
                               binning_x_to_set, pBinningHorizontal->GetMax());
                binning_x_to_set = pBinningHorizontal->GetMax();
            }

            pBinningHorizontal->SetValue(binning_x_to_set);
            reached_binning_x = currentBinningX();
        } else {
            HYPHA_LOG_WARN("Camera does not support binning. Will keep the current settings");
            reached_binning_x = currentBinningX();
        }
    }

    catch (const GenICam::GenericException& e) {
        HYPHA_LOG_ERROR("An exception while setting target horizontal binning_x factor to {} occurred: {}",
                        target_binning_x, e.GetDescription());
        return false;
    }
    return true;
}

bool ArenaDevice::setBinningX(const size_t& target_binning_x, size_t& reached_binning_x)
{
    // retry till timeout
    if (!retry(std::chrono::seconds(2), [&] { return setBinningXValue(target_binning_x, reached_binning_x); })) {
        HYPHA_LOG_ERROR("Error in setBinningX(): Unable to set target binning_x factor before timeout");
        return false;
    }
    return true;
}

bool ArenaDevice::setBinningYValue(const size_t& target_binning_y, size_t& reached_binning_y)
{
    try {
        GenApi::CIntegerPtr pBinningVertical = pDevice_->GetNodeMap()->GetNode("BinningVertical");
        if (GenApi::IsWritable(pBinningVertical)) {
            size_t binning_y_to_set = target_binning_y;
            if (binning_y_to_set < pBinningVertical->GetMin()) {
                HYPHA_LOG_WARN("Desired horizontal binning_y factor({}) unreachable! Setting to lower limit: {}",
                               binning_y_to_set, pBinningVertical->GetMin());
                binning_y_to_set = pBinningVertical->GetMin();
            } else if (binning_y_to_set > pBinningVertical->GetMax()) {
                HYPHA_LOG_WARN("Desired horizontal binning_y factor({}) unreachable! Setting to upper limit: {}",
                               binning_y_to_set, pBinningVertical->GetMax());
                binning_y_to_set = pBinningVertical->GetMax();
            }

            pBinningVertical->SetValue(binning_y_to_set);
            reached_binning_y = currentBinningY();
        } else {
            HYPHA_LOG_WARN("Camera does not support binning. Will keep the current settings");
            reached_binning_y = currentBinningY();
        }
    }

    catch (const GenICam::GenericException& e) {
        HYPHA_LOG_ERROR("An exception while setting target horizontal binning_y factor to {} occurred: {}",
                        target_binning_y, e.GetDescription());
        return false;
    }
    return true;
}

bool ArenaDevice::setBinningY(const size_t& target_binning_y, size_t& reached_binning_y)
{
    // retry till timeout
    if (!retry(std::chrono::seconds(2), [&] { return setBinningYValue(target_binning_y, reached_binning_y); })) {
        HYPHA_LOG_ERROR("Error in setBinningY(): Unable to set target binning_y factor before timeout");
        return false;
    }
    return true;
}

bool ArenaDevice::setExposureValue(const float& target_exposure, float& reached_exposure)
{
    try {
        Arena::SetNodeValue<GenICam::gcstring>(pDevice_->GetNodeMap(), "ExposureAuto", "Off");

        GenApi::CFloatPtr pExposureTime = pDevice_->GetNodeMap()->GetNode("ExposureTime");

        float exposure_to_set = target_exposure;
        if (exposure_to_set < pExposureTime->GetMin()) {
            HYPHA_LOG_WARN("Desired exposure ({}) time unreachable! Setting to lower limit: {}", exposure_to_set,
                           pExposureTime->GetMin());
            exposure_to_set = pExposureTime->GetMin();
        } else if (exposure_to_set > pExposureTime->GetMax()) {
            HYPHA_LOG_WARN("Desired exposure ({}) time unreachable! Setting to upper limit: {}", exposure_to_set,
                           pExposureTime->GetMax());
            exposure_to_set = pExposureTime->GetMax();
        }

        pExposureTime->SetValue(exposure_to_set);
        reached_exposure = pExposureTime->GetValue();
    } catch (const GenICam::GenericException& e) {
        HYPHA_LOG_ERROR("An exception while setting target exposure to {} occurred:{}", target_exposure,
                        e.GetDescription());
        return false;
    }
    return true;
}

bool ArenaDevice::setExposure(const float& target_exposure, float& reached_exposure)
{
    // wait for max 5s till the cam has updated the exposure
    if (!retry(std::chrono::seconds(5), [&] { return setExposureValue(target_exposure, reached_exposure); })) {
        HYPHA_LOG_ERROR("Error in setExposure(): Unable to set target exposure before timeout");
        return false;
    }
    return true;
}

bool ArenaDevice::setGainValue(const float& target_gain, float& reached_gain)
{
    try {
        Arena::SetNodeValue<GenICam::gcstring>(pDevice_->GetNodeMap(), "GainAuto", "Off");

        GenApi::CFloatPtr pGain = pDevice_->GetNodeMap()->GetNode("Gain");
        float truncated_gain = target_gain;
        if (truncated_gain < pGain->GetMin()) {
            HYPHA_LOG_WARN("Desired gain ({}) in percent out of range [0.0 - 1.0]! Setting to lower limit: 0.0",
                           target_gain);
            truncated_gain = pGain->GetMin();
        } else if (truncated_gain > pGain->GetMax()) {
            HYPHA_LOG_WARN("Desired gain ({}) in percent out of range [0.0 - 1.0]! Setting to upper limit: 1.0",
                           target_gain);
            truncated_gain = pGain->GetMax();
        }

        float gain_to_set = pGain->GetMin() + truncated_gain * (pGain->GetMax() - pGain->GetMin());
        pGain->SetValue(gain_to_set);
        reached_gain = currentGain();
    } catch (const GenICam::GenericException& e) {
        HYPHA_LOG_ERROR("An exception while setting target gain to {} occurred: {}", target_gain, e.GetDescription());
        return false;
    }
    return true;
}

bool ArenaDevice::setGain(const float& target_gain, float& reached_gain)
{
    // wait for max 5s till the cam has updated the gain
    if (!retry(std::chrono::seconds(5), [&] { return setGainValue(target_gain, reached_gain); })) {
        HYPHA_LOG_ERROR("Error in setGain(): Unable to set target gain before timeout");
        return false;
    }
    return true;
}

bool ArenaDevice::setGammaValue(const float& target_gamma, float& reached_gamma)
{
    // for GigE cameras you have to enable gamma first

    GenApi::CBooleanPtr pGammaEnable = pDevice_->GetNodeMap()->GetNode("GammaEnable");
    if (GenApi::IsWritable(pGammaEnable)) {
        pGammaEnable->SetValue(true);
    }

    GenApi::CFloatPtr pGamma = pDevice_->GetNodeMap()->GetNode("Gamma");
    if (!pGamma || !GenApi::IsWritable(pGamma)) {
        reached_gamma = -1;
        return true;
    } else {
        try {
            float gamma_to_set = target_gamma;
            if (pGamma->GetMin() > gamma_to_set) {
                gamma_to_set = pGamma->GetMin();
                HYPHA_LOG_WARN("Desired gamma unreachable! Setting to lower limit: {}", gamma_to_set);
            } else if (pGamma->GetMax() < gamma_to_set) {
                gamma_to_set = pGamma->GetMax();
                HYPHA_LOG_WARN("Desired gamma unreachable! Setting to upper limit: {}", gamma_to_set);
            }
            pGamma->SetValue(gamma_to_set);
            reached_gamma = currentGamma();
        } catch (const GenICam::GenericException& e) {
            HYPHA_LOG_ERROR("An exception while setting target gamma to {} occurred: {}", target_gamma,
                            e.GetDescription());
            return false;
        }
    }
    return true;
}

bool ArenaDevice::setGamma(const float& target_gamma, float& reached_gamma)
{
    // wait for max 5s till the cam has updated the gamma value
    if (!retry(std::chrono::seconds(5), [&] { return setGammaValue(target_gamma, reached_gamma); })) {
        HYPHA_LOG_ERROR("Error in setGamma(): Unable to set target gamma before timeout");
        return false;
    }
    return true;
}

// upstream's disableAllRunningAutoBrightessFunctions read the node map of a global that nothing set;
// this is the node map of the device.
void ArenaDevice::disableAllRunningAutoBrightessFunctions()
{
    try {
        GenApi::CStringPtr pExposureAuto = pDevice_->GetNodeMap()->GetNode("ExposureAuto");
        GenApi::CStringPtr pGainAuto = pDevice_->GetNodeMap()->GetNode("GainAuto");
        if (!pExposureAuto || !GenApi::IsWritable(pExposureAuto) || !pGainAuto || !GenApi::IsWritable(pGainAuto)) {
            HYPHA_LOG_WARN("Unable to disable auto brightness");
            return;
        }
        Arena::SetNodeValue<GenICam::gcstring>(pDevice_->GetNodeMap(), "ExposureAuto", "Off");
        Arena::SetNodeValue<GenICam::gcstring>(pDevice_->GetNodeMap(), "GainAuto", "Off");
    } catch (const GenICam::GenericException& e) {
        HYPHA_LOG_ERROR("An exception while disabling auto brightness occurred: {}", e.GetDescription());
    }
}

bool ArenaDevice::setBrightness(int target_brightness, int& reached_brightness, bool exposure_auto, bool gain_auto,
                                std::chrono::duration<double> exposure_search_timeout, const sensor_msgs::Image& frame)
{
    reached_brightness = 0;
    const auto begin = std::chrono::steady_clock::now();

    // brightness service can only work, if an image has already been grabbed, because it
    // calculates the mean on the current image.
    const int target_brightness_co = std::min(255, target_brightness);

    // get actual image
    sensor_msgs::Image image = frame;
    if (!grabImage(image)) {
        HYPHA_LOG_ERROR("Failed to grab image, can't calculate current brightness!");
        return false;
    }

    // calculates current brightness by generating the mean over all pixels
    float current_brightness = meanBrightness(image);
    HYPHA_LOG_DEBUG("New brightness request for target brightness {}, current brightness = {}", target_brightness_co,
                    current_brightness);

    if (std::fabs(current_brightness - static_cast<float>(target_brightness_co)) <= 1.0) {
        reached_brightness = static_cast<int>(current_brightness);
        HYPHA_LOG_DEBUG("Brightness reached without exposure search");
        return true;  // target brightness already reached
    }
    reached_brightness = static_cast<int>(current_brightness);

    // initially cancel all running exposure search by deactivating ExposureAuto & AutoGain
    disableAllRunningAutoBrightessFunctions();

    if (!exposure_auto && !gain_auto) {
        HYPHA_LOG_WARN(
            "Neither Auto Exposure Time ('exposure_auto') nor Auto Gain ('gain_auto') are enabled! Hence gain and "
            "exposure time are assumed to be fix and the target brightness ({}) can not be reached!",
            target_brightness_co);
        return false;
    }

    bool is_brightness_reached = false;
    size_t fail_safe_ctr = 0;
    const size_t fail_safe_ctr_limit = 10;

    float last_brightness = std::numeric_limits<float>::max();

    // timeout for the exposure search -> need more time for great exposure values
    const auto timeout = begin + std::chrono::duration_cast<std::chrono::steady_clock::duration>(
                                     target_brightness_co < 205 ? exposure_search_timeout
                                                                : exposure_search_timeout + std::chrono::seconds(10));

    while (!stop_.stop_requested()) {
        if (!grabImage(image)) {
            return false;
        }

        current_brightness = meanBrightness(image);

        if (std::fabs(last_brightness - current_brightness) <= 1.0) {
            fail_safe_ctr++;
        } else {
            fail_safe_ctr = 0;
        }

        last_brightness = current_brightness;
        reached_brightness = static_cast<int>(current_brightness);

        if ((fail_safe_ctr > fail_safe_ctr_limit) && !is_brightness_reached) {
            HYPHA_LOG_WARN("Seems like the desired brightness ({}) is not reachable! Stuck at brightness {} and "
                           "exposure {}us",
                           target_brightness_co, current_brightness, currentExposure());
            disableAllRunningAutoBrightessFunctions();
            return false;
        }

        if (std::chrono::steady_clock::now() > timeout) {
            // cancel all running brightness search by deactivating ExposureAuto
            disableAllRunningAutoBrightessFunctions();
            HYPHA_LOG_WARN("Did not reach the target brightness before timeout of {} sec! Stuck at brightness {} and "
                           "exposure {}us",
                           std::chrono::duration<double>(timeout - begin).count(), current_brightness,
                           currentExposure());
            return false;
        }
    }
    return false;
}

}  // namespace arena_camera
