#pragma once

// A test double: the part of the Arena SDK's system, device and image interfaces that
// arena_camera_ros calls, with its names and signatures. fake_arena.h says what stands behind it.

#include <GenApi/GenApi.h>
#include <GenApiCustom.h>

#include <cstddef>
#include <cstdint>
#include <utility>
#include <vector>

namespace Arena {

class IBuffer
{
  public:
    virtual const uint8_t* GetData() = 0;
    virtual ~IBuffer() = default;
};

class IImage : public IBuffer
{
  public:
    virtual size_t GetWidth() = 0;
    virtual size_t GetHeight() = 0;
    virtual size_t GetBitsPerPixel() = 0;
};

class IDevice
{
  public:
    virtual bool               IsConnected() = 0;
    virtual void               StartStream(size_t numBuffers = 10) = 0;
    virtual IImage*            GetImage(uint64_t timeout) = 0;
    virtual void               RequeueBuffer(IBuffer* buffer) = 0;
    virtual GenApi::INodeMap*  GetNodeMap() = 0;
    virtual GenApi::INodeMap*  GetTLStreamNodeMap() = 0;
    virtual ~IDevice() = default;
};

class DeviceInfo
{
  public:
    DeviceInfo() = default;
    explicit DeviceInfo(GenICam::gcstring userDefinedName) : name_(std::move(userDefinedName)) {}

    GenICam::gcstring UserDefinedName() { return name_; }

  private:
    GenICam::gcstring name_;
};

class ISystem
{
  public:
    virtual bool                   UpdateDevices(uint64_t timeout) = 0;
    virtual std::vector<DeviceInfo> GetDevices() = 0;
    virtual IDevice*               CreateDevice(DeviceInfo info) = 0;
    virtual void                   DestroyDevice(IDevice* device) = 0;
    virtual ~ISystem() = default;
};

ISystem* OpenSystem();
void     CloseSystem(ISystem* system);

}  // namespace Arena
