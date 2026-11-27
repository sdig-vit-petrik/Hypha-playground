#include "fake_arena.h"

#include <algorithm>
#include <cstdlib>
#include <format>
#include <functional>
#include <map>
#include <thread>

namespace fake_arena {

using GenApi::EAccessMode;
using GenApi::RO;
using GenApi::RW;

uint8_t expectedByte(uint64_t frame, size_t index, size_t size)
{
    if (index < 8) {
        return static_cast<uint8_t>(frame >> (8 * index));
    }
    if (size >= 16 && index >= size - 8) {
        return static_cast<uint8_t>(frame >> (8 * (index - (size - 8))));
    }
    return static_cast<uint8_t>(index * 31);
}

uint64_t frameOf(const uint8_t* data)
{
    uint64_t frame = 0;
    for (size_t byte = 0; byte < 8; ++byte) {
        frame |= static_cast<uint64_t>(data[byte]) << (8 * byte);
    }
    return frame;
}

Settings Settings::fromEnvironment()
{
    Settings settings;
    const auto text = [](const char* name, std::string& value) {
        if (const char* found = std::getenv(name)) {
            value = found;
        }
    };
    const auto number = [](const char* name, auto& value) {
        if (const char* found = std::getenv(name)) {
            value = static_cast<std::remove_reference_t<decltype(value)>>(std::stod(found));
        }
    };
    text("ARENA_FAKE_USER_ID", settings.device_user_id);
    text("ARENA_FAKE_PIXEL_FORMAT", settings.pixel_format);
    number("ARENA_FAKE_WIDTH", settings.sensor_width);
    number("ARENA_FAKE_HEIGHT", settings.sensor_height);
    number("ARENA_FAKE_MAX_FRAME_RATE", settings.max_frame_rate);
    if (const char* plugged = std::getenv("ARENA_FAKE_PLUGGED")) {
        settings.plugged = std::string(plugged) != "0";
    }
    if (const char* stalled = std::getenv("ARENA_FAKE_STALLED")) {
        settings.stalled = std::string(stalled) != "0";
    }
    return settings;
}

namespace {

size_t bitsPerPixel(const std::string& pixel_format)
{
    static const std::map<std::string, size_t> bits = {
        {"Mono8", 8},        {"Mono12", 16},    {"Mono16", 16},        {"RGB8", 24},
        {"BGR8", 24},        {"BayerRG8", 8},   {"BayerRG16", 16},     {"Coord3D_ABC16", 48}};
    return bits.at(pixel_format);
}

}  // namespace

// What the camera holds in its registers, and what its node maps show.
struct Features
{
    explicit Features(const Settings& settings)
        : width(settings.sensor_width)
        , height(settings.sensor_height)
        , pixel_format(settings.pixel_format)
        , frame_rate(settings.max_frame_rate)
        , device_user_id(settings.device_user_id)
    {
    }

    int64_t     width, height, offset_x = 0, offset_y = 0, binning_horizontal = 1, binning_vertical = 1;
    std::string pixel_format;
    std::string trigger_mode = "Off", trigger_source = "Software";
    std::string exposure_auto = "Continuous", gain_auto = "Continuous";
    std::string buffer_handling = "OldestFirst";
    double      exposure_time = 10000.0, gain = 0.0, gamma = 1.0, frame_rate;
    bool        gamma_enable = false, frame_rate_enable = false;
    std::string device_user_id;
};

class Image final : public Arena::IImage
{
  public:
    Image(size_t width, size_t height, size_t bits)
        : width_(width), height_(height), bits_(bits), data_(width * height * bits / 8)
    {
        for (size_t index = 0; index < data_.size(); ++index) {
            data_[index] = expectedByte(0, index, data_.size());
        }
    }

    const uint8_t* GetData() override { return data_.data(); }
    size_t         GetWidth() override { return width_; }
    size_t         GetHeight() override { return height_; }
    size_t         GetBitsPerPixel() override { return bits_; }

    void stamp(uint64_t frame)
    {
        for (size_t byte = 0; byte < 8 && data_.size() >= 16; ++byte) {
            data_[byte] = expectedByte(frame, byte, data_.size());
            data_[data_.size() - 8 + byte] = expectedByte(frame, data_.size() - 8 + byte, data_.size());
        }
    }

    bool held = false;

  private:
    size_t               width_, height_, bits_;
    std::vector<uint8_t> data_;
};

// The nodes of a map. A write of a node goes to the map, which tells the camera.
class NodeMap final : public GenApi::INodeMap
{
  public:
    using Access = std::function<EAccessMode()>;
    using Wrote = std::function<void(const std::string& name, const std::string& value)>;
    using Missing = std::function<bool(const std::string& name)>;

    NodeMap(Wrote wrote, Missing missing) : wrote_(std::move(wrote)), missing_(std::move(missing)) {}

    GenApi::INode* GetNode(const GenICam::gcstring& name) const override
    {
        const auto found = nodes_.find(name.c_str());
        return found == nodes_.end() || missing_(found->first) ? nullptr : found->second.get();
    }

    template <class N, class... Arguments>
    void add(const std::string& name, Arguments&&... arguments)
    {
        nodes_[name] = std::make_unique<N>(*this, name, std::forward<Arguments>(arguments)...);
    }

    void wrote(const std::string& name, const std::string& value) const { wrote_(name, value); }

  private:
    Wrote                                          wrote_;
    Missing                                        missing_;
    std::map<std::string, std::unique_ptr<GenApi::INode>> nodes_;
};

namespace {

class Node : public GenApi::INode
{
  public:
    Node(NodeMap& map, std::string name, NodeMap::Access access)
        : map_(map), name_(std::move(name)), access_(std::move(access))
    {
    }

    EAccessMode GetAccessMode() const override { return access_(); }

  protected:
    void requireWritable() const
    {
        if (!GenApi::IsWritable(this)) {
            throw GenICam::AccessException(("node " + name_ + " is not writable").c_str(), __FILE__, __LINE__);
        }
    }

    void wrote(const std::string& value) const { map_.wrote(name_, value); }

    NodeMap&           map_;
    std::string        name_;
    NodeMap::Access    access_;
};

template <class Interface, class T>
class Number final : public Node, public Interface
{
  public:
    Number(NodeMap& map, std::string name, T& value, std::function<T()> min, std::function<T()> max,
           NodeMap::Access access)
        : Node(map, std::move(name), std::move(access)), value_(value), min_(std::move(min)), max_(std::move(max))
    {
    }

    T GetValue() override { return value_; }
    T GetMin() override { return min_(); }
    T GetMax() override { return max_(); }

    void SetValue(T value) override
    {
        requireWritable();
        if (value < min_() || value > max_()) {
            throw GenICam::OutOfRangeException(
                std::format("{}: {} is outside [{}, {}]", name_, value, min_(), max_()).c_str(), __FILE__, __LINE__);
        }
        value_ = value;
        wrote(std::format("{}", value));
    }

  private:
    T&                value_;
    std::function<T()> min_, max_;
};

class Boolean final : public Node, public GenApi::IBoolean
{
  public:
    Boolean(NodeMap& map, std::string name, std::function<bool()> get, std::function<void(bool)> set,
            NodeMap::Access access)
        : Node(map, std::move(name), std::move(access)), get_(std::move(get)), set_(std::move(set))
    {
    }

    bool GetValue() override { return get_(); }

    void SetValue(bool value) override
    {
        requireWritable();
        set_(value);
        wrote(value ? "true" : "false");
    }

  private:
    std::function<bool()>     get_;
    std::function<void(bool)> set_;
};

// An enumeration is also an IString, as GenApi's is read through CStringPtr by the driver.
class Enumeration final : public Node, public GenApi::IEnumeration, public GenApi::IString
{
  public:
    Enumeration(NodeMap& map, std::string name, std::string& value, std::vector<std::string> entries,
                NodeMap::Access access)
        : Node(map, std::move(name), std::move(access)), value_(value), entries_(std::move(entries))
    {
    }

    GenICam::gcstring GetValue() override { return value_; }

    void SetValue(const GenICam::gcstring& value) override
    {
        requireWritable();
        if (std::ranges::find(entries_, std::string(value)) == entries_.end()) {
            throw GenICam::OutOfRangeException(
                (name_ + ": no entry " + std::string(value.c_str())).c_str(), __FILE__, __LINE__);
        }
        value_ = value;
        wrote(value_);
    }

  private:
    std::string&             value_;
    std::vector<std::string> entries_;
};

class Text final : public Node, public GenApi::IString
{
  public:
    Text(NodeMap& map, std::string name, std::string& value, NodeMap::Access access)
        : Node(map, std::move(name), std::move(access)), value_(value)
    {
    }

    GenICam::gcstring GetValue() override { return value_; }

    void SetValue(const GenICam::gcstring& value) override
    {
        requireWritable();
        value_ = value;
        wrote(value_);
    }

  private:
    std::string& value_;
};

class Command final : public Node, public GenApi::ICommand
{
  public:
    Command(NodeMap& map, std::string name, std::function<void()> run)
        : Node(map, std::move(name), [] { return GenApi::WO; }), run_(std::move(run))
    {
    }

    void Execute() override
    {
        wrote("");
        run_();
    }

  private:
    std::function<void()> run_;
};

using Integer = Number<GenApi::IInteger, int64_t>;
using Float = Number<GenApi::IFloat, double>;

}  // namespace

Camera& Camera::instance()
{
    static Camera camera;
    return camera;
}

Camera::Camera()
{
    reset();
}

Camera::~Camera() = default;

void Camera::reset(const Settings& settings)
{
    settings_ = settings;
    features_ = std::make_unique<Features>(settings);
    Features& f = *features_;
    hidden_.clear();
    buffers_.clear();
    writes_.clear();
    plugged_ = settings.plugged;
    stalled_ = settings.stalled;
    disarmed_ = false;
    streaming_ = false;
    triggers_ = frames_ = imagesHeld_ = 0;
    framePending_ = false;

    const auto missing = [this](const std::string& name) { return hidden_.contains(name); };
    device_ = std::make_unique<NodeMap>(
        [this](const std::string& name, const std::string& value) {
            note(value.empty() ? name : name + "=" + value);
            changed(name);
        },
        missing);
    stream_ = std::make_unique<NodeMap>(
        [this](const std::string& name, const std::string& value) { note("stream." + name + "=" + value); },
        missing);

    // The image format is locked while the stream runs.
    const NodeMap::Access locked = [this] { return streaming_ ? RO : RW; };
    const auto            sensorWidth = [this, &f] { return settings_.sensor_width / f.binning_horizontal; };
    const auto            sensorHeight = [this, &f] { return settings_.sensor_height / f.binning_vertical; };
    device_->add<Integer>("Width", f.width, [] { return int64_t{1}; }, sensorWidth, locked);
    device_->add<Integer>("Height", f.height, [] { return int64_t{1}; }, sensorHeight, locked);
    device_->add<Integer>("OffsetX", f.offset_x, [] { return int64_t{0}; },
                          [&f, sensorWidth] { return sensorWidth() - f.width; }, locked);
    device_->add<Integer>("OffsetY", f.offset_y, [] { return int64_t{0}; },
                          [&f, sensorHeight] { return sensorHeight() - f.height; }, locked);
    device_->add<Integer>("BinningHorizontal", f.binning_horizontal, [] { return int64_t{1}; },
                          [] { return int64_t{4}; }, locked);
    device_->add<Integer>("BinningVertical", f.binning_vertical, [] { return int64_t{1}; },
                          [] { return int64_t{4}; }, locked);
    device_->add<Enumeration>("PixelFormat", f.pixel_format,
        std::vector<std::string>{"Mono8", "Mono12", "Mono16", "RGB8", "BGR8", "BayerRG8", "BayerRG16", "Coord3D_ABC16"},
        locked);

    // The trigger is not locked by the stream: the driver asks whether TriggerMode is writable
    // after StartStream, on every frame.
    device_->add<Enumeration>("TriggerMode", f.trigger_mode, std::vector<std::string>{"Off", "On"}, [] { return RW; });
    device_->add<Enumeration>("TriggerSource", f.trigger_source, std::vector<std::string>{"Software", "Line0"},
                              [] { return RW; });
    device_->add<Boolean>("TriggerArmed", [this] { return armed(); }, [](bool) {}, [] { return RO; });
    device_->add<Command>("TriggerSoftware", [this] { trigger(); });

    device_->add<Boolean>("AcquisitionFrameRateEnable", [&f] { return f.frame_rate_enable; },
                          [&f](bool value) { f.frame_rate_enable = value; }, [] { return RW; });
    device_->add<Float>("AcquisitionFrameRate", f.frame_rate, [] { return 1.0; },
                        [this] { return settings_.max_frame_rate; },
                        [&f] { return f.frame_rate_enable ? RW : RO; });

    const std::vector<std::string> automatic = {"Off", "Once", "Continuous"};
    device_->add<Enumeration>("ExposureAuto", f.exposure_auto, automatic, [] { return RW; });
    device_->add<Float>("ExposureTime", f.exposure_time, [] { return 28.0; }, [] { return 1.0e6; },
                        [&f] { return f.exposure_auto == "Off" ? RW : RO; });
    device_->add<Enumeration>("GainAuto", f.gain_auto, automatic, [] { return RW; });
    device_->add<Float>("Gain", f.gain, [] { return 0.0; }, [] { return 48.0; },
                        [&f] { return f.gain_auto == "Off" ? RW : RO; });
    device_->add<Boolean>("GammaEnable", [&f] { return f.gamma_enable; },
                          [&f](bool value) { f.gamma_enable = value; }, [] { return RW; });
    device_->add<Float>("Gamma", f.gamma, [] { return 0.1; }, [] { return 4.0; },
                        [&f] { return f.gamma_enable ? RW : RO; });
    device_->add<Text>("DeviceUserID", f.device_user_id, [] { return RW; });

    stream_->add<Enumeration>("StreamBufferHandlingMode", f.buffer_handling,
        std::vector<std::string>{"OldestFirst", "OldestFirstOverwrite", "NewestOnly"}, [] { return RW; });
}

void Camera::unplug() { plugged_ = false; }
void Camera::plug() { plugged_ = true; }
void Camera::stall(bool stalled) { stalled_ = stalled; }
void Camera::disarm(bool disarmed) { disarmed_ = disarmed; }
void Camera::hide(const std::string& feature) { hidden_.insert(feature); }

GenApi::INodeMap& Camera::nodeMap()
{
    return *device_;
}

std::vector<std::string> Camera::writes() const
{
    const std::lock_guard lock(writesMutex_);
    return writes_;
}

void Camera::clearWrites()
{
    const std::lock_guard lock(writesMutex_);
    writes_.clear();
}

void Camera::note(const std::string& write)
{
    const std::lock_guard lock(writesMutex_);
    writes_.push_back(write);
}

// A write that moves other registers: binning gives the whole of the binned sensor.
void Camera::changed(const std::string& feature)
{
    Features& f = *features_;
    if (feature == "BinningHorizontal" || feature == "BinningVertical") {
        f.width = settings_.sensor_width / f.binning_horizontal;
        f.height = settings_.sensor_height / f.binning_vertical;
        f.offset_x = f.offset_y = 0;
    }
}

void Camera::startStream(size_t buffers)
{
    const Features& f = *features_;
    buffers_.clear();
    for (size_t index = 0; index < buffers; ++index) {
        buffers_.push_back(std::make_unique<Image>(f.width, f.height, bitsPerPixel(f.pixel_format)));
    }
    note("StartStream");
    streaming_ = true;
    framePending_ = false;
    frameDue_ = armedAgain_ = Clock::now();
}

void Camera::stopStream()
{
    streaming_ = false;
    buffers_.clear();
    imagesHeld_ = 0;
}

// One frame per period of the fastest rate, at most: the camera is busy reading out.
bool Camera::armed() const
{
    return streaming_ && features_->trigger_mode == "On" && !disarmed_ && Clock::now() >= armedAgain_;
}

void Camera::trigger()
{
    const Features& f = *features_;
    const bool      accepted = armed() && f.trigger_source == "Software";
    if (!accepted) {
        return;
    }
    ++triggers_;
    const auto now = Clock::now();
    frameDue_ = now + std::chrono::duration_cast<Clock::duration>(std::chrono::duration<double, std::micro>(f.exposure_time));
    armedAgain_ = now + std::chrono::duration_cast<Clock::duration>(std::chrono::duration<double>(1.0 / settings_.max_frame_rate));
    framePending_ = true;
}

Arena::IImage* Camera::acquire(uint64_t timeoutMs)
{
    const Features& f = *features_;
    const auto      deadline = Clock::now() + std::chrono::milliseconds(timeoutMs);
    for (;;) {
        if (!plugged_ || !streaming_) {
            throw GenICam::GenericException("the device is not streaming", __FILE__, __LINE__);
        }
        const auto now = Clock::now();
        const bool triggered = f.trigger_mode == "On";
        const bool due = triggered ? framePending_ && now >= frameDue_ : now >= frameDue_;
        if (due && !stalled_) {
            framePending_ = false;
            const double rate = f.frame_rate_enable ? f.frame_rate : settings_.max_frame_rate;
            frameDue_ = std::max(frameDue_ + std::chrono::duration_cast<Clock::duration>(std::chrono::duration<double>(1.0 / rate)), now);
            const auto free = std::ranges::find_if(buffers_, [](const auto& buffer) { return !buffer->held; });
            if (free == buffers_.end()) {
                throw GenICam::TimeoutException("no buffer is queued", __FILE__, __LINE__);
            }
            (*free)->held = true;
            (*free)->stamp(++frames_);
            ++imagesHeld_;
            return free->get();
        }
        if (now >= deadline) {
            throw GenICam::TimeoutException("no image before the timeout", __FILE__, __LINE__);
        }
        std::this_thread::sleep_for(std::chrono::microseconds(200));
    }
}

void Camera::release(Arena::IBuffer* image)
{
    auto* released = static_cast<Image*>(image);
    if (released->held) {
        released->held = false;
        --imagesHeld_;
    }
}

class Device final : public Arena::IDevice
{
  public:
    explicit Device(Camera& camera) : camera_(camera) { ++camera_.openDevices_; }
    ~Device() override
    {
        camera_.stopStream();
        --camera_.openDevices_;
    }

    bool IsConnected() override { return camera_.plugged_; }
    void StartStream(size_t numBuffers) override { camera_.startStream(numBuffers); }
    Arena::IImage* GetImage(uint64_t timeout) override { return camera_.acquire(timeout); }
    void RequeueBuffer(Arena::IBuffer* buffer) override { camera_.release(buffer); }
    GenApi::INodeMap* GetNodeMap() override { return camera_.device_.get(); }
    GenApi::INodeMap* GetTLStreamNodeMap() override { return camera_.stream_.get(); }

  private:
    Camera& camera_;
};

class System final : public Arena::ISystem
{
  public:
    explicit System(Camera& camera) : camera_(camera) { ++camera_.openSystems_; }
    ~System() override { --camera_.openSystems_; }

    bool UpdateDevices(uint64_t) override { return true; }

    std::vector<Arena::DeviceInfo> GetDevices() override
    {
        if (!camera_.plugged_) {
            return {};
        }
        return {Arena::DeviceInfo(Arena::GetNodeValue<GenICam::gcstring>(camera_.device_.get(), "DeviceUserID"))};
    }

    Arena::IDevice* CreateDevice(Arena::DeviceInfo) override
    {
        if (!camera_.plugged_) {
            throw GenICam::GenericException("no such device", __FILE__, __LINE__);
        }
        return new Device(camera_);
    }

    void DestroyDevice(Arena::IDevice* device) override { delete device; }

  private:
    Camera& camera_;
};

}  // namespace fake_arena

namespace Arena {

ISystem* OpenSystem()
{
    return new fake_arena::System(fake_arena::Camera::instance());
}

void CloseSystem(ISystem* system)
{
    delete system;
}

namespace {

template <class Interface>
Interface& node(GenApi::INodeMap* nodeMap, const GenICam::gcstring& name)
{
    auto* found = dynamic_cast<Interface*>(nodeMap->GetNode(name));
    if (found == nullptr) {
        throw GenICam::LogicalErrorException(
            ("the node map has no node " + std::string(name.c_str()) + " of this type").c_str(), __FILE__, __LINE__);
    }
    return *found;
}

template <class Interface>
Interface& readable(GenApi::INodeMap* nodeMap, const GenICam::gcstring& name)
{
    Interface& found = node<Interface>(nodeMap, name);
    if (!GenApi::IsReadable(&found)) {
        throw GenICam::AccessException(
            ("node " + std::string(name.c_str()) + " is not readable").c_str(), __FILE__, __LINE__);
    }
    return found;
}

}  // namespace

template <> bool GetNodeValue<bool>(GenApi::INodeMap* m, const GenICam::gcstring& n) { return readable<GenApi::IBoolean>(m, n).GetValue(); }
template <> double GetNodeValue<double>(GenApi::INodeMap* m, const GenICam::gcstring& n) { return readable<GenApi::IFloat>(m, n).GetValue(); }
template <> int64_t GetNodeValue<int64_t>(GenApi::INodeMap* m, const GenICam::gcstring& n) { return readable<GenApi::IInteger>(m, n).GetValue(); }
template <> GenICam::gcstring GetNodeValue<GenICam::gcstring>(GenApi::INodeMap* m, const GenICam::gcstring& n) { return readable<GenApi::IString>(m, n).GetValue(); }

template <> void SetNodeValue<bool>(GenApi::INodeMap* m, const GenICam::gcstring& n, const bool& v) { node<GenApi::IBoolean>(m, n).SetValue(v); }
template <> void SetNodeValue<double>(GenApi::INodeMap* m, const GenICam::gcstring& n, const double& v) { node<GenApi::IFloat>(m, n).SetValue(v); }
template <> void SetNodeValue<int64_t>(GenApi::INodeMap* m, const GenICam::gcstring& n, const int64_t& v) { node<GenApi::IInteger>(m, n).SetValue(v); }
template <> void SetNodeValue<GenICam::gcstring>(GenApi::INodeMap* m, const GenICam::gcstring& n, const GenICam::gcstring& v) { node<GenApi::IString>(m, n).SetValue(v); }

void ExecuteNode(GenApi::INodeMap* nodeMap, const GenICam::gcstring& name)
{
    node<GenApi::ICommand>(nodeMap, name).Execute();
}

}  // namespace Arena
