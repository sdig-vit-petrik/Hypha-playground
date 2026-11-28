/// nav2d_map: a stand-in for map_server where map_server cannot be built (it needs SDL_image 1.2: macOS has
/// none). It publishes the same latched /map from the same maps/room.yaml and .pgm, once; nothing else of
/// map_server (no static_map service: amcl reads the topic here). The launch file of the system uses
/// map_server; launch/nav2d_mac.toml uses this.
#include <hypha/hypha.h>
#include <hypha_log/hypha_log.h>

#include <nav_msgs/OccupancyGrid.h>

#include <filesystem>
#include <fstream>
#include <map>
#include <sstream>
#include <string>

namespace {

namespace constraints = hypha::constraints;

class MapPublisher final : public hypha::CycleNode
{
public:
  MapPublisher()
  {
    const hypha::ConfigView p = hypha::config();
    const std::filesystem::path yaml = p.required<std::string>("map_file", constraints::nonempty());
    frame_ = p.optional<std::string>("frame_id", std::string("map"));
    map_ = load(yaml);
    this->setRate(hypha::Hz(1.0));
  }

  hypha::Output<nav_msgs::OccupancyGrid> map{*this, "map", hypha::latched, hypha::maxPayloadDynamic(4ULL * 1024 * 1024)};

  void step(const hypha::CycleTime& time) override
  {
    if (!sent_) {
      map_.header.stamp = time.stamp;
      map.send(map_);
      sent_ = true;
      HYPHA_LOG_INFO("Published the map: {} x {} cells", map_.info.width, map_.info.height);
    }
  }

private:
  nav_msgs::OccupancyGrid load(const std::filesystem::path& yaml) const
  {
    // the keys of map_server's yaml: one `key: value` a line, origin as [x, y, yaw]
    std::ifstream in(yaml);
    if (!in) {
      throw hypha::ConfigError("nav2d_map: cannot open " + yaml.string());
    }
    std::map<std::string, std::string> keys;
    for (std::string line; std::getline(in, line);) {
      const auto colon = line.find(':');
      if (colon != std::string::npos) {
        std::string value = line.substr(colon + 1);
        value.erase(0, value.find_first_not_of(' '));
        keys[line.substr(0, colon)] = value;
      }
    }
    const double resolution = std::stod(keys.at("resolution"));
    const bool negate = std::stoi(keys.at("negate")) != 0;
    const double occupied = std::stod(keys.at("occupied_thresh")), free = std::stod(keys.at("free_thresh"));
    double origin[3] = {0, 0, 0};
    {
      std::string text = keys.at("origin");
      for (char& c : text) {
        if (c == '[' || c == ']' || c == ',') {
          c = ' ';
        }
      }
      std::istringstream numbers(text);
      numbers >> origin[0] >> origin[1] >> origin[2];
    }

    std::ifstream pgm(yaml.parent_path() / keys.at("image"), std::ios::binary);
    std::string magic;
    pgm >> magic;
    auto number = [&pgm]() {
      while (pgm >> std::ws, pgm.peek() == '#') {
        std::string comment;
        std::getline(pgm, comment);
      }
      int value = 0;
      pgm >> value;
      return value;
    };
    const int width = number(), height = number(), maxval = number();
    pgm.get();
    if (magic != "P5" || width <= 0 || height <= 0) {
      throw hypha::ConfigError("nav2d_map: " + keys.at("image") + " is no binary PGM");
    }
    nav_msgs::OccupancyGrid grid;
    grid.header.frame_id = frame_;
    grid.info.resolution = static_cast<float>(resolution);
    grid.info.width = width;
    grid.info.height = height;
    grid.info.origin.position.x = origin[0];
    grid.info.origin.position.y = origin[1];
    grid.info.origin.orientation.w = 1.0;
    grid.data.assign(static_cast<size_t>(width) * height, -1);
    for (int row = 0; row < height; ++row) {
      for (int column = 0; column < width; ++column) {
        const int pixel = pgm.get();
        const double shade = negate ? pixel / static_cast<double>(maxval) : (maxval - pixel) / static_cast<double>(maxval);
        grid.data[static_cast<size_t>((height - 1 - row) * width + column)] = shade > occupied ? 100 : (shade < free ? 0 : -1);
      }
    }
    return grid;
  }

  std::string frame_;
  nav_msgs::OccupancyGrid map_;
  bool sent_{false};
};

}  // namespace

int main(int argc, char** argv)
{
  return hypha::runNode<MapPublisher>(argc, argv, "map_server");
}
