#ifndef COSTMAP_2D_TESTING_HELPER_H
#define COSTMAP_2D_TESTING_HELPER_H

#include<costmap_2d/cost_values.h>
#include<costmap_2d/costmap_2d.h>
#include <costmap_2d/static_layer.h>
#include <costmap_2d/obstacle_layer.h>
#include <costmap_2d/inflation_layer.h>

#include <sensor_msgs/point_cloud2_iterator.h>
#include <hypha/hypha.h>
#include <nav_msgs/OccupancyGrid.h>

#include <fstream>
#include <string>

const double MAX_Z(1.0);

// TenByTen.yaml, as map_server loads it (upstream's launch files start one, and the static layer
// subscribed to its /map): the 10 x 10 cells of TenByTen.pgm, 1 m each, an occupied cell at 65 percent
// or more, a free one at 19.6 percent or less. The rows of the image are the rows of the map from the top.
inline nav_msgs::OccupancyGrid tenByTenMap()
{
  std::ifstream file(std::string(MOVE_BASE_TEST_DATA) + "/TenByTen.pgm", std::ios::binary);
  std::string magic;
  file >> magic;
  auto next_number = [&file]() {
    while (file >> std::ws, file.peek() == '#') {
      std::string comment;
      std::getline(file, comment);
    }
    int number = 0;
    file >> number;
    return number;
  };
  const int width = next_number(), height = next_number(), maxval = next_number();
  file.get();  // the one white space after the maximum value
  nav_msgs::OccupancyGrid map;
  map.header.frame_id = "map";
  map.info.resolution = 1.0F;
  map.info.width = width;
  map.info.height = height;
  map.info.origin.orientation.w = 1.0;
  map.data.assign(static_cast<size_t>(width) * height, -1);
  for (int row = 0; row < height; ++row) {
    for (int column = 0; column < width; ++column) {
      const double occupancy = (maxval - file.get()) / static_cast<double>(maxval);
      map.data[static_cast<size_t>((height - 1 - row) * width + column)] =
          occupancy > 0.65 ? 100 : (occupancy < 0.196 ? 0 : -1);
    }
  }
  return map;
}

char printableCost(unsigned char cost)
{
  switch (cost)
  {
  case costmap_2d::NO_INFORMATION: return '?';
  case costmap_2d::LETHAL_OBSTACLE: return 'L';
  case costmap_2d::INSCRIBED_INFLATED_OBSTACLE: return 'I';
  case costmap_2d::FREE_SPACE: return '.';
  default: return '0' + (unsigned char) (10 * cost / 255);
  }
}

void printMap(costmap_2d::Costmap2D& costmap)
{
  printf("map:\n");
  for (int i = 0; i < costmap.getSizeInCellsY(); i++){
    for (int j = 0; j < costmap.getSizeInCellsX(); j++){
      printf("%4d", int(costmap.getCost(j, i)));
    }
    printf("\n\n");
  }
}

unsigned int countValues(costmap_2d::Costmap2D& costmap, unsigned char value, bool equal = true)
{
  unsigned int count = 0;
  for (int i = 0; i < costmap.getSizeInCellsY(); i++){
    for (int j = 0; j < costmap.getSizeInCellsX(); j++){
      unsigned char c = costmap.getCost(j, i);
      if ((equal && c == value) || (!equal && c != value))
      {
        count+=1;
      }
    }
  }
  return count;
}

// a table of no keys: the layers take the defaults of upstream's configuration
const hypha::ConfigView kNoParameters;

void addStaticLayer(costmap_2d::LayeredCostmap& layers)
{
  costmap_2d::StaticLayer* slayer = new costmap_2d::StaticLayer();
  layers.addPlugin(std::shared_ptr<costmap_2d::Layer>(slayer));
  slayer->initialize(&layers, "static", kNoParameters);
  slayer->setMap(tenByTenMap());  // upstream: the layer subscribed to the map_server of the launch file
}

costmap_2d::ObstacleLayer* addObstacleLayer(costmap_2d::LayeredCostmap& layers)
{
  costmap_2d::ObstacleLayer* olayer = new costmap_2d::ObstacleLayer();
  olayer->initialize(&layers, "obstacles", kNoParameters);
  layers.addPlugin(std::shared_ptr<costmap_2d::Layer>(olayer));
  return olayer;
}

void addObservation(costmap_2d::ObstacleLayer* olayer, double x, double y, double z = 0.0,
                    double ox = 0.0, double oy = 0.0, double oz = MAX_Z){
  sensor_msgs::PointCloud2 cloud;
  sensor_msgs::PointCloud2Modifier modifier(cloud);
  modifier.setPointCloud2FieldsByString(1, "xyz");
  modifier.resize(1);
  sensor_msgs::PointCloud2Iterator<float> iter_x(cloud, "x");
  sensor_msgs::PointCloud2Iterator<float> iter_y(cloud, "y");
  sensor_msgs::PointCloud2Iterator<float> iter_z(cloud, "z");
  *iter_x = x;
  *iter_y = y;
  *iter_z = z;

  geometry_msgs::Point p;
  p.x = ox;
  p.y = oy;
  p.z = oz;

  costmap_2d::Observation obs(p, cloud, 100.0, 100.0);  // obstacle range = raytrace range = 100.0
  olayer->addStaticObservation(obs, true, true);
}

// the inflation_radius that the layer is made with: upstream set it on the parameter server
inline double g_inflation_radius = 0.55;

costmap_2d::InflationLayer* addInflationLayer(costmap_2d::LayeredCostmap& layers)
{
  costmap_2d::InflationLayer* ilayer = new costmap_2d::InflationLayer();
  ilayer->initialize(&layers, "inflation", kNoParameters);
  ilayer->setInflationParameters(g_inflation_radius, 1.0);  // inflation/cost_scaling_factor of inflation_tests.launch
  std::shared_ptr<costmap_2d::Layer> ipointer(ilayer);
  layers.addPlugin(ipointer);
  return ilayer;
}


#endif  // COSTMAP_2D_TESTING_HELPER_H
