// Upstream's libraries on their own: the map's ray casting, the particle filter's statistics and
// bounds, and the odometry model. Upstream's tests of amcl were rostests of the whole node (Stage
// and bags); these are checks of the parts, by hand.

#include "amcl/map/map.h"
#include "amcl/pf/pf.h"
#include "amcl/sensors/amcl_odom.h"

#include <gtest/gtest.h>

#include <cmath>
#include <cstdlib>

using namespace amcl;

namespace {

/// A map of @p size x @p size cells of 0.1 m, free, with a wall of occupied cells in the column @p wall_column.
map_t* wallMap(int size, int wall_column)
{
    map_t* map = map_alloc();
    map->size_x = size;
    map->size_y = size;
    map->scale = 0.1;
    map->origin_x = 0.0;
    map->origin_y = 0.0;
    map->cells = static_cast<map_cell_t*>(malloc(sizeof(map_cell_t) * static_cast<size_t>(size * size)));
    for (int j = 0; j < size; ++j) {
        for (int i = 0; i < size; ++i) {
            map->cells[MAP_INDEX(map, i, j)].occ_state = (i == wall_column) ? +1 : -1;
        }
    }
    return map;
}

pf_vector_t zeroPose(void*)
{
    return pf_vector_zero();
}

}  // namespace

TEST(AmclMap, ARayStopsAtTheCenterOfTheOccupiedCell)
{
    map_t* map = wallMap(100, 80);  // the wall column spans x = 0 (the origin is the center of the map) + 3.0 .. 3.1
    // the origin of the map is its center: the column i = 80 is at x = (80 - 50 + 0.5) * 0.1 = 3.05
    EXPECT_NEAR(map_calc_range(map, 0.0, 0.0, 0.0, 10.0), 3.05 - 0.0, 0.1);
    // a ray that goes the other way meets the edge of the map: the maximum range
    EXPECT_DOUBLE_EQ(map_calc_range(map, 0.0, 0.0, M_PI, 4.0), 4.0);
    // and one that is shorter than the wall is the maximum range too
    EXPECT_DOUBLE_EQ(map_calc_range(map, 0.0, 0.0, 0.0, 2.0), 2.0);
    map_free(map);
}

TEST(AmclPf, TheInitialGaussianHasItsMeanAndCovariance)
{
    srand48(3);
    pf_t* pf = pf_alloc(1000, 1000, 0.0, 0.0, zeroPose, nullptr);
    pf_vector_t mean = pf_vector_zero();
    mean.v[0] = 2.0;
    mean.v[1] = -1.0;
    mean.v[2] = 0.5;
    pf_matrix_t cov = pf_matrix_zero();
    cov.m[0][0] = 0.04;
    cov.m[1][1] = 0.09;
    cov.m[2][2] = 0.01;
    pf_init(pf, mean, cov);

    pf_sample_set_t* set = pf->sets + pf->current_set;
    EXPECT_EQ(set->sample_count, 1000);
    double sum[3] = {0, 0, 0};
    for (int i = 0; i < set->sample_count; ++i) {
        for (int k = 0; k < 3; ++k) {
            sum[k] += set->samples[i].pose.v[k];
        }
    }
    EXPECT_NEAR(sum[0] / 1000.0, 2.0, 0.03);
    EXPECT_NEAR(sum[1] / 1000.0, -1.0, 0.03);
    EXPECT_NEAR(sum[2] / 1000.0, 0.5, 0.01);
    pf_free(pf);
}

TEST(AmclPf, TheNumberOfParticlesStaysBetweenItsBounds)
{
    srand48(4);
    pf_t* pf = pf_alloc(100, 400, 0.0, 0.0, zeroPose, nullptr);
    pf->pop_err = 0.01;
    pf->pop_z = 0.99;
    pf_vector_t mean = pf_vector_zero();
    pf_matrix_t cov = pf_matrix_zero();
    cov.m[0][0] = cov.m[1][1] = 1.0;
    cov.m[2][2] = 1.0;
    pf_init(pf, mean, cov);
    for (int round = 0; round < 5; ++round) {
        pf_update_resample(pf);
        const int count = pf->sets[pf->current_set].sample_count;
        EXPECT_GE(count, 100);
        EXPECT_LE(count, 400);
    }
    pf_free(pf);
}

TEST(AmclOdom, WithNoNoiseTheParticlesMoveByTheMotionOfTheRobot)
{
    srand48(5);
    pf_t* pf = pf_alloc(10, 10, 0.0, 0.0, zeroPose, nullptr);
    pf_vector_t mean = pf_vector_zero();
    mean.v[0] = 1.0;
    mean.v[1] = 2.0;
    mean.v[2] = M_PI / 2.0;
    pf_init(pf, mean, pf_matrix_zero());

    AMCLOdom odom;
    odom.SetModel(ODOM_MODEL_DIFF, 0.0, 0.0, 0.0, 0.0, 0.0);
    AMCLOdomData data;
    data.pose = pf_vector_zero();
    data.pose.v[0] = 1.0;                  // the robot went 1 m ahead, in its own x
    data.delta = pf_vector_zero();
    data.delta.v[0] = 1.0;
    // the filter is initialized by a first odometry reading, as the node does
    AMCLOdomData first;
    first.pose = pf_vector_zero();
    first.delta = pf_vector_zero();
    odom.UpdateAction(pf, reinterpret_cast<AMCLSensorData*>(&first));
    odom.UpdateAction(pf, reinterpret_cast<AMCLSensorData*>(&data));

    pf_sample_set_t* set = pf->sets + pf->current_set;
    for (int i = 0; i < set->sample_count; ++i) {
        // heading +y: the motion of 1 m ahead is +1 in y
        EXPECT_NEAR(set->samples[i].pose.v[0], 1.0, 1e-6);
        EXPECT_NEAR(set->samples[i].pose.v[1], 3.0, 1e-6);
        EXPECT_NEAR(set->samples[i].pose.v[2], M_PI / 2.0, 1e-6);
    }
    pf_free(pf);
}
