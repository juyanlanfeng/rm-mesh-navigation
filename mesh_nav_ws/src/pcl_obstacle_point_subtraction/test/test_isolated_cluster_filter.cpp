// SPDX-License-Identifier: Apache-2.0

#include <gtest/gtest.h>

#include <limits>

#include "pcl_obstacle_point_subtraction/isolated_cluster_filter.hpp"

namespace
{
using Cloud = pcl::PointCloud<pcl::PointXYZ>;
using pcl_obstacle_point_subtraction::removeIsolatedClusters;

TEST(IsolatedClusterFilter, RemovesSinglesAndPairsButKeepsEntireChain)
{
  auto cloud = pcl::make_shared<Cloud>();
  cloud->push_back({1.2f, 0, 0});
  cloud->push_back({2, 0, 0});
  cloud->push_back({1, 0, 0});
  cloud->push_back({3, 0, 0});
  cloud->push_back({2.1f, 0, 0});
  cloud->push_back({1.1f, 0, 0});

  removeIsolatedClusters(cloud, 2, 0.15);
  ASSERT_EQ(3u, cloud->size());
  EXPECT_FLOAT_EQ(1.2f, (*cloud)[0].x);
  EXPECT_FLOAT_EQ(1.0f, (*cloud)[1].x);
  EXPECT_FLOAT_EQ(1.1f, (*cloud)[2].x);
}

TEST(IsolatedClusterFilter, UsesThreeDimensionalRadiusAndInclusiveSizeLimit)
{
  auto cloud = pcl::make_shared<Cloud>();
  cloud->push_back({0, 0, 0});
  cloud->push_back({0, 0, 0.1f});
  cloud->push_back({0, 0, 0.3f});

  removeIsolatedClusters(cloud, 2, 0.25);
  ASSERT_EQ(3u, cloud->size());
  removeIsolatedClusters(cloud, 2, 0.15);
  EXPECT_TRUE(cloud->empty());
  EXPECT_EQ(0u, cloud->width);
}

TEST(IsolatedClusterFilter, PreservesSparseEndsAfterFindingALargeCluster)
{
  auto cloud = pcl::make_shared<Cloud>();
  for (const float x : {0.2f, 0.1f, 0.3f, 0.5f, 0.4f, 0.0f, 1.0f, 1.1f}) {
    cloud->push_back({x, 0, 0});
  }

  removeIsolatedClusters(cloud, 2, 0.15);
  ASSERT_EQ(6u, cloud->size());
  EXPECT_FLOAT_EQ(0.5f, (*cloud)[3].x);
  EXPECT_FLOAT_EQ(0.0f, (*cloud)[5].x);
}

TEST(IsolatedClusterFilter, ZeroDisablesFilteringAndOneKeepsPairs)
{
  auto cloud = pcl::make_shared<Cloud>();
  cloud->push_back({0, 0, 0});
  cloud->push_back({1, 0, 0});
  cloud->push_back({1, 0, 0});

  removeIsolatedClusters(cloud, 0, 0.15);
  ASSERT_EQ(3u, cloud->size());
  removeIsolatedClusters(cloud, 1, 0.15);
  ASSERT_EQ(2u, cloud->size());
  EXPECT_FLOAT_EQ(1.0f, (*cloud)[0].x);
  EXPECT_FLOAT_EQ(1.0f, (*cloud)[1].x);
}

TEST(IsolatedClusterFilter, HandlesEmptyAndNonDenseClouds)
{
  auto cloud = pcl::make_shared<Cloud>();
  removeIsolatedClusters(cloud, 2, 0.15);
  EXPECT_TRUE(cloud->empty());

  cloud->push_back({0, 0, 0});
  cloud->push_back({0, 0, std::numeric_limits<float>::quiet_NaN()});
  cloud->push_back({0, 0, 0.1f});
  cloud->is_dense = false;
  removeIsolatedClusters(cloud, 2, 0.15);
  EXPECT_TRUE(cloud->empty());
}
}  // namespace
