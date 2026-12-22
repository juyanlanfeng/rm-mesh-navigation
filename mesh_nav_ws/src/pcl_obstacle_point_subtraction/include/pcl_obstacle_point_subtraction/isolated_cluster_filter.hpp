// SPDX-License-Identifier: Apache-2.0

#ifndef PCL_OBSTACLE_POINT_SUBTRACTION__ISOLATED_CLUSTER_FILTER_HPP_
#define PCL_OBSTACLE_POINT_SUBTRACTION__ISOLATED_CLUSTER_FILTER_HPP_

#include <pcl/filters/filter.h>
#include <pcl/kdtree/kdtree_flann.h>
#include <pcl/point_types.h>

#include <cstddef>
#include <vector>

namespace pcl_obstacle_point_subtraction
{

inline void removeIsolatedClusters(
  const pcl::PointCloud<pcl::PointXYZ>::Ptr & cloud, unsigned int max_points, double radius)
{
  if (max_points == 0 || cloud->empty()) {
    return;
  }

  // 未加载背景时会直接收到原始点云，先排除无法用于 KD 树查询的无效点。
  if (!cloud->is_dense) {
    pcl::Indices valid;
    pcl::removeNaNFromPointCloud(*cloud, *cloud, valid);
  }
  if (cloud->size() <= max_points) {
    cloud->clear();
    return;
  }

  pcl::KdTreeFLANN<pcl::PointXYZ> tree(false);
  tree.setInputCloud(cloud);
  enum class State {Unseen, Pending, Keep, Drop};
  std::vector<State> state(cloud->size(), State::Unseen);
  std::vector<std::size_t> cluster;
  pcl::Indices neighbors;
  std::vector<float> distances;

  for (std::size_t seed = 0; seed < cloud->size(); ++seed) {
    if (state[seed] != State::Unseen) {
      continue;
    }

    cluster.assign(1, seed);
    state[seed] = State::Pending;
    bool keep = false;
    for (std::size_t i = 0; i < cluster.size() && !keep; ++i) {
      // 查询包含自身。找到上限 + 1 个点即可确认大簇，小簇则会遍历所有邻居。
      tree.radiusSearch((*cloud)[cluster[i]], radius, neighbors, distances, max_points + 1);
      for (const auto index : neighbors) {
        if (state[index] == State::Keep) {
          // 触及之前已确认的大簇，其稀疏边缘也应保留。
          keep = true;
          break;
        }
        if (state[index] == State::Unseen) {
          state[index] = State::Pending;
          cluster.push_back(index);
          if (cluster.size() > max_points) {
            keep = true;
            break;
          }
        }
      }
    }

    for (const auto index : cluster) {
      state[index] = keep ? State::Keep : State::Drop;
    }
  }

  // 原地压缩，保持其余点的输入顺序。
  std::size_t kept = 0;
  for (std::size_t i = 0; i < cloud->size(); ++i) {
    if (state[i] == State::Keep) {
      (*cloud)[kept++] = (*cloud)[i];
    }
  }
  cloud->resize(kept);
}

}  // namespace pcl_obstacle_point_subtraction

#endif  // PCL_OBSTACLE_POINT_SUBTRACTION__ISOLATED_CLUSTER_FILTER_HPP_
