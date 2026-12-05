// Proximity queries on the voxel grid: is_occupied_radius, get_obstacles_in_radius,
// nearest_obstacle_distance.
//
// These used to be answered by a KD-tree over every inflated cell centre, rebuilt on every scan.
// They are now answered from the dense inflation mask. The corridor builder and the vehicle's
// collision re-checks depend on them, so the replacement is held to EXACT agreement with a
// KD-tree built the way the old code built it -- same point sets, same boundary decisions --
// on every path through the grid: dense, over budget, clipped heat box, and static obstacles.
// The corridor builder is then shown to depend only on the point SET, not its order, which is
// what makes "same points" mean "same corridors".

#include <gtest/gtest.h>

#include <algorithm>
#include <cmath>
#include <limits>
#include <memory>
#include <random>
#include <tuple>
#include <unordered_set>
#include <vector>

#include "../deps/nanoflann.hpp"
#include "dynamic_sfc.hpp"
#include "voxel_grid.hpp"

using trajectory_planner::mapping::ObstacleBox;
using trajectory_planner::mapping::SparseVoxelGrid;
using trajectory_planner::mapping::Vector3iHash;
using CellSet = std::unordered_set<Eigen::Vector3i, Vector3iHash>;

namespace
{
constexpr double kRes = 0.5;
constexpr double kInflation = 0.69;

// ---- the reference: the KD-tree exactly as SparseVoxelGrid used to build it ------------------
struct Adaptor {
  const std::vector<Eigen::Vector3d> & pts;
  size_t kdtree_get_point_count() const { return pts.size(); }
  double kdtree_get_pt(size_t i, size_t d) const { return pts[i](d); }
  template <class B> bool kdtree_get_bbox(B &) const { return false; }
};
using Tree = nanoflann::KDTreeSingleIndexAdaptor<nanoflann::L2_Simple_Adaptor<double, Adaptor>,
                                                 Adaptor, 3>;

struct Reference {
  std::vector<Eigen::Vector3d> centres;
  std::unique_ptr<Adaptor> adaptor;
  std::unique_ptr<Tree> tree;

  explicit Reference(const CellSet & inflated)
  {
    for (const auto & idx : inflated) {
      centres.push_back(idx.cast<double>() * kRes + Eigen::Vector3d::Constant(kRes / 2.0));
    }
    adaptor = std::make_unique<Adaptor>(Adaptor{centres});
    if (!centres.empty()) {
      tree = std::make_unique<Tree>(3, *adaptor, nanoflann::KDTreeSingleIndexAdaptorParams(10));
      tree->buildIndex();
    }
  }
  std::vector<Eigen::Vector3d> in_radius(const Eigen::Vector3d & p, double r) const
  {
    std::vector<Eigen::Vector3d> out;
    if (!tree) { return out; }
    std::vector<nanoflann::ResultItem<uint32_t, double>> m;
    const double q[3] = {p.x(), p.y(), p.z()};
    tree->radiusSearch(q, r * r, m, nanoflann::SearchParameters());
    for (const auto & it : m) { out.push_back(centres[it.first]); }
    return out;
  }
  double nearest(const Eigen::Vector3d & p) const
  {
    if (!tree) { return std::numeric_limits<double>::infinity(); }
    unsigned int i = 0;
    double d2 = 0.0;
    const double q[3] = {p.x(), p.y(), p.z()};
    (void)tree->knnSearch(q, 1, &i, &d2);
    return std::sqrt(d2);
  }
};

std::vector<Eigen::Vector3d> sorted(std::vector<Eigen::Vector3d> v)
{
  std::sort(v.begin(), v.end(), [](const Eigen::Vector3d & a, const Eigen::Vector3d & b) {
    return std::tie(a.x(), a.y(), a.z()) < std::tie(b.x(), b.y(), b.z());
  });
  return v;
}

CellSet random_occupancy(unsigned seed, int count, int half_extent)
{
  std::mt19937 rng(seed);
  std::uniform_int_distribution<int> u(-half_extent, half_extent);
  CellSet occ;
  while (static_cast<int>(occ.size()) < count) { occ.insert(Eigen::Vector3i(u(rng), u(rng), u(rng))); }
  return occ;
}

/// Query points: random ones in and around the map, far outside it, and points on cell centres
/// and faces (multiples of res/2), where distances tie exactly and the strict "< r" matters.
std::vector<Eigen::Vector3d> query_points(unsigned seed, double extent)
{
  std::mt19937 rng(seed);
  std::uniform_real_distribution<double> u(-extent - 4.0, extent + 4.0);
  std::uniform_int_distribution<int> g(static_cast<int>(-2 * extent), static_cast<int>(2 * extent));
  std::vector<Eigen::Vector3d> q;
  for (int i = 0; i < 150; ++i) { q.emplace_back(u(rng), u(rng), u(rng)); }
  for (int i = 0; i < 150; ++i) { q.emplace_back(g(rng) * kRes / 2.0, g(rng) * kRes / 2.0, g(rng) * kRes / 2.0); }
  q.emplace_back(500.0, -300.0, 40.0);
  return q;
}

void expect_matches_reference(const SparseVoxelGrid & grid, const std::vector<Eigen::Vector3d> & queries,
                              const char * label)
{
  const Reference ref(grid.get_occupied_inflated());
  for (const auto & p : queries) {
    for (double r : {0.25, 0.5, std::sqrt(0.5), 1.0, 3.0, 11.3}) {
      const auto want = ref.in_radius(p, r);
      ASSERT_EQ(grid.is_occupied_radius(p, r), !want.empty())
          << label << " is_occupied_radius r=" << r << " at " << p.transpose();
      ASSERT_EQ(sorted(grid.get_obstacles_in_radius(p, r)), sorted(want))
          << label << " get_obstacles_in_radius r=" << r << " at " << p.transpose();
    }
    ASSERT_EQ(grid.nearest_obstacle_distance(p), ref.nearest(p))
        << label << " nearest_obstacle_distance at " << p.transpose();
  }
}

SparseVoxelGrid scan_grid(const CellSet & raw, double heat_radius, std::size_t budget)
{
  SparseVoxelGrid grid(kRes, kInflation);
  grid.set_heat_radius(heat_radius);
  grid.set_dense_cell_budget(budget);
  grid.restore_from_snapshot(raw, CellSet{});
  return grid;
}
}  // namespace

TEST(ObstacleQueries, DenseMaskMatchesTheOldKdTree)
{
  for (unsigned seed : {1u, 2u}) {
    const CellSet raw = random_occupancy(seed, 50, 14);
    expect_matches_reference(scan_grid(raw, 1.0, 8u * 1024u * 1024u), query_points(seed, 7.0), "dense");
    expect_matches_reference(scan_grid(raw, 0.0, 8u * 1024u * 1024u), query_points(seed, 7.0), "dense, no heat");
  }
}

// Over budget the mask covers nothing (no heat) or only the clipped heat cube; outside it the
// queries must fall back to the hash set and still agree exactly.
TEST(ObstacleQueries, OverBudgetFallbackMatchesTheOldKdTree)
{
  const CellSet raw = random_occupancy(3u, 120, 30);
  expect_matches_reference(scan_grid(raw, 0.0, 0), query_points(3u, 15.0), "budget 0");
  expect_matches_reference(scan_grid(raw, 1.0, 21u * 21u * 21u), query_points(3u, 15.0), "clipped heat cube");
}

TEST(ObstacleQueries, StaticObstaclePathMatchesTheOldKdTree)
{
  std::vector<ObstacleBox> boxes;
  std::mt19937 rng(9u);
  std::uniform_real_distribution<double> u(-10.0, 10.0), s(0.2, 2.0);
  for (int i = 0; i < 12; ++i) {
    ObstacleBox b;
    b.min = Eigen::Vector3d(u(rng), u(rng), u(rng));
    b.max = b.min + Eigen::Vector3d(s(rng), s(rng), s(rng));
    boxes.push_back(b);
  }
  for (std::size_t budget : {std::size_t(8u * 1024u * 1024u), std::size_t(0)}) {
    SparseVoxelGrid grid(kRes, kInflation);
    grid.set_dense_cell_budget(budget);
    grid.update_from_obstacles(boxes);
    expect_matches_reference(grid, query_points(9u, 10.0), budget ? "static, dense" : "static, hashed");
  }
}

TEST(ObstacleQueries, EmptyGridHasNothingNearby)
{
  SparseVoxelGrid grid(kRes, kInflation);
  grid.restore_from_snapshot(CellSet{}, CellSet{});
  EXPECT_FALSE(grid.is_occupied_radius(Eigen::Vector3d::Zero(), 100.0));
  EXPECT_TRUE(grid.get_obstacles_in_radius(Eigen::Vector3d::Zero(), 100.0).empty());
  EXPECT_EQ(grid.nearest_obstacle_distance(Eigen::Vector3d::Zero()),
            std::numeric_limits<double>::infinity());
}

// The builder's greedy shrink used to depend on the order equally distant points arrived in.
// With a total order it is a function of the point set alone, so the dense queries -- same set,
// different order -- produce the same corridors the KD-tree did.
// The concrete tie that made order matter. A sits in the tunnel at (+1, +1, +1) from the segment
// start, B past the end cap at (+1, +1, 0) from the segment end: both exactly sqrt(2) from the
// segment. A first shrinks the +y face to 0.75, which takes B out of the active slab; B first
// pulls the +x end cap in before A runs. Distance-only std::sort keeps whichever order arrived.
TEST(ObstacleQueries, EquidistantTieDoesNotDependOnArrivalOrder)
{
  const trajectory_planner::sfc::AsymmetricBoxBuilder builder(0.49, 2.5, kRes, kInflation, true);
  const Eigen::Vector3d pA(0.25, 0.25, 0.25), pB(2.25, 0.25, 0.25);
  const Eigen::Vector3d A = pA + Eigen::Vector3d(1.0, 1.0, 1.0);
  const Eigen::Vector3d B = pB + Eigen::Vector3d(1.0, 1.0, 0.0);
  const auto ab = builder.build_bounds(pA, pB, {A, B}, 2.0, 2.0);
  const auto ba = builder.build_bounds(pA, pB, {B, A}, 2.0, 2.0);
  EXPECT_EQ(std::get<3>(ab), std::get<3>(ba));
  EXPECT_EQ(std::get<0>(ab), std::get<0>(ba));
}

TEST(ObstacleQueries, CorridorBoundsDoNotDependOnPointOrder)
{
  const trajectory_planner::sfc::AsymmetricBoxBuilder builder(0.49, 2.5, kRes, kInflation, true);
  std::mt19937 rng(4u);
  for (int trial = 0; trial < 20; ++trial) {
    // Grid-aligned obstacle centres around a segment: equal segment distances are everywhere.
    std::vector<Eigen::Vector3d> pts;
    std::uniform_int_distribution<int> g(-12, 12);
    for (int i = 0; i < 400; ++i) {
      pts.push_back(Eigen::Vector3i(g(rng), g(rng), g(rng)).cast<double>() * kRes +
                    Eigen::Vector3d::Constant(kRes / 2.0));
    }
    const Eigen::Vector3d a(-2.0, 0.25, 0.25), b(3.0, 0.25, 0.25);
    const auto ref = builder.build_bounds(a, b, pts, 2.0, 2.0);
    for (int s = 0; s < 5; ++s) {
      std::shuffle(pts.begin(), pts.end(), rng);
      const auto got = builder.build_bounds(a, b, pts, 2.0, 2.0);
      ASSERT_EQ(std::get<0>(got), std::get<0>(ref));
      ASSERT_EQ(std::get<1>(got), std::get<1>(ref));
      ASSERT_EQ(std::get<2>(got), std::get<2>(ref));
      ASSERT_EQ(std::get<3>(got), std::get<3>(ref)) << "trial " << trial << " shuffle " << s;
    }
  }
}
