// Proximity ("heat") field: the soft half of obstacle avoidance.
//
// The inflated occupancy set is a BINARY test, so a search using it alone has no reason to
// prefer the middle of a gap over grazing its edge. These cover the properties the A* step cost
// actually relies on -- monotonic falloff, zero inside the untraversable region, zero beyond the
// halo, and max- rather than sum-combining between neighbouring obstacles.

#include <gtest/gtest.h>

#include <algorithm>
#include <cmath>
#include <limits>
#include <random>
#include <unordered_map>
#include <unordered_set>
#include <vector>

#include "front_end.hpp"
#include "voxel_grid.hpp"

using trajectory_planner::mapping::SparseVoxelGrid;
using trajectory_planner::mapping::Vector3iHash;
using CellSet = std::unordered_set<Eigen::Vector3i, Vector3iHash>;

namespace
{
constexpr double kRes = 0.5;
constexpr double kInflation = 0.5;
constexpr double kHeatRadius = 1.0;

/// A grid holding one obstacle voxel at the origin, with the field enabled.
SparseVoxelGrid make_grid_with_one_obstacle()
{
  SparseVoxelGrid grid(kRes, kInflation);
  grid.set_heat_radius(kHeatRadius);
  // A single return at the origin. update_from_scan wants a sensor origin and hit points; put
  // the sensor well away along +x so the beam does not sweep the cells being measured.
  grid.update_from_scan(Eigen::Vector3d(10.0, 0.0, 0.0), {Eigen::Vector3d(0.0, 0.0, 0.0)});
  return grid;
}

Eigen::Vector3i idx_at(double x, double y, double z)
{
  return Eigen::Vector3i(static_cast<int>(std::floor(x / kRes)),
                         static_cast<int>(std::floor(y / kRes)),
                         static_cast<int>(std::floor(z / kRes)));
}
}  // namespace

// Cells inside the inflated set are untraversable, so charging them is meaningless -- and would
// put heat where A* never looks while inflating the map's memory.
TEST(HeatField, ZeroInsideTheInflatedSet)
{
  const SparseVoxelGrid grid = make_grid_with_one_obstacle();
  EXPECT_DOUBLE_EQ(grid.heat_at(idx_at(0.0, 0.0, 0.0)), 0.0);
}

// Far from anything there is nothing to avoid; a non-zero floor here would be a flat surcharge
// on the whole search rather than a clearance preference.
TEST(HeatField, ZeroBeyondTheHalo)
{
  const SparseVoxelGrid grid = make_grid_with_one_obstacle();
  EXPECT_DOUBLE_EQ(grid.heat_at(idx_at(6.0, 0.0, 0.0)), 0.0);
}

// The whole point: cost must fall off with distance, so the search has a gradient to follow
// toward the middle of a gap instead of a cliff edge it cannot see past.
TEST(HeatField, DecreasesMonotonicallyWithDistance)
{
  const SparseVoxelGrid grid = make_grid_with_one_obstacle();
  // Start OUTSIDE the inflated set. Inside it heat is legitimately 0 (those cells are
  // untraversable), so a scan starting at the obstacle sees 0 -> positive -> decay, and would
  // report that rise as a monotonicity failure when it is the intended shape.
  double prev = 2.0;   // above any legal value
  bool saw_positive = false;
  bool started = false;
  for (double x = 0.5; x <= 4.0; x += kRes) {
    const Eigen::Vector3i c = idx_at(x, 0.0, 0.0);
    if (!started) {
      if (grid.heat_at(c) <= 0.0) { continue; }   // still inside the inflated region
      started = true;
    }
    const double h = grid.heat_at(c);
    EXPECT_GE(h, 0.0);
    EXPECT_LE(h, 1.0);
    EXPECT_LE(h, prev + 1e-9) << "heat rose with distance at x = " << x;
    if (h > 0.0) { saw_positive = true; }
    prev = h;
  }
  EXPECT_TRUE(saw_positive) << "field never became positive anywhere outside the inflated set";
}

// Heat answers "how close is the nearest obstacle", which is a property of the cell. Summing
// contributions would make a cell midway between two distant trunks score WORSE than one
// grazing a single trunk -- the exact opposite of a clearance cost.
TEST(HeatField, CombinesByMaxNotSum)
{
  SparseVoxelGrid one(kRes, kInflation);
  one.set_heat_radius(kHeatRadius);
  one.update_from_scan(Eigen::Vector3d(0.0, 10.0, 0.0), {Eigen::Vector3d(0.0, 0.0, 0.0)});

  SparseVoxelGrid two(kRes, kInflation);
  two.set_heat_radius(kHeatRadius);
  two.update_from_scan(Eigen::Vector3d(0.0, 10.0, 0.0),
                       {Eigen::Vector3d(0.0, 0.0, 0.0), Eigen::Vector3d(3.0, 0.0, 0.0)});

  // A probe near the first obstacle and far from the second must read identically in both.
  const Eigen::Vector3i probe = idx_at(0.9, 0.0, 0.0);
  EXPECT_DOUBLE_EQ(two.heat_at(probe), one.heat_at(probe));
  EXPECT_LE(two.heat_at(probe), 1.0);
}

// Disabling must be free, not merely cheap -- it is the escape hatch if the field ever costs
// more than it earns.
TEST(HeatField, DisabledWhenRadiusNonPositive)
{
  SparseVoxelGrid grid(kRes, kInflation);
  grid.set_heat_radius(0.0);
  grid.update_from_scan(Eigen::Vector3d(10.0, 0.0, 0.0), {Eigen::Vector3d(0.0, 0.0, 0.0)});
  EXPECT_TRUE(grid.get_heat().empty());
  EXPECT_DOUBLE_EQ(grid.heat_at(idx_at(0.75, 0.0, 0.0)), 0.0);
}

// The A* guidance invariant, asserted as arithmetic so a future config change trips a test
// rather than a flood: A* prefers a step toward the goal only while the summed step-cost
// multiplier stays below the heuristic weight.
TEST(HeatField, DefaultConfigSatisfiesTheGuidanceInvariant)
{
  trajectory_planner::FrontEndConfig cfg;
  const double m_max = 1.0 + cfg.unknown_traversal_cost + cfg.astar_clearance_cost
                     + cfg.heat_weight;
  EXPECT_LT(m_max, cfg.astar_heuristic_weight)
      << "step multiplier " << m_max << " >= heuristic weight " << cfg.astar_heuristic_weight
      << "; A* would stop preferring the goal and flood outward";
}

// ---------------------------------------------------------------------------------------------
// Dense rebuild. The inflated set is a HARD constraint, so the dense construction must reproduce
// the per-voxel box stamp exactly; the heat field is soft, but its definition is checked against
// brute force so that seeding from the boundary alone is shown to be exact, not approximate.
// ---------------------------------------------------------------------------------------------
namespace
{
/// Random raw occupancy straddling the origin, so the dense box has negative indices too.
CellSet random_occupancy(unsigned seed, int count, int half_extent)
{
  std::mt19937 rng(seed);
  std::uniform_int_distribution<int> u(-half_extent, half_extent);
  CellSet occ;
  while (static_cast<int>(occ.size()) < count) { occ.insert(Eigen::Vector3i(u(rng), u(rng), u(rng))); }
  return occ;
}

/// The definition of inflation: each raw voxel claims every cell of an axis-aligned box
/// reaching (res/2 + inflation) from its centre.
CellSet reference_inflation(const CellSet & raw, double res, double inflation)
{
  CellSet out;
  const double reach = res / 2.0 + inflation;
  auto idx = [res](double v) { return static_cast<int>(std::floor(v / res)); };
  for (const auto & c : raw) {
    const Eigen::Vector3d ctr = (c.cast<double>().array() + 0.5).matrix() * res;
    for (int x = idx(ctr.x() - reach); x <= idx(ctr.x() + reach); ++x)
      for (int y = idx(ctr.y() - reach); y <= idx(ctr.y() + reach); ++y)
        for (int z = idx(ctr.z() - reach); z <= idx(ctr.z() + reach); ++z)
          out.insert(Eigen::Vector3i(x, y, z));
  }
  return out;
}

/// Heat by definition: distance from the nearest inflated cell centre, minus half a voxel.
double reference_heat(const Eigen::Vector3i & cell, const CellSet & inflated, double res, double radius)
{
  if (inflated.count(cell)) { return 0.0; }
  double best = std::numeric_limits<double>::infinity();
  for (const auto & i : inflated) { best = std::min(best, (cell - i).cast<double>().norm() * res); }
  const double d = best - res / 2.0;
  return d >= radius ? 0.0 : std::max(0.0, std::min(1.0, 1.0 - d / radius));
}

/// The field as it was built before the dense rewrite: a cube around every raw voxel, distance
/// from the raw centre minus (res/2 + inflation), max-combined, inflated cells excluded. The
/// default measure must reproduce this value for value, so planning does not change.
std::unordered_map<Eigen::Vector3i, float, Vector3iHash> reference_old_loop(
    const CellSet & raw, const CellSet & inflated, double res, double inflation, double radius)
{
  std::unordered_map<Eigen::Vector3i, float, Vector3iHash> heat;
  const double half = res / 2.0, halo = inflation + radius;
  auto idx = [res](double v) { return static_cast<int>(std::floor(v / res)); };
  for (const auto & r : raw) {
    const Eigen::Vector3d c = (r.cast<double>().array() + 0.5).matrix() * res;
    for (int x = idx(c.x() - half - halo); x <= idx(c.x() + half + halo); ++x)
      for (int y = idx(c.y() - half - halo); y <= idx(c.y() + half + halo); ++y)
        for (int z = idx(c.z() - half - halo); z <= idx(c.z() + half + halo); ++z) {
          const Eigen::Vector3i cell(x, y, z);
          if (inflated.count(cell)) { continue; }
          const Eigen::Vector3d cc = (cell.cast<double>().array() + 0.5).matrix() * res;
          const double d = (cc - c).norm() - (half + inflation);
          if (d >= radius) { continue; }
          const float h = static_cast<float>(std::max(0.0, std::min(1.0, 1.0 - d / radius)));
          auto it = heat.find(cell);
          if (it == heat.end()) { heat.emplace(cell, h); } else if (h > it->second) { it->second = h; }
        }
  }
  return heat;
}

SparseVoxelGrid grid_from(const CellSet & raw, double res, double inflation, double heat_radius,
                          std::size_t budget = 8u * 1024u * 1024u, bool boundary = false)
{
  SparseVoxelGrid grid(res, inflation);
  grid.set_heat_radius(heat_radius);
  grid.set_heat_from_inflated_boundary(boundary);
  grid.set_dense_cell_budget(budget);
  grid.restore_from_snapshot(raw, CellSet{});
  return grid;
}
}  // namespace

TEST(DenseRebuild, InflationMatchesTheBoxStampExactly)
{
  for (double inflation : {0.0, 0.2, 0.69, 1.3}) {
    for (unsigned seed : {1u, 2u, 3u}) {
      const CellSet raw = random_occupancy(seed, 60, 12);
      const CellSet expected = reference_inflation(raw, kRes, inflation);
      const SparseVoxelGrid dense = grid_from(raw, kRes, inflation, 1.0);
      EXPECT_EQ(dense.get_occupied_inflated(), expected) << "dense path, inflation " << inflation;
      // Budget 0 forces the hashed fallback; it must agree too.
      const SparseVoxelGrid hashed = grid_from(raw, kRes, inflation, 1.0, 0);
      EXPECT_EQ(hashed.get_occupied_inflated(), expected) << "fallback, inflation " << inflation;
      EXPECT_EQ(dense.get_continuous_inflated_bounds().size(), raw.size());
    }
  }
}

// The default measure is the old field, value for value: same cells, same distances, same max.
TEST(DenseRebuild, DefaultMeasureReproducesTheOldFieldExactly)
{
  for (double inflation : {0.2, 0.69}) {
    for (double radius : {0.5, 1.0, 2.0}) {
      const CellSet raw = random_occupancy(5u, 40, 10);
      const SparseVoxelGrid grid = grid_from(raw, kRes, inflation, radius);
      const auto ref = reference_old_loop(raw, grid.get_occupied_inflated(), kRes, inflation, radius);
      const auto & f = grid.get_heat();
      std::size_t nonzero = 0;
      for (int z = -1; z <= f.dims.z(); ++z)
        for (int y = -1; y <= f.dims.y(); ++y)
          for (int x = -1; x <= f.dims.x(); ++x) {
            const Eigen::Vector3i c = f.origin + Eigen::Vector3i(x, y, z);
            const auto it = ref.find(c);
            const float want = it == ref.end() ? 0.0f : it->second;
            ASSERT_EQ(static_cast<float>(grid.heat_at(c)), want)
                << "inflation " << inflation << " radius " << radius << " at " << c.transpose();
            nonzero += grid.heat_at(c) > 0.0 ? 1 : 0;
          }
      // Every reference cell lies inside the dense box (else it was checked as 0 above and
      // would have failed), so equal counts mean nothing was missed outside it either.
      std::size_t ref_nonzero = 0;
      for (const auto & kv : ref) { ref_nonzero += kv.second > 0.0f ? 1 : 0; }
      EXPECT_EQ(nonzero, ref_nonzero);
    }
  }
}

// Documents the default measure's dead zone so that changing it is a decision, not an
// accident: with box inflation of 0.69 m at 0.5 m voxels the nearest flyable cell is 0.56 m into
// the halo, so a 0.5 m radius produces no field at all and 1.0 m peaks at 0.44.
TEST(DenseRebuild, DefaultMeasureHasTheDocumentedDeadZone)
{
  const SparseVoxelGrid small = grid_from(CellSet{Eigen::Vector3i(0, 0, 0)}, kRes, 0.69, 0.5);
  EXPECT_EQ(small.get_heat().count_nonzero(), 0u);
  const SparseVoxelGrid unit = grid_from(CellSet{Eigen::Vector3i(0, 0, 0)}, kRes, 0.69, 1.0);
  float peak = 0.0f;
  for (float v : unit.get_heat().values) { peak = std::max(peak, v); }
  EXPECT_NEAR(peak, 1.0 - (1.5 - 0.25 - 0.69), 1e-6);
}

TEST(DenseRebuild, BoundaryMeasureMatchesBruteForceDistanceToTheInflatedSet)
{
  for (double radius : {0.5, 1.0, 1.7}) {
    const CellSet raw = random_occupancy(7u, 10, 8);
    const SparseVoxelGrid grid = grid_from(raw, kRes, 0.69, radius, 8u * 1024u * 1024u, true);
    const CellSet & inflated = grid.get_occupied_inflated();
    const auto & field = grid.get_heat();
    ASSERT_FALSE(field.empty());
    // Every cell of the field's box, plus a one-cell rind outside it that must read 0.
    for (int z = -1; z <= field.dims.z(); ++z) {
      for (int y = -1; y <= field.dims.y(); ++y) {
        for (int x = -1; x <= field.dims.x(); ++x) {
          const Eigen::Vector3i c = field.origin + Eigen::Vector3i(x, y, z);
          ASSERT_NEAR(grid.heat_at(c), reference_heat(c, inflated, kRes, radius), 1e-6)
              << "radius " << radius << " at cell " << c.transpose();
        }
      }
    }
  }
}

// With the boundary measure the halo starts AT the inflated boundary: the first flyable cell
// sits half a voxel past the face, so it reads 1 - (res/2)/radius -- not the default's 0.44.
TEST(DenseRebuild, BoundaryMeasureStartsAtTheInflatedFace)
{
  const SparseVoxelGrid grid =
      grid_from(CellSet{Eigen::Vector3i(0, 0, 0)}, kRes, 0.69, 1.0, 8u * 1024u * 1024u, true);
  int x = 0;
  while (grid.is_occupied_inflated(Eigen::Vector3i(x, 0, 0))) { ++x; }
  EXPECT_NEAR(grid.heat_at(Eigen::Vector3i(x, 0, 0)), 1.0 - (kRes / 2.0) / 1.0, 1e-6);
  EXPECT_NEAR(grid.heat_at(Eigen::Vector3i(x + 1, 0, 0)), 1.0 - (1.5 * kRes) / 1.0, 1e-6);
  EXPECT_DOUBLE_EQ(grid.heat_at(Eigen::Vector3i(x + 2, 0, 0)), 0.0);
}

// The boundary measure has no dead zone: the radius that is empty by default is not here.
TEST(DenseRebuild, BoundaryMeasureHasNoDeadZone)
{
  const SparseVoxelGrid grid =
      grid_from(CellSet{Eigen::Vector3i(0, 0, 0)}, kRes, 0.69, 0.5, 8u * 1024u * 1024u, true);
  EXPECT_GT(grid.get_heat().count_nonzero(), 0u);
}

TEST(DenseRebuild, NoObstaclesMeansNoField)
{
  const SparseVoxelGrid grid = grid_from(CellSet{}, kRes, 0.69, 1.0);
  EXPECT_TRUE(grid.get_heat().empty());
  EXPECT_TRUE(grid.get_occupied_inflated().empty());
}

// Over budget, inflation stays exact everywhere and heat is confined to a cube around the
// sensor -- where it must agree with the unconstrained field away from the cube's walls.
TEST(DenseRebuild, OverBudgetConfinesHeatAroundTheSensorOnly)
{
  for (bool boundary : {false, true}) {
  const CellSet raw = random_occupancy(11u, 400, 40);   // spans ~40 m
  const SparseVoxelGrid full = grid_from(raw, kRes, 0.69, 1.0, 8u * 1024u * 1024u, boundary);
  const std::size_t budget = 31u * 31u * 31u;           // cube of +/-15 cells about the origin
  const SparseVoxelGrid clipped = grid_from(raw, kRes, 0.69, 1.0, budget, boundary);

  EXPECT_EQ(clipped.get_occupied_inflated(), full.get_occupied_inflated());
  const auto & f = clipped.get_heat();
  ASSERT_FALSE(f.empty());
  EXPECT_LE(static_cast<std::size_t>(f.dims.x()) * f.dims.y() * f.dims.z(), budget);

  const int inner = 15 - 6;   // stay clear of the walls by more than the stencil reach
  for (int z = -inner; z <= inner; ++z)
    for (int y = -inner; y <= inner; ++y)
      for (int x = -inner; x <= inner; ++x) {
        const Eigen::Vector3i c(x, y, z);
        ASSERT_NEAR(clipped.heat_at(c), full.heat_at(c), 1e-6)
            << (boundary ? "boundary " : "default ") << c.transpose();
      }
  EXPECT_DOUBLE_EQ(clipped.heat_at(Eigen::Vector3i(30, 30, 30)), 0.0);
  }
}
