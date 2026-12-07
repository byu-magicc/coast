#pragma once

#include <Eigen/Dense>
#include <vector>
#include <unordered_set>
#include <unordered_map>
#include <cmath>
#include <cstddef>
#include <cstdint>
#include <memory>

namespace trajectory_planner {
namespace mapping {

// ==========================================
// Custom Hash for Eigen::Vector3i
// ==========================================
struct Vector3iHash {
    // FNV-1a. The previous form was h(x) ^ (h(y)<<1) ^ (h(z)<<2), and since libstdc++'s
    // std::hash<int> is the identity that reduces to x ^ (y<<1) ^ (z<<2) -- which collides
    // constantly on the small, dense, grid-shaped indices this map is full of. Those
    // collisions turn every unordered_set probe into a bucket walk, so occupancy lookups
    // degrade toward O(n) exactly as the map grows.
    std::size_t operator()(const Eigen::Vector3i& v) const {
        std::size_t h = 1469598103934665603ULL;          // FNV offset basis
        h = (h ^ static_cast<std::uint32_t>(v.x())) * 1099511628211ULL;
        h = (h ^ static_cast<std::uint32_t>(v.y())) * 1099511628211ULL;
        h = (h ^ static_cast<std::uint32_t>(v.z())) * 1099511628211ULL;
        return h;
    }
};

// ==========================================
// Dense proximity ("heat") field
// ==========================================
/**
 * Proximity cost per cell, in [0, 1], stored DENSELY over the box spanned by the inflated
 * obstacles plus the heat halo, and 0 everywhere outside it.
 *
 * Dense, not hashed, because building the field is a scatter: a few hundred stencil cells per
 * boundary voxel, combined by max. As an unordered_map every one of those writes was a hash
 * find/emplace plus a probe of the inflated set, and that scatter was ~75% of
 * update_from_scan. As an array it is a load, a compare and a store. The box follows the map
 * window, so it stays small (~10^5 cells for a 15 m window at 0.5 m); see
 * SparseVoxelGrid::set_dense_cell_budget for the bound.
 */
struct HeatField {
    Eigen::Vector3i origin = Eigen::Vector3i::Zero();   ///< grid index of local cell (0, 0, 0)
    Eigen::Vector3i dims = Eigen::Vector3i::Zero();     ///< extent of the box, in cells
    std::vector<float> values;                          ///< x fastest, then y, then z

    bool empty() const { return values.empty(); }

    float at(const Eigen::Vector3i& idx) const {
        if (values.empty()) { return 0.0f; }
        const Eigen::Vector3i l = idx - origin;
        if (l.x() < 0 || l.y() < 0 || l.z() < 0 ||
            l.x() >= dims.x() || l.y() >= dims.y() || l.z() >= dims.z()) {
            return 0.0f;
        }
        return values[static_cast<std::size_t>(l.x()) +
                      static_cast<std::size_t>(dims.x()) *
                          (static_cast<std::size_t>(l.y()) +
                           static_cast<std::size_t>(dims.y()) * static_cast<std::size_t>(l.z()))];
    }

    /// Cells carrying a non-zero cost. O(box); for diagnostics and tests, not the hot path.
    std::size_t count_nonzero() const {
        std::size_t n = 0;
        for (float v : values) { n += (v > 0.0f) ? 1 : 0; }
        return n;
    }

    void clear() {
        values.clear();
        origin.setZero();
        dims.setZero();
    }
};

// ==========================================
// Obstacle Bounding Box (Input Format)
// ==========================================
struct ObstacleBox {
    EIGEN_MAKE_ALIGNED_OPERATOR_NEW
    Eigen::Vector3d min;
    Eigen::Vector3d max;
};

// ==========================================
// SparseVoxelGrid
// ==========================================
class SparseVoxelGrid {
public:
    explicit SparseVoxelGrid(double resolution = 1.0, double inflation_radius = 0.0);

    /**
     * Incrementally updates the grid from a new set of obstacles.
     * Clears old data and repopulates, rebuilding the inflated set and its query index.
     *
     * NOTE: this marks OCCUPIED cells only. Every other cell is left UNKNOWN, because a
     * bare list of obstacle boxes carries no information about what was *observed to be
     * empty*. Prefer update_from_scan() when the data came from a ranging sensor.
     */
    void update_from_obstacles(const std::vector<ObstacleBox>& obstacles);

    /**
     * Updates the grid from a ranging-sensor scan, producing a three-state map.
     *
     * Each beam is traversed from sensor_origin to its return point (Amanatides-Woo), and
     * every cell along the way is marked FREE -- that space was *measured* to be empty.
     * The return points themselves are marked OCCUPIED (and inflated by the drone radius
     * for planning). Anything neither traversed nor hit stays UNKNOWN.
     *
     * This is what lets the planner tell "seen and empty" apart from "never looked at",
     * instead of inferring it after the fact from line-of-sight raycasts.
     *
     * @param sensor_origin  Beam origin in world/NED metres.
     * @param hits           Beam return points in world/NED metres.
     */
    void update_from_scan(const Eigen::Vector3d& sensor_origin,
                          const std::vector<Eigen::Vector3d>& hits);

    /**
     * Enables accumulation of observations across scans (default: on).
     *
     * With a single scan the beam pattern is angular, so past ~9.5 m (3 deg beams, 0.5 m
     * voxels) neighbouring beams are further apart than a voxel and measured-free space
     * degenerates into a fan of thin lines separated by cells nothing happened to sample.
     * That makes the FREE/UNKNOWN boundary meaningless. Accumulating successive scans fills
     * those gaps in, because the vehicle moves and each scan samples different cells --
     * and it is also what lets the planner keep using space it saw a moment ago but is no
     * longer looking at.
     *
     * Staleness is handled by raycast clearing rather than by forgetting everything:
     * a beam that passes THROUGH a cell erases any occupancy there. An obstacle that moves
     * away is cleared the first time a beam reaches through its old position.
     *
     * @param window_radius_m  Cells further than this from the sensor are dropped, which
     *                         bounds both memory and the cost of the periodic prune.
     */
    void set_accumulate(bool on, double window_radius_m = 25.0) {
        accumulate_ = on;
        map_window_radius_ = window_radius_m;
    }

    /**
     * Limits frontier extraction to this radius around the last scan origin.
     *
     * The frontier is only ever consumed as a local barrier for corridor construction, so
     * extracting it across the whole retained map is wasted work that grows with flight
     * time. Cost scales with the CUBE of this radius, so trimming it to just beyond the
     * planning horizon is the single cheapest lever on front-end time.
     */
    void set_frontier_radius(double r) { frontier_radius_ = r; frontier_dirty_ = true; }

    /**
     * Focuses frontier extraction on a specific region instead of a sphere about the sensor.
     *
     * Corridors are built along the planned path, which is a tube, not a ball centred on the
     * vehicle. Sizing the extraction to the path's bounding sphere covers exactly the space
     * the SFC builder will query while skipping the rest of the retained map -- the
     * difference is several milliseconds per replan once the map has accumulated.
     */
    void set_frontier_focus(const Eigen::Vector3d& center, double radius) {
        frontier_focus_ = center;
        frontier_radius_ = radius;
        has_frontier_focus_ = true;
        frontier_dirty_ = true;
    }
    /**
     * How far behind a return to keep marking OCCUPIED, in metres. 0 restores the old
     * single-cell behaviour.
     *
     * WHY THIS IS NEEDED. A beam deposits occupancy in exactly the cell it terminates in, and
     * nothing past it -- so the FAR SIDE of every obstacle sits in sensor shadow and is never
     * observed. It therefore stays UNKNOWN, and UNKNOWN is not blocked: A* crosses it for
     * unknown_traversal_cost. The interior of a tree the sensor is staring straight at is
     * traversable at a small premium, and the corridor builder shrinks only against KNOWN
     * obstacles, so a spine threading that interior yields a box overlapping a real trunk while
     * every diagnostic reads healthy.
     *
     * Measured on the forest_hard_s2 bottleneck (6 trunks, r 1.1-1.45 m, 1.5 deg beams,
     * accumulated over a 0->8 m approach): 22 of 55 cells physically inside a trunk were
     * unblocked in the map. Inflation alone covered only the near ~2.4 m of a 3.6 m trunk.
     *
     * A return means a solid surface, and solid things have depth -- so give it some. The fill
     * STOPS at any cell already measured FREE, which is what keeps a genuine gap behind a thin
     * obstacle from being walled off: if a beam has been through it, it stays open.
     *
     * Sized from the obstacles, not guessed: it wants to cover the deepest object whose far side
     * you will never see. 1.0 m suits 1.0-1.5 m trunks (inflation then carries the rest).
     * Too large and unswept gaps behind thin obstacles close up -- conservative, but it costs
     * routes.
     */
    void set_occupancy_thickness(double metres) {
        occupancy_thickness_ = std::max(0.0, metres);
    }
    double occupancy_thickness() const { return occupancy_thickness_; }

    bool accumulating() const { return accumulate_; }

    /** True if this cell was traversed by a sensor beam (measured empty). */
    bool is_free(const Eigen::Vector3i& idx) const;

    /** True if this cell was neither traversed by a beam nor hit by one. */
    bool is_unknown(const Eigen::Vector3i& idx) const;

    /**
     * UNKNOWN cells that touch a FREE cell -- i.e. the surface where measured space ends.
     * This is the barrier corridors must not expand through. Returned as cell centres in
     * metres, ready to feed the SFC builder.
     */
    const std::vector<Eigen::Vector3d>& get_unknown_frontier() const {
        // Computed lazily: it costs roughly as much as the rest of the scan update put
        // together, and nothing on the hot path needs it yet.
        if (frontier_dirty_) {
            compute_unknown_frontier();
            frontier_dirty_ = false;
        }
        return unknown_frontier_;
    }

    /**
     * Whether get_obstacles_in_radius() also returns the FREE/UNKNOWN frontier, making unmeasured
     * space act as a solid barrier for SFC construction. OFF by default -- see the long note at
     * the frontier block in get_obstacles_in_radius() for the measurements behind that choice.
     */
    void set_frontier_blocks_corridors(bool on) { frontier_blocks_corridors_ = on; }
    bool frontier_blocks_corridors() const { return frontier_blocks_corridors_; }

    const std::unordered_set<Eigen::Vector3i, Vector3iHash>& get_free() const { return free_voxels_; }
    std::size_t num_free() const { return free_voxels_.size(); }

    /**
     * Returns true if the given voxel index is in the inflated occupied set.
     */
    bool is_occupied_inflated(const Eigen::Vector3i& idx) const;

    /**
     * Returns true if the given voxel index is in the raw (non-inflated) occupied set.
     */
    bool is_occupied_raw(const Eigen::Vector3i& idx) const;

    /**
     * Proximity cost in [0, 1] for a traversable cell: 1 at the inflated obstacle boundary,
     * decaying linearly to 0 at heat_radius beyond it. 0 everywhere else, including inside the
     * inflated set (which is untraversable anyway) and when the field is disabled.
     *
     * HOW DISTANCE IS MEASURED -- read this before tuning heat_radius. By default it is the
     * distance from a raw obstacle voxel's centre minus (res / 2 + inflation), i.e. from the
     * voxel's inflation box taken as a SPHERE. But inflation is stamped as a CUBE, so the nearest
     * flyable cell already sits some way into that halo: at 0.5 m voxels and 0.69 m inflation it
     * is 0.56 m in. Consequences: any heat_radius <= 0.56 there gives an EMPTY field (while still
     * paying to build it), and the default 1.0 m peaks at 0.44 in a shell one voxel thick.
     *
     * set_heat_from_inflated_boundary(true) measures from the inflated boundary FACE instead, as
     * the documentation always described: the first flyable cell reads 1 - (res / 2) /
     * heat_radius and the halo really is heat_radius wide. It is NOT the default because it
     * changes which routes A* takes, and in the offline forest benchmark those routes collided
     * more often: over 80 paired 100 x 40 m forests at 15% density, 1 -> 4 at the same weight.
     * The cause was not the heat field. After a soft-obstacle A* pass, sfc_smoother() smoothed
     * the planner's stored path -- the whole soft path, through the obstacle -- instead of the
     * truncated one, and the boundary measure's routes reached that pass more often. With that
     * fixed, neither measure collided in the same 80 forests. Revisit the default then.
     *
     * This is the soft half of obstacle avoidance. The inflated set is a BINARY test -- a cell is
     * flyable or it is not -- so a search using it alone has no reason to prefer the middle of a
     * gap over grazing its edge, and paths hug inflated boundaries and wedge themselves in
     * places a slightly wider route would have cleared. Charging a graded cost for proximity is
     * what makes clearance something the search seeks rather than merely tolerates.
     *
     * Deliberately a GRADED falloff, not the binary adjacency toll this codebase tried before.
     * That version added a fixed penalty to every edge leaving a cell next to an obstacle, which
     * in a forest is nearly every cell, so it behaved as a flat surcharge on the whole search
     * while destroying the heuristic's guidance (see astar_clearance_cost in front_end.hpp).
     */
    double heat_at(const Eigen::Vector3i& idx) const;

    /**
     * Sets the halo width, in metres, over which heat decays from 1 to 0 beyond the inflated
     * boundary. <= 0 disables the field entirely and costs nothing to maintain.
     */
    /**
     * Measure heat from the inflated boundary face rather than from raw voxel centres; see
     * heat_at. Off by default.
     */
    void set_heat_from_inflated_boundary(bool on) {
        if (on != heat_from_boundary_) {
            heat_from_boundary_ = on;
            occupied_dirty_ = true;
        }
    }
    bool heat_from_inflated_boundary() const { return heat_from_boundary_; }

    void set_heat_radius(double radius_m) {
        if (radius_m != heat_radius_) {
            heat_radius_ = radius_m;
            occupied_dirty_ = true;   // the field is derived from occupancy; force a rebuild
        }
    }
    double heat_radius() const { return heat_radius_; }
    const HeatField& get_heat() const { return heat_; }

    /**
     * Upper bound, in cells, on the dense scratch box the derived-structure rebuild works in
     * (one byte of inflation mask plus one float of heat per cell, so the default 8M cells is
     * at most ~40 MB, and ~10^5 cells in practice for a 15 m window at 0.5 m).
     *
     * Beyond it -- a very large window, a fine resolution, or accumulation with no window --
     * the inflated set is built by the exact hashed path instead, and the heat field is
     * confined to a budget-sized cube around the last sensor origin. Inflation is never
     * truncated; only the soft cost can be.
     */
    void set_dense_cell_budget(std::size_t cells) {
        dense_cell_budget_ = cells;
        occupied_dirty_ = true;
    }
    std::size_t dense_cell_budget() const { return dense_cell_budget_; }

    // The three proximity queries below answer from the dense inflation mask the rebuild already
    // builds (see set_dense_cell_budget), by visiting the cells inside the query ball. They used
    // to go through a KD-tree over every inflated cell centre, rebuilt from scratch on each scan
    // -- tens of thousands of points, and the largest cost left in update_from_scan once the heat
    // field was made dense. A centre counts as "within r" exactly when nanoflann's radius search
    // counted it: dx*dx + dy*dy + dz*dz < r*r, so results are the same point sets as before.
    // Outside the mask (over budget, or the static-obstacle path when it does not fit) they fall
    // back to the inflated hash set, which is exact but slower for large radii.

    /**
     * Distance from pt to the nearest inflated obstacle voxel centre; infinity if there is none.
     * Searches outward in rings of cells, so it costs O(d^3 / res^3) for a nearest obstacle d
     * away.
     */
    double nearest_obstacle_distance(const Eigen::Vector3d& pt) const;

    /**
     * True if an inflated obstacle voxel centre lies strictly within radius of pt. O(cells in
     * the ball): a handful for the half-voxel collision checks the vehicle runs every cycle.
     */
    bool is_occupied_radius(const Eigen::Vector3d& pt, double radius) const;

    /**
     * Every inflated obstacle centre strictly within radius of pt (plus the virtual obstacles and,
     * if enabled, the unknown frontier). O(cells in the ball, clipped to the occupied region).
     * No particular order; the corridor builder sorts what it needs.
     */
    std::vector<Eigen::Vector3d> get_obstacles_in_radius(const Eigen::Vector3d& pt, double radius) const;

    // Direct access to the underlying sets (for A* planner compatibility)
    const std::unordered_set<Eigen::Vector3i, Vector3iHash>& get_occupied_inflated() const { return occupied_voxels_inflated_; }
    const std::unordered_set<Eigen::Vector3i, Vector3iHash>& get_occupied_raw() const { return occupied_voxels_raw_; }
    
    // Virtual obstacles injected from A* shadowing (cleared before next scan)
    void set_virtual_obstacles(const std::vector<Eigen::Vector3d>& obs) { virtual_obstacles_ = obs; }
    void clear_virtual_obstacles() { virtual_obstacles_.clear(); }
    
    // Continuous inflated bounds for the LoS Smoother (AABB raycaster)
    const std::vector<std::pair<Eigen::Vector3d, Eigen::Vector3d>>& get_continuous_inflated_bounds() const {
        return continuous_inflated_bounds_;
    }

    /**
     * Replace the map wholesale from a snapshot's raw sets and rebuild everything derived.
     *
     * EXISTS FOR DEBUGGING A STALL THAT ONLY HAPPENS ON A PARTIAL MAP. The planner stalls at a
     * reproducible spot outside the trunk field where the LiDAR has swept almost nothing, so A*
     * is routing largely through UNKNOWN space. Seven hypotheses about that stall were each
     * tested against an offline harness built from GROUND-TRUTH obstacles, and every one died on
     * the same gap: a fully-known map is not the map the planner had. Restoring the real one
     * turns an unreproducible flight bug into an offline test.
     *
     * Only the raw sets are stored: the inflated set, continuous bounds, query mask and heat field
     * are all pure functions of them (see rebuild_derived_from_occupied).
     */
    void restore_from_snapshot(const std::unordered_set<Eigen::Vector3i, Vector3iHash>& occupied,
                               const std::unordered_set<Eigen::Vector3i, Vector3iHash>& free)
    {
        occupied_voxels_raw_ = occupied;
        free_voxels_ = free;
        rebuild_derived_from_occupied();
    }

    double get_resolution() const { return voxel_resolution_; }
    double get_inflation_radius() const { return inflation_radius_; }
    std::size_t num_inflated() const { return occupied_voxels_inflated_.size(); }
    std::size_t num_raw() const { return occupied_voxels_raw_.size(); }

private:
    /** True if cell is in the inflated set: the dense mask where it covers the cell, otherwise
     *  the hash set. */
    bool inflated_at(const Eigen::Vector3i& cell) const;

    /** Calls f(centre, squared_distance) for every inflated cell centre strictly within r of p. */
    template <class F>
    void for_each_inflated_in_ball(const Eigen::Vector3d& p, double r, F&& f) const;

    /** After the inflated set is (re)built outside rebuild_derived_from_occupied: records its
     *  bounding box and, if it fits the budget, indexes it in the dense mask for the queries. */
    void index_inflated_for_queries();

    /**
     * Marks every cell a beam passes through as FREE, stopping before the return cell, and
     * CLEARS any occupancy it finds on the way (see set_accumulate).
     */
    void raycast_mark_free(const Eigen::Vector3d& origin, const Eigen::Vector3d& endpoint);

    /** Drops accumulated cells outside map_window_radius_ of the sensor. */
    void prune_to_window(const Eigen::Vector3d& sensor_origin);

    /** Rebuilds the inflated set, continuous bounds, heat field and query mask from
     *  occupied_voxels_raw_. */
    void rebuild_derived_from_occupied();

    /**
     * Stamps the heat field over the box [lo, lo + dims). Expects dense_mask_ to mark the
     * inflated cells of that box and inflated_list_ to hold them. bounds_checked is needed
     * only when the box was clipped to the budget and so may cut through the stencil.
     */
    void build_heat_field(const Eigen::Vector3i& lo, const Eigen::Vector3i& dims,
                          bool bounds_checked);

    /** Recomputes heat_offsets_ if the radius or resolution changed since it was built. */
    void ensure_heat_offsets();

    /** Recomputes unknown_frontier_ from the current free/occupied sets. */
    void compute_unknown_frontier() const;

    inline Eigen::Vector3i to_index(const Eigen::Vector3d& p) const {
        return Eigen::Vector3i(static_cast<int>(std::floor(p.x() / voxel_resolution_)),
                               static_cast<int>(std::floor(p.y() / voxel_resolution_)),
                               static_cast<int>(std::floor(p.z() / voxel_resolution_)));
    }
    inline Eigen::Vector3d to_center(const Eigen::Vector3i& idx) const {
        return idx.cast<double>() * voxel_resolution_
               + Eigen::Vector3d::Constant(voxel_resolution_ / 2.0);
    }

    double voxel_resolution_;
    double inflation_radius_;

    // Note these are deliberately NOT a single tri-state map. Inflation breaks the clean
    // partition: a cell can be genuinely FREE (a beam went through it) while still lying
    // inside the drone-radius halo of a nearby return, which makes it untraversable.
    // Occupancy and freedom therefore have to be tracked independently.
    std::unordered_set<Eigen::Vector3i, Vector3iHash> occupied_voxels_inflated_;
    std::unordered_set<Eigen::Vector3i, Vector3iHash> occupied_voxels_raw_;
    bool frontier_blocks_corridors_ = false;
    std::unordered_set<Eigen::Vector3i, Vector3iHash> free_voxels_;
    mutable std::vector<Eigen::Vector3d> unknown_frontier_;
    mutable bool frontier_dirty_ = true;

    /// Proximity cost per cell, in [0, 1]; non-zero only in the shell between the inflated
    /// boundary and heat_radius_ beyond it. See HeatField.
    HeatField heat_;
    double heat_radius_ = 0.0;   ///< 0 disables; see set_heat_radius()

    /// One stencil entry: a cell offset and the heat it receives from a boundary seed there.
    struct HeatOffset { int dx, dy, dz; float h; };
    bool heat_from_boundary_ = false;        ///< see set_heat_from_inflated_boundary()
    std::vector<HeatOffset> heat_offsets_;   ///< cached; see ensure_heat_offsets()
    double heat_offsets_radius_ = -1.0;
    double heat_offsets_res_ = -1.0;
    double heat_offsets_inflation_ = -1.0;
    bool heat_offsets_boundary_ = false;

    // Scratch for the dense rebuild, kept as members so capacity is reused across scans.
    std::vector<std::uint8_t> dense_mask_;        ///< 1 = inflated, over the rebuild box
    std::vector<Eigen::Vector3i> inflated_list_;  ///< inflated cells of the rebuild box
    std::vector<std::ptrdiff_t> heat_deltas_;     ///< linear offsets for the current box
    std::size_t dense_cell_budget_ = 8u * 1024u * 1024u;
    // What dense_mask_ currently covers, for the proximity queries. mask_covers_all_ means every
    // inflated cell lies inside it, so a cell outside is known free without a hash lookup.
    Eigen::Vector3i mask_origin_ = Eigen::Vector3i::Zero();
    Eigen::Vector3i mask_dims_ = Eigen::Vector3i::Zero();
    bool mask_covers_all_ = false;
    // Bounding box of the inflated set; queries never look outside it.
    Eigen::Vector3i inflated_lo_ = Eigen::Vector3i::Zero();
    Eigen::Vector3i inflated_hi_ = Eigen::Vector3i::Constant(-1);
    bool has_inflated_ = false;

    double occupancy_thickness_ = 0.0;
    bool accumulate_ = true;
    double map_window_radius_ = 25.0;
    /// Set by any mutation of occupied_voxels_raw_; gates the per-scan rebuild of the derived
    /// inflated set / bounds / heat field, which are a pure function of it. Starts true so the
    /// first scan always builds them. See the gate in update_from_scan().
    bool occupied_dirty_ = true;
    double frontier_radius_ = 18.0;
    Eigen::Vector3d last_sensor_origin_ = Eigen::Vector3d::Zero();
    Eigen::Vector3d frontier_focus_ = Eigen::Vector3d::Zero();
    mutable bool has_frontier_focus_ = false;
    // Cells whose FREE/OCCUPIED status actually changed in the last scan. Only these, and
    // their immediate neighbours, can have changed frontier membership.
    std::vector<Eigen::Vector3i> changed_cells_;
    mutable bool frontier_valid_ = false;
    mutable std::unordered_set<Eigen::Vector3i, Vector3iHash> frontier_set_;
    int scans_since_prune_ = 0;
    static constexpr int kScansPerPrune = 10;   // amortise the O(N) window prune
    std::vector<std::pair<Eigen::Vector3d, Eigen::Vector3d>> continuous_inflated_bounds_;

    std::vector<Eigen::Vector3d> virtual_obstacles_;
};

} // namespace mapping
} // namespace trajectory_planner
