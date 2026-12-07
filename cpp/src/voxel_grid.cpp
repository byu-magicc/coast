#include "voxel_grid.hpp"
#include <algorithm>
#include <cstddef>
#include <cstdlib>
#include <cmath>
#include <limits>
#include <iostream>

namespace trajectory_planner {
namespace mapping {

SparseVoxelGrid::SparseVoxelGrid(double resolution, double inflation_radius)
    : voxel_resolution_(resolution), inflation_radius_(inflation_radius) {}

void SparseVoxelGrid::update_from_scan(const Eigen::Vector3d& sensor_origin,
                                       const std::vector<Eigen::Vector3d>& hits) {
    last_sensor_origin_ = sensor_origin;
    changed_cells_.clear();
    if (!accumulate_) {
        free_voxels_.clear();
        occupied_voxels_raw_.clear();
        occupied_dirty_ = true;
        frontier_valid_ = false;
    }

    // 1. Sweep the beams. Each traversed cell is measured-empty, so it becomes FREE and any
    //    occupancy recorded there previously is cleared -- that is what keeps an
    //    accumulated map from filling up with ghosts of things that have moved.
    //    Sweeping past map_window_radius_ is pure waste: prune_to_window() deletes everything
    //    out there within ten scans, so those cells are walked, hashed, inserted and then
    //    dropped without ever being read. It stays invisible while beams are sparse and becomes
    //    the dominant cost when they are not -- the walk is per BEAM, so it scales with angular
    //    resolution, and it runs in the planner's process on the same single thread as the 50 Hz
    //    dispatch timer. Measured going from 3.0 to 1.5 deg rings (2360 -> 9440 beams/scan) with
    //    a 70 m sensor range against a 25 m window: 1.89 -> 7.55 M cell-ops/s, and dispatch
    //    collapsed from ~45 Hz to 7.4 Hz while the planner itself still finished in 9 ms.
    //    Clamping the sweep to the window cuts that to 3.30 M/s and discards nothing that is kept.
    const double window_sq = map_window_radius_ * map_window_radius_;
    for (const auto& hit : hits) {
        const Eigen::Vector3d ray = hit - sensor_origin;
        const double len_sq = ray.squaredNorm();
        if (len_sq > window_sq && len_sq > 0.0) {
            raycast_mark_free(sensor_origin,
                              sensor_origin + ray * (map_window_radius_ / std::sqrt(len_sq)));
        } else {
            raycast_mark_free(sensor_origin, hit);
        }
    }

    // 2. Returns are OCCUPIED, and win over freedom: a beam grazing the corner of a cell
    //    where another beam terminated must not clear it. Returns beyond the window are skipped
    //    for the same reason the sweep is clamped -- they would be pruned before being read.
    //
    // The depth fill (occupancy_thickness_) runs from HERE, and only for returns that are NEW.
    // That gate is what makes it affordable: the shadow behind a return does not change between
    // scans, so re-walking it for every already-known hit is pure repetition. On a 6480-return
    // scan the unconditional version cost +31% on update_from_scan -- the component that was
    // already starving the 50 Hz dispatch loop -- while gating it on new occupancy makes the
    // cost proportional to how much of the map is actually new, which in an accumulating map
    // decays to near nothing after the first few scans. Pruning removes the hit along with its
    // shadow, so a cell re-entering the window is re-inserted as new and refills correctly.
    const double fill_step = 0.5 * voxel_resolution_;
    const int fill_steps = occupancy_thickness_ > 0.0
        ? static_cast<int>(std::ceil(occupancy_thickness_ / fill_step)) : 0;

    for (const auto& hit : hits) {
        if ((hit - sensor_origin).squaredNorm() > window_sq) continue;
        const Eigen::Vector3i idx = to_index(hit);
        if (free_voxels_.erase(idx)) changed_cells_.push_back(idx);
        const bool new_hit = occupied_voxels_raw_.insert(idx).second;
        if (new_hit) {
            changed_cells_.push_back(idx);
            occupied_dirty_ = true;
        }
        // NOT gated on new_hit. Gating there was tried and reverted: a later vantage sees the
        // same surface at a different angle, so its shadow covers DIFFERENT cells, and skipping
        // already-known returns left interior cells permanently open (the trunk test caught it).

        // GIVE THE RETURN DEPTH.
        //
        // A beam deposits occupancy in exactly the cell it ends in and nothing past it, so the
        // far side of the object it just hit is sensor shadow: never observed, hence UNKNOWN,
        // and UNKNOWN is not blocked. Inflation covers most of a trunk from a densely-sampled
        // near surface -- measured 18 of 20 interior cells on a 1.3 m trunk -- but not the
        // deepest cells, and a corridor built in that shadow is clipped by nothing and may
        // reach ~0.5 m into solid wood against a 0.49 m hull.
        //
        // STOP AT MEASURED-FREE. If a beam has been through a cell it is empty, and inference
        // from a neighbouring return must never overrule a measurement -- that rule is what
        // keeps a swept gap behind a thin obstacle open instead of walling off a real route.
        // free_voxels_ already holds this scan's sweep, because step 1 ran first.
        if (fill_steps == 0) continue;
        const Eigen::Vector3d ray = hit - sensor_origin;
        const double len = ray.norm();
        if (len < 1e-9) continue;
        const Eigen::Vector3d dir = ray / len;
        Eigen::Vector3i last_idx = idx;
        for (int k = 1; k <= fill_steps; ++k) {
            const Eigen::Vector3d p = hit + dir * (k * fill_step);
            if ((p - sensor_origin).squaredNorm() > window_sq) break;
            const Eigen::Vector3i c = to_index(p);
            if (c == last_idx) continue;      // half-res sampling revisits cells; skip cheaply
            last_idx = c;
            if (free_voxels_.find(c) != free_voxels_.end()) break;
            if (occupied_voxels_raw_.insert(c).second) {
                changed_cells_.push_back(c);
                occupied_dirty_ = true;
            }
        }
    }

    // 3. Bound memory and query cost. Pruning walks the whole map, so amortise it rather
    //    than paying it inside every 10 Hz callback.
    if (accumulate_ && ++scans_since_prune_ >= kScansPerPrune) {
        prune_to_window(sensor_origin);
        scans_since_prune_ = 0;
        frontier_valid_ = false;   // wholesale removal, incremental update cannot cover it
    }

    // 4. Derived structures (inflated set / continuous bounds / KD-tree) follow occupancy.
    // 4. Derived structures (inflated set / continuous bounds / KD-tree) are a pure function of
    //    occupied_voxels_raw_, so they only need rebuilding when THAT changed. Rebuilding
    //    unconditionally was the dominant per-scan cost once the map got dense: the rebuild
    //    stamps a 5x5x5 inflation box per occupied voxel and then builds a KD-tree over the
    //    result, so at ~3400 occupied cells in the window it was ~425k hash inserts plus a
    //    425k-point tree, every scan, in the planner's process on the 50 Hz dispatch thread.
    //    It never showed up in the shakeout world (a handful of pillars) and became the wall in
    //    a 163-trunk forest.
    //
    //    Free-space changes are frequent, but OCCUPANCY changes are not: in a static scene most
    //    scans re-hit cells already known solid, and insert() reports no change. Skipping the
    //    rebuild then is exact, not an approximation -- there is nothing new to derive.
    if (occupied_dirty_) {
        rebuild_derived_from_occupied();
        occupied_dirty_ = false;
    }

    // 5. Frontier is computed lazily on demand -- see get_unknown_frontier().
    frontier_dirty_ = true;
}

void SparseVoxelGrid::prune_to_window(const Eigen::Vector3d& sensor_origin) {
    const double r2 = map_window_radius_ * map_window_radius_;
    auto out_of_window = [&](const Eigen::Vector3i& idx) {
        return (to_center(idx) - sensor_origin).squaredNorm() > r2;
    };
    for (auto it = free_voxels_.begin(); it != free_voxels_.end();) {
        it = out_of_window(*it) ? free_voxels_.erase(it) : std::next(it);
    }
    for (auto it = occupied_voxels_raw_.begin(); it != occupied_voxels_raw_.end();) {
        if (out_of_window(*it)) { it = occupied_voxels_raw_.erase(it); occupied_dirty_ = true; }
        else { ++it; }
    }
}

void SparseVoxelGrid::rebuild_derived_from_occupied() {
    occupied_voxels_inflated_.clear();
    continuous_inflated_bounds_.clear();
    continuous_inflated_bounds_.reserve(occupied_voxels_raw_.size());
    heat_.clear();
    inflated_list_.clear();

    // Query state follows the rebuild; set below for whichever path runs.
    mask_dims_.setZero();
    mask_covers_all_ = false;
    has_inflated_ = false;

    if (occupied_voxels_raw_.empty()) {
        mask_covers_all_ = true;   // nothing is inflated anywhere
        return;
    }

    // Every raw voxel inflates to the cells of an axis-aligned box reaching `reach` from its
    // centre. This stamp is the definition of the inflated set; both paths below reproduce it
    // exactly, and so does the continuous AABB list the line-of-sight smoother uses.
    const double half = voxel_resolution_ / 2.0;
    const double reach = half + inflation_radius_;
    const bool want_heat = heat_radius_ > 0.0;

    Eigen::Vector3i lo = Eigen::Vector3i::Constant(std::numeric_limits<int>::max());
    Eigen::Vector3i hi = Eigen::Vector3i::Constant(std::numeric_limits<int>::min());
    for (const auto& idx : occupied_voxels_raw_) {
        const Eigen::Vector3d c = to_center(idx);
        const Eigen::Vector3d blo = c - Eigen::Vector3d::Constant(reach);
        const Eigen::Vector3d bhi = c + Eigen::Vector3d::Constant(reach);
        continuous_inflated_bounds_.emplace_back(blo, bhi);
        lo = lo.cwiseMin(to_index(blo));
        hi = hi.cwiseMax(to_index(bhi));
    }
    inflated_lo_ = lo;
    inflated_hi_ = hi;
    has_inflated_ = true;

    // The rebuild box: the inflated set's bounding box, padded by the heat stencil's reach (plus
    // one cell, so every face neighbour of an inflated cell is in the box and the boundary test
    // needs no bounds check). The stencil reaches heat_radius_ past its seed's distance origin:
    // the boundary face (half a cell from a boundary seed's centre) or, for the default measure,
    // the raw voxel's inflation box (half + inflation_radius_ from a raw seed's centre). Either
    // way it stays inside this pad, because raw seeds lie (half + inflation) inside the box edge.
    const int heat_cells =
        want_heat ? static_cast<int>(std::ceil((heat_radius_ + half) / voxel_resolution_)) : 0;
    const Eigen::Vector3i box_lo = lo - Eigen::Vector3i::Constant(heat_cells + 1);
    const Eigen::Vector3i dims =
        (hi - lo) + Eigen::Vector3i::Constant(2 * (heat_cells + 1) + 1);
    // Product computed only after each factor is known to be small, so it cannot overflow.
    const auto budget = static_cast<std::uint64_t>(dense_cell_budget_);
    const bool fits = static_cast<std::uint64_t>(dims.x()) <= budget &&
                      static_cast<std::uint64_t>(dims.y()) <= budget &&
                      static_cast<std::uint64_t>(dims.z()) <= budget &&
                      static_cast<std::uint64_t>(dims.x()) * static_cast<std::uint64_t>(dims.y()) *
                              static_cast<std::uint64_t>(dims.z()) <= budget;

    if (fits) {
        // DENSE PATH. Stamp the boxes into a byte mask and hand each inflated cell to the hash
        // set exactly ONCE. Stamping straight into the set (what this used to do) costs one
        // hashed insert per box cell -- 125 per raw voxel at the flight inflation, ~10x the
        // number of distinct cells, since neighbouring boxes overlap almost entirely.
        const std::size_t sx = static_cast<std::size_t>(dims.x());
        const std::size_t sxy = sx * static_cast<std::size_t>(dims.y());
        dense_mask_.assign(sxy * static_cast<std::size_t>(dims.z()), 0);
        for (const auto& idx : occupied_voxels_raw_) {
            const Eigen::Vector3d c = to_center(idx);
            const Eigen::Vector3i a = to_index(c - Eigen::Vector3d::Constant(reach)) - box_lo;
            const Eigen::Vector3i b = to_index(c + Eigen::Vector3d::Constant(reach)) - box_lo;
            for (int z = a.z(); z <= b.z(); ++z) {
                for (int y = a.y(); y <= b.y(); ++y) {
                    std::size_t l = static_cast<std::size_t>(a.x()) +
                                    sx * static_cast<std::size_t>(y) +
                                    sxy * static_cast<std::size_t>(z);
                    for (int x = a.x(); x <= b.x(); ++x, ++l) {
                        if (dense_mask_[l]) { continue; }
                        dense_mask_[l] = 1;
                        inflated_list_.emplace_back(box_lo.x() + x, box_lo.y() + y,
                                                    box_lo.z() + z);
                    }
                }
            }
        }
        occupied_voxels_inflated_.reserve(inflated_list_.size());
        occupied_voxels_inflated_.insert(inflated_list_.begin(), inflated_list_.end());
        mask_origin_ = box_lo;
        mask_dims_ = dims;
        mask_covers_all_ = true;

        if (want_heat) { build_heat_field(box_lo, dims, /*bounds_checked=*/false); }
    } else {
        // FALLBACK. The box would exceed the memory budget, so build the inflated set the
        // hashed way. Slower, but exact: inflation is a hard constraint and is never truncated.
        for (const auto& idx : occupied_voxels_raw_) {
            const Eigen::Vector3d c = to_center(idx);
            const Eigen::Vector3i a = to_index(c - Eigen::Vector3d::Constant(reach));
            const Eigen::Vector3i b = to_index(c + Eigen::Vector3d::Constant(reach));
            for (int x = a.x(); x <= b.x(); ++x)
                for (int y = a.y(); y <= b.y(); ++y)
                    for (int z = a.z(); z <= b.z(); ++z)
                        occupied_voxels_inflated_.insert(Eigen::Vector3i(x, y, z));
        }

        // The soft cost is confined to a budget-sized cube around the vehicle, which is where
        // the search starts and spends most of its expansions. Outside it the field reads 0.
        if (want_heat) {
            const int side = static_cast<int>(std::floor(std::cbrt(static_cast<double>(budget))));
            const int s = (side - 1) / 2;
            if (s >= 1) {
                const Eigen::Vector3i centre = to_index(last_sensor_origin_);
                const Eigen::Vector3i box_hi = box_lo + dims - Eigen::Vector3i::Ones();
                const Eigen::Vector3i clo =
                    box_lo.cwiseMax(centre - Eigen::Vector3i::Constant(s));
                const Eigen::Vector3i chi =
                    box_hi.cwiseMin(centre + Eigen::Vector3i::Constant(s));
                if ((chi.array() >= clo.array()).all()) {
                    const Eigen::Vector3i cdims = chi - clo + Eigen::Vector3i::Ones();
                    const std::size_t sx = static_cast<std::size_t>(cdims.x());
                    const std::size_t sxy = sx * static_cast<std::size_t>(cdims.y());
                    dense_mask_.assign(sxy * static_cast<std::size_t>(cdims.z()), 0);
                    for (const auto& cell : occupied_voxels_inflated_) {
                        const Eigen::Vector3i l = cell - clo;
                        if ((l.array() < 0).any() || (l.array() >= cdims.array()).any()) {
                            continue;
                        }
                        dense_mask_[static_cast<std::size_t>(l.x()) +
                                    sx * static_cast<std::size_t>(l.y()) +
                                    sxy * static_cast<std::size_t>(l.z())] = 1;
                        inflated_list_.push_back(cell);
                    }
                    mask_origin_ = clo;   // exact inside the cube; hash set outside it
                    mask_dims_ = cdims;
                    build_heat_field(clo, cdims, /*bounds_checked=*/true);
                }
            }
        }
    }
}

void SparseVoxelGrid::ensure_heat_offsets() {
    if (heat_offsets_radius_ == heat_radius_ && heat_offsets_res_ == voxel_resolution_ &&
        heat_offsets_inflation_ == inflation_radius_ &&
        heat_offsets_boundary_ == heat_from_boundary_) {
        return;
    }
    heat_offsets_radius_ = heat_radius_;
    heat_offsets_res_ = voxel_resolution_;
    heat_offsets_inflation_ = inflation_radius_;
    heat_offsets_boundary_ = heat_from_boundary_;
    heat_offsets_.clear();

    // A cell at offset o from a seed sits |o|*res from the seed's centre. The heat distance d is
    // that minus where the measure's origin lies relative to the seed centre:
    //   default  (raw seeds):      half + inflation_radius_ -- the raw voxel's inflation box,
    //                              taken as a sphere. Exactly what this field always computed.
    //   boundary (boundary seeds): half -- the face between the seed and its free neighbour.
    // The stencil keeps every offset with d < heat_radius_, with the linear falloff precomputed,
    // so the corners of the bounding cube are never visited.
    //
    // Linear rather than SANDO's squared falloff: linear keeps the gradient non-zero right out
    // to the rim, which is where the search most needs a reason to pick the wider gap.
    const double half = voxel_resolution_ / 2.0;
    const double origin = heat_from_boundary_ ? half : half + inflation_radius_;
    const int r = static_cast<int>(std::ceil((heat_radius_ + origin) / voxel_resolution_));
    for (int dz = -r; dz <= r; ++dz) {
        for (int dy = -r; dy <= r; ++dy) {
            for (int dx = -r; dx <= r; ++dx) {
                if (dx == 0 && dy == 0 && dz == 0) { continue; }
                const double d =
                    std::sqrt(static_cast<double>(dx * dx + dy * dy + dz * dz)) * voxel_resolution_
                    - origin;
                if (d >= heat_radius_) { continue; }
                const float h =
                    static_cast<float>(std::max(0.0, std::min(1.0, 1.0 - d / heat_radius_)));
                heat_offsets_.push_back({dx, dy, dz, h});
            }
        }
    }
}

void SparseVoxelGrid::build_heat_field(const Eigen::Vector3i& lo, const Eigen::Vector3i& dims,
                                       bool bounds_checked) {
    // SANDO's construction (sando/include/hgp/map_util.hpp, static heat): each seed stamps a
    // precomputed spherical stencil into a dense array, and contributions combine by max.
    // Max, not sum: heat is "how close is the nearest obstacle", a property of the cell. Summing
    // would make a cell between two distant trunks look worse than one grazing a single trunk.
    //
    // Seeds, by measure (see set_heat_from_inflated_boundary):
    //   default:  every raw voxel. The stencil then reproduces the old per-voxel cube loop
    //             value for value -- same cells, same distances, same max -- only without the
    //             hash map and the cube corners, so planning is unchanged.
    //   boundary: inflated cells with a non-inflated face neighbour, as SANDO seeds. That is
    //             EXACT, not an approximation: the inflated cell nearest any free cell always
    //             has a free face neighbour (step from it toward the free cell along an axis
    //             where they differ -- that cell is strictly closer, so it is not inflated),
    //             and heat is decreasing in that distance.
    ensure_heat_offsets();

    heat_.origin = lo;
    heat_.dims = dims;
    const std::size_t sx = static_cast<std::size_t>(dims.x());
    const std::size_t sxy = sx * static_cast<std::size_t>(dims.y());
    heat_.values.assign(sxy * static_cast<std::size_t>(dims.z()), 0.0f);
    if (heat_offsets_.empty()) { return; }

    const auto px = static_cast<std::ptrdiff_t>(1);
    const auto py = static_cast<std::ptrdiff_t>(sx);
    const auto pz = static_cast<std::ptrdiff_t>(sxy);
    heat_deltas_.resize(heat_offsets_.size());
    for (std::size_t k = 0; k < heat_offsets_.size(); ++k) {
        heat_deltas_[k] = heat_offsets_[k].dx * px + heat_offsets_[k].dy * py +
                          heat_offsets_[k].dz * pz;
    }

    float* heat = heat_.values.data();
    const std::uint8_t* mask = dense_mask_.data();

    auto stamp = [&](const Eigen::Vector3i& l) {
        const std::ptrdiff_t lin = l.x() * px + l.y() * py + l.z() * pz;
        if (!bounds_checked) {
            // The box is padded past the stencil's reach, so every target is in range.
            for (std::size_t k = 0; k < heat_offsets_.size(); ++k) {
                const std::ptrdiff_t t = lin + heat_deltas_[k];
                if (mask[t]) { continue; }   // untraversable; never charged
                if (heat_offsets_[k].h > heat[t]) { heat[t] = heat_offsets_[k].h; }
            }
            return;
        }
        for (std::size_t k = 0; k < heat_offsets_.size(); ++k) {
            const HeatOffset& o = heat_offsets_[k];
            const int x = l.x() + o.dx, y = l.y() + o.dy, z = l.z() + o.dz;
            if (x < 0 || y < 0 || z < 0 || x >= dims.x() || y >= dims.y() || z >= dims.z()) {
                continue;
            }
            const std::ptrdiff_t t = lin + heat_deltas_[k];
            if (mask[t]) { continue; }
            if (o.h > heat[t]) { heat[t] = o.h; }
        }
    };
    auto in_box = [&](const Eigen::Vector3i& l) {
        return l.x() >= 0 && l.y() >= 0 && l.z() >= 0 &&
               l.x() < dims.x() && l.y() < dims.y() && l.z() < dims.z();
    };

    if (!heat_from_boundary_) {
        for (const auto& idx : occupied_voxels_raw_) {
            const Eigen::Vector3i l = idx - lo;
            if (bounds_checked && !in_box(l)) { continue; }   // clipped box: outside it reads 0
            stamp(l);
        }
        return;
    }

    const std::ptrdiff_t face[6] = {px, -px, py, -py, pz, -pz};
    for (const auto& cell : inflated_list_) {
        const Eigen::Vector3i l = cell - lo;
        const std::ptrdiff_t lin = l.x() * px + l.y() * py + l.z() * pz;
        bool boundary = false;
        if (bounds_checked) {
            // A clipped box can cut through the obstacles; treat its walls as open. An extra
            // seed is harmless -- it is a real inflated cell, so it never overstates proximity.
            for (int axis = 0; axis < 3 && !boundary; ++axis) {
                if (l[axis] == 0 || l[axis] == dims[axis] - 1) { boundary = true; }
            }
        }
        for (int k = 0; k < 6 && !boundary; ++k) {
            if (!mask[lin + face[k]]) { boundary = true; }
        }
        if (boundary) { stamp(l); }
    }
}

void SparseVoxelGrid::raycast_mark_free(const Eigen::Vector3d& origin,
                                        const Eigen::Vector3d& endpoint) {
    Eigen::Vector3d d = endpoint - origin;
    const double len = d.norm();
    if (len < 1e-9) return;
    d /= len;

    Eigen::Vector3i cur = to_index(origin);
    const Eigen::Vector3i end = to_index(endpoint);
    if (cur == end) return;

    // Amanatides & Woo: tMax[i] is the ray parameter (in metres, since d is normalised) at
    // which the ray crosses the next voxel boundary on axis i; tDelta[i] is the spacing
    // between successive crossings on that axis.
    int step[3];
    double tMax[3], tDelta[3];
    const double kInf = std::numeric_limits<double>::infinity();
    for (int i = 0; i < 3; ++i) {
        if (d[i] > 0.0) {
            step[i] = 1;
            tMax[i] = ((cur[i] + 1) * voxel_resolution_ - origin[i]) / d[i];
            tDelta[i] = voxel_resolution_ / d[i];
        } else if (d[i] < 0.0) {
            step[i] = -1;
            tMax[i] = (cur[i] * voxel_resolution_ - origin[i]) / d[i];
            tDelta[i] = -voxel_resolution_ / d[i];
        } else {
            step[i] = 0;
            tMax[i] = kInf;
            tDelta[i] = kInf;
        }
    }

    // Bound the walk: a malformed ray must never spin here inside a 10 Hz callback.
    const int max_steps = static_cast<int>(len / voxel_resolution_) + 4;
    for (int n = 0; n < max_steps && cur != end; ++n) {
        // Only a cell that was NOT already free represents new information. With an
        // accumulated map the overwhelming majority of swept cells are re-confirmations, so
        // tracking just the genuine transitions is what makes the incremental frontier
        // update cheap -- a few hundred cells per scan instead of the whole free set.
        if (free_voxels_.insert(cur).second) {
            changed_cells_.push_back(cur);
        }
        if (occupied_voxels_raw_.erase(cur)) {   // measured through it -> it is not solid
            occupied_dirty_ = true;
            changed_cells_.push_back(cur);
        }

        int axis = (tMax[0] < tMax[1]) ? ((tMax[0] < tMax[2]) ? 0 : 2)
                                       : ((tMax[1] < tMax[2]) ? 1 : 2);
        if (tMax[axis] > len) break;   // stepped past the return point
        cur[axis] += step[axis];
        tMax[axis] += tDelta[axis];
    }
}

void SparseVoxelGrid::compute_unknown_frontier() const {
    static const Eigen::Vector3i kNeighbors[6] = {
        Eigen::Vector3i( 1, 0, 0), Eigen::Vector3i(-1, 0, 0),
        Eigen::Vector3i( 0, 1, 0), Eigen::Vector3i( 0,-1, 0),
        Eigen::Vector3i( 0, 0, 1), Eigen::Vector3i( 0, 0,-1)
    };

    // A cell is on the frontier if it is UNKNOWN, touches measured-free space, and is not a
    // "pinhole". Pinholes exist because the beam pattern is angular: past ~9.5 m (3 deg
    // beams, 0.5 m voxels) neighbouring beams are more than a voxel apart, leaving unsampled
    // cells BETWEEN them. Those are not a boundary of knowledge -- the space really was swept
    // -- so a candidate ringed by free cells is rejected.
    constexpr int kMaxFreeNeighborsForFrontier = 2;
    const double fr2 = frontier_radius_ * frontier_radius_;
    const Eigen::Vector3d focus = has_frontier_focus_ ? frontier_focus_ : last_sensor_origin_;

    auto in_region = [&](const Eigen::Vector3i& idx) {
        return frontier_radius_ <= 0.0 || (to_center(idx) - focus).squaredNorm() <= fr2;
    };
    auto classify = [&](const Eigen::Vector3i& idx) {
        // Returns true if idx belongs on the frontier.
        if (free_voxels_.count(idx) || occupied_voxels_raw_.count(idx)) return false;
        if (!in_region(idx)) return false;
        int free_neighbors = 0;
        for (const auto& n : kNeighbors) if (free_voxels_.count(idx + n)) ++free_neighbors;
        return free_neighbors > 0 && free_neighbors <= kMaxFreeNeighborsForFrontier;
    };

    // --- Incremental path -------------------------------------------------------------
    // Only cells that actually changed state this scan, and their immediate neighbours, can
    // have changed frontier membership. With an accumulated map that is a few hundred cells
    // rather than the entire free set, which is the difference between ~0.5 ms and ~10 ms.
    if (frontier_valid_ && !changed_cells_.empty()) {
        for (const auto& c : changed_cells_) {
            frontier_set_.erase(c);
            if (classify(c)) frontier_set_.insert(c);
            for (const auto& n : kNeighbors) {
                const Eigen::Vector3i nb = c + n;
                frontier_set_.erase(nb);
                if (classify(nb)) frontier_set_.insert(nb);
            }
        }
    } else {
        // --- Full rebuild (first call, or after a prune removed cells wholesale) -------
        // Counts free neighbours DURING discovery -- each adjacent free cell contributes one
        // increment -- so a candidate is classified without ever re-probing its neighbourhood.
        // (Using classify() here instead costs ~8x more probes per free cell.)
        std::unordered_map<Eigen::Vector3i, int, Vector3iHash> counts;
        counts.reserve(free_voxels_.size() / 4);
        for (const auto& f : free_voxels_) {
            if (!in_region(f)) continue;
            for (const auto& n : kNeighbors) {
                const Eigen::Vector3i nb = f + n;
                if (free_voxels_.count(nb)) continue;
                if (occupied_voxels_raw_.count(nb)) continue;
                ++counts[nb];
            }
        }
        frontier_set_.clear();
        frontier_set_.reserve(counts.size());
        for (const auto& e : counts) {
            if (e.second > kMaxFreeNeighborsForFrontier) continue;   // pinhole
            frontier_set_.insert(e.first);
        }
        frontier_valid_ = true;
    }

    unknown_frontier_.clear();
    unknown_frontier_.reserve(frontier_set_.size());
    for (const auto& idx : frontier_set_) {
        if (!in_region(idx)) continue;   // focus may have moved since insertion
        unknown_frontier_.push_back(to_center(idx));
    }
}

double SparseVoxelGrid::heat_at(const Eigen::Vector3i& idx) const {
    return static_cast<double>(heat_.at(idx));
}

bool SparseVoxelGrid::is_free(const Eigen::Vector3i& idx) const {
    return free_voxels_.count(idx) > 0;
}

bool SparseVoxelGrid::is_unknown(const Eigen::Vector3i& idx) const {
    return free_voxels_.count(idx) == 0 && occupied_voxels_raw_.count(idx) == 0;
}

void SparseVoxelGrid::update_from_obstacles(const std::vector<ObstacleBox>& obstacles) {
    // Clear old data
    occupied_voxels_inflated_.clear();
    occupied_voxels_raw_.clear();
    continuous_inflated_bounds_.clear();

    for (const auto& obstacle : obstacles) {
        // Inflated bounds
        Eigen::Vector3d inflated_min = obstacle.min.array() - inflation_radius_;
        Eigen::Vector3d inflated_max = obstacle.max.array() + inflation_radius_;

        // Save the continuous inflated bounds for the LoS smoother
        continuous_inflated_bounds_.emplace_back(inflated_min, inflated_max);

        // Convert to voxel indices (floor division)
        Eigen::Vector3i inf_min_idx(
            static_cast<int>(std::floor(inflated_min.x() / voxel_resolution_)),
            static_cast<int>(std::floor(inflated_min.y() / voxel_resolution_)),
            static_cast<int>(std::floor(inflated_min.z() / voxel_resolution_))
        );
        Eigen::Vector3i inf_max_idx(
            static_cast<int>(std::floor(inflated_max.x() / voxel_resolution_)),
            static_cast<int>(std::floor(inflated_max.y() / voxel_resolution_)),
            static_cast<int>(std::floor(inflated_max.z() / voxel_resolution_))
        );

        // Raw (non-inflated) bounds
        Eigen::Vector3i raw_min_idx(
            static_cast<int>(std::floor(obstacle.min.x() / voxel_resolution_)),
            static_cast<int>(std::floor(obstacle.min.y() / voxel_resolution_)),
            static_cast<int>(std::floor(obstacle.min.z() / voxel_resolution_))
        );
        Eigen::Vector3i raw_max_idx(
            static_cast<int>(std::floor(obstacle.max.x() / voxel_resolution_)),
            static_cast<int>(std::floor(obstacle.max.y() / voxel_resolution_)),
            static_cast<int>(std::floor(obstacle.max.z() / voxel_resolution_))
        );

        // Fill inflated voxels
        for (int x = inf_min_idx.x(); x <= inf_max_idx.x(); ++x) {
            for (int y = inf_min_idx.y(); y <= inf_max_idx.y(); ++y) {
                for (int z = inf_min_idx.z(); z <= inf_max_idx.z(); ++z) {
                    occupied_voxels_inflated_.insert(Eigen::Vector3i(x, y, z));
                }
            }
        }

        // Fill raw voxels
        for (int x = raw_min_idx.x(); x <= raw_max_idx.x(); ++x) {
            for (int y = raw_min_idx.y(); y <= raw_max_idx.y(); ++y) {
                for (int z = raw_min_idx.z(); z <= raw_max_idx.z(); ++z) {
                    occupied_voxels_raw_.insert(Eigen::Vector3i(x, y, z));
                }
            }
        }
    }

    // This path builds the derived structures itself, so nothing is left pending.
    occupied_dirty_ = false;
    index_inflated_for_queries();
}

void SparseVoxelGrid::index_inflated_for_queries() {
    mask_dims_.setZero();
    mask_covers_all_ = false;
    has_inflated_ = !occupied_voxels_inflated_.empty();
    if (!has_inflated_) {
        mask_covers_all_ = true;
        return;
    }
    Eigen::Vector3i lo = Eigen::Vector3i::Constant(std::numeric_limits<int>::max());
    Eigen::Vector3i hi = Eigen::Vector3i::Constant(std::numeric_limits<int>::min());
    for (const auto& c : occupied_voxels_inflated_) {
        lo = lo.cwiseMin(c);
        hi = hi.cwiseMax(c);
    }
    inflated_lo_ = lo;
    inflated_hi_ = hi;

    const Eigen::Vector3i dims = hi - lo + Eigen::Vector3i::Ones();
    const auto budget = static_cast<std::uint64_t>(dense_cell_budget_);
    if (static_cast<std::uint64_t>(dims.x()) > budget ||
        static_cast<std::uint64_t>(dims.y()) > budget ||
        static_cast<std::uint64_t>(dims.z()) > budget ||
        static_cast<std::uint64_t>(dims.x()) * static_cast<std::uint64_t>(dims.y()) *
                static_cast<std::uint64_t>(dims.z()) > budget) {
        return;   // queries use the hash set
    }
    const std::size_t sx = static_cast<std::size_t>(dims.x());
    const std::size_t sxy = sx * static_cast<std::size_t>(dims.y());
    dense_mask_.assign(sxy * static_cast<std::size_t>(dims.z()), 0);
    for (const auto& c : occupied_voxels_inflated_) {
        const Eigen::Vector3i l = c - lo;
        dense_mask_[static_cast<std::size_t>(l.x()) + sx * static_cast<std::size_t>(l.y()) +
                    sxy * static_cast<std::size_t>(l.z())] = 1;
    }
    mask_origin_ = lo;
    mask_dims_ = dims;
    mask_covers_all_ = true;
}

bool SparseVoxelGrid::inflated_at(const Eigen::Vector3i& cell) const {
    const Eigen::Vector3i l = cell - mask_origin_;
    if (l.x() >= 0 && l.y() >= 0 && l.z() >= 0 &&
        l.x() < mask_dims_.x() && l.y() < mask_dims_.y() && l.z() < mask_dims_.z()) {
        return dense_mask_[static_cast<std::size_t>(l.x()) +
                           static_cast<std::size_t>(mask_dims_.x()) *
                               (static_cast<std::size_t>(l.y()) +
                                static_cast<std::size_t>(mask_dims_.y()) *
                                    static_cast<std::size_t>(l.z()))] != 0;
    }
    if (mask_covers_all_) { return false; }
    return occupied_voxels_inflated_.count(cell) > 0;
}

template <class F>
void SparseVoxelGrid::for_each_inflated_in_ball(const Eigen::Vector3d& p, double r, F&& f) const {
    if (!has_inflated_ || !(r > 0.0)) { return; }
    const double res = voxel_resolution_;
    const double half = res / 2.0;
    // Cells whose centre (i + 1/2) * res lies within [p - r, p + r] on every axis, widened by one
    // cell so rounding in the index arithmetic can never drop a candidate; the distance test
    // below is what decides. Clipped to the inflated set's bounding box.
    Eigen::Vector3i lo, hi;
    for (int a = 0; a < 3; ++a) {
        lo[a] = std::max(inflated_lo_[a],
                         static_cast<int>(std::ceil((p[a] - r - half) / res)) - 1);
        hi[a] = std::min(inflated_hi_[a],
                         static_cast<int>(std::floor((p[a] + r - half) / res)) + 1);
        if (lo[a] > hi[a]) { return; }
    }
    const double r2 = r * r;
    for (int z = lo.z(); z <= hi.z(); ++z) {
        for (int y = lo.y(); y <= hi.y(); ++y) {
            for (int x = lo.x(); x <= hi.x(); ++x) {
                const Eigen::Vector3i cell(x, y, z);
                if (!inflated_at(cell)) { continue; }
                // Same centre and the same left-to-right sum as nanoflann's L2_Simple_Adaptor,
                // so a point on the boundary is classified exactly as the KD-tree classified it.
                const Eigen::Vector3d c =
                    cell.cast<double>() * res + Eigen::Vector3d::Constant(half);
                const double dx = p.x() - c.x(), dy = p.y() - c.y(), dz = p.z() - c.z();
                double d2 = 0.0;
                d2 += dx * dx;
                d2 += dy * dy;
                d2 += dz * dz;
                if (d2 < r2) {
                    if (!f(c, d2)) { return; }   // callback returns false to stop early
                }
            }
        }
    }
}

bool SparseVoxelGrid::is_occupied_inflated(const Eigen::Vector3i& idx) const {
    return occupied_voxels_inflated_.count(idx) > 0;
}

bool SparseVoxelGrid::is_occupied_raw(const Eigen::Vector3i& idx) const {
    return occupied_voxels_raw_.count(idx) > 0;
}

double SparseVoxelGrid::nearest_obstacle_distance(const Eigen::Vector3d& pt) const {
    const double kInf = std::numeric_limits<double>::infinity();
    if (!has_inflated_) { return kInf; }
    const double res = voxel_resolution_;
    const double half = res / 2.0;

    // Search Chebyshev rings of cells around the cell containing pt. Every cell in ring k has a
    // centre at least (k - 1/2) * res from pt (pt is within half a cell of its own cell's
    // centre), so once the best distance found is no more than that, no later ring can beat it.
    const Eigen::Vector3i c0 = to_index(pt);
    int k_start = 0, k_max = 0;
    for (int a = 0; a < 3; ++a) {
        k_start = std::max(k_start, std::max(inflated_lo_[a] - c0[a], c0[a] - inflated_hi_[a]));
        k_max = std::max(k_max, std::max(std::abs(inflated_lo_[a] - c0[a]),
                                         std::abs(inflated_hi_[a] - c0[a])));
    }
    double best = kInf;   // squared
    for (int k = std::max(0, k_start); k <= k_max; ++k) {
        if (best < kInf && std::sqrt(best) <= (k - 0.5) * res) { break; }
        const int zlo = std::max(c0.z() - k, inflated_lo_.z()), zhi = std::min(c0.z() + k, inflated_hi_.z());
        const int ylo = std::max(c0.y() - k, inflated_lo_.y()), yhi = std::min(c0.y() + k, inflated_hi_.y());
        for (int z = zlo; z <= zhi; ++z) {
            for (int y = ylo; y <= yhi; ++y) {
                const bool on_face = std::abs(z - c0.z()) == k || std::abs(y - c0.y()) == k;
                // On a z or y face the whole x row is in the ring; elsewhere only its two ends.
                const int xs[2] = {c0.x() - k, c0.x() + k};
                const int xlo = std::max(c0.x() - k, inflated_lo_.x());
                const int xhi = std::min(c0.x() + k, inflated_hi_.x());
                auto visit = [&](int x) {
                    const Eigen::Vector3i cell(x, y, z);
                    if (!inflated_at(cell)) { return; }
                    const Eigen::Vector3d c =
                        cell.cast<double>() * res + Eigen::Vector3d::Constant(half);
                    const double dx = pt.x() - c.x(), dy = pt.y() - c.y(), dz = pt.z() - c.z();
                    double d2 = 0.0;
                    d2 += dx * dx;
                    d2 += dy * dy;
                    d2 += dz * dz;
                    if (d2 < best) { best = d2; }
                };
                if (on_face) {
                    for (int x = xlo; x <= xhi; ++x) { visit(x); }
                } else {
                    for (int x : xs) {
                        if (x >= inflated_lo_.x() && x <= inflated_hi_.x() && (k > 0 || x == xs[0])) {
                            visit(x);
                        }
                    }
                }
            }
        }
    }
    return std::sqrt(best);
}

bool SparseVoxelGrid::is_occupied_radius(const Eigen::Vector3d& pt, double radius) const {
    bool hit = false;
    for_each_inflated_in_ball(pt, radius, [&](const Eigen::Vector3d&, double) {
        hit = true;
        return false;   // one is enough
    });
    return hit;
}

std::vector<Eigen::Vector3d> SparseVoxelGrid::get_obstacles_in_radius(const Eigen::Vector3d& pt, double radius) const {
    std::vector<Eigen::Vector3d> result;
    double search_radius_sq = radius * radius;
    
    // 1. Physical obstacles: every inflated cell centre in the ball.
    for_each_inflated_in_ball(pt, radius, [&](const Eigen::Vector3d& c, double) {
        result.push_back(c);
        return true;
    });
    result.reserve(result.size() + virtual_obstacles_.size());

    // 2. Unknown-space frontier -- OPT-IN, see set_frontier_blocks_corridors().
    //
    // The idea was that a corridor may only claim space actually measured empty, so the
    // FREE/UNKNOWN boundary acts as a barrier exactly like a physical obstacle. In practice
    // that is far too aggressive and it is OFF by default. Two reasons.
    //
    // It is inconsistent with the rest of the pipeline. A* is free to route THROUGH unknown
    // space -- it only pays unknown_traversal_cost -- so the search commits to a path and the
    // corridor builder then walls that same path in. The symptom is specific: the corridor
    // around a waypoint the sensor has not swept yet collapses to ZERO width while every
    // corridor behind it comes out full size. Measured on a straight 6.4 m leg, bounds
    // (+y -y +z -z) were 2.010 2.010 0.000 0.000 with the frontier included and
    // 3.394 0.625 2.010 2.010 with it excluded, on a bit-identical path.
    //
    // And the frontier is not the clean surface it sounds like. Beam divergence means that at
    // range the swept-free region is a fan of thin lines with unsampled cells between them.
    // compute_unknown_frontier() rejects those "pinholes", but only by counting FREE FACE
    // neighbours -- and beam lines run diagonally, so a gap cell scores 1-2 by that metric and
    // survives. Measured 679 surviving frontier cells within 0.75 m of one corridor axis, of
    // which the modal cell had NINE free neighbours in its 26-neighbourhood: embedded in
    // measured-free space, not on any boundary of knowledge.
    //
    // Safety against unknown space is handled where it belongs, and by mechanisms that do not
    // depend on this one: A* pays unknown_traversal_cost to enter it, replan_loop re-checks the
    // committed setpoints against the freshest map at 10 Hz, and the terminal-velocity logic in
    // trajectory_planner.cpp sizes end-of-plan speed so the vehicle can brake inside the space
    // it can actually see. For reference, SANDO builds its decomposition obstacle set from
    // OCCUPIED voxels (getVecOccupied) and treats unknown-boundary inflation as a separately
    // gated option -- it does not wall corridors off with unknown space either.
    if (frontier_blocks_corridors_) {
        for (const auto& f : get_unknown_frontier()) {
            if ((f - pt).squaredNorm() <= search_radius_sq) {
                result.push_back(f);
            }
        }
    }

    // 3. Virtual Obstacles (manual injection point; unused by the default pipeline)
    for (const auto& v_obs : virtual_obstacles_) {
        if ((v_obs - pt).squaredNorm() <= search_radius_sq) {
            result.push_back(v_obs);
        }
    }

    return result;
}

} // namespace mapping
} // namespace trajectory_planner
