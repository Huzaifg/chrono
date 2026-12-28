// =============================================================================
// PROJECT CHRONO - http://projectchrono.org
//
// Copyright (c) 2026 projectchrono.org
// All rights reserved.
//
// Use of this source code is governed by a BSD-style license that can be found
// in the LICENSE file at the top level of the distribution and at
// http://projectchrono.org/license-chrono.txt.
//
// =============================================================================

#ifndef CH_FSI_TERRAIN_WINDOW_H
#define CH_FSI_TERRAIN_WINDOW_H

#include <cstddef>
#include <functional>
#include <memory>
#include <string>
#include <vector>

#include "chrono/geometry/ChAABB.h"
#include "chrono_fsi/ChApiFsi.h"

namespace chrono {
namespace fsi {
namespace sph {

class ChFsiFluidSystemSPH;

/// A CRM bed following one or more vehicles in world XY. A single window defaults to material ownership.
/// The GPU holds the window and transfer strips. Older changed tiles spill losslessly to temporary files.
/// Only scratch storage grows with the route. Keep the window alive throughout the simulation.
///
/// The solver uses a local frame. Supply world coordinates and use GetParticlePositions for double-precision output.
/// Keep the rigid-body active cylinders enabled and allow room for two kernel supports and any overhang.
/// Material tiles cannot be evicted with more than one tile width of overhang. The bed has no lateral walls.
/// Lazy ownership assigns soil to tiles by position at each shift. Keep moving soil inside the resident window.
/// Lazy beds traverse equal-cell neighbors in original tile and lattice order, independent of slot reuse.
/// Compare against the same lattice order and neighbor search schedule when checking reproducibility.
/// In supported FP32 runs, lazy shifts preserve each marker's integer frame and local offset.
/// The frame size is independent of tile_cells. Use GetParticlePositions to resolve distant tracks.
/// Lazy shifts may change particle indices and counts. Reacquire marker views after a shift.
/// Forces and free-surface flags are valid again after the next solver step.
class CH_FSI_API ChFsiTerrainWindow {
  public:
    enum class Ownership {
        MATERIAL,  ///< Keep each particle with its original tile.
        LAZY       ///< Evict particles by current position and reuse their slots for incoming soil.
    };

    struct Config {
        int tile_cells = 32;       ///< columns along each side of a tile, in SPH spacings
        int tiles_per_side = 9;    ///< odd number of tiles along X and Y
        int layers = 16;           ///< soil particles per column, excluding the bottom BCE layers
        double min_height = 0;     ///< minimum surface elevation in meters
        double max_height = 0;     ///< maximum surface elevation in meters
        double clearance = 1;      ///< vertical space above max_height for solids and displaced soil, in meters
        std::function<double(double, double)> height;  ///< deterministic surface z(x,y) in meters, flat zero by default

        /// Limit retained compressed tile data. Zero spills every changed tile to disk.
        /// Transfer buffers, metadata and pending I/O use additional memory.
        size_t host_cache_bytes = 128 * 1024 * 1024;

        /// Existing scratch directory, or empty for the system temp directory.
        /// The window owns and removes its private subdirectory. Leave it intact during the run.
        std::string cache_directory;

        /// Vertical origin spacing in meters. Zero keeps the origin at world Z = 0.
        /// A positive value rounds the center tile's surface elevation to this spacing at each shift.
        /// The height callback returns world Z. min_height and max_height must bound all resident
        /// surface samples relative to the rounded origin.
        double vertical_origin_step = 0;

        Ownership ownership = Ownership::MATERIAL;
        size_t extra_particles = 0;  ///< Lazy mode reserves this many particles beyond the maximum unmodified bed.
    };

    struct Stats {
        size_t shifts = 0;
        size_t generated = 0;         ///< fresh tiles installed after initialization
        size_t restored = 0;          ///< previously evicted tiles restored
        size_t prefetched = 0;        ///< incoming tiles staged ahead of a shift and used
        size_t cached_tiles = 0;      ///< changed tiles outside the window, including disk
        size_t cached_bytes = 0;      ///< allocated capacity of retained payloads in RAM
        size_t uploaded_bytes = 0;    ///< streamed height samples and returning particle states
        size_t downloaded_bytes = 0;  ///< evicted particle states and missing indices
        size_t disk_tiles = 0;        ///< cached tiles assigned to disk, including pending writes
        size_t disk_bytes = 0;        ///< compressed payload assigned to disk
        size_t disk_restores = 0;     ///< tiles reinstalled from disk
        size_t spatial_out = 0;       ///< cumulative particles evicted in lazy mode
        size_t spatial_in = 0;        ///< cumulative particles loaded in lazy mode
        size_t relocations = 0;       ///< retained particle states rewritten in full
        size_t peak_particles = 0;    ///< largest resident soil population
    };

    /// Create the bed and bottom on an empty CRM system before FSI initialization. Disable free flow and settling.
    /// Surface elevation is sampled only for resident and incoming tiles. Material parameters are uniform.
    ChFsiTerrainWindow(ChFsiFluidSystemSPH& sph, const Config& config, const ChVector3d& center);

    /// Follow a fixed number of centers on one lazy bed. Each requests a square of tiles_per_side by tiles_per_side.
    /// Overlapping requests share soil and bottom markers. Choose an odd domain_tiles wide enough
    /// to enclose all windows at their maximum separation, excluding guard tiles.
    /// Tile transfers search only the sorted resident tiles. Use sparse SPH neighbor search for large gaps.
    /// All centers share one solver origin. Keep domain_tiles fixed for reproducible comparisons
    /// because it sets the SPH grid bounds.
    ChFsiTerrainWindow(ChFsiFluidSystemSPH& sph, const Config& config, const std::vector<ChVector3d>& centers, int domain_tiles);
    ~ChFsiTerrainWindow();

    /// Call before each coupled step with the rover position. Returns true on a shift.
    /// Move at most one tile per axis per step. A shift waits for unfinished tile I/O. Storage failures throw.
    /// The ChFsiProblemCartesian::ConstructStreamingPatch wrapper calls this automatically.
    bool Synchronize(const ChVector3d& center);

    /// Update all requests in their original order, at most one tile per axis per step.
    /// Returns true if the resident set changes. GetSoilBounds encloses any gaps between windows.
    bool SynchronizeWindows(const std::vector<ChVector3d>& centers);

    /// Original particle spacing in meters, before conversion to solver precision.
    double GetSpacing() const;

    /// Number of distinct resident tiles, counting overlaps once.
    size_t GetNumResidentTiles() const;

    /// Current resident soil population, excluding boundary markers.
    size_t GetNumSPHParticles() const;

    /// Number of resident bottom markers.
    size_t GetNumBoundaryBCEMarkers() const;

    /// World bounds of the undeformed resident bed.
    const ChAABB& GetSoilBounds() const;

    /// World bounds of the search grid, including guard regions.
    const ChAABB& GetComputationalDomain() const;

    /// Cumulative transfers and current cache occupancy.
    Stats GetStats() const;

  private:
    class Impl;
    std::unique_ptr<Impl> m_impl;
};

}  // namespace sph
}  // namespace fsi
}  // namespace chrono

#endif
