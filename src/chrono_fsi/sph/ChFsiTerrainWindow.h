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

#include "chrono/geometry/ChAABB.h"
#include "chrono_fsi/ChApiFsi.h"

namespace chrono {
namespace fsi {
namespace sph {

class ChFsiFluidSystemSPH;

/// A square CRM bed following a rover in world XY. Tiles retain their material particles across boundaries.
/// GPU storage is bounded by the window and transfer strips. The lossless host cache grows with the
/// number of changed, nonresident tiles. Keep the window alive throughout the simulation.
///
/// The solver uses a local frame. Supply world coordinates and use GetParticlePositions for double-precision output.
/// Keep the rigid-body active cylinders enabled and allow room for two kernel supports and any overhang.
/// Tiles with more than one tile width of overhang cannot be evicted. The bed has no lateral walls.
class CH_FSI_API ChFsiTerrainWindow {
  public:
    struct Config {
        int tile_cells = 32;       ///< columns along each side of a tile, in SPH spacings
        int tiles_per_side = 9;    ///< odd number of tiles along X and Y
        int layers = 16;           ///< soil particles per column, excluding the bottom BCE layers
        double min_height = 0;     ///< minimum surface elevation in meters
        double max_height = 0;     ///< maximum surface elevation in meters
        double clearance = 1;      ///< vertical space above max_height for solids and displaced soil, in meters
        std::function<double(double, double)> height;  ///< deterministic surface z(x,y) in meters, flat zero by default
    };

    struct Stats {
        size_t shifts = 0;
        size_t generated = 0;         ///< fresh tiles installed after initialization
        size_t restored = 0;          ///< previously evicted tiles restored
        size_t prefetched = 0;        ///< incoming tiles staged ahead of a shift and used
        size_t cached_tiles = 0;
        size_t cached_bytes = 0;      ///< compressed payload in host memory
        size_t uploaded_bytes = 0;    ///< streamed height samples and returning particle states
        size_t downloaded_bytes = 0;  ///< evicted particle states
    };

    /// Create the bed and bottom on an empty CRM system before FSI initialization. Disable free flow and settling.
    /// Surface elevation is sampled only for resident and incoming tiles. Material parameters are uniform.
    ChFsiTerrainWindow(ChFsiFluidSystemSPH& sph, const Config& config, const ChVector3d& center);
    ~ChFsiTerrainWindow();

    /// Call before each coupled step with the rover position. Returns true on a shift.
    /// Move at most one tile per axis per step.
    /// The ChFsiProblemCartesian::ConstructStreamingPatch wrapper calls this automatically.
    bool Synchronize(const ChVector3d& center);

    /// Original particle spacing in meters, before conversion to solver precision.
    double GetSpacing() const;

    /// Number of resident soil particles, excluding boundary markers.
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
