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

/// A fixed square of CRM soil tiles following a rover in world XY. One tile holds the same material particles
/// throughout a run, even when they cross a tile boundary. The GPU holds the window and a transfer strip.
/// Only changed, evicted tiles occupy the lossless host cache. Keep this object alive for the whole drive.
/// Particle dynamics use coordinates relative to the center tile. Pass world coordinates to all public
/// APIs, including the height callback. Use GetParticlePositions for double-precision world output.
/// Keep rigid-body active cylinders enabled throughout the run. Free flow and settling require a static bed.
/// Allow room for the cylinders, two kernel supports and any overhang. Tiles with more than one tile width
/// of overhang cannot be evicted. No lateral walls are added.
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
        size_t generated = 0;      ///< fresh tiles installed after initialization
        size_t restored = 0;       ///< previously evicted tiles restored
        size_t prefetched = 0;     ///< incoming tiles staged ahead of a shift and used
        size_t cached_tiles = 0;
        size_t cached_bytes = 0;   ///< compressed payload in host memory
        size_t uploaded_bytes = 0; ///< streamed height samples and returning particle states
        size_t downloaded_bytes = 0; ///< evicted particle states
    };

    /// Construct on an empty, configured CRM system before FSI initialization. Creates the initial bed and bottom.
    /// Surface elevation is sampled only for resident and incoming tiles. Material parameters are uniform.
    ChFsiTerrainWindow(ChFsiFluidSystemSPH& sph, const Config& config, const ChVector3d& center);
    ~ChFsiTerrainWindow();

    /// Call before each coupled step with the current rover position. Move at most one tile per axis per step. Returns true on a shift.
    /// The ChFsiProblemCartesian::ConstructStreamingPatch wrapper calls this automatically.
    bool Synchronize(const ChVector3d& center);
    Stats GetStats() const;
    ChAABB GetSoilBounds() const;

  private:
    class Impl;
    std::unique_ptr<Impl> m_impl;
};

}  // namespace sph
}  // namespace fsi
}  // namespace chrono

#endif
