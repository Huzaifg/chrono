// =============================================================================
// PROJECT CHRONO - http://projectchrono.org
//
// Copyright (c) 2026 projectchrono.org
// All rights reserved.
//
// Use of this source code is governed by a BSD-style license that can be found
// in the LICENSE file at the top level of the distribution and at
// http://projectchrono.org/license-chrono.txt.
// =============================================================================

#ifndef CH_SPH_TILE_COORDINATES_H
#define CH_SPH_TILE_COORDINATES_H

#include <cmath>

#if defined(__CUDACC__) || defined(__HIPCC__)
    #define CH_SPH_TILE_HD __host__ __device__
#else
    #define CH_SPH_TILE_HD
#endif

namespace chrono {
namespace fsi {
namespace sph {

// One-meter coordinate frames are independent of terrain ownership and source IDs.
// Each axis is an integer origin plus an offset in [-0.5, 0.5) m.
struct SphTile {
    int x, y, z;

    // Leave room for a signed difference between any two valid origins.
    static constexpr int limit = (1 << 30) - 1;

    template <class T>
    CH_SPH_TILE_HD static bool Normalize(int& tile, T& offset) {
        if (offset >= T(-0.5) && offset < T(0.5))
            return true;
        double shift = floor(double(offset) + 0.5);
        double next = double(tile) + shift;
        if (!(next >= -limit && next <= limit))
            return false;
        tile = int(next);
        offset = T(double(offset) - shift);
        return true;
    }

    template <class V>
    CH_SPH_TILE_HD bool Normalize(V& pos) {
        return Normalize(x, pos.x) && Normalize(y, pos.y) && Normalize(z, pos.z);
    }

    // Split the double input before narrowing. Rounding to float can land on the upper face.
    template <class T>
    CH_SPH_TILE_HD static bool Split(double value, int& tile, T& offset) {
        tile = 0;
        if (!Normalize(tile, value))
            return false;
        offset = T(value);
        return Normalize(tile, offset);
    }

    template <class V>
    CH_SPH_TILE_HD V Difference(const V& a, const SphTile& other, const V& b) const {
        return V{(x - other.x) + (a.x - b.x), (y - other.y) + (a.y - b.y), (z - other.z) + (a.z - b.z)};
    }

    // Only the grid rebuild needs the absolute cell index.
    template <class T>
    CH_SPH_TILE_HD static int Cell(int tile, T offset, double origin, T width) {
        return int(floor((double(tile) - double(origin) + double(offset)) / double(width)));
    }
};

// The search domain moves independently of the particle and body frames.
struct SphGridOrigin {
    double x, y, z;
};

}  // namespace sph
}  // namespace fsi
}  // namespace chrono

#undef CH_SPH_TILE_HD
#endif
