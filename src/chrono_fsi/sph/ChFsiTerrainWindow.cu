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

#include "chrono_fsi/sph/ChFsiTerrainWindow.h"

#include <algorithm>
#include <climits>
#include <cmath>
#include <cstddef>
#include <cstdint>
#include <cstring>
#include <limits>
#include <list>
#include <map>
#include <memory>
#include <stdexcept>
#include <utility>
#include <vector>

#include <thrust/binary_search.h>
#include <thrust/copy.h>
#include <thrust/fill.h>
#include <thrust/gather.h>
#include <thrust/iterator/counting_iterator.h>
#include <thrust/sort.h>

#include "chrono/gpu/ChGpuRuntime.h"
#include "chrono_fsi/sph/ChFsiFluidSystemSPH.h"
#include "chrono_fsi/sph/physics/SphBceManager.cuh"
#include "chrono_fsi/sph/physics/SphDataManager.cuh"
#include "chrono_fsi/sph/physics/SphGeneral.cuh"
#include "chrono_fsi/sph/utils/SphTerrainCache.h"

namespace chrono {
namespace fsi {
namespace sph {

namespace {

void Check(gpuError error) {
    if (error != gpuSuccess)
        throw std::runtime_error(gpuGetErrorString(error));
}

// Separate from the solver stream so preparation of the next strip can overlap the current step.
struct TransferStream {
    gpuStream stream;
    TransferStream() {
#if defined(__HIPCC__)
        Check(hipStreamCreateWithFlags(&stream, hipStreamNonBlocking));
#else
        Check(cudaStreamCreateWithFlags(&stream, cudaStreamNonBlocking));
#endif
    }
    TransferStream(const TransferStream&) = delete;
    TransferStream& operator=(const TransferStream&) = delete;
    ~TransferStream() { gpuStreamDestroy(stream); }
};

template <class T>
struct Staging {
    T* host = nullptr;
    T* device = nullptr;
    size_t capacity = 0;
    Staging() = default;
    Staging(const Staging&) = delete;
    Staging& operator=(const Staging&) = delete;

    void Reserve(size_t count) {
        if (count <= capacity)
            return;
        Staging next;
        Check(gpuMalloc(&next.device, count * sizeof(T)));
#if defined(__HIPCC__)
        Check(hipHostMalloc(reinterpret_cast<void**>(&next.host), count * sizeof(T)));
#else
        Check(cudaMallocHost(reinterpret_cast<void**>(&next.host), count * sizeof(T)));
#endif
        std::swap(host, next.host);
        std::swap(device, next.device);
        capacity = count;
    }
    ~Staging() {
        if (device)
            gpuFree(device);
        if (host) {
#if defined(__HIPCC__)
            hipHostFree(host);
#else
            cudaFreeHost(host);
#endif
        }
    }
};

using Tile = SphTerrainCache::Tile;

__host__ __device__ Tile operator-(Tile a, Tile b) {
    return {a.x - b.x, a.y - b.y};
}

// Original marker order is stable across proximity sorts. Tile slots use that order, never sorted indices.
struct State {
    Real4 pos;
    Real3 vel;
    Real4 rho;
    Real3 diag;
    Real3 shear;
    Real3 history;
    Tile frame;  // material tile relative to the window center when pos.xy was recorded
};

// Repeatedly adding and subtracting a pitch in FP32 would perturb resting particles. Keep the last
// physical position and its small integer frame. Only window handoffs access this array.
struct Anchor {
    Real x, y;
    Tile frame;
};

// One vertical datum per material tile. Only the projection onto the solver frame changes.
struct Elevation {
    double datum = 0;
    double low = 0;
    double high = 0;
};

struct Arrays {
    Real4* pos;
    Real3* vel;
    Real4* rho;
    Real3* diag;
    Real3* shear;
    Real3* history;
    Anchor* anchors;
    Real* local_z;
    SphTile* frames;

    // Ownership uses the terrain lattice, which need not align with the one-meter coordinate frames.
    __device__ bool Locate(int i, Tile center, double pitch, double edge, int& x, int& y) const {
        const auto p = pos[i];
        double px = frames ? fma(-double(center.x), pitch, double(frames[i].x)) + p.x : double(p.x);
        double py = frames ? fma(-double(center.y), pitch, double(frames[i].y)) + p.y : double(p.y);
        if (!(px >= -edge && px < edge && py >= -edge && py < edge && isfinite(p.z)))
            return false;
        x = int(floor(px / pitch + 0.5));
        y = int(floor(py / pitch + 0.5));
        return true;
    }

    // Preserve the tile-local value when a handoff is the only source of rounding.
    __device__ Real CaptureZ(int i, Real z, Real offset) const {
        Real previous = local_z[i];
        return z == previous + offset ? previous : z - offset;
    }

    __device__ State Read(int i) const { return {pos[i], vel[i], rho[i], diag[i], shear[i], history[i], {0, 0}}; }
    __device__ void Write(int i, const State& s) {
        pos[i] = s.pos;
        vel[i] = s.vel;
        rho[i] = s.rho;
        diag[i] = s.diag;
        shear[i] = s.shear;
        history[i] = s.history;
    }
};

struct Grid {
    int cells, layers, bottom, columns, soil, wall, total_soil, side;
    Real dx;
    double pitch;

    // Use the unrounded terrain pitch before splitting the world position.
    __host__ __device__ SphTile Place(Real4& p, Tile tile, double datum) const {
        SphTile frame{};
        if (!SphTile::Split(fma(double(tile.x), pitch, double(p.x)), frame.x, p.x) || !SphTile::Split(fma(double(tile.y), pitch, double(p.y)), frame.y, p.y) ||
            !SphTile::Split(datum + p.z, frame.z, p.z))
            p.x = Real(NAN);
        return frame;
    }

    __host__ __device__ Real Coordinate(int cell) const {
        return (Real(cell) + Real(0.5) - Real(0.5) * cells) * dx;
    }

    __host__ __device__ Real Translate(Real value, int tiles) const {
#ifdef CHRONO_SPH_USE_DOUBLE
        return fma(double(tiles * cells), dx, value);
#else
        return fmaf(float(tiles * cells), dx, value);
#endif
    }

    __host__ __device__ Real4 Project(Real4 pos, Anchor anchor, Tile relative) const {
        Tile delta = relative - anchor.frame;
        pos.x = Translate(anchor.x, delta.x);
        pos.y = Translate(anchor.y, delta.y);
        return pos;
    }

    __device__ State Initial(int i, const State* profile, const Real* heights) const {
        int col = i % columns;
        State s = profile[i / columns];
        s.pos.x = Coordinate(col % cells);
        s.pos.y = Coordinate(col / cells);
        s.pos.z += heights[col];
        return s;
    }

    __device__ Anchor Capture(Real4 pos, Anchor previous, Tile relative) const {
        auto projected = Project(pos, previous, relative);
        if (pos.x != projected.x) {
            previous.x = pos.x;
            previous.frame.x = relative.x;
        }
        if (pos.y != projected.y) {
            previous.y = pos.y;
            previous.frame.y = relative.y;
        }
        return previous;
    }
};

// The ring is addressed in original marker order. Rebuild retained soil and bottom positions
// directly in the new frame, without shifting the cached or prefetched states.
__global__ void Rebase(Grid grid, Arrays data, int center_slot, Tile shift, const Real* offsets, const Real* heights) {
    int i = blockIdx.x * blockDim.x + threadIdx.x;
    if (i >= grid.total_soil + grid.side * grid.side * grid.wall)
        return;
    bool soil = i < grid.total_soil;
    int slot = soil ? i / grid.soil : (i - grid.total_soil) / grid.wall;
    int n = grid.side;
    int r = n / 2;
    Tile relative{(slot % n - center_slot % n + n + r) % n - r, (slot / n - center_slot / n + n + r) % n - r};
    Tile next = relative - shift;
    if (abs(next.x) > r || abs(next.y) > r)
        return;
    Real4 pos = data.pos[i];
    Anchor anchor;
    if (soil) {
        anchor = grid.Capture(pos, data.anchors[i], relative);
        data.anchors[i] = anchor;
    } else {
        int col = (i - grid.total_soil) % grid.columns;
        anchor = {grid.Coordinate(col % grid.cells), grid.Coordinate(col / grid.cells), {0, 0}};
    }
    if (data.local_z) {
        Real offset = offsets[slot];
        Real z;
        if (soil) {
            z = data.CaptureZ(i, pos.z, offset);
            data.local_z[i] = z;
        } else {
            int wall = (i - grid.total_soil) % grid.wall;
            int k = grid.layers + wall / grid.columns;
            z = heights[slot * grid.columns + wall % grid.columns] - (Real(k) + Real(0.5)) * grid.dx;
        }
        pos.z = z + offsets[grid.side * grid.side + slot];
    }
    data.pos[i] = grid.Project(pos, anchor, next);
}

__global__ void Generate(Grid grid, const State* profile, const Real* heights, State* incoming) {
    int i = blockIdx.x * blockDim.x + threadIdx.x;
    if (i < grid.soil)
        incoming[i] = grid.Initial(i, profile, heights);
}

__global__ void Pack(Grid grid, Tile relative, int slot, Arrays data, const State* profile, const Real* heights, State* outgoing, unsigned int* flags, Real z_offset) {
    int i = blockIdx.x * blockDim.x + threadIdx.x;
    if (i >= grid.soil)
        return;
    int index = slot * grid.soil + i;
    State s = data.Read(index);
    auto anchor = grid.Capture(s.pos, data.anchors[index], relative);
    s.pos.x = anchor.x;
    s.pos.y = anchor.y;
    s.frame = anchor.frame;
    if (data.local_z)
        s.pos.z = data.CaptureZ(index, s.pos.z, z_offset);
    State initial = grid.Initial(i, profile, heights + slot * grid.columns);
    outgoing[i] = s;
    const auto a = reinterpret_cast<const unsigned char*>(&s);
    const auto b = reinterpret_cast<const unsigned char*>(&initial);
    for (unsigned int j = 0; j < sizeof(State); ++j) {
        if (a[j] != b[j]) {
            // A marker can travel freely inside its material tile. Only the overhang can reach a
            // neighboring active region after eviction. Round outward to a whole particle spacing.
            Real x = fabs(grid.Translate(s.pos.x, -s.frame.x));
            Real y = fabs(grid.Translate(s.pos.y, -s.frame.y));
            Real excess = fmax(x, y) / grid.dx - Real(0.5) * grid.cells;
            unsigned int overhang = (isfinite(x) && isfinite(y) && excess < grid.cells) ? (unsigned int)ceil(fmax(excess, Real(0))) : grid.cells + 1;
            atomicMax(flags, 1u + overhang);
            break;
        }
    }
}

__global__ void Install(Grid grid, Tile relative, int slot, Arrays data, const State* profile, const Real* heights, Real* resident_heights, const State* incoming, Real z_offset) {
    int i = blockIdx.x * blockDim.x + threadIdx.x;
    if (i < grid.columns)
        resident_heights[slot * grid.columns + i] = heights[i];
    if (i >= grid.soil + grid.wall)
        return;
    State s = i < grid.soil ? incoming[i] : grid.Initial(i, profile, heights);
    Anchor anchor{s.pos.x, s.pos.y, s.frame};
    s.pos = grid.Project(s.pos, anchor, relative);
    if (data.local_z) {
        if (i < grid.soil)
            data.local_z[slot * grid.soil + i] = s.pos.z;
        s.pos.z += z_offset;
    }
    if (i < grid.soil) {
        data.anchors[slot * grid.soil + i] = anchor;
        data.Write(slot * grid.soil + i, s);
    } else {
        data.Write(grid.total_soil + slot * grid.wall + (i - grid.soil), s);
    }
}

// Lossless zero suppression. Copy object representations so signed zeros and MCC history survive a round trip.
using Payload = SphTerrainCache::Payload;
constexpr int words = offsetof(State, frame) / sizeof(Real);
static_assert(words == 20 && sizeof(State) == words * sizeof(Real) + sizeof(Tile));

// The 12 spare mask bits hold two signed tile offsets for windows up to 63 tiles across.
// Reserve the all-ones code for larger offsets, which are stored verbatim after the mask.
constexpr uint32_t wide_frame = 0xfff;
uint32_t FrameCode(Tile frame) {
    if (frame.x < -31 || frame.x > 31 || frame.y < -31 || frame.y > 31)
        return wide_frame;
    return uint32_t(frame.x + 31) | (uint32_t(frame.y + 31) << 6);
}

Payload Encode(const State* states, int count) {
    Payload bytes;
    bytes.reserve(count * sizeof(State));
    for (int i = 0; i < count; ++i) {
        auto code = FrameCode(states[i].frame);
        uint32_t mask = code << words;
        auto start = bytes.size();
        bytes.resize(start + sizeof(mask));
        if (code == wide_frame) {
            auto frame = reinterpret_cast<const unsigned char*>(&states[i].frame);
            bytes.insert(bytes.end(), frame, frame + sizeof(Tile));
        }
        auto src = reinterpret_cast<const unsigned char*>(&states[i]);
        for (int j = 0; j < words; ++j) {
            uint64_t bits = 0;
            std::memcpy(&bits, src, sizeof(Real));
            if (bits) {
                mask |= 1u << j;
                bytes.insert(bytes.end(), src, src + sizeof(Real));
            }
            src += sizeof(Real);
        }
        std::memcpy(bytes.data() + start, &mask, sizeof(mask));
    }
    bytes.shrink_to_fit();
    return bytes;
}

void Decode(const Payload& bytes, State* states, int count) {
    auto src = bytes.data();
    const auto end = src + bytes.size();
    auto read = [&](void* dst, size_t size) {
        if (size > size_t(end - src))
            throw std::runtime_error("Truncated CRM tile payload.");
        std::memcpy(dst, src, size);
        src += size;
    };
    std::memset(states, 0, count * sizeof(State));
    for (int i = 0; i < count; ++i) {
        uint32_t mask;
        read(&mask, sizeof(mask));
        auto code = mask >> words;
        if (code == wide_frame) {
            read(&states[i].frame, sizeof(Tile));
        } else {
            states[i].frame = {int(code & 63) - 31, int(code >> 6) - 31};
        }
        auto dst = reinterpret_cast<unsigned char*>(&states[i]);
        for (int j = 0; j < words; ++j) {
            if (mask & (1u << j))
                read(dst + j * sizeof(Real), sizeof(Real));
        }
    }
    if (src != end)
        throw std::runtime_error("Invalid CRM tile payload size.");
}

template <class T>
T* Raw(thrust::device_vector<T>& v) {
    return thrust::raw_pointer_cast(v.data());
}

#include "chrono_fsi/sph/SphTerrainTransfer.cuh"

}  // namespace

class ChFsiTerrainWindow::Impl {
  public:
    Impl(ChFsiFluidSystemSPH& system, const Config& cfg, const ChVector3d& position, const std::vector<ChVector3d>* positions = nullptr, int span = 0)
        : sph(system), config(cfg), cache(cfg.host_cache_bytes, cfg.cache_directory) {
        auto& mgr = *sph.m_data_mgr;
        const auto& p = sph.GetParams();
        int cells = cfg.tile_cells;
        int n = cfg.tiles_per_side;
        int bottom = sph.GetNumBCELayers();
        if (sph.m_is_initialized || !mgr.sphMarkers_H->posRadH.empty() || p.physics_problem != PhysicsProblem::CRM || !(mgr.active_radius > 0))
            throw std::invalid_argument("Configure CRM and a positive active cylinder on an empty SPH system first.");
        if (sph.ActiveDomainsSuspended() || p.use_init_pressure || p.d0 <= 0 || !std::isfinite(p.d0))
            throw std::invalid_argument("Streaming requires positive spacing, enabled active domains and depth-based initialization.");
        if (cells < 1 || n < 3 || n % 2 == 0 || cfg.layers < 1 || bottom < 1 || double(cells) * cells * n * n * (double(cfg.layers) + bottom) > std::numeric_limits<int>::max() ||
            !std::isfinite(cfg.min_height) || !std::isfinite(cfg.max_height) || cfg.max_height < cfg.min_height || cfg.vertical_origin_step < 0 ||
            !std::isfinite(cfg.vertical_origin_step) || cfg.clearance <= 0 || !std::isfinite(cfg.clearance))
            throw std::invalid_argument("Invalid CRM streaming window dimensions.");
        int columns = cells * cells;
        grid = {cells, cfg.layers, bottom, columns, columns * cfg.layers, columns * bottom, n * n * columns * cfg.layers, n, p.d0, cells * sph.m_initial_spacing};
        // A rounded spacing multiplied by a distant tile index would move the entire lattice.
        spacing = sph.m_initial_spacing;
        pitch = grid.pitch;
        int max_tiles = n * n;
        if (positions) {
            if (positions->empty() || cfg.ownership != Ownership::LAZY || span < n || span % 2 == 0 || span > INT_MAX / cells - 2)
                throw std::invalid_argument("Shared CRM requires centers, lazy ownership and an odd search span covering every request.");
            layout.span = span;
            requests.reserve(positions->size());
            for (const auto& pos : *positions)
                requests.push_back(Index(pos));
            pending.resize(requests.size());
            center = SharedOrigin(requests);
            size_t peak = std::min(size_t(span) * span, requests.size() * n * n);
            if (peak > size_t(INT_MAX - 1) / (grid.soil + grid.wall))
                throw std::overflow_error("Shared CRM exceeds the marker index range.");
            max_tiles = int(peak);
            for (const auto& entry : Union(requests))
                slots.push_back(entry.first);
            grid.total_soil = int(slots.size()) * grid.soil;
        } else {
            center = Index(position);
            slots.resize(n * n);
        }
        first = prepared = center;
        int capacity = 2 * n - 1;
        stats.peak_particles = grid.total_soil;
        if (config.ownership == Ownership::MATERIAL) {
            flags.Reserve(capacity);
            staging.Reserve(size_t(capacity) * grid.soil);
            outgoing.resize(size_t(capacity) * grid.soil);
        } else {
            if (config.extra_particles >= size_t(INT_MAX) - size_t(max_tiles) * (grid.soil + grid.wall))
                throw std::overflow_error("CRM spatial capacity exceeds the marker index range.");
            spatial = std::make_unique<SpatialTransfer>(grid, config, max_tiles);
        }
        heights.Reserve(size_t(capacity) * columns);
        strip.reserve(capacity);
        elevations.resize(slots.size());
        next_elevations.resize(slots.size());
        std::vector<Real> initial_z;
        if (cfg.vertical_origin_step > 0) {
            initial_z.resize(grid.total_soil);
            if (!spatial)
                offsets.Reserve(2 * n * n);
        }
        std::vector<Real> levels(slots.size() * columns);
        if (!positions) {
            for (int i = 0; i < n * n; ++i) {
                Tile tile{center.x + i % n - n / 2, center.y + i / n - n / 2};
                slots[Slot(tile)] = tile;
            }
        }
        for (size_t i = 0; i < slots.size(); ++i)
            elevations[i] = Sample(slots[i], levels.data() + i * columns);
        current_z = positions ? elevations.front().datum : elevations[Slot(center)].datum;
        ValidateRelief(elevations, current_z);
        resident_heights.resize(max_tiles * columns);
        thrust::copy(levels.begin(), levels.end(), resident_heights.begin());
        // Use the same pressure initialization as a static bed. Keep one depth profile for all future tiles.
        std::vector<DepthPressurePropertiesCallback> props;
        props.reserve(cfg.layers);
        for (int k = 0; k < cfg.layers; ++k) {
            props.emplace_back(0.0);
            props.back().set(sph, ChVector3d(0, 0, -(k + 0.5) * grid.dx));
        }
        // Build the local search grid before enabling the world-to-window conversion.
        // Adding and then subtracting a distant origin can change which side of a cell face a marker occupies.
        sph.SetComputationalDomain(Domain(), BC_NONE);
        mgr.terrain_origin = Origin(center, current_z);
        soil_bounds = ResidentBounds();
        domain = sph.GetComputationalDomain();
        std::vector<Anchor> initial(grid.total_soil);
        auto& inputs = mgr.sphMarkers_H->initial_positions;
        const bool precise = spatial && sizeof(Real) == sizeof(float);
        if (precise)
            inputs.reserve(size_t(grid.total_soil) + slots.size() * grid.wall);
        for (int pass = 0; pass < 2; ++pass) {
            for (int slot = 0; slot < int(slots.size()); ++slot) {
                Tile relative = slots[slot] - center;
                for (int i = 0; i < (pass ? grid.wall : grid.soil); ++i) {
                    int col = i % columns;
                    int k = i / columns + (pass ? cfg.layers : 0);
                    Real z = levels[slot * columns + col] - (Real(k) + Real(0.5)) * grid.dx;
                    if (precise) {
                        const auto tile = slots[slot];
                        inputs.emplace_back(std::fma(double(tile.x), pitch, double(grid.Coordinate(col % cells))),
                                            std::fma(double(tile.y), pitch, double(grid.Coordinate(col / cells))), elevations[slot].datum + z);
                    }
                    if (cfg.vertical_origin_step > 0) {
                        if (!pass)
                            initial_z[slot * grid.soil + i] = z;
                        z += Real(elevations[slot].datum - current_z);
                    }
                    Anchor anchor{grid.Coordinate(col % cells), grid.Coordinate(col / cells), {0, 0}};
                    Real3 pos = mR3(grid.Translate(anchor.x, relative.x), grid.Translate(anchor.y, relative.y), z);
                    if (pass) {
                        mgr.AddBceMarker(MarkerType::BCE_WALL, pos, mR3(0));
                    } else {
                        initial[slot * grid.soil + i] = anchor;
                        const auto& a = props[k];
                        mgr.AddSphParticle(pos, a.rho0, a.p0, a.mu0, mR3(0), mR3(-a.p0), mR3(0), a.consolidation_pressure);
                    }
                }
            }
        }
        if (spatial) {
            anchors.reserve(spatial->capacity);
            if (!initial_z.empty())
                local_z.reserve(spatial->capacity);
            spatial->Initialize(slots, elevations);
            spatial->UpdateOrder(mgr, slots, layout, center);
        }
        anchors.assign(initial.begin(), initial.end());
        local_z.assign(initial_z.begin(), initial_z.end());
        if (spatial) {
            anchors.resize(spatial->capacity);
            if (!initial_z.empty())
                local_z.resize(spatial->capacity);
        }
        const auto& h = *mgr.sphMarkers_H;
        std::vector<State> column;
        column.reserve(cfg.layers + bottom);
        for (int k = 0; k < cfg.layers + bottom; ++k) {
            int i = k < cfg.layers ? k * columns : grid.total_soil + (k - cfg.layers) * columns;
            State s{h.posRadH[i], h.velMasH[i], h.rhoPresMuH[i], h.tauXxYyZzH[i], h.tauXyXzYzH[i], h.pcEvSvH.empty() ? mR3(0) : h.pcEvSvH[i], {0, 0}};
            s.pos.z = -(Real(k) + Real(0.5)) * grid.dx;
            column.push_back(s);
        }
        profile.assign(column.begin(), column.end());
        mgr.streaming = true;
        mgr.terrain_bytes = GetDeviceBytes();
    }

    ~Impl() { gpuStreamSynchronize(transfer.stream); }

    size_t GetDeviceBytes() const {
        size_t staging_bytes = heights.capacity * sizeof(Real) + flags.capacity * sizeof(unsigned int);
        staging_bytes += spatial ? spatial->Bytes() : staging.capacity * sizeof(State);
        staging_bytes += (local_z.capacity() + offsets.capacity) * sizeof(Real);
        return staging_bytes + (outgoing.capacity() + profile.capacity()) * sizeof(State) + anchors.capacity() * sizeof(Anchor) + resident_heights.capacity() * sizeof(Real);
    }

    Tile Index(const ChVector3d& pos) const {
        auto index = [&](double value) {
            double i = std::floor(value / pitch + 0.5);
            if (!std::isfinite(i) || (std::abs(i) + config.tiles_per_side + 1) * grid.cells >= std::numeric_limits<int>::max())
                throw std::out_of_range("Terrain tile coordinate out of range.");
            return int(i);
        };
        return {index(pos.x()), index(pos.y())};
    }

    int Slot(Tile t) const {
        int n = config.tiles_per_side;
        // Keep sort tie-breaking independent of the absolute starting tile.
        return ((t.y % n - first.y % n + 2 * n) % n) * n + (t.x % n - first.x % n + 2 * n) % n;
    }

    ChAABB Bounds(Tile t, double z = 0) const {
        double half = 0.5 * config.tiles_per_side * pitch;
        return ChAABB(ChVector3d(t.x * pitch - half, t.y * pitch - half, z + config.min_height - grid.layers * double(grid.dx)),
                      ChVector3d(t.x * pitch + half, t.y * pitch + half, z + config.max_height));
    }

    ChVector3d Origin(Tile t, double z) const { return ChVector3d(t.x * pitch, t.y * pitch, z); }

    void ValidateRelief(const std::vector<Elevation>& tiles, double z) const {
        for (const auto& e : tiles) {
            if (e.low - z < config.min_height || e.high - z > config.max_height)
                throw std::out_of_range("Terrain surface outside the vertical window.");
        }
    }

    ChAABB ResidentBounds() const {
        if (requests.empty())
            return Bounds(center, current_z);
        auto box = Bounds(requests.front(), current_z);
        for (auto t : requests)
            box += Bounds(t, current_z);
        return box;
    }

    ChAABB Domain() const {
        auto box = Bounds({0, 0});
        if (!requests.empty()) {
            double half = 0.5 * layout.span * pitch;
            box.min.x() = box.min.y() = -half;
            box.max.x() = box.max.y() = half;
        }
        double guard = (grid.bottom + 1) * double(grid.dx);
        box.min -= ChVector3d(pitch, pitch, guard);
        box.max += ChVector3d(pitch, pitch, config.clearance);
        return box;
    }

    Elevation Sample(Tile t, Real* dst) const {
        Elevation e;
        const double step = config.vertical_origin_step;
        if (step > 0 && config.height) {
            e.datum = std::round(config.height(t.x * pitch, t.y * pitch) / step) * step;
            if (!std::isfinite(e.datum))
                throw std::out_of_range("Invalid terrain datum.");
        }
        for (int i = 0; i < grid.columns; ++i) {
            double x = t.x * pitch + (i % grid.cells + 0.5 - 0.5 * grid.cells) * spacing;
            double y = t.y * pitch + (i / grid.cells + 0.5 - 0.5 * grid.cells) * spacing;
            double z = config.height ? config.height(x, y) : 0;
            if (!std::isfinite(z) || !std::isfinite(Real(z - e.datum)))
                throw std::out_of_range("Invalid terrain sample.");
            e.low = i ? std::min(e.low, z) : z;
            e.high = i ? std::max(e.high, z) : z;
            dst[i] = Real(z - e.datum);
        }
        return e;
    }

    void Prepare(Tile target) {
        if (target.x < center.x - 1 || target.x > center.x + 1 || target.y < center.y - 1 || target.y > center.y + 1)
            throw std::out_of_range("Move the streaming window at most one tile per axis per step.");
        Check(gpuStreamSynchronize(transfer.stream));
        prepared = center;
        staged = true;
        strip.clear();
        // Only the leading edges change. On a diagonal, include the shared corner once.
        Tile shift = target - center;
        int r = grid.side / 2;
        for (int i = -r; i <= r; ++i) {
            if (shift.x)
                strip.push_back({target.x + shift.x * r, target.y + i});
            if (shift.y && (!shift.x || i != shift.x * r))
                strip.push_back({target.x + i, target.y + shift.y * r});
        }
        cache.Prefetch(strip);
        next_elevations = elevations;
        for (size_t j = 0; j < strip.size(); ++j) {
            auto col = j * grid.columns;
            next_elevations[Slot(strip[j])] = Sample(strip[j], heights.host + col);
            size_t size = grid.columns * sizeof(Real);
            Check(gpuMemcpyAsync(heights.device + col, heights.host + col, size, gpuMemcpyHostToDevice, transfer.stream));
            stats.uploaded_bytes += size;
        }
        prepared = target;
        staged = false;
        if (cache.Ready())
            Stage();
    }

    // Submit GPU copies on the simulation thread as soon as the predicted disk reads finish.
    void Stage() {
        if (spatial) {
            spatial->Stage(cache, strip, transfer.stream, stats);
            sph.m_data_mgr->terrain_bytes = GetDeviceBytes();
            staged = true;
            return;
        }
        for (size_t j = 0; j < strip.size(); ++j) {
            auto offset = j * grid.soil;
            if (const auto* payload = cache.Find(strip[j])) {
                Decode(*payload, staging.host + offset, grid.soil);
                size_t size = grid.soil * sizeof(State);
                Check(gpuMemcpyAsync(staging.device + offset, staging.host + offset, size, gpuMemcpyHostToDevice, transfer.stream));
                stats.uploaded_bytes += size;
            } else {
                auto col = j * grid.columns;
                Generate<<<(grid.soil + 255) / 256, 256, 0, transfer.stream>>>(grid, Raw(profile), heights.device + col, staging.device + offset);
                Check(gpuGetLastError());
            }
        }
        staged = true;
    }

    Arrays Markers() {
        auto& d = *sph.m_data_mgr->sphMarkers_D;
        // The solver selects its representation at initialization, after all bodies have been registered.
        if (d.Tiles() && !anchors.empty()) {
            thrust::device_vector<Anchor>().swap(anchors);
            thrust::device_vector<Real>().swap(local_z);
        }
        return {Raw(d.posRadD), Raw(d.velMasD), Raw(d.rhoPresMuD), Raw(d.tauXxYyZzD), Raw(d.tauXyXzYzD), Raw(d.pcEvSvD), Raw(anchors), local_z.empty() ? nullptr : Raw(local_z),
                d.Tiles()};
    }

    void Exchange(Tile target, double available) {
        auto& mgr = *sph.m_data_mgr;
        Arrays arrays = Markers();
        sph.SynchronizeCopyStream();
        bool prefetched = prepared == target;
        if (!prefetched)
            Prepare(target);

        double next_z = next_elevations[Slot(target)].datum;
        ValidateRelief(next_elevations, next_z);
        if (spatial) {
            if (!staged) {
                cache.Wait();
                Stage();
            }
            Check(gpuStreamSynchronize(transfer.stream));
            std::vector<int> outgoing_slots;
            for (auto tile : strip)
                outgoing_slots.push_back(Slot(tile));
            auto evicted = spatial->Exchange(mgr, arrays, Raw(profile), Raw(resident_heights), heights.device, slots, strip, outgoing_slots, next_elevations, center, target,
                                             Slot(center), current_z, next_z, stats, exchange_incomplete);
            Finish(target, next_z, prefetched, std::move(evicted));
            return;
        }
        if (offsets.device) {
            for (size_t j = 0; j < slots.size(); ++j) {
                offsets.host[j] = Real(elevations[j].datum - current_z);
                offsets.host[slots.size() + j] = Real(next_elevations[j].datum - next_z);
            }
            size_t bytes = 2 * slots.size() * sizeof(Real);
            Check(gpuMemcpy(offsets.device, offsets.host, bytes, gpuMemcpyHostToDevice));
            stats.uploaded_bytes += bytes;
        }

        Check(gpuMemset(flags.device, 0, strip.size() * sizeof(unsigned int)));
        for (size_t j = 0; j < strip.size(); ++j) {
            int slot = Slot(strip[j]);
            Pack<<<(grid.soil + 255) / 256, 256>>>(grid, slots[slot] - center, slot, arrays, Raw(profile), Raw(resident_heights), Raw(outgoing) + j * grid.soil, flags.device + j,
                                                   Real(elevations[slot].datum - current_z));
            Check(gpuGetLastError());
        }
        Check(gpuMemcpy(flags.host, flags.device, strip.size() * sizeof(unsigned int), gpuMemcpyDeviceToHost));
        for (size_t j = 0; j < strip.size(); ++j) {
            if (flags.host[j] && (flags.host[j] - 1) * double(grid.dx) > available)
                throw std::runtime_error("Evicted soil would overlap the resident halo. Increase the tile size or window width.");
        }

        if (!staged) {
            cache.Wait();
            Stage();
        }
        // Once uploads finish, reuse their pinned host storage for dirty tiles.
        Check(gpuStreamSynchronize(transfer.stream));
        for (size_t j = 0; j < strip.size(); ++j) {
            if (flags.host[j]) {
                size_t offset = j * grid.soil;
                size_t bytes = grid.soil * sizeof(State);
                Check(gpuMemcpyAsync(staging.host + offset, Raw(outgoing) + offset, bytes, gpuMemcpyDeviceToHost, transfer.stream));
                stats.downloaded_bytes += bytes;
            }
        }
        Check(gpuStreamSynchronize(transfer.stream));

        std::list<SphTerrainCache::Entry> evicted;
        for (size_t j = 0; j < strip.size(); ++j) {
            if (flags.host[j])
                evicted.push_back({slots[Slot(strip[j])], Encode(staging.host + j * grid.soil, grid.soil), flags.host[j] - 1});
        }

        exchange_incomplete = true;
        unsigned int count = grid.total_soil + grid.side * grid.side * grid.wall;
        Rebase<<<(count + 255) / 256, 256>>>(grid, arrays, Slot(center), target - center, offsets.device, Raw(resident_heights));
        Check(gpuGetLastError());
        for (size_t j = 0; j < strip.size(); ++j) {
            Install<<<(grid.soil + grid.wall + 255) / 256, 256>>>(grid, strip[j] - target, Slot(strip[j]), arrays, Raw(profile), heights.device + j * grid.columns,
                                                                  Raw(resident_heights), staging.device + j * grid.soil, Real(next_elevations[Slot(strip[j])].datum - next_z));
            Check(gpuGetLastError());
        }
        Check(gpuStreamSynchronize(0));
        Finish(target, next_z, prefetched, std::move(evicted));
    }

    void Finish(Tile target, double next_z, bool prefetched, std::list<SphTerrainCache::Entry> evicted) {
        auto& mgr = *sph.m_data_mgr;
        size_t restored = cache.Commit(strip, std::move(evicted));
        stats.restored += restored;
        stats.generated += strip.size() - restored;
        if (prefetched)
            stats.prefetched += strip.size();
        if (requests.empty()) {
            for (auto tile : strip)
                slots[Slot(tile)] = tile;
        } else {
            slots.swap(layout.slots);
            requests.swap(pending);
        }

        if (spatial) {
            spatial->UpdateOrder(mgr, slots, layout, target);
            mgr.terrain_bytes = GetDeviceBytes();
        }
        current_z = next_z;
        elevations.swap(next_elevations);
        // Concurrent coupling may already have advanced the bodies past the last exchange.
        mgr.RebaseBodyPositions(Origin(target, current_z));
        sph.m_bce_mgr->UpdateBodyMarkerStateInitial();

        stats.cached_tiles = cache.Size();
        stats.cached_bytes = cache.MemoryBytes();
        stats.disk_tiles = cache.DiskTiles();
        stats.disk_bytes = cache.DiskBytes();
        stats.disk_restores = cache.DiskRestores();
        ++stats.shifts;
        center = prepared = target;
        soil_bounds = ResidentBounds();
        domain = sph.GetComputationalDomain();
        strip.clear();
        sph.m_force_proximity_search = true;
        exchange_incomplete = false;
    }

    double CheckStep() const {
        if (exchange_incomplete)
            throw std::logic_error("Cannot resume an interrupted terrain exchange.");
        if (!sph.m_is_initialized)
            throw std::logic_error("Initialize the FSI system before moving the terrain window.");
        auto& mgr = *sph.m_data_mgr;
        auto& p = sph.GetParams();
        if (mgr.has_ad || mgr.countersH->numFsiNodes1D || mgr.countersH->numFsiNodes2D || mgr.countersH->numFluidMarkers != unsigned(spatial ? spatial->live : grid.total_soil) ||
            mgr.countersH->numBoundaryMarkers != unsigned(grid.wall * slots.size()) || !mgr.active_radius || sph.ActiveDomainsSuspended())
            throw std::logic_error("Streaming requires an isolated CRM bed with rigid active cylinders only.");
        return mgr.active_radius + 2 * p.h_multiplier * p.h;
    }

    bool Step(const ChVector3d& pos) {
        if (!requests.empty())
            throw std::logic_error("Use SynchronizeWindows for a shared CRM bed.");
        double margin = CheckStep();
        if (cache.Ready() && !staged)
            Stage();
        Tile next = Index(pos);
        double available = pitch;
        auto box = Bounds(next);
        for (auto& body : sph.m_bodies) {
            const auto& q = body.fsi_body->body->GetPos();
            double gap = std::min({q.x() - box.min.x(), box.max.x() - q.x(), q.y() - box.min.y(), box.max.y() - q.y()});
            available = std::min(available, gap - margin);
        }
        if (cache.MaxOverhang() * double(grid.dx) > available)
            throw std::out_of_range("Window too small for the wheel footprints, halo and cached soil overhang.");
        if (!(center == next)) {
            Exchange(next, available);
            return true;
        }
        // Start loading at a quarter tile of travel. A turn or reversal can replace this prediction.
        auto lookahead = [&](double x, int i) {
            double offset = x / pitch - i;
            return i + (offset > 0.25) - (offset < -0.25);
        };
        Tile ahead{lookahead(pos.x(), center.x), lookahead(pos.y(), center.y)};
        if (!(ahead == center) && !(ahead == prepared))
            Prepare(ahead);
        return false;
    }

    // Retain the local origin while the entire union fits the search grid.
    Tile SharedOrigin(const std::vector<Tile>& centers) const {
        Tile lo = centers.front(), hi = lo;
        for (auto t : centers) {
            lo.x = std::min(lo.x, t.x);
            lo.y = std::min(lo.y, t.y);
            hi.x = std::max(hi.x, t.x);
            hi.y = std::max(hi.y, t.y);
        }
        int slack = (layout.span - grid.side) / 2;
        auto axis = [slack](int low, int high, int origin) {
            if (int64_t(high) - low > 2 * slack)
                throw std::out_of_range("CRM requests exceed the shared search span.");
            return int64_t(high) - origin <= slack && int64_t(origin) - low <= slack ? origin : low + (high - low) / 2;
        };
        return {axis(lo.x, hi.x, center.x), axis(lo.y, hi.y, center.y)};
    }

    std::map<Tile, int> Union(const std::vector<Tile>& centers) const {
        std::map<Tile, int> requested;
        int r = grid.side / 2;
        for (auto t : centers)
            for (int x = -r; x <= r; ++x)
                for (int y = -r; y <= r; ++y)
                    requested.emplace(Tile{t.x + x, t.y + y}, -1);
        return requested;
    }

    bool StepWindows(const std::vector<ChVector3d>& positions) {
        if (requests.empty() || requests.size() != positions.size())
            throw std::invalid_argument("Supply one center per original CRM request.");
        double margin = CheckStep();
        for (size_t i = 0; i < positions.size(); ++i) {
            pending[i] = Index(positions[i]);
            if (std::abs(int64_t(pending[i].x) - requests[i].x) > 1 || std::abs(int64_t(pending[i].y) - requests[i].y) > 1)
                throw std::out_of_range("Move each CRM window at most one tile per axis per step.");
        }
        // A bounding box alone would also accept bodies in the gap between two windows.
        for (const auto& body : sph.m_bodies) {
            const auto& q = body.fsi_body->body->GetPos();
            bool covered = std::any_of(pending.begin(), pending.end(), [&](Tile t) {
                double d = std::max(std::abs(q.x() - t.x * pitch), std::abs(q.y() - t.y * pitch));
                return d + margin <= 0.5 * grid.side * pitch;
            });
            if (!covered)
                throw std::out_of_range("CRM body and its halo must fit within a requested window.");
        }
        if (pending == requests)
            return false;

        Tile target = SharedOrigin(pending);
        auto desired = Union(pending);
        layout.slot_keys.resize(slots.size());
        std::vector<int> leaving;
        for (int i = 0; i < int(slots.size()); ++i) {
            auto it = desired.find(slots[i]);
            layout.slot_keys[i] = it == desired.end() ? i : spatial->tiles;
            if (it == desired.end())
                leaving.push_back(i);
            else
                it->second = i;
        }
        if (leaving.empty() && desired.size() == slots.size()) {
            pending.swap(requests);
            return false;
        }

        layout.slots.clear();
        layout.source.clear();
        layout.incoming.clear();
        next_elevations.resize(desired.size());
        strip.clear();
        for (const auto& entry : desired) {
            int i = int(layout.slots.size());
            layout.slots.push_back(entry.first);
            if (entry.second < 0) {
                layout.source.push_back(~int(strip.size()));
                layout.incoming.push_back(i);
                strip.push_back(entry.first);
            } else {
                layout.source.push_back(entry.second);
                next_elevations[i] = elevations[entry.second];
            }
        }

        // Only entering tiles read back their cached state. Retained particles never leave the GPU.
        cache.Prefetch(strip);
        heights.Reserve(strip.size() * grid.columns);
        for (size_t i = 0; i < strip.size(); ++i)
            next_elevations[layout.incoming[i]] = Sample(strip[i], heights.host + i * grid.columns);
        double next_z = next_elevations.front().datum;
        ValidateRelief(next_elevations, next_z);
        cache.Wait();
        sph.SynchronizeCopyStream();
        auto& mgr = *sph.m_data_mgr;
        Arrays arrays = Markers();
        size_t bytes = strip.size() * grid.columns * sizeof(Real);
        if (bytes)
            Check(gpuMemcpy(heights.device, heights.host, bytes, gpuMemcpyHostToDevice));
        stats.uploaded_bytes += bytes;
        spatial->Stage(cache, strip, 0, stats);
        auto evicted = spatial->Exchange(mgr, arrays, Raw(profile), Raw(resident_heights), heights.device, slots, strip, leaving, next_elevations,
                                         center, target, 0, current_z, next_z, stats, exchange_incomplete, &layout);
        Finish(target, next_z, false, std::move(evicted));
        return true;
    }

    ChFsiFluidSystemSPH& sph;
    Config config;
    Grid grid;
    double spacing, pitch;
    ChAABB soil_bounds, domain;
    bool exchange_incomplete = false;
    Tile first, center{}, prepared;
    SharedLayout layout{};
    std::vector<Tile> requests, pending;
    Stats stats;
    std::vector<Tile> slots, strip;
    std::vector<Elevation> elevations, next_elevations;
    double current_z = 0;
    Staging<Real> offsets;
    thrust::device_vector<Real> local_z;
    std::unique_ptr<SpatialTransfer> spatial;
    SphTerrainCache cache;
    bool staged = true;
    thrust::device_vector<Real> resident_heights;
    thrust::device_vector<State> profile;
    thrust::device_vector<Anchor> anchors;
    TransferStream transfer;
    Staging<State> staging;
    thrust::device_vector<State> outgoing;
    Staging<Real> heights;
    Staging<unsigned int> flags;
};

ChFsiTerrainWindow::ChFsiTerrainWindow(ChFsiFluidSystemSPH& sph, const Config& config, const ChVector3d& center)
    : m_impl(std::make_unique<Impl>(sph, config, center)) {}

ChFsiTerrainWindow::ChFsiTerrainWindow(ChFsiFluidSystemSPH& sph, const Config& config, const std::vector<ChVector3d>& centers, int domain_tiles)
    : m_impl(std::make_unique<Impl>(sph, config, VNULL, &centers, domain_tiles)) {}

bool ChFsiTerrainWindow::SynchronizeWindows(const std::vector<ChVector3d>& centers) {
    return m_impl->StepWindows(centers);
}

ChFsiTerrainWindow::~ChFsiTerrainWindow() = default;

bool ChFsiTerrainWindow::Synchronize(const ChVector3d& center) {
    return m_impl->Step(center);
}

ChFsiTerrainWindow::Stats ChFsiTerrainWindow::GetStats() const {
    return m_impl->stats;
}

double ChFsiTerrainWindow::GetSpacing() const {
    return m_impl->spacing;
}

size_t ChFsiTerrainWindow::GetNumResidentTiles() const {
    return m_impl->slots.size();
}

size_t ChFsiTerrainWindow::GetNumSPHParticles() const {
    return m_impl->spatial ? m_impl->spatial->live : m_impl->grid.total_soil;
}

size_t ChFsiTerrainWindow::GetNumBoundaryBCEMarkers() const {
    return m_impl->slots.size() * m_impl->grid.wall;
}

const ChAABB& ChFsiTerrainWindow::GetSoilBounds() const {
    return m_impl->soil_bounds;
}

const ChAABB& ChFsiTerrainWindow::GetComputationalDomain() const {
    return m_impl->domain;
}

}  // namespace sph
}  // namespace fsi
}  // namespace chrono
