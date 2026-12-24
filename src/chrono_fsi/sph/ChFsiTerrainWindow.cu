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
#include <cmath>
#include <cstddef>
#include <cstdint>
#include <cstring>
#include <limits>
#include <map>
#include <set>
#include <stdexcept>
#include <utility>
#include <vector>

#include "chrono/gpu/ChGpuRuntime.h"
#include "chrono_fsi/sph/ChFsiFluidSystemSPH.h"
#include "chrono_fsi/sph/physics/SphBceManager.cuh"
#include "chrono_fsi/sph/physics/SphDataManager.cuh"
#include "chrono_fsi/sph/utils/SphUtilsTypeConvert.cuh"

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
    Staging() = default;
    Staging(const Staging&) = delete;
    Staging& operator=(const Staging&) = delete;

    void Allocate(size_t count) {
        Check(gpuMalloc(&device, count * sizeof(T)));
#if defined(__HIPCC__)
        Check(hipHostMalloc(reinterpret_cast<void**>(&host), count * sizeof(T)));
#else
        Check(cudaMallocHost(reinterpret_cast<void**>(&host), count * sizeof(T)));
#endif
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

struct Tile {
    int x, y;
    __host__ __device__ Tile operator-(Tile b) const { return {x - b.x, y - b.y}; }
    bool operator==(Tile b) const { return x == b.x && y == b.y; }
    bool operator<(Tile b) const { return x == b.x ? y < b.y : x < b.x; }
};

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

struct Arrays {
    Real4* pos;
    Real3* vel;
    Real4* rho;
    Real3* diag;
    Real3* shear;
    Real3* history;
    Anchor* anchors;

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
__global__ void Rebase(Grid grid, Arrays data, int center_slot, Tile shift) {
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
    data.pos[i] = grid.Project(pos, anchor, next);
}

__global__ void Generate(Grid grid, const State* profile, const Real* heights, State* incoming) {
    int i = blockIdx.x * blockDim.x + threadIdx.x;
    if (i < grid.soil)
        incoming[i] = grid.Initial(i, profile, heights);
}

__global__ void Pack(Grid grid, Tile relative, int slot, Arrays data, const State* profile, const Real* heights, State* outgoing, unsigned int* flags) {
    int i = blockIdx.x * blockDim.x + threadIdx.x;
    if (i >= grid.soil)
        return;
    int index = slot * grid.soil + i;
    State s = data.Read(index);
    auto anchor = grid.Capture(s.pos, data.anchors[index], relative);
    s.pos.x = anchor.x;
    s.pos.y = anchor.y;
    s.frame = anchor.frame;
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

__global__ void Install(Grid grid, Tile relative, int slot, Arrays data, const State* profile, const Real* heights, Real* resident_heights, const State* incoming) {
    int i = blockIdx.x * blockDim.x + threadIdx.x;
    if (i < grid.columns)
        resident_heights[slot * grid.columns + i] = heights[i];
    if (i >= grid.soil + grid.wall)
        return;
    State s = i < grid.soil ? incoming[i] : grid.Initial(i, profile, heights);
    Anchor anchor{s.pos.x, s.pos.y, s.frame};
    s.pos = grid.Project(s.pos, anchor, relative);
    if (i < grid.soil) {
        data.anchors[slot * grid.soil + i] = anchor;
        data.Write(slot * grid.soil + i, s);
    } else {
        data.Write(grid.total_soil + slot * grid.wall + (i - grid.soil), s);
    }
}

// Lossless zero suppression. Copy object representations so signed zeros and MCC history survive a round trip.
using Payload = std::vector<unsigned char>;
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
    std::memset(states, 0, count * sizeof(State));
    for (int i = 0; i < count; ++i) {
        uint32_t mask;
        std::memcpy(&mask, src, sizeof(mask));
        src += sizeof(mask);
        auto code = mask >> words;
        if (code == wide_frame) {
            std::memcpy(&states[i].frame, src, sizeof(Tile));
            src += sizeof(Tile);
        } else {
            states[i].frame = {int(code & 63) - 31, int(code >> 6) - 31};
        }
        auto dst = reinterpret_cast<unsigned char*>(&states[i]);
        for (int j = 0; j < words; ++j) {
            if (mask & (1u << j)) {
                std::memcpy(dst + j * sizeof(Real), src, sizeof(Real));
                src += sizeof(Real);
            }
        }
    }
}

template <class T>
T* Raw(thrust::device_vector<T>& v) {
    return thrust::raw_pointer_cast(v.data());
}

}  // namespace

class ChFsiTerrainWindow::Impl {
  public:
    Impl(ChFsiFluidSystemSPH& system, const Config& cfg, const ChVector3d& position) : sph(system), config(cfg) {
        auto& mgr = *sph.m_data_mgr;
        const auto& p = sph.GetParams();
        int cells = cfg.tile_cells;
        int n = cfg.tiles_per_side;
        int bottom = sph.GetNumBCELayers();
        if (sph.m_is_initialized || !mgr.sphMarkers_H->posRadH.empty() || p.physics_problem != PhysicsProblem::CRM || !(mgr.active_radius > 0))
            throw std::invalid_argument("Configure CRM and a positive active cylinder on an empty SPH system first.");
        if (sph.ActiveDomainsSuspended() || p.use_init_pressure || p.d0 <= 0 || !std::isfinite(p.d0))
            throw std::invalid_argument("Streaming requires positive spacing, enabled active domains and depth-based initialization.");
        if (cells < 1 || n < 3 || n % 2 == 0 || cfg.layers < 1 || bottom < 1 ||
            double(cells) * cells * n * n * (double(cfg.layers) + bottom) > std::numeric_limits<int>::max() ||
            !std::isfinite(cfg.min_height) || !std::isfinite(cfg.max_height) || cfg.max_height < cfg.min_height ||
            cfg.clearance <= 0 || !std::isfinite(cfg.clearance))
            throw std::invalid_argument("Invalid CRM streaming window dimensions.");
        int columns = cells * cells;
        grid = {cells, cfg.layers, bottom, columns, columns * cfg.layers, columns * bottom, n * n * columns * cfg.layers, n, p.d0};
        // A rounded spacing multiplied by a distant tile index would move the entire lattice.
        spacing = sph.m_initial_spacing;
        pitch = cells * spacing;
        first = center = prepared = Index(position);
        int capacity = 2 * n - 1;
        staging.Allocate(size_t(capacity) * grid.soil);
        outgoing.resize(size_t(capacity) * grid.soil);
        heights.Allocate(size_t(capacity) * columns);
        flags.Allocate(capacity);
        strip.reserve(capacity);
        slots.resize(n * n);
        std::vector<Real> levels(n * n * columns);
        for (int i = 0; i < n * n; ++i) {
            Tile tile{center.x + i % n - n / 2, center.y + i / n - n / 2};
            int slot = Slot(tile);
            slots[slot] = tile;
            Sample(tile, levels.data() + slot * columns);
        }
        resident_heights.assign(levels.begin(), levels.end());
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
        mgr.terrain_origin = Origin(center);
        soil_bounds = Bounds(center);
        domain = sph.GetComputationalDomain();
        std::vector<Anchor> initial(grid.total_soil);
        for (int pass = 0; pass < 2; ++pass) {
            for (int slot = 0; slot < n * n; ++slot) {
                Tile relative = slots[slot] - center;
                for (int i = 0; i < (pass ? grid.wall : grid.soil); ++i) {
                    int col = i % columns;
                    int k = i / columns + (pass ? cfg.layers : 0);
                    Real z = levels[slot * columns + col] - (Real(k) + Real(0.5)) * grid.dx;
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
        anchors.assign(initial.begin(), initial.end());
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
        size_t capacity = 2 * grid.side - 1;
        size_t staging_bytes = capacity * (grid.soil * sizeof(State) + grid.columns * sizeof(Real) + sizeof(unsigned int));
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

    ChAABB Bounds(Tile t) const {
        double half = 0.5 * config.tiles_per_side * pitch;
        return ChAABB(ChVector3d(t.x * pitch - half, t.y * pitch - half, config.min_height - grid.layers * double(grid.dx)),
                      ChVector3d(t.x * pitch + half, t.y * pitch + half, config.max_height));
    }

    ChVector3d Origin(Tile t) const { return ChVector3d(t.x * pitch, t.y * pitch, 0); }

    ChAABB Domain() const {
        auto box = Bounds({0, 0});
        double guard = (grid.bottom + 1) * double(grid.dx);
        box.min -= ChVector3d(pitch, pitch, guard);
        box.max += ChVector3d(pitch, pitch, config.clearance);
        return box;
    }

    void Sample(Tile t, Real* dst) const {
        for (int i = 0; i < grid.columns; ++i) {
            double x = t.x * pitch + (i % grid.cells + 0.5 - 0.5 * grid.cells) * spacing;
            double y = t.y * pitch + (i / grid.cells + 0.5 - 0.5 * grid.cells) * spacing;
            double z = config.height ? config.height(x, y) : 0;
            if (!std::isfinite(z) || z < config.min_height || z > config.max_height)
                throw std::out_of_range("Terrain surface outside declared elevation range.");
            dst[i] = Real(z);
        }
    }

    void Prepare(Tile target) {
        if (target.x < center.x - 1 || target.x > center.x + 1 || target.y < center.y - 1 || target.y > center.y + 1)
            throw std::out_of_range("Move the streaming window at most one tile per axis per step.");
        Check(gpuStreamSynchronize(transfer.stream));
        prepared = center;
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
        for (size_t j = 0; j < strip.size(); ++j) {
            auto col = j * grid.columns;
            auto offset = j * grid.soil;
            Sample(strip[j], heights.host + col);
            size_t size = grid.columns * sizeof(Real);
            Check(gpuMemcpyAsync(heights.device + col, heights.host + col, size, gpuMemcpyHostToDevice, transfer.stream));
            stats.uploaded_bytes += size;
            auto found = cache.find(strip[j]);
            if (found != cache.end()) {
                Decode(found->second.first, staging.host + offset, grid.soil);
                size = grid.soil * sizeof(State);
                Check(gpuMemcpyAsync(staging.device + offset, staging.host + offset, size, gpuMemcpyHostToDevice, transfer.stream));
                stats.uploaded_bytes += size;
            } else {
                Generate<<<(grid.soil + 255) / 256, 256, 0, transfer.stream>>>(grid, Raw(profile), heights.device + col, staging.device + offset);
                Check(gpuGetLastError());
            }
        }
        prepared = target;
    }

    void Exchange(Tile target, double available) {
        auto& mgr = *sph.m_data_mgr;
        auto& d = *mgr.sphMarkers_D;
        Arrays arrays{Raw(d.posRadD), Raw(d.velMasD), Raw(d.rhoPresMuD), Raw(d.tauXxYyZzD), Raw(d.tauXyXzYzD), Raw(d.pcEvSvD), Raw(anchors)};
        sph.SynchronizeCopyStream();
        bool prefetched = prepared == target;
        if (!prefetched)
            Prepare(target);

        Check(gpuMemset(flags.device, 0, strip.size() * sizeof(unsigned int)));
        for (size_t j = 0; j < strip.size(); ++j) {
            int slot = Slot(strip[j]);
            Pack<<<(grid.soil + 255) / 256, 256>>>(grid, slots[slot] - center, slot, arrays, Raw(profile), Raw(resident_heights),
                                                   Raw(outgoing) + j * grid.soil, flags.device + j);
            Check(gpuGetLastError());
        }
        Check(gpuMemcpy(flags.host, flags.device, strip.size() * sizeof(unsigned int), gpuMemcpyDeviceToHost));
        for (size_t j = 0; j < strip.size(); ++j) {
            if (flags.host[j] && (flags.host[j] - 1) * double(grid.dx) > available)
                throw std::runtime_error("Evicted soil would overlap the resident halo. Increase the tile size or window width.");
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

        // Allocate cache entries before overwriting any resident state.
        decltype(cache) evicted;
        decltype(overhangs) evicted_overhangs;
        size_t added_bytes = 0;
        for (size_t j = 0; j < strip.size(); ++j) {
            if (!flags.host[j])
                continue;
            auto payload = Encode(staging.host + j * grid.soil, grid.soil);
            added_bytes += payload.size();
            unsigned int overhang = flags.host[j] - 1;
            evicted_overhangs.insert(overhang);
            evicted.emplace(slots[Slot(strip[j])], std::make_pair(std::move(payload), overhang));
        }

        exchange_incomplete = true;
        unsigned int count = grid.total_soil + grid.side * grid.side * grid.wall;
        Rebase<<<(count + 255) / 256, 256>>>(grid, arrays, Slot(center), target - center);
        Check(gpuGetLastError());
        for (size_t j = 0; j < strip.size(); ++j) {
            Install<<<(grid.soil + grid.wall + 255) / 256, 256>>>(grid, strip[j] - target, Slot(strip[j]), arrays, Raw(profile), heights.device + j * grid.columns,
                                                               Raw(resident_heights), staging.device + j * grid.soil);
            Check(gpuGetLastError());
        }
        Check(gpuStreamSynchronize(0));
        cache.merge(evicted);
        overhangs.merge(evicted_overhangs);
        stats.cached_bytes += added_bytes;
        if (prefetched)
            stats.prefetched += strip.size();
        for (size_t j = 0; j < strip.size(); ++j) {
            int slot = Slot(strip[j]);
            auto it = cache.find(strip[j]);
            if (it == cache.end()) {
                ++stats.generated;
            } else {
                stats.cached_bytes -= it->second.first.size();
                overhangs.erase(overhangs.find(it->second.second));
                cache.erase(it);
                ++stats.restored;
            }
            slots[slot] = strip[j];
        }
        // Parallel coupling uses the already-loaded rigid markers before the next state exchange.
        mgr.terrain_origin = Origin(target);
        auto& pos = mgr.fsiBodyState_H->pos;
        for (size_t i = 0; i < sph.m_bodies.size(); ++i)
            pos[i] = ToReal3(sph.m_bodies[i].fsi_body->body->GetPos() - mgr.terrain_origin);
        thrust::copy(pos.begin(), pos.end(), mgr.fsiBodyState_D->pos.begin());
        sph.m_bce_mgr->UpdateBodyMarkerStateInitial();

        stats.cached_tiles = cache.size();
        ++stats.shifts;
        center = prepared = target;
        soil_bounds = Bounds(center);
        domain = sph.GetComputationalDomain();
        strip.clear();
        sph.m_force_proximity_search = true;
        exchange_incomplete = false;
    }

    bool Step(const ChVector3d& pos) {
        if (exchange_incomplete)
            throw std::logic_error("Cannot resume an interrupted terrain exchange.");
        if (!sph.m_is_initialized)
            throw std::logic_error("Initialize the FSI system before moving the terrain window.");
        auto& mgr = *sph.m_data_mgr;
        auto& p = sph.GetParams();
        if (mgr.has_ad || mgr.countersH->numFsiNodes1D || mgr.countersH->numFsiNodes2D || mgr.countersH->numFluidMarkers != unsigned(grid.total_soil) ||
            mgr.countersH->numBoundaryMarkers != unsigned(grid.wall * slots.size()) || !mgr.active_radius || sph.ActiveDomainsSuspended())
            throw std::logic_error("Streaming requires an isolated CRM bed with rigid active cylinders only.");
        Tile next = Index(pos);
        double margin = mgr.active_radius + 2 * p.h_multiplier * p.h;
        double available = pitch;
        auto box = Bounds(next);
        for (auto& body : sph.m_bodies) {
            const auto& q = body.fsi_body->body->GetPos();
            double gap = std::min({q.x() - box.min.x(), box.max.x() - q.x(), q.y() - box.min.y(), box.max.y() - q.y()});
            available = std::min(available, gap - margin);
        }
        // The largest cached overhang bounds every nonresident marker. No scan of the host map is needed.
        if (available < 0 || (!overhangs.empty() && *overhangs.rbegin() * double(grid.dx) > available))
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

    ChFsiFluidSystemSPH& sph;
    Config config;
    Grid grid;
    double spacing, pitch;
    ChAABB soil_bounds, domain;
    bool exchange_incomplete = false;
    Tile first, center, prepared;
    Stats stats;
    std::vector<Tile> slots, strip;
    std::map<Tile, std::pair<Payload, unsigned int>> cache;
    std::multiset<unsigned int> overhangs;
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

size_t ChFsiTerrainWindow::GetNumSPHParticles() const {
    return m_impl->grid.total_soil;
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
