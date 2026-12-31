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
// Spatial handoff kernels and storage, private to ChFsiTerrainWindow.cu.
// =============================================================================

using Window = ChFsiTerrainWindow;

// The original lattice address never changes. The spatial owner is derived only at a shift.
struct Source {
    double datum;
    Tile tile;
    int ordinal;
    int frame_z = 0;  // position frame of a cached particle, independent of its lattice address
};

__global__ void InitializeSources(Source* sources, int live, int soil, const Tile* slots, const double* datums) {
    int i = blockIdx.x * blockDim.x + threadIdx.x;
    if (i < live) {
        int slot = i / soil;
        sources[i] = {datums[slot], slots[slot], i % soil};
    }
}

// Shared slots follow Tile::operator< (x, then y). The slot index is also the canonical tile rank.
struct ResidentTiles {
    const Tile* slots;
    int count;

    __device__ int Find(int64_t x, int64_t y) const {
        int lo = 0;
        int hi = count;
        while (lo < hi) {
            int mid = lo + (hi - lo) / 2;
            Tile t = slots[mid];
            if (t.x == x && t.y == y)
                return mid;
            if (t.x < x || (t.x == x && t.y < y))
                lo = mid + 1;
            else
                hi = mid;
        }
        return -1;
    }
};

// A single window is a complete square, even when the physical slots wrap.
__host__ __device__ int SquareRank(Tile tile, Tile center, int side) {
    int64_t x = int64_t(tile.x) - center.x + side / 2;
    int64_t y = int64_t(tile.y) - center.y + side / 2;
    return x >= 0 && y >= 0 && x < side && y < side ? int(x * side + y) : -1;
}

__global__ void DirectOrder(int n, const Source* sources, int soil, Tile center, int side, ResidentTiles shared, uint* order, int* missing) {
    int i = blockIdx.x * blockDim.x + threadIdx.x;
    if (i >= n)
        return;
    const auto& src = sources[i];
    int tile = shared.slots ? shared.Find(src.tile.x, src.tile.y) : SquareRank(src.tile, center, side);
    if (tile < 0 || uint(src.ordinal) >= uint(soil)) {
        atomicExch(missing, 1);
        return;
    }
    int j = tile * soil + src.ordinal;
    order[j] = i;
}

__global__ void SourceOrdinals(int n, const Source* sources, int* ordinal, int* permutation) {
    int i = blockIdx.x * blockDim.x + threadIdx.x;
    if (i < n) {
        ordinal[i] = sources[i].ordinal;
        permutation[i] = i;
    }
}

// Bias signed coordinates so the unsigned key sorts by (x, y).
__global__ void SourceTiles(int n, const Source* sources, const int* permutation, uint64_t* tiles) {
    int i = blockIdx.x * blockDim.x + threadIdx.x;
    if (i < n) {
        auto t = sources[permutation[i]].tile;
        tiles[i] = (uint64_t(uint(t.x) ^ 0x80000000u) << 32) | (uint(t.y) ^ 0x80000000u);
    }
}

__global__ void FloorOrder(int n, int wall, const int* slots, uint* order, int soil) {
    int i = blockIdx.x * blockDim.x + threadIdx.x;
    if (i < n)
        order[soil + i] = soil + (slots ? slots[i / wall] * wall + i % wall : i);
}

struct Parcel {
    State state;
    Source source;
};

// A parcel uses the existing frame fields to preserve offsets bit for bit across evictions.
__device__ void PlaceParcel(Parcel& p, const Grid& grid) {
    auto frame = grid.Place(p.state.pos, p.source.tile, p.source.datum);
    p.state.frame = {frame.x, frame.y};
    p.source.frame_z = frame.z;
}

struct Bed {
    Grid grid;
    Arrays markers;
    Source* sources;
    Tile center;
    double datum;

    __device__ Parcel Read(int i) const {
        Parcel p{markers.Read(i), sources[i]};
        auto& s = p.state;
        if (markers.frames) {
            auto frame = markers.frames[i];
            s.frame = {frame.x, frame.y};
            p.source.frame_z = frame.z;
            return p;
        }
        Anchor a = grid.Capture(s.pos, markers.anchors[i], p.source.tile - center);
        s.pos.x = a.x;
        s.pos.y = a.y;
        s.frame = a.frame;
        if (markers.local_z) {
            Real z = markers.local_z[i];
            if (s.pos.z == z + Real(p.source.datum - datum))
                s.pos.z = z;
            else
                p.source.datum = datum;
        }
        return p;
    }

    __device__ Real4 Project(int i, const Parcel& p) const {
        const auto& s = p.state;
        sources[i] = p.source;
        if (markers.frames) {
            markers.frames[i] = {s.frame.x, s.frame.y, p.source.frame_z};
            return s.pos;
        }
        Anchor a{s.pos.x, s.pos.y, s.frame};
        markers.anchors[i] = a;
        auto pos = grid.Project(s.pos, a, p.source.tile - center);
        if (markers.local_z) {
            markers.local_z[i] = s.pos.z;
            pos.z += Real(p.source.datum - datum);
        }
        return pos;
    }

    __device__ void Write(int i, Parcel p) {
        p.state.pos = Project(i, p);
        markers.Write(i, p.state);
    }
};

// Compact the resident heights in the same order as the new tile list.
__global__ void GatherLevels(int n, int columns, const int* source, const Real* old, const Real* incoming, Real* next) {
    int i = blockIdx.x * blockDim.x + threadIdx.x;
    if (i < n) {
        int s = source[i / columns];
        next[i] = s < 0 ? incoming[(~s) * columns + i % columns] : old[s * columns + i % columns];
    }
}

// Old tile -> its outgoing slot, the retained sentinel, or an uncovered cell.
__global__ void ClassifyUnion(Arrays data, int live, Tile center, int span, double pitch, ResidentTiles resident, const int* slot_keys, int* keys, int invalid) {
    int i = blockIdx.x * blockDim.x + threadIdx.x;
    if (i >= live)
        return;
    int key = invalid;
    int x, y;
    if (data.Locate(i, center, pitch, 0.5 * span * pitch, x, y)) {
        int slot = resident.Find(int64_t(center.x) + x, int64_t(center.y) + y);
        if (slot >= 0)
            key = slot_keys[slot];
    }
    keys[i] = key;
}

struct SharedLayout {
    int span;
    std::vector<int> slot_keys;  // outgoing slot or retained sentinel for each old tile
    std::vector<int> source;     // old slot or bitwise complement of incoming index
    std::vector<Tile> slots;
    std::vector<int> incoming;
};

struct Selected {
    int skip;
    __host__ __device__ bool operator()(int key) const { return key != skip; }
};

struct Modified {
    __host__ __device__ bool operator()(int code) const { return code < 0; }
};

struct Retained {
    int skip;
    __host__ __device__ bool operator()(int key) const { return key == skip; }
};

// Use half-open tiles in the local frame. Never round a distant world position to Real.
__global__ void Classify(Arrays data, int live, Tile center, int side, double pitch, int center_slot, Tile shift, int* keys) {
    int i = blockIdx.x * blockDim.x + threadIdx.x;
    if (i >= live)
        return;
    int r = side / 2;
    int x, y;
    if (!data.Locate(i, center, pitch, (r + 0.5) * pitch, x, y) || abs(x) > r || abs(y) > r) {
        keys[i] = side * side + 1;
        return;
    }
    if (abs(x - shift.x) <= r && abs(y - shift.y) <= r) {
        keys[i] = side * side;
        return;
    }
    keys[i] = (center_slot % side + x + side) % side + side * ((center_slot / side + y + side) % side);
}

__device__ bool Pristine(const Parcel& p, Tile tile, double datum, const Bed& bed, const State* profile, const Real* levels) {
    if (p.source.tile.x != tile.x || p.source.tile.y != tile.y || p.source.datum != datum)
        return false;
    Parcel native{bed.grid.Initial(p.source.ordinal, profile, levels), {datum, tile, p.source.ordinal}};
    if (bed.markers.frames) {
        PlaceParcel(native, bed.grid);
        if (native.source.frame_z != p.source.frame_z)
            return false;
    }
    const auto& initial = native.state;
    const auto* a = reinterpret_cast<const unsigned char*>(&p.state);
    const auto* b = reinterpret_cast<const unsigned char*>(&initial);
    for (int l = 0; l < int(sizeof(State)); ++l)
        if (a[l] != b[l])
            return false;
    return true;
}

// A nonnegative ordinal can be regenerated. Store only changed particles and immigrants.
__global__ void SaveSpatial(Bed old,
                            int count,
                            int* sorted,
                            const int* order,
                            const State* profile,
                            const Real* levels,
                            unsigned int* changed,
                            const Tile* tiles,
                            const double* datums) {
    int j = blockIdx.x * blockDim.x + threadIdx.x;
    if (j >= count)
        return;
    int slot = sorted[j];
    auto p = old.Read(order[j]);
    bool initial = Pristine(p, tiles[slot], datums[slot], old, profile, levels + slot * old.grid.columns);
    // Reuse the consumed sort key. A negative value encodes the original solver index.
    sorted[j] = initial ? p.source.ordinal : ~order[j];
    if (!initial)
        atomicAdd(changed + slot, 1u);
}

__global__ void MarkNative(int n, const int* ordinal, int* present) {
    int i = blockIdx.x * blockDim.x + threadIdx.x;
    if (i < n && ordinal[i] >= 0)
        present[ordinal[i]] = 1;
}

__global__ void GatherChanges(Bed old, int count, bool sparse, const int* indices, const int* codes, Parcel* out) {
    int i = blockIdx.x * blockDim.x + threadIdx.x;
    if (i >= count)
        return;
    out[i] = old.Read(sparse ? ~codes[indices[i]] : indices[i]);
}

struct Patch {
    int native;
    int changed;

    __host__ __device__ int Count() const { return native + changed; }
    __host__ __device__ int Missing(int soil) const { return native ? soil - native : 0; }
};

// Find the ith surviving lattice site without a full tile-sized lookup table.
__device__ int LatticeIndex(int i, const int* missing, int n) {
    int lo = 0;
    while (lo < n) {
        int mid = lo + (n - lo) / 2;
        if (missing[mid] - mid <= i)
            lo = mid + 1;
        else
            n = mid;
    }
    return i + lo;
}

// Only positions and anchors change for a survivor that stays in its original solver slot.
__global__ void KeepSpatial(Bed old, Bed next, int count, const int* keys, int retained) {
    int i = blockIdx.x * blockDim.x + threadIdx.x;
    if (i < count && keys[i] == retained) {
        auto p = old.Read(i);
        next.markers.pos[i] = next.Project(i, p);
    }
}

__global__ void MoveTail(Bed old, Bed next, int count, const int* tail, const int* holes) {
    int i = blockIdx.x * blockDim.x + threadIdx.x;
    if (i < count)
        next.Write(holes[i], old.Read(tail[i]));
}

__global__ void FillSpatial(Bed next,
                            Tile tile,
                            double datum,
                            Patch patch,
                            const int* missing,
                            const Parcel* restored,
                            const State* profile,
                            const Real* levels,
                            const int* holes,
                            int first,
                            int removed,
                            int live) {
    int i = blockIdx.x * blockDim.x + threadIdx.x;
    if (i >= patch.Count())
        return;
    Parcel p;
    if (i < patch.native) {
        int ordinal = LatticeIndex(i, missing, patch.Missing(next.grid.soil));
        p = {next.grid.Initial(ordinal, profile, levels), {datum, tile, ordinal}};
        if (next.markers.frames)
            PlaceParcel(p, next.grid);
    } else {
        p = restored[i - patch.native];
    }
    int j = first + i;
    next.Write(j < removed ? holes[j] : live + (j - removed), p);
}

__global__ void SetFloor(Bed next, int live, int walls, const Tile* slots, const Real* heights, const State* profile, const double* datums) {
    int i = blockIdx.x * blockDim.x + threadIdx.x;
    const auto& g = next.grid;
    if (i >= walls)
        return;
    int slot = i / g.wall;
    State s = g.Initial(g.soil + i % g.wall, profile, heights + slot * g.columns);
    if (next.markers.frames) {
        next.markers.frames[live + i] = g.Place(s.pos, slots[slot], datums[slot]);
        next.markers.Write(live + i, s);
        return;
    }
    auto rel = slots[slot] - next.center;
    s.pos.x = g.Translate(s.pos.x, rel.x);
    s.pos.y = g.Translate(s.pos.y, rel.y);
    s.pos.z += Real(datums[slot] - next.datum);
    next.markers.Write(live + i, s);
}

__global__ void MoveRigid(Arrays data, int first, int n, State* saved, bool save) {
    int i = blockIdx.x * blockDim.x + threadIdx.x;
    if (i < n) {
        if (save)
            saved[i] = data.Read(first + i);
        else
            data.Write(first + i, saved[i]);
    }
}

// A present, zero-count record represents an excavated tile. A cache miss generates virgin material.
Payload SaveTile(Patch patch, const int* missing, const Parcel* changed, int soil) {
    size_t ids = size_t(patch.Missing(soil)) * sizeof(int);
    size_t states = size_t(patch.changed) * sizeof(Parcel);
    Payload bytes(sizeof(patch) + ids + states);
    std::memcpy(bytes.data(), &patch, sizeof(patch));
    if (ids)
        std::memcpy(bytes.data() + sizeof(patch), missing, ids);
    if (states)
        std::memcpy(bytes.data() + sizeof(patch) + ids, changed, states);
    return bytes;
}

Patch ReadPatch(const Payload& bytes, int soil, int capacity) {
    Patch p;
    if (bytes.size() < sizeof(p))
        throw std::runtime_error("Missing CRM spatial tile header.");
    std::memcpy(&p, bytes.data(), sizeof(p));
    if (p.native < 0 || p.native > soil || p.changed < 0 || p.changed > capacity - p.native ||
        bytes.size() != sizeof(p) + p.Missing(soil) * sizeof(int) + p.changed * sizeof(Parcel))
        throw std::runtime_error("Invalid CRM spatial tile size.");
    return p;
}

void ResizeBed(FsiDataManager& mgr, int live, int walls, int capacity, int max_walls) {
    auto& c = *mgr.countersH;
    auto& d = *mgr.sphMarkers_D;
    int wall_delta = walls - int(c.numBoundaryMarkers);
    c.numBoundaryMarkers = walls;
    c.numBceMarkers = walls + c.numRigidMarkers;
    auto resize = [&](auto& v, int extra = 0) {
        v.reserve(size_t(capacity) + max_walls + c.numRigidMarkers + extra);
        v.resize(live + c.numBceMarkers + extra);
    };
    if (d.Tiles())
        resize(d.tiles);
    resize(d.posRadD);
    resize(d.velMasD);
    resize(d.rhoPresMuD);
    resize(d.tauXxYyZzD);
    resize(d.tauXyXzYzD);
    resize(d.pcEvSvD);
    resize(mgr.markersProximity_D->mapOriginalToSorted);
    resize(mgr.derivVelRhoOriginalD);
    resize(mgr.bceAcc);
    resize(mgr.activityIdentifierOriginalD);
    resize(mgr.activityIdentifierSortedD);
    resize(mgr.extendedActivityIdentifierOriginalD, 1);
    mgr.terrain_order.reserve(size_t(capacity) + max_walls);
    resize(mgr.activeListD);
    resize(mgr.numNeighborsPerPart, 1);
    int delta = live - int(c.numFluidMarkers);
    for (auto& group : mgr.referenceArray) {
        if (group.z >= 0)
            group.x += delta + (group.z > 0 ? wall_delta : 0);
        group.y += delta + (group.z >= 0 ? wall_delta : 0);
    }
    c.numFluidMarkers = live;
    c.numAllMarkers = live + c.numBceMarkers;
    c.startBoundaryMarkers = live;
    c.startRigidMarkers = live + c.numBoundaryMarkers;
    c.startMesh1DMarkers = c.startMesh2DMarkers = c.numAllMarkers;
    c.worlds = SphWorldLayout::Create(1, live, c.numBoundaryMarkers, c.numFsiBodies, mgr.paramsH->gridSize, mgr.paramsH->neighbor_search_method, nullptr, c.numAllMarkers,
                                      c.numAllMarkers);
    CopyParametersToDevice(mgr.paramsH, mgr.countersH);
}

class SpatialTransfer {
  public:
    SpatialTransfer(Grid g, const Window::Config& cfg, int max_tiles)
        : live(g.total_soil), capacity(max_tiles * g.soil + int(cfg.extra_particles)), tiles(max_tiles), grid(g) {
        keys.resize(capacity);
        sources.resize(capacity);
        holes.resize(capacity);
        offsets.resize(tiles + 1);
        dirty.resize(tiles);
        locations.resize(tiles);
        datums.resize(tiles);
        scratch.resize(2 * grid.soil);
    }

    void Initialize(const std::vector<Tile>& slots, const std::vector<Elevation>& elevations) {
        std::vector<double> vertical(slots.size());
        for (size_t s = 0; s < slots.size(); ++s)
            vertical[s] = elevations[s].datum;
        thrust::copy(vertical.begin(), vertical.end(), datums.begin());
        thrust::copy(slots.begin(), slots.end(), locations.begin());
        InitializeSources<<<Blocks(live), 256>>>(Raw(sources), live, grid.soil, Raw(locations), Raw(datums));
        Check(gpuGetLastError());
    }

    // Reuse transfer scratch only after the exchange has consumed the hole list.
    void UpdateOrder(FsiDataManager& mgr, const std::vector<Tile>& slots, SharedLayout& layout, Tile center) {
        const int walls = int(slots.size()) * grid.wall;
        auto& ranks = mgr.terrain_order;
        ranks.resize(live + walls);

        // Shared slots are already in tile order. A single window stores tiles in a ring.
        const bool full_count = live == int(slots.size()) * grid.soil;
        ResidentTiles shared{nullptr, 0};
        if (layout.span) {
            shared = {Raw(locations), int(slots.size())};
        } else {
            auto& ring = layout.source;
            ring.resize(slots.size());
            for (int i = 0; i < int(slots.size()); ++i)
                ring[SquareRank(slots[i], center, grid.side)] = i;
            slot_map.assign(ring.begin(), ring.end());
        }
        FloorOrder<<<Blocks(walls), 256>>>(walls, grid.wall, layout.span ? nullptr : Raw(slot_map), Raw(ranks), live);
        Check(gpuGetLastError());

        if (full_count) {
            keys[0] = 0;
            DirectOrder<<<Blocks(live), 256>>>(live, Raw(sources), grid.soil, center, grid.side, shared, Raw(ranks), Raw(keys));
            Check(gpuGetLastError());
            if (!keys[0])
                return;
        }
        if (!live)
            return;

        // A pile can contain sites from evicted tiles. Sort by ordinal, then stably by full source coordinates.
        thrust::device_vector<uint64_t> tile_keys(live);
        SourceOrdinals<<<Blocks(live), 256>>>(live, Raw(sources), Raw(keys), Raw(holes));
        Check(gpuGetLastError());
        thrust::sort_by_key(keys.begin(), keys.begin() + live, holes.begin());
        SourceTiles<<<Blocks(live), 256>>>(live, Raw(sources), Raw(holes), Raw(tile_keys));
        Check(gpuGetLastError());
        thrust::stable_sort_by_key(tile_keys.begin(), tile_keys.end(), holes.begin());
        thrust::copy_n(holes.begin(), live, ranks.begin());
    }

    size_t Bytes() const {
        return slot_map.capacity() * sizeof(int) + compact_levels.capacity() * sizeof(Real) + sources.capacity() * sizeof(Source) + locations.capacity() * sizeof(Tile) +
               rigid.capacity() * sizeof(State) + datums.capacity() * sizeof(double) +
               (keys.capacity() + order.capacity() + sorted.capacity() + holes.capacity() + offsets.capacity() + dirty.capacity() + scratch.capacity() + absent.capacity()) *
                   sizeof(int) +
               (upload.capacity + download.capacity) * sizeof(Parcel);
    }

    void Stage(const SphTerrainCache& cache, const std::vector<Tile>& strip, gpuStream stream, Window::Stats& stats) {
        incoming.clear();
        int total = 0, dirty_count = 0, missing_count = 0;
        for (auto tile : strip) {
            auto payload = cache.Find(tile);
            Patch p = payload ? ReadPatch(*payload, grid.soil, capacity) : Patch{grid.soil, 0};
            if (p.Count() > capacity - total) {
                // A speculative strip can still be canceled by a turn.
                incoming.clear();
                return;
            }
            incoming.push_back({p, dirty_count, missing_count});
            total += p.Count();
            dirty_count += p.changed;
            missing_count += p.Missing(grid.soil);
        }
        std::vector<int> missing(missing_count);
        upload.Reserve(dirty_count);
        for (size_t j = 0; j < incoming.size(); ++j) {
            auto part = incoming[j];
            size_t ids = part.patch.Missing(grid.soil) * sizeof(int);
            if (!ids && !part.patch.changed)
                continue;
            auto bytes = cache.Find(strip[j])->data() + sizeof(Patch);
            if (ids)
                std::memcpy(missing.data() + part.first, bytes, ids);
            if (part.patch.changed)
                std::memcpy(upload.host + part.offset, bytes + ids, part.patch.changed * sizeof(Parcel));
        }
        if (missing_count) {
            absent.assign(missing.begin(), missing.end());
            stats.uploaded_bytes += size_t(missing_count) * sizeof(int);
        }
        if (dirty_count) {
            size_t bytes = size_t(dirty_count) * sizeof(Parcel);
            Check(gpuMemcpyAsync(upload.device, upload.host, bytes, gpuMemcpyHostToDevice, stream));
            stats.uploaded_bytes += bytes;
        }
    }

    std::list<SphTerrainCache::Entry> Exchange(FsiDataManager& mgr,
                                               Arrays arrays,
                                               const State* profile,
                                               Real* heights,
                                               const Real* levels,
                                               const std::vector<Tile>& slots,
                                               const std::vector<Tile>& strip,
                                               const std::vector<int>& outgoing,
                                               const std::vector<Elevation>& elevations,
                                               Tile center,
                                               Tile target,
                                               int center_slot,
                                               double z,
                                               double next_z,
                                               Window::Stats& stats,
                                               bool& incomplete,
                                               const SharedLayout* layout = nullptr) {
        const auto& c = *mgr.countersH;
        if (c.worlds.count != 1 || mgr.paramsH->integration_scheme == IntegrationScheme::IMPLICIT_SPH || c.numRigidMarkers > size_t(INT_MAX - capacity - tiles * grid.wall - 1))
            throw std::logic_error("Spatial CRM requires one explicit bed within the marker index range.");
        if (incoming.size() != strip.size())
            throw std::length_error("Incoming soil exceeds CRM spatial capacity.");
        auto zero = thrust::make_counting_iterator(0);
        if (live) {
            double pitch = arrays.frames ? grid.pitch : double(grid.dx * grid.cells);
            if (layout) {
                ResidentTiles resident{Raw(locations), int(slots.size())};
                slot_map.assign(layout->slot_keys.begin(), layout->slot_keys.end());
                ClassifyUnion<<<Blocks(live), 256>>>(arrays, live, center, layout->span, pitch, resident, Raw(slot_map), Raw(keys), tiles + 1);
            } else {
                Classify<<<Blocks(live), 256>>>(arrays, live, center, grid.side, pitch, center_slot, target - center, Raw(keys));
            }
            Check(gpuGetLastError());
        }
        // Keep holes in ascending order. Sort only outgoing indices.
        int removed = int(thrust::copy_if(thrust::device, zero, zero + live, keys.begin(), holes.begin(), Selected{tiles}) - holes.begin());
        order.resize(removed);
        sorted.resize(removed);
        thrust::copy_n(holes.begin(), removed, order.begin());
        thrust::gather(order.begin(), order.end(), keys.begin(), sorted.begin());
        thrust::stable_sort_by_key(sorted.begin(), sorted.end(), order.begin());
        thrust::lower_bound(thrust::device, sorted.begin(), sorted.end(), zero, zero + tiles + 1, offsets.begin());
        std::vector<int> start(tiles + 1);
        thrust::copy(offsets.begin(), offsets.end(), start.begin());
        if (start.back() != removed)
            throw std::out_of_range("Soil left the resident CRM window before handoff.");
        int added = 0;
        for (const auto& part : incoming)
            added += part.patch.Count();
        if (added > capacity - (live - removed))
            throw std::length_error("CRM spatial capacity exceeded. Increase extra_particles.");
        int next = live - removed + added;
        Bed old{grid, arrays, Raw(sources), center, z};
        Bed after{grid, arrays, Raw(sources), target, next_z};
        thrust::fill(dirty.begin(), dirty.end(), 0u);
        if (removed) {
            SaveSpatial<<<Blocks(removed), 256>>>(old, removed, Raw(sorted), Raw(order), profile, heights, Raw(dirty), Raw(locations), Raw(datums));
            Check(gpuGetLastError());
        }
        auto evicted = Download(old, slots, outgoing, start, stats);
        incomplete = true;
        int nrigid = int(c.numRigidMarkers);
        int walls = int(elevations.size()) * grid.wall;
        bool resize = live != next || walls != int(c.numBoundaryMarkers);
        if (resize && nrigid) {
            rigid.resize(nrigid);
            MoveRigid<<<Blocks(nrigid), 256>>>(arrays, int(c.startRigidMarkers), nrigid, Raw(rigid), true);
            Check(gpuGetLastError());
        }
        int keep = std::min(live, next);
        if (!arrays.frames && keep && (!(center == target) || z != next_z)) {
            KeepSpatial<<<Blocks(keep), 256>>>(old, after, keep, Raw(keys), tiles);
            Check(gpuGetLastError());
        }
        if (live > next) {
            int n = int(thrust::copy_if(thrust::device, zero + next, zero + live, keys.begin() + next, order.begin(), Retained{tiles}) - order.begin());
            if (n) {
                MoveTail<<<Blocks(n), 256>>>(old, after, n, Raw(order), Raw(holes) + added);
                Check(gpuGetLastError());
                stats.relocations += n;
            }
        }
        // The old sorted-to-original map is invalid until the next proximity search.
        mgr.countersH->numExtendedParticles = 0;
        mgr.countersH->numActiveParticles = 0;
        if (resize) {
            ResizeBed(mgr, next, walls, capacity, tiles * grid.wall);
            auto& d = *mgr.sphMarkers_D;
            after.markers = {Raw(d.posRadD), Raw(d.velMasD), Raw(d.rhoPresMuD), Raw(d.tauXxYyZzD), Raw(d.tauXyXzYzD), Raw(d.pcEvSvD), arrays.anchors, arrays.local_z, d.Tiles()};
            if (nrigid) {
                MoveRigid<<<Blocks(nrigid), 256>>>(after.markers, int(c.startRigidMarkers), nrigid, Raw(rigid), false);
                Check(gpuGetLastError());
            }
        }
        std::vector<Tile> ring_slots;
        const auto& destinations = layout ? layout->incoming : outgoing;
        if (layout) {
            slot_map.assign(layout->source.begin(), layout->source.end());
            int count = int(layout->slots.size()) * grid.columns;
            compact_levels.resize(count);
            GatherLevels<<<Blocks(count), 256>>>(count, grid.columns, Raw(slot_map), heights, levels, Raw(compact_levels));
            Check(gpuGetLastError());
            Check(gpuMemcpyAsync(heights, Raw(compact_levels), count * sizeof(Real), gpuMemcpyDeviceToDevice, 0));
        } else {
            ring_slots = slots;
            for (size_t j = 0; j < strip.size(); ++j) {
                int s = outgoing[j];
                ring_slots[s] = strip[j];
                Check(gpuMemcpyAsync(heights + s * grid.columns, levels + j * grid.columns, grid.columns * sizeof(Real), gpuMemcpyDeviceToDevice, 0));
            }
        }
        int first = 0;
        for (size_t j = 0; j < strip.size(); ++j) {
            auto part = incoming[j];
            if (!part.patch.Count())
                continue;
            auto p = part.patch.changed ? upload.device + part.offset : nullptr;
            auto missing = part.patch.Missing(grid.soil) ? Raw(absent) + part.first : nullptr;
            FillSpatial<<<Blocks(part.patch.Count()), 256>>>(after, strip[j], elevations[destinations[j]].datum, part.patch, missing, p, profile, levels + j * grid.columns, Raw(holes),
                                                             first, removed, live);
            Check(gpuGetLastError());
            first += part.patch.Count();
        }
        const auto& updated = layout ? layout->slots : ring_slots;
        std::vector<double> vertical(updated.size());
        for (size_t s = 0; s < updated.size(); ++s)
            vertical[s] = elevations[s].datum;
        thrust::copy(vertical.begin(), vertical.end(), datums.begin());
        thrust::copy(updated.begin(), updated.end(), locations.begin());
        SetFloor<<<Blocks(walls), 256>>>(after, next, walls, Raw(locations), heights, profile, Raw(datums));
        Check(gpuGetLastError());
        Check(gpuStreamSynchronize(0));
        live = next;
        stats.peak_particles = std::max(stats.peak_particles, size_t(next));
        stats.spatial_in += added;
        stats.spatial_out += removed;
        return evicted;
    }

    int live;
    const int capacity;
    const int tiles;

  private:
    static int Blocks(int n) { return (n - 1) / 256 + 1; }

    std::list<SphTerrainCache::Entry> Download(Bed old,
                                               const std::vector<Tile>& slots,
                                               const std::vector<int>& outgoing,
                                               const std::vector<int>& start,
                                               Window::Stats& stats) {
        std::vector<unsigned int> changed(tiles);
        thrust::copy(dirty.begin(), dirty.end(), changed.begin());
        // Dense disturbance is cheaper to gather directly than to build an exception list.
        int total = 0;
        for (int s : outgoing) {
            unsigned int n = start[s + 1] - start[s];
            if (changed[s] > n / 4)
                changed[s] = n;
            total += changed[s];
        }
        download.Reserve(total);
        auto zero = thrust::make_counting_iterator(0);
        std::vector<int> missing;
        std::vector<Incoming> saved;
        int offset = 0;
        for (int s : outgoing) {
            int n = start[s + 1] - start[s];
            Patch p{n - int(changed[s]), int(changed[s])};
            if (p.native > grid.soil)
                throw std::logic_error("Excess native CRM particles.");
            saved.push_back({p, offset, int(missing.size())});
            int holes_here = p.Missing(grid.soil);
            if (holes_here) {
                thrust::fill_n(scratch.begin(), grid.soil, 0);
                MarkNative<<<Blocks(n), 256>>>(n, Raw(sorted) + start[s], Raw(scratch));
                Check(gpuGetLastError());
                auto ids = scratch.begin() + grid.soil;
                auto last = thrust::copy_if(thrust::device, zero, zero + grid.soil, scratch.begin(), ids, Retained{0});
                if (last - ids != holes_here)
                    throw std::logic_error("Duplicate native CRM particle.");
                missing.resize(missing.size() + holes_here);
                thrust::copy_n(ids, holes_here, missing.end() - holes_here);
            }
            if (p.changed) {
                if (p.native)
                    thrust::copy_if(thrust::device, zero, zero + n, sorted.begin() + start[s], order.begin() + start[s], Modified{});
                GatherChanges<<<Blocks(p.changed), 256>>>(old, p.changed, p.native != 0, Raw(order) + start[s], Raw(sorted) + start[s], download.device + offset);
                Check(gpuGetLastError());
                offset += p.changed;
            }
        }
        stats.downloaded_bytes += missing.size() * sizeof(int);
        if (total) {
            size_t bytes = size_t(total) * sizeof(Parcel);
            Check(gpuMemcpy(download.host, download.device, bytes, gpuMemcpyDeviceToHost));
            stats.downloaded_bytes += bytes;
        }
        std::list<SphTerrainCache::Entry> evicted;
        for (size_t j = 0; j < outgoing.size(); ++j) {
            auto p = saved[j];
            if (p.patch.changed || p.patch.native != grid.soil) {
                auto ids = p.patch.Missing(grid.soil) ? missing.data() + p.first : nullptr;
                auto records = p.patch.changed ? download.host + p.offset : nullptr;
                evicted.push_back({slots[outgoing[j]], SaveTile(p.patch, ids, records, grid.soil), 0});
            }
        }
        return evicted;
    }

    Grid grid;
    struct Incoming {
        Patch patch;
        int offset, first;
    };
    std::vector<Incoming> incoming;
    thrust::device_vector<Source> sources;
    thrust::device_vector<int> slot_map;  // ownership keys, then height sources or single-window ring indices
    thrust::device_vector<Real> compact_levels;
    thrust::device_vector<int> keys, order, sorted, holes, offsets, scratch, absent;
    thrust::device_vector<unsigned int> dirty;
    thrust::device_vector<Tile> locations;
    thrust::device_vector<double> datums;
    thrust::device_vector<State> rigid;
    Staging<Parcel> upload, download;
};
