// =============================================================================
// PROJECT CHRONO - http://projectchrono.org
//
// Copyright (c) 2014 projectchrono.org
// All rights reserved.
//
// Use of this source code is governed by a BSD-style license that can be found
// in the LICENSE file at the top level of the distribution and at
// http://projectchrono.org/license-chrono.txt.
//
// =============================================================================
// Author: Arman Pazouki, Milad Rakhsha, Wei Hu, Radu Serban
// =============================================================================
//
// Base class for processing proximity in fsi system.
// =============================================================================

#include <thrust/copy.h>
#include <thrust/execution_policy.h>
#include <thrust/fill.h>
#include <thrust/iterator/counting_iterator.h>
#include <thrust/scan.h>
#include <thrust/sort.h>
#include "chrono_fsi/sph/physics/SphCollisionSystem.cuh"
#include "chrono_fsi/sph/physics/SphGeneral.cuh"
#include "chrono_fsi/sph/utils/SphUtilsDevice.cuh"

namespace chrono {
namespace fsi {
namespace sph {

void CopyParametersToDevice_SphCollisionSystem(std::shared_ptr<ChFsiParamsSPH> paramsH, std::shared_ptr<Counters> countersH) {
    gpuMemcpyToSymbolAsync(paramsD, paramsH.get(), sizeof(ChFsiParamsSPH));
    gpuCheckError();
    gpuMemcpyToSymbolAsync(countersD, countersH.get(), sizeof(Counters));
    gpuCheckError();
}

// =============================================================================

// Create the active list
// Writes only if active - thus active list has all active particles at the front
// The index's are the index of the original particle arrangement
// After the active particles, random values that were initialized are stored
__global__ void fillActiveListD(const uint* __restrict__ prefixSum, const int32_t* __restrict__ extendedActivityIdD, uint* __restrict__ activeListD, uint numAllMarkers) {
    uint tid = blockIdx.x * blockDim.x + threadIdx.x;
    if (tid >= numAllMarkers)
        return;

    // Check if the value is 1 (active)
    if (extendedActivityIdD[tid] == 1) {
        uint writePos = prefixSum[tid];  // an integer in [0..(numActive-1)]
        activeListD[writePos] = tid;
    }
}

// Sort by world and cell, preserving the original order within canonical cells.
template <class Key>
__global__ void calcHashD(SphGridOrigin origin,
                          const SphTile* tiles,
                          Key* gridMarkerHashD,
                          uint* gridMarkerIndexD,
                          const uint* activeListD,
                          const Real4* posRad,
                          const Real4* rhoPresMu,
                          const uint* rigid_body_ids,
                          uint numActive,
                          volatile bool* error_flag) {
    // Calculate the index of where the particle is stored in posRad.
    uint globalIndex = blockIdx.x * blockDim.x + threadIdx.x;
    if (globalIndex >= numActive)
        return;

    uint index = activeListD[globalIndex];
    Real3 p = SolverPosition(mR3(posRad[index]), tiles, index, origin);

    if (!IsFinite(p)) {
        printf("[calcHashD] index %d position is NaN\n", index);
        *error_flag = true;
        return;
    }

    if (IsFluidParticle(rhoPresMu[index].w) && OutsideFluidGuard(p)) {
        printf("[calcHashD] fluid particle %u (%f %f %f) more than 40h outside the domain\n", index, p.x, p.y, p.z);
        *error_flag = true;
        return;
    }

    const auto& worlds = countersD.worlds;
    Key hash = calcGridHash<Key>(SolverCell(mR3(posRad[index]), tiles, index, origin));
    if (hash >= worlds.cells_per_world) {
        printf("[calcHashD] index %u (%f %f %f) produced an invalid cell key\n", index, p.x, p.y, p.z);
        *error_flag = true;
        return;
    }
    gridMarkerHashD[globalIndex] = worlds.CellKey(worlds.WorldOf(index, rigid_body_ids), hash);
    gridMarkerIndexD[globalIndex] = index;
}

__global__ void findCellStartEndD(uint* cellStartD,        // output: cell start index
                                  uint* cellEndD,          // output: cell end index
                                  uint* gridMarkerHashD,   // input: sorted grid hashes
                                  uint* gridMarkerIndexD,  // input: sorted particle indices
                                  uint numActive) {
    extern __shared__ uint sharedHash[];  // blockSize + 1 elements
    // Get the particle index the current thread is supposed to be looking at.
    uint index = blockIdx.x * blockDim.x + threadIdx.x;
    uint hash;

    if (index >= numActive)
        return;

    hash = gridMarkerHashD[index];
    if (hash == UINT_MAX)
        return;
    // Load hash data into shared memory so that we can look at neighboring
    // particle's hash value without loading two hash values per thread
    sharedHash[threadIdx.x + 1] = hash;

    // first thread in block must load neighbor particle hash
    if (index > 0 && threadIdx.x == 0)
        sharedHash[0] = gridMarkerHashD[index - 1];

    __syncthreads();
    if (index > 0 && sharedHash[threadIdx.x] == UINT_MAX)
        return;

    // If this particle has a different cell index to the previous
    // particle then it must be the first particle in the cell,
    // so store the index of this particle in the cell. As it
    // isn't the first particle, it must also be the cell end of
    // the previous particle's cell.
    if (index == 0 || hash != sharedHash[threadIdx.x]) {
        cellStartD[hash] = index;
        if (index > 0)
            cellEndD[sharedHash[threadIdx.x]] = index;
    }

    if (index == numActive - 1)
        cellEndD[hash] = index + 1;
}

__global__ void OriginalToSortedD(uint* mapOriginalToSorted, uint* gridMarkerIndex, uint numActive) {
    uint id = blockIdx.x * blockDim.x + threadIdx.x;
    if (id >= numActive)
        return;

    uint index = gridMarkerIndex[id];

    mapOriginalToSorted[index] = id;
}

__global__ void reorderDataD(SphTile* sortedTiles,
                             const SphTile* tiles,
                             const uint* __restrict__ gridMarkerIndexD,
                             Real4* __restrict__ sortedPosRadD,
                             Real3* __restrict__ sortedVelMasD,
                             Real4* __restrict__ sortedRhoPreMuD,
                             Real3* __restrict__ sortedTauXxYyZzD,
                             Real3* __restrict__ sortedTauXyXzYzD,
                             Real3* __restrict__ sortedPcEvSvD,
                             int32_t* __restrict__ activityIdentifierSortedD,
                             const Real4* __restrict__ posRadD,
                             const Real3* __restrict__ velMasD,
                             const Real4* __restrict__ rhoPresMuD,
                             const Real3* __restrict__ tauXxYyZzD,
                             const Real3* __restrict__ tauXyXzYzD,
                             const Real3* __restrict__ pcEvSvD,
                             const int32_t* __restrict__ activityIdentifierOriginalD,
                             uint numActive) {
    uint tid = blockIdx.x * blockDim.x + threadIdx.x;
    if (tid >= numActive)
        return;

    uint originalIndex = gridMarkerIndexD[tid];

    // Read from original arrays
    Real4 posRadVal = posRadD[originalIndex];
    Real3 velMasVal = velMasD[originalIndex];
    Real4 rhoPreMuVal = rhoPresMuD[originalIndex];
    int32_t activityIdentifierVal = activityIdentifierOriginalD[originalIndex];

    if (!IsFinite(mR3(posRadVal))) {
        printf("Error! reorderDataD_ActiveOnly: posRad is NAN at original index %u\n", originalIndex);
    }

    // Write to sorted arrays at index 'tid'
    if (tiles)
        sortedTiles[tid] = tiles[originalIndex];
    sortedPosRadD[tid] = posRadVal;
    sortedVelMasD[tid] = velMasVal;
    sortedRhoPreMuD[tid] = rhoPreMuVal;
    activityIdentifierSortedD[tid] = activityIdentifierVal;

    // For CRM only
    if (paramsD.physics_problem == PhysicsProblem::CRM) {
        Real3 tauXxYyZzVal = tauXxYyZzD[originalIndex];
        Real3 tauXyXzYzVal = tauXyXzYzD[originalIndex];
        Real3 pcEvSvVal = pcEvSvD[originalIndex];

        if (!IsFinite(tauXxYyZzVal)) {
            printf("Error! reorderDataD_ActiveOnly: tauXxYyZz is NAN at original index %u\n", originalIndex);
        }

        sortedTauXxYyZzD[tid] = tauXxYyZzVal;
        sortedTauXyXzYzD[tid] = tauXyXzYzVal;
        sortedPcEvSvD[tid] = pcEvSvVal;
    }
}

// =============================================================================

namespace {

// Each occupied block owns 64 consecutive cell IDs. Only the directory uses global coordinates.
using BlockKey = unsigned long long;
constexpr uint block_side = 4;
constexpr uint block_cells = block_side * block_side * block_side;
constexpr uint stencil_size = 27;

__device__ inline int3 stencilOffset(uint s) {
    return mI3(int(s % 3) - 1, int(s / 3 % 3) - 1, int(s / 9) - 1);
}

__device__ inline bool inBounds(int3 c) {
    return c.x >= paramsD.minBounds.x && c.x <= paramsD.maxBounds.x && c.y >= paramsD.minBounds.y && c.y <= paramsD.maxBounds.y && c.z >= paramsD.minBounds.z &&
           c.z <= paramsD.maxBounds.z;
}

struct BlockDirectory {
    BlockKey* tags;
    uint* block_ids;
    uint* slots;
    uint mask;

    // Use the cell strides for block coordinates so each world has a distinct key range.
    __device__ static BlockKey tag(BlockKey base, int3 c) {
        const auto grid = paramsD.gridSize;
        return base + ((BlockKey(c.z / block_side) * grid.y + c.y / block_side) * grid.x + c.x / block_side);
    }

    __device__ uint hash(BlockKey key) const {
        uint x = uint(key) ^ uint(key >> 32);
        x ^= x >> 16;
        x *= 0x7feb352du;
        x ^= x >> 15;
        x *= 0x846ca68bu;
        return (x ^ (x >> 16)) & mask;
    }

    __device__ void claim(BlockKey key, uint* count) const {
        uint bin = hash(key);
        for (;;) {
            BlockKey old = atomicCAS(tags + bin, ULLONG_MAX, key);
            if (old == key)
                return;
            if (old == ULLONG_MAX) {
                block_ids[bin] = atomicAdd(count, 1u);
                return;
            }
            bin = (bin + 1) & mask;
        }
    }

    __device__ uint* find(BlockKey base, int3 c) const {
        BlockKey key = tag(base, c);
        uint bin = hash(key);
        while (tags[bin] != key) {
            if (tags[bin] == ULLONG_MAX)
                return nullptr;
            bin = (bin + 1) & mask;
        }
        uint local = ((c.z % block_side) * block_side + c.y % block_side) * block_side + c.x % block_side;
        return slots + size_t(block_ids[bin]) * block_cells + local;
    }
};

template <class Key>
struct FirstInCell {
    const Key* keys;
    __device__ bool operator()(uint i) const { return i == 0 || keys[i] != keys[i - 1]; }
};

struct GridCell {
    BlockKey base;
    int3 pos;

    template <class Key>
    __device__ explicit GridCell(Key key) {
        const auto grid = paramsD.gridSize;
        base = countersD.worlds.CellBase(key);
        Key local = key - Key(base);
        pos.x = int(local % grid.x);
        local /= grid.x;
        pos.y = int(local % grid.y);
        pos.z = int(local / grid.y);
    }
};

template <class Key>
__global__ void claimBlocks(uint n, const uint* starts, const Key* keys, BlockDirectory directory, uint* count, uint* owner) {
    uint i = blockIdx.x * blockDim.x + threadIdx.x;
    if (i >= n)
        return;
    GridCell cell(keys[starts[i]]);
    directory.claim(directory.tag(cell.base, cell.pos), count);
    for (uint j = starts[i]; j < starts[i + 1]; ++j)
        owner[j] = i;
}

template <class Key>
__global__ void insertCells(uint n, const uint* starts, const Key* keys, BlockDirectory directory) {
    uint i = blockIdx.x * blockDim.x + threadIdx.x;
    if (i >= n)
        return;
    GridCell cell(keys[starts[i]]);
    *directory.find(cell.base, cell.pos) = i;
}

// Resolve the stencil once per occupied cell. Block allocation order never enters the particle traversal.
template <class Key>
__global__ void linkCells(uint n, const uint* starts, const Key* keys, BlockDirectory directory, uint* stencil) {
    uint i = blockIdx.x * (blockDim.x / 32) + threadIdx.x / 32;
    uint s = threadIdx.x % 32;
    if (i >= n || s >= stencil_size)
        return;
    GridCell cell(keys[starts[i]]);
    int3 c = cell.pos + stencilOffset(s);
    const uint* slot = inBounds(c) ? directory.find(cell.base, reduceGridPos(c)) : nullptr;
    stencil[size_t(i) * stencil_size + s] = slot ? *slot : UINT_MAX;
}

template <class Key>
void buildSparseGrid(SparseGridData& grid, const Key* keys, uint n) {
    grid.starts.resize(size_t(n) + 1);
    auto first = thrust::make_counting_iterator(0u);
    auto end = thrust::copy_if(thrust::device, first, first + n, grid.starts.begin(), FirstInCell<Key>{keys});
    const uint cells = uint(end - grid.starts.begin());
    grid.starts[cells] = n;

    // At most one block per occupied cell. Keep the table at most half full for linear probing.
    size_t bins = 1;
    while (bins < size_t(cells) * 2)
        bins *= 2;
    grid.tags.resize(bins);
    thrust::fill(grid.tags.begin(), grid.tags.end(), ULLONG_MAX);
    grid.block_ids.resize(bins + 1);
    // The final entry counts allocated blocks.
    grid.block_ids[bins] = 0;
    grid.owner.resize(n);
    grid.stencil.resize(size_t(cells) * stencil_size);

    BlockDirectory directory{thrust::raw_pointer_cast(grid.tags.data()), U1CAST(grid.block_ids), nullptr, uint(bins - 1)};
    const uint threads = 256;
    const uint blocks = (cells + threads - 1) / threads;
    auto starts = U1CAST(grid.starts);
    claimBlocks<<<blocks, threads>>>(cells, starts, keys, directory, directory.block_ids + bins, U1CAST(grid.owner));
    const uint occupied = grid.block_ids[bins];
    grid.slots.resize(size_t(occupied) * block_cells);
    thrust::fill(grid.slots.begin(), grid.slots.end(), UINT_MAX);
    directory.slots = U1CAST(grid.slots);
    insertCells<<<blocks, threads>>>(cells, starts, keys, directory);
    constexpr uint cells_per_block = threads / 32;
    linkCells<<<(cells + cells_per_block - 1) / cells_per_block, threads>>>(cells, starts, keys, directory, U1CAST(grid.stencil));
}

struct DenseCells {
    const uint* keys;
    const uint* starts;
    const uint* ends;

    __device__ uint row(uint i) const { return countersD.worlds.CellBase(keys[i]); }

    __device__ bool range(uint base, int3 center, uint s, uint& begin, uint& end) const {
        int3 c = center + stencilOffset(s);
        if (!inBounds(c))
            return false;
        uint key = base + calcGridHash(c);
        begin = starts[key];
        end = ends[key];
        return true;
    }
};

struct SparseCells {
    const uint* owner;
    const uint* starts;
    const uint* stencil;

    __device__ const uint* row(uint i) const { return stencil + size_t(owner[i]) * stencil_size; }

    // A marker one cell outside a nonperiodic face can see only the edge cell along that axis.
    // Its sort key is clamped, so that cell is at offset zero in the shared stencil.
    __device__ static bool visible(int c, int offset, int lo, int hi) {
        if (c < lo)
            return c == lo - 1 && offset == 0;
        if (c > hi)
            return c == hi + 1 && offset == 0;
        return true;
    }

    __device__ bool range(const uint* row, int3 center, uint s, uint& begin, uint& end) const {
        uint cell = row[s];
        if (cell == UINT_MAX)
            return false;
        if (!inBounds(center)) {
            int3 d = stencilOffset(s);
            if (!visible(center.x, d.x, paramsD.minBounds.x, paramsD.maxBounds.x) || !visible(center.y, d.y, paramsD.minBounds.y, paramsD.maxBounds.y) ||
                !visible(center.z, d.z, paramsD.minBounds.z, paramsD.maxBounds.z))
                return false;
        }
        begin = starts[cell];
        end = starts[cell + 1];
        return true;
    }
};

// Count and fill with identical cell order and support test. Each marker is its own first neighbor.
template <bool write, class Cells>
__global__ void visitNeighbors(SphGridOrigin origin, const SphTile* tiles, const Real4* positions, Cells cells, uint n, uint* counts, uint* neighbors) {
    uint i = blockIdx.x * blockDim.x + threadIdx.x;
    if (i >= n)
        return;
    const Real3 a = mR3(positions[i]);
    const Real radius = paramsD.h_multiplier * paramsD.h;
    const int3 center = SolverCell(a, tiles, i, origin);
    const auto row = cells.row(i);
    uint cursor = 0;
    if constexpr (write) {
        cursor = counts[i];
        neighbors[cursor] = i;
    }
    ++cursor;
#pragma unroll 1
    for (uint s = 0; s < stencil_size; ++s) {
        uint begin, end;
        if (!cells.range(row, center, s, begin, end))
            continue;
        for (uint j = begin; j < end; ++j) {
            if (j == i)
                continue;
            Real3 d = SolverDistance(a, mR3(positions[j]), tiles, i, j);
            if (d.x * d.x + d.y * d.y + d.z * d.z < radius * radius) {
                if constexpr (write)
                    neighbors[cursor] = j;
                ++cursor;
            }
        }
    }
    if constexpr (!write)
        counts[i] = cursor;
}

}  // namespace

SphCollisionSystem::SphCollisionSystem(FsiDataManager& data_mgr) : m_data_mgr(data_mgr), m_errflagD(nullptr), m_sphMarkersD(nullptr) {
    // Allocated once here rather than on every ArrangeData call: that runs every step, and a
    // device allocation plus free per step is pure overhead for a one-byte flag.
    gpuMallocErrorFlag(m_errflagD);
}

SphCollisionSystem::~SphCollisionSystem() {
    gpuFreeErrorFlag(m_errflagD);
}

void SphCollisionSystem::Initialize() {
    gpuMemcpyToSymbolAsync(paramsD, m_data_mgr.paramsH.get(), sizeof(ChFsiParamsSPH));
    gpuMemcpyToSymbolAsync(countersD, m_data_mgr.countersH.get(), sizeof(Counters));
}

void SphCollisionSystem::ArrangeData(std::shared_ptr<SphMarkerDataD> sphMarkersD, std::shared_ptr<SphMarkerDataD> sortedSphMarkersD) {
    gpuResetErrorFlag(m_errflagD);

    m_sphMarkersD = sphMarkersD;  //// TODO RADU: why is this cached?!?!

    if (m_data_mgr.countersH->numExtendedParticles > INT_MAX)
        throw std::overflow_error("SPH marker count exceeds the neighbor offset range.");
    const uint n = uint(m_data_mgr.countersH->numExtendedParticles);
    if (n == 0)
        return;

    // Create active list where all active particles are at the front of the array
    uint numThreads, numBlocks;
    const bool canonical = !m_data_mgr.terrain_order.empty();
    if (!canonical) {
        computeGridSize((uint)m_data_mgr.countersH->numAllMarkers, 1024, numBlocks, numThreads);
        fillActiveListD<<<numBlocks, numThreads>>>(U1CAST(m_data_mgr.prefixSumExtendedActivityIdD), INT_32CAST(m_data_mgr.extendedActivityIdentifierOriginalD),
                                                   U1CAST(m_data_mgr.activeListD), (uint)m_data_mgr.countersH->numAllMarkers);
    }

    auto& proximity = *m_data_mgr.markersProximity_D;
    const auto& worlds = m_data_mgr.countersH->worlds;
    const bool sparse = m_data_mgr.paramsH->neighbor_search_method == NeighborSearchMethod::SPARSE;
    computeGridSize(n, 1024, numBlocks, numThreads);
    auto sort_markers = [&](auto& keys) {
        auto hashes = thrust::raw_pointer_cast(keys.data());
        auto& indices = proximity.gridMarkerIndexD;
        calcHashD<<<numBlocks, numThreads>>>(m_data_mgr.GridOrigin(), m_sphMarkersD->Tiles(), hashes, U1CAST(indices), U1CAST(m_data_mgr.activeListD),
                                             mR4CAST(m_sphMarkersD->posRadD), mR4CAST(m_sphMarkersD->rhoPresMuD), thrust::raw_pointer_cast(m_data_mgr.rigid_BCEsolids_D.data()), n,
                                             m_errflagD);
        gpuCheckErrorFlag(m_errflagD, "calcHashD");
        if (canonical)
            thrust::stable_sort_by_key(keys.begin(), keys.begin() + n, indices.begin());
        else
            thrust::sort_by_key(keys.begin(), keys.begin() + n, indices.begin());
        if (sparse)
            buildSparseGrid(proximity.sparse, hashes, n);
    };
    if (worlds.NeedsWideKeys())
        sort_markers(proximity.wideMarkerHashD);
    else
        sort_markers(proximity.gridMarkerHashD);

    if (!sparse) {
        const size_t numCells = worlds.count * worlds.cells_per_world;
        proximity.cellStartD.resize(numCells);
        proximity.cellEndD.resize(numCells);
        thrust::fill(proximity.cellStartD.begin(), proximity.cellStartD.end(), 0u);
        thrust::fill(proximity.cellEndD.begin(), proximity.cellEndD.end(), 0u);
        computeGridSize(n, 256, numBlocks, numThreads);
        uint smemSize = sizeof(uint) * (numThreads + 1);
        findCellStartEndD<<<numBlocks, numThreads, smemSize>>>(U1CAST(proximity.cellStartD), U1CAST(proximity.cellEndD), U1CAST(proximity.gridMarkerHashD),
                                                               U1CAST(proximity.gridMarkerIndexD), n);
    }

    // Launch a kernel to find the location of original particles in the sorted arrays
    // This is faster than using thrust::sort_by_key()
    computeGridSize((uint)m_data_mgr.countersH->numExtendedParticles, 1024, numBlocks, numThreads);
    OriginalToSortedD<<<numBlocks, numThreads>>>(U1CAST(m_data_mgr.markersProximity_D->mapOriginalToSorted), U1CAST(m_data_mgr.markersProximity_D->gridMarkerIndexD),
                                                 (uint)m_data_mgr.countersH->numExtendedParticles);

    // Reorder the arrays according to the sorted index of all particles
    computeGridSize((uint)m_data_mgr.countersH->numExtendedParticles, 1024, numBlocks, numThreads);
    reorderDataD<<<numBlocks, numThreads>>>(sortedSphMarkersD->Tiles(), m_sphMarkersD->Tiles(), U1CAST(m_data_mgr.markersProximity_D->gridMarkerIndexD),
                                            mR4CAST(sortedSphMarkersD->posRadD), mR3CAST(sortedSphMarkersD->velMasD), mR4CAST(sortedSphMarkersD->rhoPresMuD),
                                            mR3CAST(sortedSphMarkersD->tauXxYyZzD), mR3CAST(sortedSphMarkersD->tauXyXzYzD), mR3CAST(sortedSphMarkersD->pcEvSvD),
                                            INT_32CAST(m_data_mgr.activityIdentifierSortedD), mR4CAST(m_sphMarkersD->posRadD), mR3CAST(m_sphMarkersD->velMasD),
                                            mR4CAST(m_sphMarkersD->rhoPresMuD), mR3CAST(m_sphMarkersD->tauXxYyZzD), mR3CAST(m_sphMarkersD->tauXyXzYzD),
                                            mR3CAST(m_sphMarkersD->pcEvSvD), INT_32CAST(m_data_mgr.activityIdentifierOriginalD), (uint)m_data_mgr.countersH->numExtendedParticles);
    gpuCheckError();
}

// A large batch can run out of 32-bit neighbor offsets before running out of memory.
// Saturate the prefix sum so we can reject it before the list-writing pass.
struct AddNeighborCounts {
    __host__ __device__ uint operator()(uint a, uint b) const { return b > UINT_MAX - a ? UINT_MAX : a + b; }
};

void SphCollisionSystem::NeighborSearch(std::shared_ptr<SphMarkerDataD> sortedSphMarkersD) {
    const uint n = uint(m_data_mgr.countersH->numExtendedParticles);
    auto counts = m_data_mgr.numNeighborsPerPart.begin();
    thrust::fill(counts + n, counts + n + 1, 0u);
    if (n == 0) {
        m_data_mgr.neighborList.clear();
        return;
    }

    auto search = [&](auto cells) {
        uint blocks, threads;
        computeGridSize(n, 256, blocks, threads);
        auto positions = mR4CAST(sortedSphMarkersD->posRadD);
        auto offsets = U1CAST(m_data_mgr.numNeighborsPerPart);
        visitNeighbors<false><<<blocks, threads>>>(m_data_mgr.GridOrigin(), sortedSphMarkersD->Tiles(), positions, cells, n, offsets, nullptr);
        thrust::exclusive_scan(counts, counts + n + 1, counts, 0u, AddNeighborCounts());
        const uint total = m_data_mgr.numNeighborsPerPart[n];
        if (total > INT_MAX)
            throw std::overflow_error("SPH neighbor list exceeds the offset range. Reduce the batch size.");
        m_data_mgr.neighborList.resize(total);
        visitNeighbors<true><<<blocks, threads>>>(m_data_mgr.GridOrigin(), sortedSphMarkersD->Tiles(), positions, cells, n, offsets, U1CAST(m_data_mgr.neighborList));
    };

    auto& proximity = *m_data_mgr.markersProximity_D;
    if (m_data_mgr.paramsH->neighbor_search_method == NeighborSearchMethod::SPARSE) {
        auto& grid = proximity.sparse;
        search(SparseCells{U1CAST(grid.owner), U1CAST(grid.starts), U1CAST(grid.stencil)});
    } else {
        search(DenseCells{U1CAST(proximity.gridMarkerHashD), U1CAST(proximity.cellStartD), U1CAST(proximity.cellEndD)});
    }
}

}  // namespace sph
}  // end namespace fsi
}  // end namespace chrono
