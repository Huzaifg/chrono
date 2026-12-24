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

#include "chrono_fsi/sph/utils/SphTerrainCache.h"

#include <algorithm>
#include <chrono>
#include <fstream>
#include <functional>
#include <random>
#include <stdexcept>
#include <string_view>
#include <utility>

namespace chrono {
namespace fsi {
namespace sph {

namespace fs = std::filesystem;

SphTerrainCache::SphTerrainCache(size_t budget, const std::string& directory) : budget(budget), parent(directory) {}

SphTerrainCache::~SphTerrainCache() {
    if (io.valid())
        io.wait();
    if (!directory.empty()) {
        std::error_code ec;
        fs::remove_all(directory, ec);
    }
}

void SphTerrainCache::CreateDirectory() {
    auto root = parent.empty() ? fs::temp_directory_path() : fs::absolute(parent);
    std::random_device random;
    for (int i = 0; i < 16; ++i) {
        auto path = root / ("chrono-crm-" + std::to_string(random()));
        if (fs::create_directory(path)) {
            directory = std::move(path);
            fs::permissions(directory, fs::perms::owner_all);
            return;
        }
    }
    throw std::runtime_error("Cannot create a unique CRM scratch directory.");
}

// Tile coordinates are the disk index. No per-file offsets or filenames accumulate in RAM.
fs::path SphTerrainCache::Filename(Tile tile) const {
    return directory / (std::to_string(tile.x) + "_" + std::to_string(tile.y));
}

// Scratch records are read only by the process that created them.
static size_t Checksum(const SphTerrainCache::Entry& entry) {
    auto data = reinterpret_cast<const char*>(entry.bytes.data());
    return std::hash<std::string_view>{}({data, entry.bytes.size()}) ^ entry.overhang;
}

void SphTerrainCache::Write(const Entry& entry) const {
    std::ofstream file;
    file.exceptions(std::ios::badbit | std::ios::failbit);
    file.open(Filename(entry.tile), std::ios::binary);
    auto checksum = Checksum(entry);
    file.write(reinterpret_cast<const char*>(&checksum), sizeof(checksum));
    file.write(reinterpret_cast<const char*>(&entry.overhang), sizeof(entry.overhang));
    file.write(reinterpret_cast<const char*>(entry.bytes.data()), entry.bytes.size());
    file.close();
}

void SphTerrainCache::Read(Tile tile) {
    auto path = Filename(tile);
    if (!fs::exists(path))
        return;
    std::ifstream file;
    file.exceptions(std::ios::badbit | std::ios::failbit);
    file.open(path, std::ios::binary | std::ios::ate);
    const auto size = file.tellg();
    Entry entry{tile, {}, 0};
    size_t checksum;
    constexpr size_t header = sizeof(checksum) + sizeof(entry.overhang);
    if (size <= std::streamoff(header) || size_t(size) - header > largest_payload)
        throw std::runtime_error("Invalid CRM terrain tile size.");
    entry.bytes.resize(size_t(size) - header);
    file.seekg(0);
    file.read(reinterpret_cast<char*>(&checksum), sizeof(checksum));
    file.read(reinterpret_cast<char*>(&entry.overhang), sizeof(entry.overhang));
    file.read(reinterpret_cast<char*>(entry.bytes.data()), entry.bytes.size());
    if (checksum != Checksum(entry))
        throw std::runtime_error("Corrupt CRM terrain tile.");
    incoming.emplace(tile, std::move(entry));
}

void SphTerrainCache::Wait() {
    if (io.valid()) {
        io.get();  // Keep failures observable on every subsequent step.
        io = {};
    }
}

bool SphTerrainCache::Ready() {
    if (io.valid() && io.wait_for(std::chrono::seconds(0)) != std::future_status::ready)
        return false;
    Wait();
    return true;
}

void SphTerrainCache::Prefetch(const std::vector<Tile>& strip) {
    Wait();
    incoming.clear();
    if (!disk_tiles)
        return;

    // Avoid filesystem lookups when moving into untouched terrain.
    std::vector<Tile> reads;
    for (auto t : strip) {
        if (t.x >= low.x && t.x <= high.x && t.y >= low.y && t.y <= high.y && !index.count(t))
            reads.push_back(t);
    }
    if (!reads.empty()) {
        io = std::async(std::launch::async, [this, reads = std::move(reads)] {
            if (!fs::is_directory(directory))
                throw std::runtime_error("CRM scratch directory is missing.");
            for (auto tile : reads)
                Read(tile);
        });
    }
}

const SphTerrainCache::Payload* SphTerrainCache::Find(Tile tile) const {
    auto it = index.find(tile);
    if (it != index.end())
        return &it->second->bytes;
    auto disk = incoming.find(tile);
    return disk != incoming.end() ? &disk->second.bytes : nullptr;
}

void SphTerrainCache::RemoveOverhang(unsigned int distance) {
    auto it = overhangs.find(distance);
    if (--it->second == 0)
        overhangs.erase(it);
}

size_t SphTerrainCache::Commit(const std::vector<Tile>& strip, std::list<Entry> evicted) {
    size_t restored = 0;
    for (auto tile : strip) {
        auto it = index.find(tile);
        if (it == index.end())
            continue;
        memory_bytes -= it->second->bytes.capacity();
        RemoveOverhang(it->second->overhang);
        recent.erase(it->second);
        index.erase(it);
        ++restored;
    }

    std::vector<Tile> consumed;
    for (const auto& pair : incoming) {
        const auto& entry = pair.second;
        disk_bytes -= entry.bytes.size();
        RemoveOverhang(entry.overhang);
        consumed.push_back(entry.tile);
    }
    incoming.clear();
    disk_tiles -= consumed.size();
    disk_restores += consumed.size();
    restored += consumed.size();

    // A hit returns to the GPU, so time of last eviction also gives recency.
    for (auto it = evicted.begin(); it != evicted.end(); ++it) {
        index.emplace(it->tile, it);
        ++overhangs[it->overhang];
        memory_bytes += it->bytes.capacity();
    }
    recent.splice(recent.end(), evicted);

    std::list<Entry> writes;
    while (memory_bytes > budget) {
        const auto& entry = recent.front();
        auto t = entry.tile;
        if (!disk_tiles)
            low = high = t;
        low = {std::min(low.x, t.x), std::min(low.y, t.y)};
        high = {std::max(high.x, t.x), std::max(high.y, t.y)};
        ++disk_tiles;
        disk_bytes += entry.bytes.size();
        largest_payload = std::max(largest_payload, entry.bytes.size());
        memory_bytes -= entry.bytes.capacity();
        index.erase(t);
        writes.splice(writes.end(), recent, recent.begin());
    }
    if (!writes.empty() || !consumed.empty()) {
        if (directory.empty())
            CreateDirectory();
        io = std::async(std::launch::async, [this, writes = std::move(writes), consumed = std::move(consumed)] {
            for (auto t : consumed)
                fs::remove(Filename(t));
            for (const auto& entry : writes)
                Write(entry);
        });
    }
    return restored;
}

}  // namespace sph
}  // namespace fsi
}  // namespace chrono
