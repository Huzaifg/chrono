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
#include <system_error>
#include <utility>

namespace chrono {
namespace fsi {
namespace sph {

namespace fs = std::filesystem;

SphTerrainCache::SphTerrainCache(size_t budget, const std::string& directory)
    : m_budget(budget), m_parent(directory.empty() ? fs::path{} : fs::absolute(directory)) {}

SphTerrainCache::~SphTerrainCache() {
    if (m_io.valid())
        m_io.wait();
    if (!m_directory.empty()) {
        std::error_code ec;
        fs::remove_all(m_directory, ec);
    }
}

void SphTerrainCache::CreateDirectory() {
    const auto root = m_parent.empty() ? fs::absolute(fs::temp_directory_path()) : m_parent;
    std::random_device random;
    for (int i = 0; i < 16; ++i) {
        auto path = root / ("chrono-crm-" + std::to_string(random()));
        if (fs::create_directory(path)) {
            m_directory = std::move(path);
            fs::permissions(m_directory, fs::perms::owner_all);
            return;
        }
    }
    throw std::runtime_error("Cannot create a unique CRM scratch directory.");
}

// Tile coordinates are the disk index. No per-file offsets or filenames accumulate in RAM.
fs::path SphTerrainCache::Filename(Tile tile) const {
    return m_directory / (std::to_string(tile.x) + "_" + std::to_string(tile.y));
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
    file.write(reinterpret_cast<const char*>(&entry.tile), sizeof(Tile));
    file.write(reinterpret_cast<const char*>(&checksum), sizeof(checksum));
    file.write(reinterpret_cast<const char*>(&entry.overhang), sizeof(entry.overhang));
    file.write(reinterpret_cast<const char*>(entry.bytes.data()), static_cast<std::streamsize>(entry.bytes.size()));
    file.close();
}

void SphTerrainCache::Read(Tile tile) {
    auto path = Filename(tile);
    if (!fs::exists(path))
        return;
    std::ifstream file;
    file.exceptions(std::ios::badbit | std::ios::failbit);
    file.open(path, std::ios::binary | std::ios::ate);
    const std::streamoff size = file.tellg();
    Entry entry;
    size_t checksum;
    constexpr std::streamoff header = sizeof(Tile) + sizeof(checksum) + sizeof(entry.overhang);
    if (size <= header || size - header > static_cast<std::streamoff>(m_largest_payload))
        throw std::runtime_error("Invalid CRM terrain tile size.");
    file.seekg(0);
    file.read(reinterpret_cast<char*>(&entry.tile), sizeof(Tile));
    if (!(entry.tile == tile))
        throw std::runtime_error("CRM terrain tile coordinates do not match.");
    file.read(reinterpret_cast<char*>(&checksum), sizeof(checksum));
    file.read(reinterpret_cast<char*>(&entry.overhang), sizeof(entry.overhang));
    entry.bytes.resize(static_cast<size_t>(size - header));
    file.read(reinterpret_cast<char*>(entry.bytes.data()), size - header);
    if (checksum != Checksum(entry))
        throw std::runtime_error("Corrupt CRM terrain tile.");
    m_incoming.emplace(tile, std::move(entry));
}

void SphTerrainCache::Wait() {
    if (m_io.valid()) {
        m_io.get();  // Keep failures observable on every subsequent step.
        m_io = {};
    }
}

bool SphTerrainCache::Ready() {
    if (m_io.valid() && m_io.wait_for(std::chrono::seconds(0)) != std::future_status::ready)
        return false;
    Wait();
    return true;
}

void SphTerrainCache::Prefetch(const std::vector<Tile>& strip) {
    Wait();
    m_incoming.clear();
    if (!m_disk_tiles)
        return;

    // Avoid filesystem lookups when moving into untouched terrain.
    std::vector<Tile> reads;
    for (auto t : strip) {
        if (t.x >= m_low.x && t.x <= m_high.x && t.y >= m_low.y && t.y <= m_high.y && !m_index.count(t))
            reads.push_back(t);
    }
    if (!reads.empty()) {
        m_io = std::async(std::launch::async, [this, reads = std::move(reads)] {
            if (!fs::is_directory(m_directory))
                throw std::runtime_error("CRM scratch directory is missing.");
            for (auto tile : reads)
                Read(tile);
        });
    }
}

const SphTerrainCache::Payload* SphTerrainCache::Find(Tile tile) const {
    auto it = m_index.find(tile);
    if (it != m_index.end())
        return &it->second->bytes;
    auto disk = m_incoming.find(tile);
    return disk != m_incoming.end() ? &disk->second.bytes : nullptr;
}

void SphTerrainCache::RemoveOverhang(unsigned int distance) {
    auto it = m_overhangs.find(distance);
    if (it == m_overhangs.end())
        throw std::logic_error("Unknown CRM terrain tile overhang.");
    if (--it->second == 0)
        m_overhangs.erase(it);
}

size_t SphTerrainCache::Commit(const std::vector<Tile>& strip, std::list<Entry> evicted) {
    size_t restored = 0;
    for (auto tile : strip) {
        auto it = m_index.find(tile);
        if (it == m_index.end())
            continue;
        m_memory_bytes -= it->second->bytes.capacity();
        RemoveOverhang(it->second->overhang);
        m_recent.erase(it->second);
        m_index.erase(it);
        ++restored;
    }

    std::vector<Tile> consumed;
    consumed.reserve(m_incoming.size());
    for (const auto& pair : m_incoming) {
        const auto& entry = pair.second;
        m_disk_bytes -= entry.bytes.size();
        RemoveOverhang(entry.overhang);
        consumed.push_back(entry.tile);
    }
    m_incoming.clear();
    m_disk_tiles -= consumed.size();
    m_disk_restores += consumed.size();
    restored += consumed.size();

    for (const auto& entry : evicted) {
        ++m_overhangs[entry.overhang];
        m_memory_bytes += entry.bytes.capacity();
    }

    // Spill the oldest entries first. Only index new tiles that will stay in RAM.
    std::list<Entry> writes;
    while (m_memory_bytes > m_budget) {
        auto& oldest = m_recent.empty() ? evicted : m_recent;
        const auto& entry = oldest.front();
        auto t = entry.tile;
        if (!m_disk_tiles)
            m_low = m_high = t;
        m_low = {std::min(m_low.x, t.x), std::min(m_low.y, t.y)};
        m_high = {std::max(m_high.x, t.x), std::max(m_high.y, t.y)};
        ++m_disk_tiles;
        m_disk_bytes += entry.bytes.size();
        m_largest_payload = std::max(m_largest_payload, entry.bytes.size());
        m_memory_bytes -= entry.bytes.capacity();
        if (!m_recent.empty())
            m_index.erase(t);
        writes.splice(writes.end(), oldest, oldest.begin());
    }
    for (auto it = evicted.begin(); it != evicted.end(); ++it)
        m_index.emplace(it->tile, it);
    m_recent.splice(m_recent.end(), evicted);

    if (!writes.empty() || !consumed.empty()) {
        if (m_directory.empty())
            CreateDirectory();
        m_io = std::async(std::launch::async, [this, writes = std::move(writes), consumed = std::move(consumed)] {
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
