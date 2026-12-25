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

#ifndef SPH_TERRAIN_CACHE_H
#define SPH_TERRAIN_CACHE_H

#include <cstddef>
#include <filesystem>
#include <future>
#include <list>
#include <map>
#include <string>
#include <vector>

namespace chrono {
namespace fsi {
namespace sph {

/// Lossless storage for changed tiles outside a single CRM window.
class SphTerrainCache {
  public:
    struct Tile {
        int x, y;
        bool operator==(Tile b) const { return x == b.x && y == b.y; }
        bool operator<(Tile b) const { return x == b.x ? y < b.y : x < b.x; }
    };

    using Payload = std::vector<unsigned char>;

    struct Entry {
        Tile tile;
        Payload bytes;
        unsigned int overhang;
    };

    SphTerrainCache(size_t budget, const std::string& directory);
    ~SphTerrainCache();
    SphTerrainCache(const SphTerrainCache&) = delete;
    SphTerrainCache& operator=(const SphTerrainCache&) = delete;

    /// Read a predicted strip without consuming it. A turn may replace the prediction.
    void Prefetch(const std::vector<Tile>& strip);
    bool Ready();
    void Wait();

    /// Look up a tile after Wait(). A miss means undisturbed soil.
    const Payload* Find(Tile tile) const;

    /// Consume the installed strip and move the oldest evictions to disk.
    size_t Commit(const std::vector<Tile>& strip, std::list<Entry> evicted);

    unsigned int MaxOverhang() const { return m_overhangs.empty() ? 0 : m_overhangs.rbegin()->first; }
    size_t Size() const { return m_recent.size() + m_disk_tiles; }
    size_t MemoryBytes() const { return m_memory_bytes; }
    size_t DiskTiles() const { return m_disk_tiles; }
    size_t DiskBytes() const { return m_disk_bytes; }
    size_t DiskRestores() const { return m_disk_restores; }

  private:
    void CreateDirectory();
    std::filesystem::path Filename(Tile tile) const;
    void Read(Tile tile);
    void Write(const Entry& entry) const;
    void RemoveOverhang(unsigned int distance);

    const size_t m_budget;
    const std::filesystem::path m_parent;
    std::filesystem::path m_directory;
    std::list<Entry> m_recent;
    std::map<Tile, std::list<Entry>::iterator> m_index;
    std::map<Tile, Entry> m_incoming;
    std::map<unsigned int, size_t> m_overhangs;  // at most one counter per particle spacing
    size_t m_memory_bytes = 0;
    size_t m_disk_tiles = 0;
    size_t m_disk_bytes = 0;
    size_t m_disk_restores = 0;
    Tile m_low{};
    Tile m_high{};
    size_t m_largest_payload = 0;
    std::shared_future<void> m_io;  // One read or write batch at a time.
};

}  // namespace sph
}  // namespace fsi
}  // namespace chrono

#endif
