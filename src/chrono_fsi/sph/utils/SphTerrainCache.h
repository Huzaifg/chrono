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
    const Payload* Find(Tile tile) const;  ///< after Wait, nullptr means undisturbed soil

    /// Consume the installed strip and move the oldest evictions to disk.
    size_t Commit(const std::vector<Tile>& strip, std::list<Entry> evicted);

    unsigned int MaxOverhang() const { return overhangs.empty() ? 0 : overhangs.rbegin()->first; }
    size_t Size() const { return recent.size() + disk_tiles; }
    size_t MemoryBytes() const { return memory_bytes; }
    size_t DiskTiles() const { return disk_tiles; }
    size_t DiskBytes() const { return disk_bytes; }
    size_t DiskRestores() const { return disk_restores; }

  private:
    void CreateDirectory();
    std::filesystem::path Filename(Tile tile) const;
    void Read(Tile tile);
    void Write(const Entry& entry) const;
    void RemoveOverhang(unsigned int distance);

    size_t budget;
    std::filesystem::path parent;
    std::filesystem::path directory;
    std::list<Entry> recent;
    std::map<Tile, std::list<Entry>::iterator> index;
    std::map<Tile, Entry> incoming;
    std::map<unsigned int, size_t> overhangs;  // at most one counter per particle spacing
    size_t memory_bytes = 0;
    size_t disk_tiles = 0;
    size_t disk_bytes = 0;
    size_t disk_restores = 0;
    Tile low{}, high{};
    size_t largest_payload = 0;
    std::shared_future<void> io;
};

}  // namespace sph
}  // namespace fsi
}  // namespace chrono

#endif
