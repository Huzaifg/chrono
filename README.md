Project CHRONO
==============

[![pipeline status](https://gitlab.com/uwsbel/chrono/badges/main/pipeline.svg)](https://gitlab.com/uwsbel/chrono/commits/main)
[![BSD License](http://www.projectchrono.org/assets/logos/chrono-bsd.svg)](https://projectchrono.org/license-chrono.txt)

## Features in this fork

This public fork regularly integrates changes from [Project Chrono’s `main` branch](https://github.com/projectchrono/chrono/tree/main). We develop our own improvements across Chrono, with a focus on the Continuum Representation Model (CRM) for deformable terrain.

The following features are available in this fork and have yet to land in upstream `main`.

<!-- Add each fork feature with its PR link and three bullets. Remove it when upstream main includes it. -->

### Local coordinates for distant CRM vehicles · [PR #11](https://github.com/Huzaifg/chrono/pull/11)

- Eligible FP32 simulations track sub-millimeter motion even when vehicles share a bed tens of kilometers apart.
- Each marker carries a one-meter coordinate frame. Crossing a frame boundary leaves terrain ownership unchanged.
- Use `GetParticlePositions()` for double-precision world positions. Native device views retain solver precision.

### Stable CRM forces at zero pressure · [PR #10](https://github.com/Huzaifg/chrono/pull/10)

- In μ(I) soil, a small stress trace can remain after pressure is clamped to zero.
- The solver ignores roundoff in that trace so it cannot trigger an artificial tensile force from a neighbor.
- The check runs once per particle and leaves resolved tension and Modified Cam Clay unchanged.

### Resident tile lookup for CRM terrain · [PR #9](https://github.com/Huzaifg/chrono/pull/9)

- Shared windows search a sorted list of resident tiles. The lookup uses no memory for gaps between vehicles.
- Single windows compute tile ranks directly. Both paths preserve the existing particle order for a fixed domain.
- With two VIPERs 20 km apart, peak host RAM fell from 3,054 to 342 MiB and sampled VRAM from 3,776 to 1,060 MiB.

### Sparse SPH neighbor search · [PR #8](https://github.com/Huzaifg/chrono/pull/8)

- The default grid stores occupied 4 × 4 × 4 blocks of cells. Empty space between vehicles and across elevation changes adds no blocks.
- Large grids use 64-bit cell keys. Neighbor lists keep 32-bit offsets and the same traversal order as the dense grid.
- For compact, densely filled domains, set `SPHParameters::neighbor_search_method` to `NeighborSearchMethod::DENSE` before initialization.

### Reproducible neighbor order for lazy CRM beds · [PR #7](https://github.com/Huzaifg/chrono/pull/7)

- Lazy windows use each particle’s original tile and lattice site to break ties within a search cell.
- The solver caches the order between tile exchanges. Only lazy beds need this ordering map.
- Matched CUDA tests reproduced fully resident vehicle loads and soil state bit for bit with the same lattice and search schedule.

### Shared CRM terrain for multiple vehicles · [PR #6](https://github.com/Huzaifg/chrono/pull/6)

- Create one lazy terrain window with a center per vehicle and an odd grid width that covers their maximum spread.
- Call `SynchronizeWindows` before each coupled step. Overlapping windows share the same soil and bottom markers.
- As vehicles separate and rejoin, only tiles outside every window leave the GPU. Returning vehicles encounter the same tracks.

### Moving soil across CRM tiles · [PR #5](https://github.com/Huzaifg/chrono/pull/5)

- Set `ownership` to `ChFsiTerrainWindow::Ownership::LAZY` to push soil across tile boundaries.
- Each window shift reuses vacated particle slots. Set `extra_particles` to accommodate piles that increase the resident count.
- Revisiting a tile restores the displaced soil, including piles and empty excavations.

### Vertical floating origin for CRM terrain · [PR #4](https://github.com/Huzaifg/chrono/pull/4)

- Set `vertical_origin_step` to follow changes in elevation while keeping the GPU search grid compact.
- Supply world elevations through the existing height callback and read particle positions in world coordinates.
- Tile-local heights preserve small deformations as terrain leaves the window and returns.

### Bounded CPU memory for CRM terrain · [PR #3](https://github.com/Huzaifg/chrono/pull/3)

- `host_cache_bytes` limits compressed soil data in RAM to 128 MiB by default. Set it to zero to send all changed tiles to disk.
- Older tiles move to temporary files in `cache_directory`. Use a disk-backed directory with room for the disturbed terrain.
- The window prefetches tiles on the return trip and restores the full particle state without quantization.

### Streaming terrain for long rover drives · [PR #2](https://github.com/Huzaifg/chrono/pull/2)

- `ConstructStreamingPatch` keeps a fixed number of tiles around the rover, so longer routes need no extra GPU memory.
- Local coordinates preserve small displacements in single precision (FP32) far from the world origin.
- The window generates untouched soil on demand and preserves wheel tracks when the rover returns.

### Moving active domains for wheels · [PR #1](https://github.com/Huzaifg/chrono/pull/1)

- `SetActiveDomainCylinder` activates a full-depth cylinder of soil around each coupled rigid body.
- The footprint follows the wheel center, ignores wheel spin and combines with active boxes in the same world.
- Only active soil and its neighbor halo enter the sort and neighbor search. Inactive soil stays in memory with its deformation and stress.

### Independent CRM worlds on one GPU · [Fork changes](https://github.com/Huzaifg/chrono/compare/993497459f42061d8d2139f76572845f280d634b...0424e908fb1507d662aa8b8807c2dda980f20be0) · [Upstream PR #913](https://github.com/projectchrono/chrono/pull/913)

- `ChFsiCrmBatch` runs multiple simulations with separate soil states, multibody systems and controllers.
- Worlds share GPU sorting, neighbor search and force evaluation. Their particles can occupy the same coordinates without interacting.
- Each world can couple rigid bodies, ANCF cables and shells. OpenMP advances the CPU systems in parallel after the first step.

### Fused CRM force and XSPH evaluation · [Commit 9934974](https://github.com/Huzaifg/chrono/commit/993497459f42061d8d2139f76572845f280d634b)

- The CRM force kernel computes XSPH velocity smoothing in the same pass, even for a single simulation.
- Reusing particle data avoids a second neighbor traversal and a separate GPU kernel launch.
- Fixed-step CRM selects this path automatically with XSPH, the cubic spline kernel and bilateral artificial viscosity.

## About Project Chrono

Distributed under a permissive BSD license, Chrono is an open-source multi-physics package used to model and simulate:
-	dynamics of large systems of connected rigid bodies governed by differential-algebraic equations (DAE)
-	dynamics of deformable bodies governed by partial differential equations (PDE)
-	granular dynamics using either a non-smooth contact formulation resulting in differential  variational inequality (DVI) problems or a smooth contact formulation resulting in DAEs
-	fluid-solid interaction problems whose dynamics is governed by coupled DAEs and PDEs
-	first-order dynamic systems governed by ordinary differential equations (ODE)
-	sensors (camera, LiDAR, GPS, IMU, SPAD) to support simulation in robotics and autonomous agents via a ROS2 interface

Chrono provides a mature and stable code base that continues to be augmented with new features and modules.  The core functionality of Chrono provides support for the modeling, simulation, and visualization of rigid and flexible multibody systems with additional capabilities offered through optional modules. These modules provide support for additional classes of problems (e.g., granular dynamics and fluid-solid interaction), modeling and simulation of specialized systems (such as ground vehicles and robots), co-simulation, run-time visualization, post-processing, interfaces to external linear solvers, or specialized parallel computing algorithms (multi-core, GPU, and distributed) for large-scale simulations.

Used in many different scientific and engineering problems by researchers from academia, industry, and federal government, Chrono has mature support for multibody dynamics, finite element analysis, granular dynamics, fluid-solid interaction, ground vehicle simulation, robotics, embodied AI, and terramechanics.  

Implemented almost entirely in C++, Chrono also provides Python and C# APIs. The build system is based on CMake. Chrono is platform-independent and is actively tested on Linux, Windows, and MacOS using a variety of compilers.

- [Project website](http://projectchrono.org/)
- [Build and install instructions](https://api.projectchrono.org/install_guides.html)


### Documentation

- C++ API reference
  - [Main development branch](http://api.projectchrono.org/)
  - [Release 10.0.0](http://api.projectchrono.org/10.0.0/)
  - [Release 9.0.0](http://api.projectchrono.org/9.0.0/)
- Python interface
  - [PyChrono](https://api.projectchrono.org/pychrono_introduction.html)
- **AMD GPUs (ROCm)** — [Chrono on AMD GPUs (ROCm)](docs/README_AMD_GPU.md) (CPU PyChrono vs HIP/FSI, CMake hints, `ROCR_VISIBLE_DEVICES`)
- Reference manuals
  - [Core module](https://api.projectchrono.org/manual_root.html)
  - [Chrono::Vehicle module](https://api.projectchrono.org/manual_vehicle.html)

### Agent Guidance

If you are using a coding agent to work with this repository, see `AGENTS.md`. It describes the recommended workflow for both Chrono developers and external users, including build setup, template projects, module manuals, demos, and contribution expectations. If you use Claude locally, the recommended setup is to create a local symlink instead of a copy:

```
ln -s AGENTS.md CLAUDE.md
```

### Contributing

Please report bugs as [GitHub issues](https://github.com/projectchrono/chrono/issues/new/choose); we do not accept pull requests that fix bugs. See [CONTRIBUTING.md](CONTRIBUTING.md) for the reasons, what a bug report should contain, and which pull requests we accept.

### Support

- [Google Groups user forum](https://groups.google.com/g/projectchrono)

### Note on Chrono repository structure

The structure of the Chrono git repository was changed as follows:
- The main development branch is now called `main` (previously `develop`)
- The `master` branch, now obsolete, was deleted
- Releases are located in branches named `release/*.*` and have tags of the form `*.*.*`
