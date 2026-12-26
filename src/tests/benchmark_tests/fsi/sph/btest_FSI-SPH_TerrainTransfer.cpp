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
// Compare handoffs on an untouched bed and across a cut made by a prescribed blade.
// Default: time only the shifts, holding the blade still during cache round trips.
// With --revisit, time a continuous cut followed by a raised return over the same soil.
// =============================================================================

#include <algorithm>
#include <chrono>
#include <cmath>
#include <iostream>
#include <stdexcept>
#include <string>
#include <vector>

#include "chrono/physics/ChSystemSMC.h"
#include "chrono_fsi/sph/ChFsiProblemSPH.h"

using namespace chrono;
using namespace chrono::fsi;
using namespace chrono::fsi::sph;

namespace {

using Mode = ChFsiTerrainWindow::Ownership;
using Clock = std::chrono::steady_clock;

enum class Case { FLAT, CUT, REVISIT };

void Measure(Mode mode, int side, int cells, int layers, Case run) {
    const char* label = mode == Mode::MATERIAL ? "material" : "lazy";
    const bool cut = run == Case::CUT;
    const double dx = 1.0 / 32;
    const double dt = 0.00025;
    const double pitch = cells * dx;
    const int tile = cells * cells * layers;
    const int nominal = side * side * tile;

    ChSystemSMC sys;
    ChFsiProblemCartesian fsi(dx, &sys);
    fsi.SetVerbose(false);
    auto sph = fsi.GetFluidSystemSPH();
    auto coupled = fsi.GetFsiSystemSPH();
    fsi.SetGravitationalAcceleration({0, 0, -1.62});
    ChFsiFluidSystemSPH::SoilProperties soil;
    soil.density = 1580;
    soil.Young_modulus = 1e6;
    soil.Poisson_ratio = 0.3;
    fsi.SetCrmSPH(soil);
    ChFsiFluidSystemSPH::SPHParameters params;
    params.initial_spacing = dx;
    params.d0_multiplier = 1.2;
    params.num_proximity_search_steps = 4;
    params.viscosity_method = ViscosityMethod::ARTIFICIAL_BILATERAL;
    fsi.SetSPHParameters(params);
    fsi.SetStepSizeCFD(dt);
    fsi.SetStepsizeMBD(dt);

    auto blade = chrono_types::make_shared<ChBody>();
    blade->SetFixed(true);
    blade->SetPos({0, 0, 4 * dx});
    sys.AddBody(blade);
    fsi.AddRigidBodyBox(blade, ChFramed(VNULL), {3 * dx, 10 * dx, 7 * dx});
    fsi.SetActiveDomainCylinder(0.44);
    ChFsiTerrainWindow::Config cfg;
    cfg.tile_cells = cells;
    cfg.tiles_per_side = side;
    cfg.layers = layers;
    cfg.ownership = mode;
    cfg.extra_particles = tile;
    cfg.vertical_origin_step = 0.25;
    if (run == Case::REVISIT)
        cfg.host_cache_bytes = 0;
    // Hold the window fixed for isolated handoffs so every method starts with the same solver order.
    auto tracker = run == Case::REVISIT ? blade : chrono_types::make_shared<ChBody>();
    auto& window = fsi.ConstructStreamingPatch(cfg, tracker);
    fsi.Initialize();

    double impulse = 0;
    if (run == Case::REVISIT) {
        coupled->SynchronizeDevice();
        auto start = Clock::now();
        for (int i = 0; i < 15000; ++i) {
            double t = i * dt;
            // Lower into the bed, cut 1.5 m, lift 0.25 m and return.
            double x = 0.625 * std::clamp(t - 0.125, 0., 2.4) - 1.5 * std::clamp(t - 2.65, 0., 1.);
            double z = dx * (4 - 2 * std::min(1., t / 0.125)) + 2 * std::clamp(t - 2.525, 0., 0.125);
            double vx = t >= 0.125 && t < 2.525 ? 0.625 : t >= 2.65 && t < 3.65 ? -1.5 : 0;
            double vz = t < 0.125 ? -0.5 : t >= 2.525 && t < 2.65 ? 2 : 0;
            blade->SetPos({x, 0, z});
            blade->SetPosDt({vx, 0, vz});
            fsi.DoStepDynamics(dt);
            impulse += dt * fsi.GetFsiBodyForce(blade).x();
            auto stats = window.GetStats();
            if (sph->GetNumFluidMarkers() + stats.spatial_out != nominal + stats.spatial_in)
                throw std::runtime_error("Unbalanced soil transfer");
        }
        coupled->SynchronizeDevice();
        double ms = std::chrono::duration<double, std::milli>(Clock::now() - start).count();
        auto end = window.GetStats();
        if (end.shifts != 6 || !end.disk_restores || !std::isfinite(impulse))
            throw std::runtime_error("Incomplete moving-blade revisit");
        // Count the complete swept strip, including soil pushed beyond the original window.
        size_t resident = sph->GetNumFluidMarkers();
        size_t total = resident;
        for (int j = 1; j <= 3; ++j) {
            blade->SetPos({j * pitch, 0, 10 * dx});
            window.Synchronize(blade->GetPos());
        }
        auto front = sph->GetParticlePositions(MarkerGroup::FLUID);
        total += std::count_if(front.begin(), front.end(), [=](const auto& p) { return p.x() >= 0.5 * side * pitch; });
        if (total != size_t(nominal + 3 * side * tile))
            throw std::runtime_error("Particle count changed across the swept strip");
        std::cout << "revisit," << label << "," << ms << "," << impulse << "," << end.shifts << "," << end.disk_restores << "," << end.peak_particles << "," << resident << ","
                  << end.relocations << "," << total << std::endl;
        return;
    }

    if (cut) {
        for (int i = 0; i < 3200; ++i) {
            double t = i * dt;
            double x = std::clamp(t - 0.125, 0.0, 0.6) * 0.625;
            blade->SetPos({x, 0, dx * (4 - 2 * std::min(1., t / 0.125))});
            blade->SetPosDt({t >= 0.125 && t < 0.725 ? 0.625 : 0, 0, t < 0.125 ? -0.5 : 0});
            fsi.DoStepDynamics(dt);
            impulse += dt * fsi.GetFsiBodyForce(blade).x();
        }
        if (!std::isfinite(impulse))
            throw std::runtime_error("Nonfinite blade reaction");
    }
    coupled->SynchronizeDevice();
    auto initial = sph->GetParticlePositions(MarkerGroup::FLUID);
    auto left = std::count_if(initial.begin(), initial.end(), [=](const auto& p) { return p.x() < pitch / 2; });
    int net = (side / 2 + 1) * side * tile - int(left);

    if (cut && (!net || !impulse))
        throw std::runtime_error("Blade failed to move soil across the tile boundary");

    auto shift = [&](int j) {
        auto p = ChVector3d(j * pitch, 0, 4 * dx);
        blade->SetPos(p);
        if (!window.Synchronize(p))
            throw std::runtime_error("Expected a terrain shift");
        coupled->SynchronizeDevice();
    };
    int r = side / 2;
    for (int j = 1; j <= r; ++j)
        shift(j);
    auto before = window.GetStats();
    std::vector<double> samples;
    for (int i = 0; i < 86; ++i) {
        auto begin = Clock::now();
        shift(i % 2 == 0 ? r + 1 : r);
        double ms = std::chrono::duration<double, std::milli>(Clock::now() - begin).count();
        if (i >= 6)
            samples.push_back(ms);
        int expected = nominal + (mode != Mode::MATERIAL && i % 2 == 0 ? net : 0);
        if (sph->GetNumFluidMarkers() != size_t(expected))
            throw std::runtime_error("Spatial count disagrees with the cut");
    }
    auto end = window.GetStats();
    for (int j = r - 1; j >= 0; --j)
        shift(j);
    auto restored = sph->GetParticlePositions(MarkerGroup::FLUID);
    auto less = [](const auto& p, const auto& q) {
        if (p.x() != q.x())
            return p.x() < q.x();
        if (p.y() != q.y())
            return p.y() < q.y();
        return p.z() < q.z();
    };
    std::sort(initial.begin(), initial.end(), less);
    std::sort(restored.begin(), restored.end(), less);
    if (initial != restored)
        throw std::runtime_error("Round trip changed soil positions");
    std::sort(samples.begin(), samples.end());
    std::cout << "transfer," << label << "," << side << "," << nominal << "," << cut << "," << net << "," << impulse << "," << samples[40] << "," << samples[75] << ","
              << sph->GetEstimatedDeviceBytes() << "," << (end.relocations - before.relocations) / 86. << "," << (end.downloaded_bytes - before.downloaded_bytes) / 86.
              << std::endl;
}

}  // namespace

int main(int argc, char** argv) {
    if (argc == 2 && std::string(argv[1]) == "--revisit") {
        std::cout << "case,mode,elapsed_ms,impulse_Ns,shifts,disk_restores,peak_particles,final_particles,retained_rewrites,swept_particles" << std::endl;
        Measure(Mode::LAZY, 5, 16, 8, Case::REVISIT);
        return 0;
    }
    if (argc != 1)
        throw std::invalid_argument("Expected no arguments or --revisit");
    std::cout << "case,mode,side,particles,blade,net_crossing,impulse_Ns,median_ms,p95_ms,device_bytes,retained_rewrites,download_bytes" << std::endl;
    for (auto mode : {Mode::MATERIAL, Mode::LAZY}) {
        Measure(mode, 5, 48, 12, Case::FLAT);
        Measure(mode, 9, 32, 8, Case::FLAT);
        Measure(mode, 15, 16, 12, Case::FLAT);
        Measure(mode, 5, 16, 8, Case::CUT);
    }
}
