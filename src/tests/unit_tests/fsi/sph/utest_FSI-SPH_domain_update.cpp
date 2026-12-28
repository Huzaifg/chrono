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
//
// Unit test for post-initialization computational-domain updates (the mechanism
// used by the CRMTerrain moving patch). A domain update issued after
// Initialize() must reach the DEVICE parameters, not only the host copy.
//
// Setup: a static periodic fluid box. After Initialize(), the computational
// domain is translated along +x. Fluid particles that fall below the new lower
// x-boundary must be wrapped by the periodic-boundary kernel to the far end of
// the NEW domain within a few steps. That wrap is executed on the device using
// paramsD.cMin/cMax, so observing it proves the update propagated to the GPU.
//
// Also checks the safety rails: a post-init domain update that changes the
// domain SIZE (grid dimensions) must throw and leave the domain unchanged, and
// a post-init update that changes the boundary-condition types must throw.
//
// =============================================================================

#include <algorithm>
#include <array>
#include <cmath>
#include <functional>
#include <iostream>
#include <stdexcept>
#include <string>
#include <tuple>

#include "chrono/physics/ChSystemSMC.h"

#include "chrono/utils/ChBodyGeometry.h"
#include "chrono_fsi/sph/ChFsiProblemSPH.h"
#include "chrono_fsi/sph/ChFsiSystemSPH.h"

using namespace chrono;
using namespace chrono::fsi;
using namespace chrono::fsi::sph;

double bxDim = 0.1;
double byDim = 0.1;
double bzDim = 0.1;
double initial_spacing = 0.01;
double dt = 2e-4;

int num_failures = 0;

void ExpectThrow(const std::string& name, std::function<void()> f) {
    try {
        f();
        std::cout << "FAIL (no throw): " << name << std::endl;
        num_failures++;
    } catch (const std::runtime_error&) {
        std::cout << "  ok (rejected): " << name << std::endl;
    }
}

void Check(const std::string& name, bool cond) {
    if (cond) {
        std::cout << "  ok:            " << name << std::endl;
    } else {
        std::cout << "FAIL:           " << name << std::endl;
        num_failures++;
    }
}

// Each step crosses a frame boundary but is smaller than one FP32 spacing at 20 km.
void TestDistantParticles() {
    ChSystemSMC solid;
    ChFsiFluidSystemSPH soil;
    ChFsiSystemSPH system(&solid, &soil);
    system.SetVerbose(false);
    system.SetGravitationalAcceleration(VNULL);
    soil.SetCrmSPH(ChFsiFluidSystemSPH::SoilProperties());
    ChFsiFluidSystemSPH::SPHParameters params;
    params.initial_spacing = 1.0 / 32;
    params.d0_multiplier = 1.25;
    soil.SetSPHParameters(params);
    const double start = 20000.5 - 0.000025;
    for (int side : {-1, 1})
        soil.AddSPHParticle(ChVector3d(side * start, 0, 0), ChVector3d(side * 0.1, 0, 0));
    soil.SetComputationalDomain(ChAABB(ChVector3d(-20480, -1, -1), ChVector3d(20480, 1, 1)), BC_NONE);
    system.SetStepSizeCFD(0.0005);
    system.SetStepsizeMBD(0.0005);
    system.Initialize();
    system.DoStepDynamics(0.0005);
    const auto pos = soil.GetParticlePositions();
    const double end = start + 0.00005;
    Check("sub-millimeter motion across distant coordinate frames", pos.size() == 2 && std::abs(pos[0].x() + end) < 1e-7 && std::abs(pos[1].x() - end) < 1e-7);
    const ChVector3d box(1e-5, 1, 1);
    const auto selected = soil.FindParticlesInBox(ChFramed(ChVector3d(end, 0, 0), QUNIT), box);
    Check("distant box distinguishes the two positions", selected.size() == 1 && soil.FindParticlesInBox(ChFramed(ChVector3d(start, 0, 0), QUNIT), box).empty());
    const auto points = soil.GetPositions(selected);
    Check("selected marker has world coordinates", points.size() == 1 && pos.size() == 2 && points.front().x == Real(pos[1].x()));
}

using Ownership = ChFsiTerrainWindow::Ownership;

// Move the entire original bed out of the window and back without integrating during the trip.
std::vector<ChVector3d> TestStreamingPatch(const ChVector3d& origin, bool disk_only, Ownership mode = Ownership::MATERIAL) {
    ChSystemSMC sys;
    // A non-binary pitch exposes cumulative drift if the global lattice uses FP32 spacing.
    const double dx = 0.02;
    const double offset = 1.0 / 1024;
    ChFsiProblemCartesian fsi(dx / 2, &sys);  // SetSPHParameters below supplies the final spacing.
    auto sph = fsi.GetFluidSystemSPH();
    fsi.SetGravitationalAcceleration(ChVector3d(0, 0, -9.81));
    ChFsiFluidSystemSPH::SoilProperties soil;
    soil.density = 1700;
    soil.Young_modulus = 1e6;
    soil.Poisson_ratio = 0.3;
    fsi.SetCrmSPH(soil);
    ChFsiFluidSystemSPH::SPHParameters params;
    params.initial_spacing = dx;
    params.d0_multiplier = 1.2;
    params.num_proximity_search_steps = 3;
    params.viscosity_method = ViscosityMethod::ARTIFICIAL_BILATERAL;
    fsi.SetSPHParameters(params);
    fsi.SetStepSizeCFD(1e-4);
    fsi.SetStepsizeMBD(1e-4);
    auto body = chrono_types::make_shared<ChBody>();
    body->SetFixed(true);
    // At 40 km this sub-millimeter offset would disappear if cast to float before subtracting the origin.
    const ChVector3d start = origin + ChVector3d(offset, -offset, 0.035);
    body->SetPos(start);
    sys.AddBody(body);
    fsi.AddRigidBodySphere(body, VNULL, 0.03, false);
    fsi.SetActiveDomainCylinder(0.09);
    ChFsiTerrainWindow::Config config;
    if (mode == Ownership::LAZY)
        fsi.GetFsiSystemSPH()->SetCouplingScheme(ChFsiSystem::CouplingScheme::SEQUENTIAL);
    config.ownership = mode;
    config.extra_particles = 384;
    config.tile_cells = 8;
    config.tiles_per_side = 5;
    config.layers = 6;
    const double rise = origin.z() == 0 ? dx : 0.03125;
    config.vertical_origin_step = origin.z() == 0 ? 0 : rise;
    config.min_height = -config.vertical_origin_step;
    config.max_height = rise;
    if (disk_only)
        config.host_cache_bytes = 0;
    config.height = [rise, origin](double x, double y) { return origin.z() + (x - origin.x() < -0.2 || y - origin.y() > 0.2 ? rise : 0); };
    auto& window = fsi.ConstructStreamingPatch(config, body);
    size_t side = config.tiles_per_side * config.tile_cells;
    Check("resident counts before initialization",
          fsi.GetNumSPHParticles() == side * side * config.layers && fsi.GetNumBoundaryBCEMarkers() == side * side * sph->GetNumBCELayers());
    fsi.Initialize();
    Check("streamed depth excludes surface relief", fsi.GetSPHDepth() == (config.layers - 1) * dx);
    for (int i = 0; i < 3; ++i)
        fsi.DoStepDynamics(1e-4);

    // Prescribe a new pose so the last exchange differs from both initialization and the return pose.
    const auto start_markers = sph->GetParticlePositions(MarkerGroup::SOLID);
    body->SetPos(start + ChVector3d(offset, 0, 0));
    fsi.DoStepDynamics(1e-4);
    const auto exchanged = sph->GetParticlePositions(MarkerGroup::SOLID);

    auto snapshot = [&] {
        auto fluid = MarkerGroup::FLUID;
        return std::make_tuple(sph->GetParticlePositions(fluid), sph->GetParticleVelocities(fluid), sph->GetParticleFluidProperties(fluid),
                               sph->GetParticleStressDiagonal(fluid), sph->GetParticleStressOffDiagonal(fluid));
    };
    auto initial = snapshot();
    const auto& points = std::get<0>(initial);
    Check("soil positions use the world frame", !points.empty() && (points.front() - origin).Length() < 1);
    auto ids = sph->FindParticlesInBox(ChFramed(origin), ChVector3d(1, 1, 1), MarkerGroup::FLUID);
    Check("world-space marker query covers the bed", ids.size() == points.size() && !ids.empty());
    bool bounds_follow = true;
    bool pose_preserved = !exchanged.empty() && exchanged != start_markers;
    for (int i : {1, 2, 3, 4, 5, 4, 3, 2, 1, 0}) {
        body->SetPos(start + ChVector3d(-i * dx * config.tile_cells, i * dx * config.tile_cells, 0));
        window.Synchronize(body->GetPos());
        const auto markers = sph->GetParticlePositions(MarkerGroup::SOLID);
        pose_preserved &= std::equal(markers.begin(), markers.end(), exchanged.begin(), exchanged.end(), [](const auto& a, const auto& b) { return a.Equals(b, 1e-7); });
        const double z = origin.z() + (i >= 2 ? config.vertical_origin_step : 0);
        bounds_follow &= window.GetSoilBounds().max.z() == z + config.max_height;
        if (i == 5) {
            const auto cache = window.GetStats();
            Check("evicted soil respects the RAM budget", cache.cached_bytes <= config.host_cache_bytes);
            if (disk_only)
                Check("changed tiles spill to disk", cache.disk_tiles == cache.cached_tiles && cache.disk_bytes > 0);
            else
                Check("changed tiles fit in memory", cache.disk_tiles == 0 && cache.cached_bytes > 0);
        }
        for (const auto& center : {sph->GetComputationalDomain().Center(), fsi.GetComputationalDomain().Center(), fsi.GetSPHBoundingBox().Center()}) {
            bounds_follow &= std::abs(center.x() - body->GetPos().x() + offset) < 1e-10 && std::abs(center.y() - body->GetPos().y() - offset) < 1e-10;
        }
    }
    Check("domain and soil bounds follow the tile center", bounds_follow);
    auto stats = window.GetStats();
    auto final = snapshot();
    // Spatial handoffs may permute solver slots. Compare complete records, including velocity and stress.
    auto ordered = [](const auto& sample) {
        std::vector<std::array<double, 15>> records(std::get<0>(sample).size());
        for (size_t i = 0; i < records.size(); ++i) {
            int j = 0;
            auto append = [&](const auto& v) {
                for (int k = 0; k < 3; ++k)
                    records[i][j++] = v.at(i)[k];
            };
            std::apply([&](const auto&... fields) { (append(fields), ...); }, sample);
        }
        std::sort(records.begin(), records.end());
        return records;
    };
    bool exact = mode == Ownership::MATERIAL ? initial == final : ordered(initial) == ordered(final);
    Check("streamed soil returns exactly after diagonal reversal", exact && stats.restored > 0 && stats.cached_tiles == 0);
    Check("restored tiles release storage", stats.disk_restores == (disk_only ? stats.restored : 0) && stats.cached_bytes == 0 && stats.disk_bytes == 0);
    Check("shifts preserve the last exchanged rigid pose", pose_preserved && sph->GetParticlePositions(MarkerGroup::SOLID) == exchanged);
    fsi.DoStepDynamics(1e-4);
    Check("the next exchange updates the rigid pose", sph->GetParticlePositions(MarkerGroup::SOLID) == start_markers);
    return sph->GetParticleVelocities(MarkerGroup::FLUID);
}

// A disturbed tile under both requests must survive separation, disk eviction and reunion exactly once.
auto TestSharedWindows(bool move, int span) {
    ChSystemSMC sys;
    ChFsiFluidSystemSPH sph;
    ChFsiSystemSPH fsi(&sys, &sph);
    fsi.SetVerbose(false);
    fsi.SetCouplingScheme(ChFsiSystem::CouplingScheme::SEQUENTIAL);
    fsi.SetStepSizeCFD(0.0001);
    fsi.SetStepsizeMBD(0.0001);
    ChFsiFluidSystemSPH::SoilProperties soil;
    soil.density = 1700;
    soil.Young_modulus = 1e6;
    soil.Poisson_ratio = 0.3;
    sph.SetCrmSPH(soil);
    ChFsiFluidSystemSPH::SPHParameters params;
    params.initial_spacing = 0.015625;
    params.d0_multiplier = 1.2;
    params.viscosity_method = ViscosityMethod::ARTIFICIAL_BILATERAL;
    sph.SetSPHParameters(params);
    fsi.SetGravitationalAcceleration(ChVector3d(0, 0, -1.62));
    sph.SetActiveDomainCylinder(0.08);
    auto body = chrono_types::make_shared<ChBody>();
    body->SetFixed(true);
    body->SetPos(ChVector3d(0, 0, 0.025));
    sys.AddBody(body);
    auto shape = chrono_types::make_shared<utils::ChBodyGeometry>();
    shape->coll_spheres.emplace_back(VNULL, 0.035);
    fsi.AddRigidBody(body, shape, false);
    ChFsiTerrainWindow::Config config;
    config.ownership = Ownership::LAZY;
    config.tile_cells = 8;
    config.tiles_per_side = 5;
    config.layers = 6;
    config.host_cache_bytes = 0;
    config.extra_particles = 512;
    config.max_height = 0.02;
    config.height = [](double x, double y) { return x < -0.2 && y > 0 ? 0.015625 : 0.; };
    std::vector<ChVector3d> centers(2, VNULL);
    ChFsiTerrainWindow window(sph, config, centers, span);
    fsi.Initialize();
    for (int i = 0; i < 3; ++i)
        fsi.DoStepDynamics(0.0001);
    auto snapshot = [&]() {
        auto pos = sph.GetParticlePositions(MarkerGroup::FLUID);
        auto vel = sph.GetParticleVelocities(MarkerGroup::FLUID);
        auto stress = sph.GetParticleStressDiagonal(MarkerGroup::FLUID);
        auto shear = sph.GetParticleStressOffDiagonal(MarkerGroup::FLUID);
        auto props = sph.GetParticleFluidProperties(MarkerGroup::FLUID);
        std::vector<std::array<double, 15>> records;
        for (size_t j = 0; j < pos.size(); ++j)
            records.push_back({pos[j].x(), pos[j].y(), pos[j].z(), vel[j].x(), vel[j].y(), vel[j].z(), stress[j].x(), stress[j].y(), stress[j].z(), shear[j].x(), shear[j].y(),
                               shear[j].z(), props[j].x(), props[j].y(), props[j].z()});
        std::sort(records.begin(), records.end());
        return records;
    };
    auto advance = [&]() {
        fsi.DoStepDynamics(0.0001);
        return std::make_tuple(snapshot(), fsi.GetFsiBodyForce(0), fsi.GetFsiBodyTorque(0));
    };
    if (!move)
        return advance();

    auto before = snapshot();
    bool valid = !window.SynchronizeWindows(centers);
    try {
        window.SynchronizeWindows({ChVector3d(0.25, 0, 0), VNULL});
        valid = false;
    } catch (const std::out_of_range&) {
        valid &= !window.SynchronizeWindows(centers) && window.GetNumResidentTiles() == 25;
    }
    for (int i : {1, 2, 3, 4, 5, 4, 3, 2, 1, 0}) {
        centers[0].x() = i * 0.125;
        centers[1].x() = -centers[0].x();
        body->SetPos(centers[0] + ChVector3d(0, 0, 0.025));
        window.SynchronizeWindows(centers);
        auto stats = window.GetStats();
        size_t tiles = 5 * (5 + std::min(5, 2 * i));
        valid &= window.GetNumResidentTiles() == tiles && sph.GetNumBoundaryMarkers() == tiles * 64 * sph.GetNumBCELayers();
        valid &= before.size() + stats.spatial_in == window.GetNumSPHParticles() + stats.spatial_out;
        if (i == 5) {
            valid &= stats.disk_tiles > 0;
            body->SetPos(ChVector3d(0, 0, 0.025));
            try {
                window.SynchronizeWindows(centers);
                valid = false;
            } catch (const std::out_of_range&) {
                // The gap is inside the global bounds but has no soil.
            }
        }
    }
    Check("shared tiles, bottom markers and spatial handoffs", valid && window.GetStats().disk_restores > 0);
    Check("split and reunion preserve disturbed soil", before == snapshot());
    auto result = advance();
    Check("rigid force after reunion", std::isfinite(std::get<1>(result).Length()));
    return result;
}

int main(int argc, char* argv[]) {
    TestDistantParticles();

    // The next step must match an uninterrupted bed after a round trip without integration.
    // The larger domain would require more than INT_MAX entries in a dense tile map.
    for (int span : {15, 50001}) {
        auto reference = TestSharedWindows(false, span);
        Check("canonical ordering after reunion", TestSharedWindows(true, span) == reference);
    }
    auto near_vel = TestStreamingPatch(VNULL, false);
    auto far_vel = TestStreamingPatch(ChVector3d(40000, -40000, 0), true);
    Check("translation preserves the resumed soil velocity field", near_vel == far_vel);
    for (auto mode : {Ownership::MATERIAL, Ownership::LAZY})
        TestStreamingPatch(ChVector3d(40000, -40000, 5225.5), true, mode);
    ChSystemSMC sysMBS;
    ChFsiProblemCartesian fsi(initial_spacing, &sysMBS);
    fsi.SetVerbose(false);
    auto sysSPH = fsi.GetFluidSystemSPH();

    fsi.SetGravitationalAcceleration(ChVector3d(0, 0, 0));

    ChFsiFluidSystemSPH::FluidProperties fluid_props;
    fluid_props.density = 1000;
    fluid_props.viscosity = 1;
    fsi.SetCfdSPH(fluid_props);

    ChFsiFluidSystemSPH::SPHParameters sph_params;
    sph_params.integration_scheme = IntegrationScheme::RK2;
    sph_params.num_bce_layers = 3;
    sph_params.initial_spacing = initial_spacing;
    sph_params.d0_multiplier = 1;
    sph_params.max_velocity = 0.1;
    sph_params.shifting_method = ShiftingMethod::NONE;
    sph_params.density_reinit_steps = 10000;
    sph_params.viscosity_method = ViscosityMethod::LAMINAR;
    sph_params.use_delta_sph = false;
    sph_params.eos_type = EosType::ISOTHERMAL;
    sph_params.use_consistent_gradient_discretization = true;
    sph_params.use_consistent_laplacian_discretization = true;
    fsi.SetSPHParameters(sph_params);

    fsi.SetStepSizeCFD(dt);
    fsi.SetStepsizeMBD(dt);

    // Fluid box with bottom and top walls, periodic laterally
    ChVector3d fsize(bxDim, byDim, bzDim - 2 * initial_spacing);
    fsi.Construct(fsize, ChVector3d(0, 0, initial_spacing), BoxSide::Z_NEG | BoxSide::Z_POS);

    ChVector3d c_min(-bxDim / 2 - initial_spacing / 2, -byDim / 2 - initial_spacing / 2, -10 * initial_spacing);
    ChVector3d c_max(+bxDim / 2 + initial_spacing / 2, +byDim / 2 + initial_spacing / 2, bzDim + 10 * initial_spacing);
    ChAABB domain(c_min, c_max);
    fsi.SetComputationalDomain(domain, BC_ALL_PERIODIC);

    fsi.Initialize();

    for (int step = 0; step < 5; step++)
        fsi.DoStepDynamics(dt);

    // Scan only the SPH fluid particles: GetParticlePositions returns all markers with
    // the fluid particles first, and the boundary BCE markers must not wrap.
    size_t num_fluid = fsi.GetNumSPHParticles();
    auto pos0 = sysSPH->GetParticlePositions();
    double min_x0 = 1e9, max_x0 = -1e9;
    for (size_t i = 0; i < num_fluid; i++) {
        min_x0 = std::min(min_x0, pos0[i].x());
        max_x0 = std::max(max_x0, pos0[i].x());
    }
    std::cout << "before update: fluid x in [" << min_x0 << ", " << max_x0 << "]" << std::endl;

    // ------------------------------------------------------------------------
    // Translate the domain by +0.04 in x (pure translation, same size, same BCs).
    double shift = 0.04;
    ChAABB shifted(ChVector3d(c_min.x() + shift, c_min.y(), c_min.z()),
                   ChVector3d(c_max.x() + shift, c_max.y(), c_max.z()));
    double Lx = c_max.x() - c_min.x();

    sysSPH->SetComputationalDomain(shifted);  // fluid-system API, the CRMTerrain path; must reach the device

    for (int step = 0; step < 5; step++)
        fsi.DoStepDynamics(dt);

    auto pos1 = sysSPH->GetParticlePositions();
    double min_x1 = 1e9, max_x1 = -1e9;
    size_t n_wrapped = 0;
    for (size_t i = 0; i < num_fluid; i++) {
        min_x1 = std::min(min_x1, pos1[i].x());
        max_x1 = std::max(max_x1, pos1[i].x());
        if (pos1[i].x() > max_x0 + shift / 2)
            n_wrapped++;
    }
    std::cout << "after  update: fluid x in [" << min_x1 << ", " << max_x1 << "], wrapped particles: " << n_wrapped
              << std::endl;

    const double tol = 1e-3;
    // Particles below the new lower boundary must have wrapped to the far end of the
    // NEW domain: this happens in the device periodic-wrap kernel using paramsD, so it
    // proves the post-init update reached the GPU.
    Check("particles wrapped to the far end of the new domain (device saw the update)", n_wrapped > 0);
    Check("no fluid particle below the new lower x-boundary", min_x1 >= shifted.min.x() - tol);
    Check("no fluid particle beyond the new upper x-boundary", max_x1 <= shifted.max.x() + tol);
    Check("wrap distance equals the domain period", max_x1 <= max_x0 + Lx + tol);

    // ------------------------------------------------------------------------
    // Safety rails
    ChAABB scaled_x(shifted.min, ChVector3d(shifted.max.x() + 3 * bxDim, shifted.max.y(), shifted.max.z()));
    ExpectThrow("post-init domain update that changes the domain size in x",
                [&] { sysSPH->SetComputationalDomain(scaled_x); });

    // Small y/z size changes that would preserve the integer grid counts must ALSO be
    // rejected (the extent comparison is direct, not grid-derived).
    ChAABB scaled_y(shifted.min, ChVector3d(shifted.max.x(), shifted.max.y() + bxDim / 10, shifted.max.z()));
    ExpectThrow("post-init domain update that changes the domain size in y",
                [&] { sysSPH->SetComputationalDomain(scaled_y); });
    ChAABB scaled_z(shifted.min, ChVector3d(shifted.max.x(), shifted.max.y(), shifted.max.z() + bxDim / 10));
    ExpectThrow("post-init domain update that changes the domain size in z",
                [&] { sysSPH->SetComputationalDomain(scaled_z); });

    ExpectThrow("post-init domain update that changes the BC types",
                [&] { sysSPH->SetComputationalDomain(shifted, BC_NONE); });

    // The rejected updates must not have corrupted the working domain: stepping continues.
    try {
        for (int step = 0; step < 3; step++)
            fsi.DoStepDynamics(dt);
        std::cout << "  ok:            stepping continues after rejected updates" << std::endl;
    } catch (const std::exception& e) {
        std::cout << "FAIL:           stepping after rejected updates - " << e.what() << std::endl;
        num_failures++;
    }

    // ------------------------------------------------------------------------
    // Repeated small translations (the moving-patch traverse pattern): none may be
    // falsely rejected by floating-point jitter, and stepping must continue throughout.
    try {
        ChAABB dom = shifted;
        for (int k = 0; k < 25; k++) {
            dom = ChAABB(ChVector3d(dom.min.x() + 0.005, dom.min.y(), dom.min.z()),
                         ChVector3d(dom.max.x() + 0.005, dom.max.y(), dom.max.z()));
            sysSPH->SetComputationalDomain(dom);
            fsi.DoStepDynamics(dt);
            fsi.DoStepDynamics(dt);
        }
        std::cout << "  ok:            25 successive translations accepted, stepping continues" << std::endl;
    } catch (const std::exception& e) {
        std::cout << "FAIL:           repeated translations - " << e.what() << std::endl;
        num_failures++;
    }
    auto pos2 = sysSPH->GetParticlePositions();
    double min_x2 = 1e9, max_x2 = -1e9;
    for (size_t i = 0; i < num_fluid; i++) {
        min_x2 = std::min(min_x2, pos2[i].x());
        max_x2 = std::max(max_x2, pos2[i].x());
    }
    double final_cmin_x = shifted.min.x() + 25 * 0.005;
    double final_cmax_x = shifted.max.x() + 25 * 0.005;
    std::cout << "after traverse: fluid x in [" << min_x2 << ", " << max_x2 << "], domain ["
              << final_cmin_x << ", " << final_cmax_x << "]" << std::endl;
    Check("fluid inside the final domain after the traverse",
          min_x2 >= final_cmin_x - tol && max_x2 <= final_cmax_x + tol);

    if (num_failures > 0) {
        std::cout << "\n" << num_failures << " failure(s)" << std::endl;
        return 1;
    }
    std::cout << "\nAll domain-update checks passed" << std::endl;
    return 0;
}
