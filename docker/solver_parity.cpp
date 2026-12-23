// Two-node pose graph solved by both native backends of abseil. The odometry factor asks for
// x = 1.0 and the registration samples ask for x = 1.2, so a solver that uses both factors ends
// in between, and one that ignores the registration stays at 1.0.
#include <abseil/abseil.hpp>

#include <cstdio>
#include <utility>

int main()
{
    abseil::problem graph;
    graph.nodes.push_back({1, {}, true});
    graph.nodes.push_back({2, {1.0, 0.0, 0.0, 0.0}, false});
    graph.relative_factors.push_back({0, 1, {1.0, 0.0, 0.0, 0.0}});
    graph.volumes.push_back({0, 1.0, true, true});
    graph.volumes.push_back({1, 1.0, true, true});
    abseil::tsdf_tile tsdf;
    abseil::esdf_tile esdf;
    tsdf.volume = esdf.volume = 1;
    for (std::size_t i = 0; i < 512; ++i) {
        tsdf.voxels[i] = {float(i % 8), 2.0F, 1U};
        esdf.voxels[i] = {float(i % 8), 1U};
    }
    graph.tsdf_tiles.push_back(tsdf);
    graph.esdf_tiles.push_back(esdf);
    for (int k = 0; k < 4; ++k)
        graph.registration_samples.push_back({0, {3.5 + k * 0.5, 2.5, 2.5}, float(1.8 + k * 0.5), 2.0, std::uint64_t(k)});
    graph.registration_groups.push_back({0, 1, 0, 1, abseil::field_kind::esdf, 0, 4, 1.0, 0});
    auto prepared = abseil::prepare(std::move(graph));
    if (!prepared) { std::printf("prepare: %s\n", prepared.error().message.c_str()); return 1; }
    for (auto backend : {abseil::backend::native_cpu, abseil::backend::native_cuda_cold}) {
        abseil::solve_options options;
        options.selected_backend = backend;
        if (backend == abseil::backend::native_cuda_cold) options.specific = abseil::native_cuda_cold_options{};
        auto result = abseil::solve(*prepared, options);
        if (!result) { std::printf("solve: %s\n", result.error().message.c_str()); return 1; }
        std::printf("[parity] %s: x = %.6f, cost %.6f -> %.6f, %s\n",
            backend == abseil::backend::native_cpu ? "CPU " : "CUDA", result->poses[1].x,
            result->initial_cost.total(), result->final_cost.total(), abseil::termination_name(result->stop).data());
    }
}
