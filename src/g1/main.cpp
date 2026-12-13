#include "g1/controller.h"
#include "g1/dds.h"
#include <iostream>

int main(int argc, char** argv) {
    using namespace g1;
    try {
        auto options = parse_launch_options(argc, argv);
        const std::string_view mode = argc > 1 ? argv[1] : "";
        const bool has_options = !options.policy.empty() || !options.config.empty() || !options.motions.empty();
        if (!((mode == "--check" && (argc == 3 || argc == 4)) ||
              (mode == "--probe" && ((argc == 3 && !has_options) || argc == 4)) ||
              ((mode == "--sim" || mode == "--real" || mode == "--unitree") && (argc == 4 || argc == 5)))) {
            std::cerr << "Usage: g1_ctrl --check ROOT | --probe INTERFACE [ROOT] | --sim ROOT lo | --real ROOT INTERFACE | --unitree ROOT INTERFACE\n"
                         "Options: [--config YAML] [--policy MODEL] [--motion [SLOT=]PACKAGE]...\n";
            return 2;
        }
#ifndef G1_CUDA_BACKEND
        if (mode == "--real" || mode == "--unitree") {
            throw std::runtime_error("real control requires the TensorRT CUDA build");
        }
#endif
        g1::dds::install_signals();
        if (mode == "--probe") {
            const auto kind = argc == 4 ? load_deployment(argv[3], options, false).loco.kind : PolicyKind::sac;
            return probe_robot(argv[2], kind);
        }
        const std::filesystem::path root(argv[2]);
        const int model_arg = mode == "--check" ? 3 : 4;
        if (argc > model_arg) {
            if (!options.policy.empty()) {
                throw std::runtime_error("specify only one policy model");
            }
            options.policy = argv[model_arg];
        }
        const auto config = load_deployment(root, options, mode == "--sim");
        const auto& files = config.loco;
        std::cout << "Policy: " << files.model.filename().string() << std::endl;
        const auto joints = load_joints(files.joints);
        auto policy = open_policy(files.model, tensor_shape(files.kind));
        check_policy(*policy, backend_name(), joints, files.fixture, files.kind);
        const auto motions = load_motions(config, joints);
        if (mode == "--check") {
            return 0;
        }
        run_dds(argv[3], mode == "--sim", config, *policy, joints, motions, mode == "--unitree");
    } catch (const std::exception& error) {
        std::cerr << error.what() << '\n';
        return 1;
    }
}
