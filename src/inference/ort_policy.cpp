#include "inference/policy.h"

#include <onnxruntime_cxx_api.h>

#include <algorithm>
#include <stdexcept>
#include <vector>

namespace g1 {
namespace {
Ort::SessionOptions session_options() {
    Ort::SessionOptions options;
    options.SetIntraOpNumThreads(1);
    options.SetGraphOptimizationLevel(GraphOptimizationLevel::ORT_ENABLE_ALL);
    return options;
}

class OrtPolicy final : public Policy {
public:
    OrtPolicy(const std::filesystem::path& path, TensorShape shape)
        : shape_(shape), session_(env_, path.c_str(), session_options()) {
        if (session_.GetInputCount() != 1 || session_.GetOutputCount() != 1) {
            throw std::runtime_error("expected one ONNX input and output");
        }
        const auto input_type = session_.GetInputTypeInfo(0);
        const auto output_type = session_.GetOutputTypeInfo(0);
        const auto input = input_type.GetTensorTypeAndShapeInfo();
        const auto output = output_type.GetTensorTypeAndShapeInfo();
        Ort::AllocatorWithDefaultOptions allocator;
        if (std::string_view(session_.GetInputNameAllocated(0, allocator).get()) != "obs" ||
            std::string_view(session_.GetOutputNameAllocated(0, allocator).get()) != "action" ||
            input.GetShape() != std::vector<int64_t>{1, shape_.input} ||
            output.GetShape() != std::vector<int64_t>{1, shape_.output} ||
            input.GetElementType() != ONNX_TENSOR_ELEMENT_DATA_TYPE_FLOAT ||
            output.GetElementType() != ONNX_TENSOR_ELEMENT_DATA_TYPE_FLOAT) {
            throw std::runtime_error("unexpected ONNX tensor contract");
        }
    }

    Joints infer(const float* input) override {
        std::array<float, max_obs_count> host_input;
        std::copy_n(input, shape_.input, host_input.begin());
        Joints action{};
        const int64_t input_shape[]{1, shape_.input};
        const int64_t output_shape[]{1, shape_.output};
        auto in = Ort::Value::CreateTensor<float>(memory_, host_input.data(), shape_.input,
                                                  input_shape, 2);
        auto out = Ort::Value::CreateTensor<float>(memory_, action.data(), shape_.output,
                                                   output_shape, 2);
        const char* inputs[]{"obs"};
        const char* outputs[]{"action"};
        session_.Run(Ort::RunOptions{nullptr}, inputs, &in, 1, outputs, &out, 1);
        return action;
    }

private:
    TensorShape shape_;
    Ort::Env env_{ORT_LOGGING_LEVEL_WARNING, "g1_joystick"};
    Ort::MemoryInfo memory_ = Ort::MemoryInfo::CreateCpu(OrtArenaAllocator, OrtMemTypeDefault);
    Ort::Session session_;
};
}  // namespace

std::string_view backend_name() { return "ONNX Runtime CPU"; }
std::unique_ptr<Policy> open_policy(const std::filesystem::path& path, TensorShape shape) {
    return std::make_unique<OrtPolicy>(path, shape);
}
}  // namespace g1
