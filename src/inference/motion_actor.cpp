#include "inference/motion_actor.h"
#include "algorithms/motion_track.h"

#include <onnxruntime_cxx_api.h>
#include <stdexcept>
#include <algorithm>

namespace g1 {
namespace {
class OriginalMotion final : public MotionActor {
public:
    explicit OriginalMotion(const std::filesystem::path& model) {
        Ort::SessionOptions options;
        options.SetIntraOpNumThreads(1);
        session_ = Ort::Session(env_, model.c_str(), options);
        if (session_.GetInputCount() != 2) {
            throw std::runtime_error("expected obs and time_step in " + model.string());
        }
        validate("obs", tracking_width, true);
        validate("time_step", 1, true);
        validate("actions", motor_count, false);
    }

    Joints infer(const float* obs, std::size_t frame) override {
        std::array<float, tracking_width> observation;
        std::copy_n(obs, observation.size(), observation.begin());
        float timestep = static_cast<float>(frame);
        Joints action{};
        const int64_t obs_shape[]{1, tracking_width}, time_shape[]{1, 1}, out_shape[]{1, motor_count};
        Ort::Value inputs[]{
            Ort::Value::CreateTensor<float>(memory_, observation.data(), observation.size(), obs_shape, 2),
            Ort::Value::CreateTensor<float>(memory_, &timestep, 1, time_shape, 2)
        };
        auto output = Ort::Value::CreateTensor<float>(memory_, action.data(), action.size(), out_shape, 2);
        const char* in[]{"obs", "time_step"};
        const char* out[]{"actions"};
        session_.Run(Ort::RunOptions{nullptr}, in, inputs, 2, out, &output, 1);
        return action;
    }

private:
    void validate(std::string_view name, int64_t width, bool input) {
        Ort::AllocatorWithDefaultOptions allocator;
        const auto count = input ? session_.GetInputCount() : session_.GetOutputCount();
        for (std::size_t i = 0; i < count; ++i) {
            auto tensor_name = input ? session_.GetInputNameAllocated(i, allocator)
                                     : session_.GetOutputNameAllocated(i, allocator);
            if (name != tensor_name.get()) continue;
            auto type = input ? session_.GetInputTypeInfo(i) : session_.GetOutputTypeInfo(i);
            const auto tensor = type.GetTensorTypeAndShapeInfo();
            if (tensor.GetElementType() == ONNX_TENSOR_ELEMENT_DATA_TYPE_FLOAT &&
                tensor.GetShape() == std::vector<int64_t>{1, width}) return;
            break;
        }
        throw std::runtime_error("unexpected original motion tensor: " + std::string(name));
    }
    Ort::Env env_{ORT_LOGGING_LEVEL_WARNING, "g1_motion"};
    Ort::MemoryInfo memory_ = Ort::MemoryInfo::CreateCpu(OrtArenaAllocator, OrtMemTypeDefault);
    Ort::Session session_{nullptr};
};
}
std::unique_ptr<MotionActor> open_motion_actor(const std::filesystem::path& model) {
    return std::make_unique<OriginalMotion>(model);
}
}
