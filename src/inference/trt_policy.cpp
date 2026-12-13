#include "inference/policy.h"

#include <NvInfer.h>
#include <NvOnnxParser.h>
#include <cuda_runtime_api.h>

#include <cstring>
#include <fstream>
#include <iostream>
#include <stdexcept>
#include <vector>

#if NV_TENSORRT_MAJOR < 8 || (NV_TENSORRT_MAJOR == 8 && NV_TENSORRT_MINOR < 5)
#error "TensorRT 8.5 or newer is required"
#endif

namespace g1 {
namespace {
class Logger final : public nvinfer1::ILogger {
    void log(Severity severity, const char* message) noexcept override {
        if (severity <= Severity::kWARNING) {
            std::cerr << "TensorRT: " << message << '\n';
        }
    }
};

void cuda_check(cudaError_t status, const char* operation) {
    if (status != cudaSuccess) {
        throw std::runtime_error(std::string(operation) + ": " + cudaGetErrorString(status));
    }
}

class Stream {
public:
    Stream() { cuda_check(cudaStreamCreateWithFlags(&value, cudaStreamNonBlocking), "cudaStreamCreate"); }
    ~Stream() { cudaStreamDestroy(value); }
    Stream(const Stream&) = delete;
    Stream& operator=(const Stream&) = delete;
    cudaStream_t value{};
};

class Buffers {
public:
    explicit Buffers(std::size_t bytes) : bytes(bytes) {
        cuda_check(cudaMallocHost(&host, bytes), "cudaMallocHost");
        if (const auto status = cudaMalloc(&device, bytes); status != cudaSuccess) {
            cudaFreeHost(host);
            cuda_check(status, "cudaMalloc");
        }
    }
    ~Buffers() {
        cudaFree(device);
        cudaFreeHost(host);
    }
    Buffers(const Buffers&) = delete;
    Buffers& operator=(const Buffers&) = delete;
    const std::size_t bytes;
    void* host = nullptr;
    void* device = nullptr;
};

std::unique_ptr<nvinfer1::IHostMemory> build_engine(const std::filesystem::path& path, Logger& log) {
    std::unique_ptr<nvinfer1::IBuilder> builder(nvinfer1::createInferBuilder(log));
    if (!builder) {
        throw std::runtime_error("could not create TensorRT builder");
    }
    constexpr auto flags = 1U << static_cast<unsigned>(
        nvinfer1::NetworkDefinitionCreationFlag::kEXPLICIT_BATCH);
    std::unique_ptr<nvinfer1::INetworkDefinition> network(builder->createNetworkV2(flags));
    std::unique_ptr<nvinfer1::IBuilderConfig> config(builder->createBuilderConfig());
    if (!network || !config) {
        throw std::runtime_error("could not create TensorRT network or builder settings");
    }
    std::unique_ptr<nvonnxparser::IParser> parser(nvonnxparser::createParser(*network, log));
    if (!parser || !parser->parseFromFile(path.c_str(), int(nvinfer1::ILogger::Severity::kWARNING))) {
        throw std::runtime_error("TensorRT cannot parse " + path.string());
    }
    config->clearFlag(nvinfer1::BuilderFlag::kTF32);
    config->setMemoryPoolLimit(nvinfer1::MemoryPoolType::kWORKSPACE, 64ULL * 1024 * 1024);
    auto plan = std::unique_ptr<nvinfer1::IHostMemory>(builder->buildSerializedNetwork(*network, *config));
    if (!plan) {
        throw std::runtime_error("TensorRT engine build failed");
    }
    return plan;
}

bool tensor_matches(const nvinfer1::ICudaEngine& engine, const char* name,
                    nvinfer1::TensorIOMode mode, int width) {
    const auto shape = engine.getTensorShape(name);
    return engine.getTensorIOMode(name) == mode && shape.nbDims == 2 &&
           shape.d[0] == 1 && shape.d[1] == width &&
           engine.getTensorDataType(name) == nvinfer1::DataType::kFLOAT &&
           engine.getTensorFormat(name) == nvinfer1::TensorFormat::kLINEAR &&
           engine.getTensorLocation(name) == nvinfer1::TensorLocation::kDEVICE;
}

class TensorRtPolicy final : public Policy {
public:
    TensorRtPolicy(const std::filesystem::path& path, TensorShape shape)
        : in_(sizeof(float) * shape.input), out_(sizeof(float) * shape.output) {
        runtime_.reset(nvinfer1::createInferRuntime(log_));
        if (!runtime_) {
            throw std::runtime_error("could not create TensorRT runtime");
        }
        if (path.extension() == ".engine") {
            std::ifstream stream(path, std::ios::binary | std::ios::ate);
            const auto bytes = stream.tellg();
            if (bytes <= 0 || bytes > 128 * 1024 * 1024) {
                throw std::runtime_error("invalid TensorRT engine " + path.string());
            }
            std::vector<char> plan(static_cast<std::size_t>(bytes));
            stream.seekg(0);
            if (!stream.read(plan.data(), static_cast<std::streamsize>(plan.size()))) {
                throw std::runtime_error("could not read TensorRT engine " + path.string());
            }
            engine_.reset(runtime_->deserializeCudaEngine(plan.data(), plan.size()));
        } else {
            auto plan = build_engine(path, log_);
            engine_.reset(runtime_->deserializeCudaEngine(plan->data(), plan->size()));
        }
        if (!engine_ || engine_->getNbIOTensors() != 2 ||
            !tensor_matches(*engine_, "obs", nvinfer1::TensorIOMode::kINPUT, shape.input) ||
            !tensor_matches(*engine_, "action", nvinfer1::TensorIOMode::kOUTPUT, shape.output)) {
            throw std::runtime_error("unexpected TensorRT tensor contract or incompatible engine");
        }
        context_.reset(engine_->createExecutionContext());
        if (!context_ || !context_->setTensorAddress("obs", in_.device) ||
            !context_->setTensorAddress("action", out_.device)) {
            throw std::runtime_error("could not bind TensorRT buffers");
        }
    }

    Joints infer(const float* input) override {
        std::memcpy(in_.host, input, in_.bytes);
        cuda_check(cudaMemcpyAsync(in_.device, in_.host, in_.bytes,
                                   cudaMemcpyHostToDevice, stream_.value), "copy observation to GPU");
        if (!context_->enqueueV3(stream_.value)) {
            cudaStreamSynchronize(stream_.value);
            throw std::runtime_error("TensorRT enqueue failed");
        }
        const auto copy_status = cudaMemcpyAsync(out_.host, out_.device, out_.bytes,
                                                  cudaMemcpyDeviceToHost, stream_.value);
        const auto sync_status = cudaStreamSynchronize(stream_.value);
        cuda_check(copy_status, "copy action from GPU");
        cuda_check(sync_status, "synchronize CUDA inference");
        Joints action{};
        std::memcpy(action.data(), out_.host, out_.bytes);
        return action;
    }

private:
    Logger log_;
    Stream stream_;
    Buffers in_, out_;
    std::unique_ptr<nvinfer1::IRuntime> runtime_;
    std::unique_ptr<nvinfer1::ICudaEngine> engine_;
    std::unique_ptr<nvinfer1::IExecutionContext> context_;
};
}  // namespace

std::string_view backend_name() { return "TensorRT CUDA FP32"; }
std::unique_ptr<Policy> open_policy(const std::filesystem::path& path, TensorShape shape) {
    cuda_check(cudaSetDevice(0), "select CUDA device 0");
    return std::make_unique<TensorRtPolicy>(path, shape);
}
}  // namespace g1
