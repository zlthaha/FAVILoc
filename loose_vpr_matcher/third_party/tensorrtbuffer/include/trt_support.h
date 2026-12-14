#ifndef TENSORRT_SUPPORT_H
#define TENSORRT_SUPPORT_H

#include <NvInfer.h>
#include <cuda_runtime_api.h>

#include <cstdint>
#include <cstddef>
#include <memory>
#include <stdexcept>
#include <string>

namespace tensorrt_buffer
{

struct InferDeleter
{
    template <typename T>
    void operator()(T* object) const
    {
        delete object;
    }
};

template <typename T>
using TensorRTUniquePtr = std::unique_ptr<T, InferDeleter>;

inline int64_t volume(const nvinfer1::Dims& dims)
{
    int64_t result = 1;
    for (int32_t i = 0; i < dims.nbDims; ++i)
    {
        if (dims.d[i] < 0)
            throw std::runtime_error("TensorRT returned unresolved tensor dimensions");
        result *= dims.d[i];
    }
    return result;
}

inline uint32_t getElementSize(nvinfer1::DataType type) noexcept
{
    switch (type)
    {
    case nvinfer1::DataType::kFLOAT:
    case nvinfer1::DataType::kINT32: return 4;
    case nvinfer1::DataType::kHALF: return 2;
    case nvinfer1::DataType::kINT8:
    case nvinfer1::DataType::kUINT8:
    case nvinfer1::DataType::kBOOL: return 1;
#if NV_TENSORRT_MAJOR > 8 || (NV_TENSORRT_MAJOR == 8 && NV_TENSORRT_MINOR >= 6)
    case nvinfer1::DataType::kFP8: return 1;
#endif
    default: return 0;
    }
}

inline std::unique_ptr<cudaStream_t, void (*)(cudaStream_t*)> makeCudaStream()
{
    auto deleter = [](cudaStream_t* stream) {
        if (stream)
        {
            if (*stream) cudaStreamDestroy(*stream);
            delete stream;
        }
    };
    std::unique_ptr<cudaStream_t, void (*)(cudaStream_t*)> stream(new cudaStream_t, deleter);
    if (cudaStreamCreateWithFlags(stream.get(), cudaStreamNonBlocking) != cudaSuccess)
        stream.reset();
    return stream;
}

inline void checkCuda(cudaError_t status, const char* operation)
{
    if (status != cudaSuccess)
        throw std::runtime_error(std::string(operation) + ": " + cudaGetErrorString(status));
}

inline bool setWorkspaceLimit(nvinfer1::IBuilderConfig* config, std::size_t bytes)
{
    if (!config) return false;
#if NV_TENSORRT_MAJOR >= 10
    config->setMemoryPoolLimit(nvinfer1::MemoryPoolType::kWORKSPACE, bytes);
    return config->getMemoryPoolLimit(nvinfer1::MemoryPoolType::kWORKSPACE) >= bytes;
#else
    config->setMaxWorkspaceSize(bytes);
    return true;
#endif
}

inline bool enableDLA(nvinfer1::IBuilder* builder, nvinfer1::IBuilderConfig* config, int core,
                      bool allow_gpu_fallback = true)
{
    if (core < 0) return true;
#if defined(__aarch64__) || defined(__QNX__)
    if (!builder || !config || builder->getNbDLACores() <= core)
        return false;
    if (allow_gpu_fallback) config->setFlag(nvinfer1::BuilderFlag::kGPU_FALLBACK);
    config->setFlag(nvinfer1::BuilderFlag::kFP16);
    config->setDefaultDeviceType(nvinfer1::DeviceType::kDLA);
    config->setDLACore(core);
    return true;
#else
    (void)builder;
    (void)config;
    (void)allow_gpu_fallback;
    return false;
#endif
}

}  // namespace tensorrt_buffer

#define TRT_ASSERT(condition)                                                                  \
    do                                                                                         \
    {                                                                                          \
        if (!(condition))                                                                      \
            throw std::runtime_error(std::string("TensorRT assertion failed: ") + #condition); \
    } while (false)

#endif  // TENSORRT_SUPPORT_H
