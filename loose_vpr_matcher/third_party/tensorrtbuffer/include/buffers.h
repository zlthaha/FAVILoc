/*
 * SPDX-FileCopyrightText: Copyright (c) 1993-2023 NVIDIA CORPORATION & AFFILIATES. All rights reserved.
 * SPDX-License-Identifier: Apache-2.0
 *
 * Licensed under the Apache License, Version 2.0 (the "License");
 * you may not use this file except in compliance with the License.
 * You may obtain a copy of the License at
 *
 * http://www.apache.org/licenses/LICENSE-2.0
 *
 * Unless required by applicable law or agreed to in writing, software
 * distributed under the License is distributed on an "AS IS" BASIS,
 * WITHOUT WARRANTIES OR CONDITIONS OF ANY KIND, either express or implied.
 * See the License for the specific language governing permissions and
 * limitations under the License.
 */
#ifndef TENSORRT_BUFFERS_H
#define TENSORRT_BUFFERS_H

#include "NvInfer.h"
#include "half.h"
#include "trt_support.h"
#include <cassert>
#include <cstdlib>
#include <cuda_runtime_api.h>
#include <iostream>
#include <iterator>
#include <memory>
#include <new>
#include <numeric>
#include <string>
#include <stdexcept>
#include <unordered_map>
#include <vector>

namespace tensorrt_buffer
{

//!
//! \brief  The GenericBuffer class is a templated class for buffers.
//!
//! \details This templated RAII (Resource Acquisition Is Initialization) class handles the allocation,
//!          deallocation, querying of buffers on both the device and the host.
//!          It can handle data of arbitrary types because it stores byte buffers.
//!          The template parameters AllocFunc and FreeFunc are used for the
//!          allocation and deallocation of the buffer.
//!          AllocFunc must be a functor that takes in (void** ptr, size_t size)
//!          and returns bool. ptr is a pointer to where the allocated buffer address should be stored.
//!          size is the amount of memory in bytes to allocate.
//!          The boolean indicates whether or not the memory allocation was successful.
//!          FreeFunc must be a functor that takes in (void* ptr) and returns void.
//!          ptr is the allocated buffer address. It must work with nullptr input.
//!
    template <typename AllocFunc, typename FreeFunc>
    class GenericBuffer
    {
    public:
        //!
        //! \brief Construct an empty buffer.
        //!
        GenericBuffer(nvinfer1::DataType type = nvinfer1::DataType::kFLOAT)
                : mSize(0)
                , mCapacity(0)
                , mType(type)
                , mBuffer(nullptr)
        {
        }

        //!
        //! \brief Construct a buffer with the specified allocation size in bytes.
        //!
        GenericBuffer(size_t size, nvinfer1::DataType type)
                : mSize(size)
                , mCapacity(size)
                , mType(type)
                , mBuffer(nullptr)
        {
            if (!allocFn(&mBuffer, this->nbBytes()))
            {
                throw std::bad_alloc();
            }
        }

        GenericBuffer(GenericBuffer&& buf)
                : mSize(buf.mSize)
                , mCapacity(buf.mCapacity)
                , mType(buf.mType)
                , mBuffer(buf.mBuffer)
        {
            buf.mSize = 0;
            buf.mCapacity = 0;
            buf.mType = nvinfer1::DataType::kFLOAT;
            buf.mBuffer = nullptr;
        }

        GenericBuffer& operator=(GenericBuffer&& buf)
        {
            if (this != &buf)
            {
                freeFn(mBuffer);
                mSize = buf.mSize;
                mCapacity = buf.mCapacity;
                mType = buf.mType;
                mBuffer = buf.mBuffer;
                // Reset buf.
                buf.mSize = 0;
                buf.mCapacity = 0;
                buf.mBuffer = nullptr;
            }
            return *this;
        }

        //!
        //! \brief Returns pointer to underlying array.
        //!
        void* data()
        {
            return mBuffer;
        }

        //!
        //! \brief Returns pointer to underlying array.
        //!
        const void* data() const
        {
            return mBuffer;
        }

        //!
        //! \brief Returns the size (in number of elements) of the buffer.
        //!
        size_t size() const
        {
            return mSize;
        }

        //!
        //! \brief Returns the size (in bytes) of the buffer.
        //!
        size_t nbBytes() const
        {
            return this->size() * tensorrt_buffer::getElementSize(mType);
        }

        //!
        //! \brief Resizes the buffer. This is a no-op if the new size is smaller than or equal to the current capacity.
        //!
        void resize(size_t newSize)
        {
            if (mCapacity < newSize)
            {
                void* newBuffer = nullptr;
                const size_t newBytes = newSize * tensorrt_buffer::getElementSize(mType);
                if (!allocFn(&newBuffer, newBytes))
                {
                    throw std::bad_alloc{};
                }
                freeFn(mBuffer);
                mBuffer = newBuffer;
                mCapacity = newSize;
            }
            mSize = newSize;
        }

        //!
        //! \brief Overload of resize that accepts Dims
        //!
        void resize(const nvinfer1::Dims& dims)
        {
            return this->resize(tensorrt_buffer::volume(dims));
        }

        ~GenericBuffer()
        {
            freeFn(mBuffer);
        }

    private:
        size_t mSize{0}, mCapacity{0};
        nvinfer1::DataType mType;
        void* mBuffer;
        AllocFunc allocFn;
        FreeFunc freeFn;
    };

    class DeviceAllocator
    {
    public:
        bool operator()(void** ptr, size_t size) const
        {
            return cudaMalloc(ptr, size) == cudaSuccess;
        }
    };

    class DeviceFree
    {
    public:
        void operator()(void* ptr) const
        {
            cudaFree(ptr);
        }
    };

    class HostAllocator
    {
    public:
        bool operator()(void** ptr, size_t size) const
        {
            *ptr = malloc(size);
            return *ptr != nullptr;
        }
    };

    class HostFree
    {
    public:
        void operator()(void* ptr) const
        {
            free(ptr);
        }
    };

    using DeviceBuffer = GenericBuffer<DeviceAllocator, DeviceFree>;
    using HostBuffer = GenericBuffer<HostAllocator, HostFree>;

//!
//! \brief  The ManagedBuffer class groups together a pair of corresponding device and host buffers.
//!
    class ManagedBuffer
    {
    public:
        DeviceBuffer deviceBuffer;
        HostBuffer hostBuffer;
    };

//!
//! \brief  The BufferManager class handles host and device buffer allocation and deallocation.
//!
//! \details This RAII class handles host and device buffer allocation and deallocation,
//!          memcpy between host and device buffers to aid with inference,
//!          and debugging dumps to validate inference. The BufferManager class is meant to be
//!          used to simplify buffer management and any interactions between buffers and the engine.
//!
    class BufferManager
    {
    public:
        static const size_t kINVALID_SIZE_VALUE = ~size_t(0);

        //!
        //! \brief Create a BufferManager for handling buffer interactions with engine.
        //!
        BufferManager(std::shared_ptr<nvinfer1::ICudaEngine> engine, const int batchSize = 0,
                      nvinfer1::IExecutionContext* context = nullptr)
                : mEngine(engine)
                , mBatchSize(batchSize)
        {
            if (!mEngine)
                throw std::invalid_argument("BufferManager requires a TensorRT engine");
#if NV_TENSORRT_MAJOR >= 10
            if (mBatchSize != 0)
                throw std::invalid_argument("TensorRT 10 BufferManager uses explicit batch dimensions");
            for (int32_t i = 0; i < mEngine->getNbIOTensors(); ++i)
            {
                const char* tensor_name = mEngine->getIOTensorName(i);
                if (!tensor_name) throw std::runtime_error("TensorRT engine returned a null IO tensor name");
                const std::string name(tensor_name);
                const bool input = mEngine->getTensorIOMode(name.c_str()) == nvinfer1::TensorIOMode::kINPUT;
                const auto dims = context ? context->getTensorShape(name.c_str()) : mEngine->getTensorShape(name.c_str());
                const auto type = mEngine->getTensorDataType(name.c_str());
                addTensor(name, input, dims, type, context);
            }
#else
            if (mEngine->hasImplicitBatchDimension() && mBatchSize == 0)
                throw std::invalid_argument("Implicit-batch TensorRT engine requires a batch size");
            for (int32_t i = 0; i < mEngine->getNbBindings(); ++i)
            {
                const std::string name = mEngine->getBindingName(i);
                auto dims = context ? context->getBindingDimensions(i) : mEngine->getBindingDimensions(i);
                std::size_t extra_volume = context || !mBatchSize ? 1 : static_cast<std::size_t>(mBatchSize);
                const auto type = mEngine->getBindingDataType(i);
                const int vector_dim = mEngine->getBindingVectorizedDim(i);
                if (vector_dim != -1)
                {
                    const int components = mEngine->getBindingComponentsPerElement(i);
                    if (components <= 0 || dims.d[vector_dim] < 0)
                        throw std::runtime_error("TensorRT binding has invalid vectorized dimensions: " + name);
                    dims.d[vector_dim] = (dims.d[vector_dim] + components - 1) / components;
                    extra_volume *= static_cast<std::size_t>(components);
                }
                addTensor(name, mEngine->bindingIsInput(i), dims, type, context, extra_volume);
            }
#endif
        }

        //!
        //! \brief Returns a vector of device buffers that you can use directly as
        //!        bindings for the execute and enqueue methods of IExecutionContext.
        //!
        std::vector<void*>& getDeviceBindings()
        {
            return mDeviceBindings;
        }

        //!
        //! \brief Returns a vector of device buffers.
        //!
        const std::vector<void*>& getDeviceBindings() const
        {
            return mDeviceBindings;
        }

        //!
        //! \brief Returns the device buffer corresponding to tensorName.
        //!        Returns nullptr if no such tensor can be found.
        //!
        void* getDeviceBuffer(const std::string& tensorName) const
        {
            return getBuffer(false, tensorName);
        }

        //!
        //! \brief Returns the host buffer corresponding to tensorName.
        //!        Returns nullptr if no such tensor can be found.
        //!
        void* getHostBuffer(const std::string& tensorName) const
        {
            return getBuffer(true, tensorName);
        }

        //!
        //! \brief Returns the size of the host and device buffers that correspond to tensorName.
        //!        Returns kINVALID_SIZE_VALUE if no such tensor can be found.
        //!
        size_t size(const std::string& tensorName) const
        {
            const auto it = mTensorIndices.find(tensorName);
            if (it == mTensorIndices.end()) return kINVALID_SIZE_VALUE;
            return mManagedBuffers[it->second]->hostBuffer.nbBytes();
        }

        //!
        //! \brief Templated print function that dumps buffers of arbitrary type to std::ostream.
        //!        rowCount parameter controls how many elements are on each line.
        //!        A rowCount of 1 means that there is only 1 element on each line.
        //!
        template <typename T>
        void print(std::ostream& os, void* buf, size_t bufSize, size_t rowCount)
        {
            assert(rowCount != 0);
            assert(bufSize % sizeof(T) == 0);
            T* typedBuf = static_cast<T*>(buf);
            size_t numItems = bufSize / sizeof(T);
            for (int i = 0; i < static_cast<int>(numItems); i++)
            {
                // Handle rowCount == 1 case
                if (rowCount == 1 && i != static_cast<int>(numItems) - 1)
                    os << typedBuf[i] << std::endl;
                else if (rowCount == 1)
                    os << typedBuf[i];
                    // Handle rowCount > 1 case
                else if (i % rowCount == 0)
                    os << typedBuf[i];
                else if (i % rowCount == rowCount - 1)
                    os << " " << typedBuf[i] << std::endl;
                else
                    os << " " << typedBuf[i];
            }
        }

        //!
        //! \brief Copy the contents of input host buffers to input device buffers synchronously.
        //!
        void copyInputToDevice()
        {
            memcpyBuffers(true, false, false);
        }

        //!
        //! \brief Copy the contents of output device buffers to output host buffers synchronously.
        //!
        void copyOutputToHost()
        {
            memcpyBuffers(false, true, false);
        }

        //!
        //! \brief Copy the contents of input host buffers to input device buffers asynchronously.
        //!
        void copyInputToDeviceAsync(const cudaStream_t& stream = 0)
        {
            memcpyBuffers(true, false, true, stream);
        }

        //!
        //! \brief Copy the contents of output device buffers to output host buffers asynchronously.
        //!
        void copyOutputToHostAsync(const cudaStream_t& stream = 0)
        {
            memcpyBuffers(false, true, true, stream);
        }

        ~BufferManager() = default;

    private:
        void addTensor(const std::string& name, bool input, const nvinfer1::Dims& dims,
                       nvinfer1::DataType type, nvinfer1::IExecutionContext* context,
                       std::size_t extra_volume = 1)
        {
            const auto count = tensorrt_buffer::volume(dims);
            if (count <= 0 || getElementSize(type) == 0)
                throw std::runtime_error("TensorRT tensor has invalid dimensions or unsupported type: " + name);
            const auto elements = static_cast<std::size_t>(count) * extra_volume;
            std::unique_ptr<ManagedBuffer> buffer(new ManagedBuffer());
            buffer->deviceBuffer = DeviceBuffer(elements, type);
            buffer->hostBuffer = HostBuffer(elements, type);
            mTensorIndices.emplace(name, mManagedBuffers.size());
            mDeviceBindings.emplace_back(buffer->deviceBuffer.data());
            mManagedBuffers.emplace_back(std::move(buffer));
            mTensorNames.emplace_back(name);
            mTensorIsInput.emplace_back(input);
#if NV_TENSORRT_MAJOR >= 10
                if (context && !context->setTensorAddress(name.c_str(), mDeviceBindings.back()))
                throw std::runtime_error("TensorRT rejected device address for tensor: " + name);
#endif
        }

        void* getBuffer(const bool isHost, const std::string& tensorName) const
        {
            const auto it = mTensorIndices.find(tensorName);
            if (it == mTensorIndices.end()) return nullptr;
            const auto& buffer = mManagedBuffers[it->second];
            return isHost ? buffer->hostBuffer.data() : buffer->deviceBuffer.data();
        }

        void memcpyBuffers(const bool copyInput, const bool deviceToHost, const bool async, const cudaStream_t& stream = 0)
        {
            for (std::size_t i = 0; i < mManagedBuffers.size(); ++i)
            {
                void* dstPtr
                        = deviceToHost ? mManagedBuffers[i]->hostBuffer.data() : mManagedBuffers[i]->deviceBuffer.data();
                const void* srcPtr
                        = deviceToHost ? mManagedBuffers[i]->deviceBuffer.data() : mManagedBuffers[i]->hostBuffer.data();
                const size_t byteSize = mManagedBuffers[i]->hostBuffer.nbBytes();
                const cudaMemcpyKind memcpyType = deviceToHost ? cudaMemcpyDeviceToHost : cudaMemcpyHostToDevice;
                if ((copyInput && mTensorIsInput[i]) || (!copyInput && !mTensorIsInput[i]))
                {
                    if (async)
                        tensorrt_buffer::checkCuda(cudaMemcpyAsync(dstPtr, srcPtr, byteSize, memcpyType, stream), "cudaMemcpyAsync");
                    else
                        tensorrt_buffer::checkCuda(cudaMemcpy(dstPtr, srcPtr, byteSize, memcpyType), "cudaMemcpy");
                }
            }
        }

        std::shared_ptr<nvinfer1::ICudaEngine> mEngine;              //!< The pointer to the engine
        int mBatchSize;                                              //!< The batch size for legacy networks, 0 otherwise.
        std::vector<std::unique_ptr<ManagedBuffer>> mManagedBuffers; //!< The vector of pointers to managed buffers
        std::vector<void*> mDeviceBindings;                          //!< The vector of device buffers needed for engine execution
        std::vector<std::string> mTensorNames;
        std::vector<bool> mTensorIsInput;
        std::unordered_map<std::string, std::size_t> mTensorIndices;
    };

} // namespace tensorrt_buffer

#endif // TENSORRT_BUFFERS_H
