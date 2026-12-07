// I have adapted the class from Ingo Wald's boilerplate OptiX course
// https://github.com/ingowald/optix7course

#pragma once

#include <cuda.h>
#include <cuda_runtime.h>
#include <optix.h>

#include <cassert>
#include <sstream>
#include <stdexcept>
#include <vector>

// ---- Error checking ------------------------------------------------------------

#define CUDA_CHECK(call)                                                              \
    do {                                                                              \
        cudaError_t rc__ = (call);                                                    \
        if (rc__ != cudaSuccess) {                                                    \
            std::ostringstream ss__;                                                  \
            ss__ << "CUDA error " << cudaGetErrorName(rc__) << " (" << cudaGetErrorString(rc__) \
                 << ") in " << #call << " at " << __FILE__ << ":" << __LINE__;        \
            throw std::runtime_error(ss__.str());                                     \
        }                                                                             \
    } while (0)

#define CUDA_SYNC_CHECK()                                                             \
    do {                                                                              \
        CUDA_CHECK(cudaDeviceSynchronize());                                          \
        CUDA_CHECK(cudaGetLastError());                                               \
    } while (0)

#define OPTIX_CHECK(call)                                                             \
    do {                                                                              \
        OptixResult rc__ = (call);                                                    \
        if (rc__ != OPTIX_SUCCESS) {                                                  \
            std::ostringstream ss__;                                                  \
            ss__ << "OptiX error " << optixGetErrorName(rc__) << " (" << optixGetErrorString(rc__) \
                 << ") in " << #call << " at " << __FILE__ << ":" << __LINE__;        \
            throw std::runtime_error(ss__.str());                                     \
        }                                                                             \
    } while (0)

// ---- A simple owning device buffer ---------------------------------------------

struct CUDABuffer
{
    CUDABuffer() = default;
    ~CUDABuffer() { free(); }

    CUDABuffer(const CUDABuffer&) = delete;
    CUDABuffer& operator=(const CUDABuffer&) = delete;

    CUdeviceptr devicePtr() const { return reinterpret_cast<CUdeviceptr>(d_ptr); }
    size_t size() const { return sizeInBytes; }

    template <typename T>
    T* as() const { return reinterpret_cast<T*>(d_ptr); }

    void alloc(size_t size)
    {
        free();
        sizeInBytes = size;
        if (size > 0)
            CUDA_CHECK(cudaMalloc(&d_ptr, size));
    }

    // Reallocates only if the size changes (contents are not preserved)
    void resize(size_t size)
    {
        if (size != sizeInBytes)
            alloc(size);
    }

    void free()
    {
        if (d_ptr)
            cudaFree(d_ptr);   // no CUDA_CHECK: called from the destructor
        d_ptr = nullptr;
        sizeInBytes = 0;
    }

    template <typename T>
    void upload(const T* t, size_t count)
    {
        assert(d_ptr != nullptr && sizeInBytes == count * sizeof(T));
        CUDA_CHECK(cudaMemcpy(d_ptr, t, count * sizeof(T), cudaMemcpyHostToDevice));
    }

    template <typename T>
    void download(T* t, size_t count) const
    {
        assert(d_ptr != nullptr && sizeInBytes == count * sizeof(T));
        CUDA_CHECK(cudaMemcpy(t, d_ptr, count * sizeof(T), cudaMemcpyDeviceToHost));
    }

    template <typename T>
    void allocAndUpload(const std::vector<T>& v)
    {
        alloc(v.size() * sizeof(T));
        if (!v.empty())
            upload(v.data(), v.size());
    }

    template <typename T>
    void allocAndUpload(const T& value)
    {
        alloc(sizeof(T));
        upload(&value, 1);
    }

private:
    void*  d_ptr = nullptr;
    size_t sizeInBytes = 0;
};
