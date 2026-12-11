#pragma once

// NOLINTBEGIN(modernize-use-using, modernize-deprecated-headers, hicpp-deprecated-headers, cppcoreguidelines-use-enum-class)

#include <Zivid/CoreCAPI/CoreCAPI.h>
#include <Zivid/CoreCAPI/ZividCoreCAPIExport.h>

#include <stdbool.h>

#ifdef __cplusplus
extern "C"
{
#endif

    /*
    GPU buffers shared through DLPack (https://dmlc.github.io/dlpack/latest/).

    Include <dlpack/dlpack.h> to read the returned tensors. The samples include it in 3rd-party/dlpack, and the
    ZividCoreCAPI CMake target adds it to the include path of its users.

    The functions below give access to SDK GPU buffers without copying them to the CPU. Each returns a new
    DLManagedTensorVersioned that refers to the SDK buffer. The caller owns it and must release it by calling its
    `deleter` exactly once. The buffer stays valid until then, even if the point cloud or 2D frame it came from is
    destroyed first. Like a point cloud, a tensor must be released before its application is destroyed.

    The tensors are read-only (DLPACK_FLAG_BITMASK_READ_ONLY): the SDK may share the buffer with other results from the
    same capture. Copy the data before you change it.

    Every tensor is organized row by row, with the channels of each element last: shape is {height, width} for
    single-channel data and {height, width, channels} otherwise. Strides are in elements, as DLPack requires, and
    byte_offset is 0.

    Synchronization: `stream_or_queue` is the CUstream (CUDA) or cl_command_queue (OpenCL) on which you will read the
    tensor. It must not be NULL. The SDK orders the buffer against that stream or queue before it returns, so the work
    you enqueue on it afterwards sees the finished data without further synchronization. Work on any other stream or
    queue must first wait for `stream_or_queue`. The deleter is safe to call while your work on `stream_or_queue` is
    still running: the SDK only reuses the memory after that work is done. The deleter orders the release on
    `stream_or_queue`, so a stream or queue of your own must stay valid until every tensor acquired with it has been
    released. Use zivid_application_sdk_stream_or_queue() if you do not have a stream or queue of your own.

    CUDA backend: device.device_type is kDLCUDA, device.device_id is the CUDA device ordinal, and data is a CUDA device
    pointer. The tensor can be passed to any DLPack consumer, such as PyTorch, CuPy or JAX.

    OpenCL backend: device.device_type is kDLOpenCL and data is a cl_mem handle, not a pointer that can be offset or
    dereferenced. A cl_mem is only valid in the OpenCL context that created it, so the consumer must use the SDK's
    context: get it from the SDK queue with clGetCommandQueueInfo(queue, CL_QUEUE_CONTEXT, ...) and create your own
    queues, buffers and kernels in that context. `stream_or_queue` must belong to that context too. device.device_id
    is always 0, because the SDK uses a single OpenCL device. Most DLPack consumers do not accept kDLOpenCL tensors.
    */

    struct DLManagedTensorVersioned;

    typedef enum zivid_compute_backend
    {
        ZIVID_COMPUTE_BACKEND_CUDA = 0,
        ZIVID_COMPUTE_BACKEND_OPENCL = 1,
    } zivid_compute_backend;

    ZIVID_CORECAPI_EXPORT bool zivid_application_compute_backend(
        const zivid_application *application,
        zivid_compute_backend *out_backend,
        zivid_error **out_error);

    /*
    Writes the CUstream (CUDA) or cl_command_queue (OpenCL) that the SDK uses internally. It is owned by the SDK, stays
    valid as long as the application, and must not be destroyed by the caller.
    */
    ZIVID_CORECAPI_EXPORT bool zivid_application_sdk_stream_or_queue(
        const zivid_application *application,
        void **out_stream_or_queue,
        zivid_error **out_error);

    /* float32, shape {height, width, 3}: X, Y, Z in mm. Missing points are NaN. */
    ZIVID_CORECAPI_EXPORT struct DLManagedTensorVersioned *zivid_point_cloud_device_points_xyz(
        const zivid_point_cloud *point_cloud,
        void *stream_or_queue,
        zivid_error **out_error);

    /* float32, shape {height, width}: Z in mm. Missing points are NaN. */
    ZIVID_CORECAPI_EXPORT struct DLManagedTensorVersioned *zivid_point_cloud_device_points_z(
        const zivid_point_cloud *point_cloud,
        void *stream_or_queue,
        zivid_error **out_error);

    /* uint8, shape {height, width, 4}: R, G, B, A in sRGB. */
    ZIVID_CORECAPI_EXPORT struct DLManagedTensorVersioned *zivid_point_cloud_device_colors_rgba_srgb(
        const zivid_point_cloud *point_cloud,
        void *stream_or_queue,
        zivid_error **out_error);

    /* uint8, shape {height, width, 4}: R, G, B, A in sRGB. */
    ZIVID_CORECAPI_EXPORT struct DLManagedTensorVersioned *zivid_frame_2d_device_image_rgba_srgb(
        const zivid_frame_2d *frame_2d,
        void *stream_or_queue,
        zivid_error **out_error);

#ifdef __cplusplus
}
#endif

// NOLINTEND(modernize-use-using, modernize-deprecated-headers, hicpp-deprecated-headers, cppcoreguidelines-use-enum-class)
