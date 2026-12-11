#include "Zivid/CoreCAPI/Calls.h"
#include "Zivid/CoreCAPI/DLPack.h"
#include "Zivid/CoreCAPI/Handles.h"

#include <Zivid/Zivid.h>

#include <dlpack/dlpack.h>

#include <bit>
#include <cstddef>
#include <cstdint>
#include <memory>
#include <stdexcept>
#include <string>
#include <string_view>
#include <tuple>
#include <type_traits>
#include <utility>
#include <vector>

#ifdef _WIN32
#    include <windows.h>
#else
#    include <dlfcn.h>
#endif

namespace
{
    using Zivid::CoreCAPI::ApplicationChild;
    using Zivid::CoreCAPI::deref;
    using Zivid::CoreCAPI::translateExceptions;

    class CudaDriver
    {
    public:
        CudaDriver()
            : m_library{ openLibrary() }
            , m_pointerGetAttribute{ reinterpret_cast<PointerGetAttribute>(symbol("cuPointerGetAttribute")) }
        {}

        auto deviceOrdinal(void *devicePointer) const -> int
        {
            constexpr int cuPointerAttributeDeviceOrdinal = 9;
            constexpr int cudaSuccess = 0;
            int ordinal{};
            const auto result = m_pointerGetAttribute(
                &ordinal, cuPointerAttributeDeviceOrdinal, std::bit_cast<std::uintptr_t>(devicePointer));
            if(result != cudaSuccess)
            {
                throw std::runtime_error{
                    "cuPointerGetAttribute(CU_POINTER_ATTRIBUTE_DEVICE_ORDINAL) failed with CUresult "
                    + std::to_string(result)
                };
            }
            return ordinal;
        }

    private:
        using PointerGetAttribute = int (*)(void *, int, std::uintptr_t);

#ifdef _WIN32
        static constexpr auto libraryName = "nvcuda.dll";

        struct LibraryCloser
        {
            void operator()(HMODULE library) const
            {
                FreeLibrary(library);
            }
        };

        using Library = std::unique_ptr<std::remove_pointer_t<HMODULE>, LibraryCloser>;

        static auto openLibrary() -> Library
        {
            auto library = Library{ LoadLibraryA(libraryName) };
            if(!library)
            {
                throw std::runtime_error{ std::string{ "Failed to load " } + libraryName + ", error "
                                          + std::to_string(GetLastError()) };
            }
            return library;
        }

        auto symbol(const char *name) const -> FARPROC
        {
            const auto address = GetProcAddress(m_library.get(), name);
            if(address == nullptr)
            {
                throw std::runtime_error{ std::string{ "Failed to find " } + name + " in " + libraryName };
            }
            return address;
        }
#else
        static constexpr auto libraryName = "libcuda.so.1";

        struct LibraryCloser
        {
            void operator()(void *library) const
            {
                dlclose(library);
            }
        };

        using Library = std::unique_ptr<void, LibraryCloser>;

        static auto openLibrary() -> Library
        {
            auto library = Library{ dlopen(libraryName, RTLD_NOW | RTLD_LOCAL) };
            if(!library)
            {
                throw std::runtime_error{ std::string{ "Failed to load " } + libraryName + ": " + dlerror() };
            }
            return library;
        }

        auto symbol(const char *name) const -> void *
        {
            auto *const address = dlsym(m_library.get(), name);
            if(address == nullptr)
            {
                throw std::runtime_error{ std::string{ "Failed to find " } + name + " in " + libraryName };
            }
            return address;
        }
#endif

        Library m_library;
        PointerGetAttribute m_pointerGetAttribute;
    };

    auto cudaDeviceOrdinal(void *devicePointer) -> int
    {
        return CudaDriver{}.deviceOrdinal(devicePointer);
    }

    template<typename Format>
    constexpr auto dataType() -> DLDataType
    {
        using ValueType = typename Format::ValueType;
        constexpr auto bits = std::uint8_t{ sizeof(ValueType) * 8 };
        constexpr auto lanes = std::uint16_t{ 1 };
        if constexpr(std::is_floating_point_v<ValueType>)
        {
            return DLDataType{ kDLFloat, bits, lanes };
        }
        else
        {
            static_assert(std::is_integral_v<ValueType> && std::is_unsigned_v<ValueType>);
            return DLDataType{ kDLUInt, bits, lanes };
        }
    }

    auto toStreamOrQueue(Zivid::ComputeBackend backend, void *streamOrQueue) -> Zivid::StreamOrQueue
    {
        if(streamOrQueue == nullptr)
        {
            throw std::invalid_argument{ "stream_or_queue must not be NULL" };
        }
        if(backend == Zivid::ComputeBackend::cuda)
        {
            return Zivid::CUDAStreamPtr{ streamOrQueue };
        }
        if(backend == Zivid::ComputeBackend::opencl)
        {
            return Zivid::OpenCLCommandQueuePtr{ streamOrQueue };
        }
        throw std::invalid_argument{ "Unsupported compute backend: " + Zivid::toString(backend) };
    }

    auto toCBackend(Zivid::ComputeBackend backend) -> zivid_compute_backend
    {
        if(backend == Zivid::ComputeBackend::cuda)
        {
            return ZIVID_COMPUTE_BACKEND_CUDA;
        }
        if(backend == Zivid::ComputeBackend::opencl)
        {
            return ZIVID_COMPUTE_BACKEND_OPENCL;
        }
        throw std::invalid_argument{ "Unsupported compute backend: " + Zivid::toString(backend) };
    }

    template<typename Format>
    auto toDevice(const Zivid::DeviceArray<Format> &deviceArray) -> DLDevice
    {
        const auto backend = deviceArray.backend();
        if(backend == Zivid::ComputeBackend::cuda)
        {
            return DLDevice{ kDLCUDA, cudaDeviceOrdinal(deviceArray.devicePointer()) };
        }
        if(backend == Zivid::ComputeBackend::opencl)
        {
            return DLDevice{ kDLOpenCL, 0 };
        }
        throw std::invalid_argument{ "Unsupported compute backend: " + Zivid::toString(backend) };
    }

    auto toInt64(const std::vector<int> &values) -> std::vector<std::int64_t>
    {
        return std::vector<std::int64_t>{ values.begin(), values.end() };
    }

    auto toDimensionCount(size_t dimensions) -> std::int32_t
    {
        if(!std::in_range<std::int32_t>(dimensions))
        {
            throw std::out_of_range{ "DeviceArray has " + std::to_string(dimensions)
                                     + " dimensions, more than a DLPack tensor can hold" };
        }
        return static_cast<std::int32_t>(dimensions);
    }

    template<typename Format>
    class ExportedTensor
    {
    public:
        static auto create(ApplicationChild owner, Zivid::DeviceArray<Format> deviceArray) -> DLManagedTensorVersioned *
        {
            auto tensor = std::make_unique<ExportedTensor>(std::move(owner), std::move(deviceArray));
            auto *const managed = &tensor->m_managed;
            std::ignore = tensor.release();
            return managed;
        }

        ExportedTensor(ApplicationChild owner, Zivid::DeviceArray<Format> deviceArray)
            : m_owner{ std::move(owner) }
            , m_deviceArray{ std::move(deviceArray) }
            , m_shape{ toInt64(m_deviceArray.shape()) }
            , m_strides{ toInt64(m_deviceArray.strides()) }
            , m_managed{
                .version = DLPackVersion{ .major = DLPACK_MAJOR_VERSION, .minor = DLPACK_MINOR_VERSION },
                .manager_ctx = this,
                .deleter = &ExportedTensor::destroy,
                .flags = DLPACK_FLAG_BITMASK_READ_ONLY,
                .dl_tensor =
                    DLTensor{
                        .data = m_deviceArray.devicePointer(),
                        .device = toDevice(m_deviceArray),
                        .ndim = toDimensionCount(m_shape.size()),
                        .dtype = dataType<Format>(),
                        .shape = m_shape.data(),
                        .strides = m_strides.data(),
                        .byte_offset = 0,
                    },
            }
        {}

        ExportedTensor(const ExportedTensor &) = delete;
        ExportedTensor(ExportedTensor &&) = delete;
        ExportedTensor &operator=(const ExportedTensor &) = delete;
        ExportedTensor &operator=(ExportedTensor &&) = delete;
        ~ExportedTensor() = default;

    private:
        static void destroy(DLManagedTensorVersioned *self)
        {
            std::ignore = std::unique_ptr<ExportedTensor>{ static_cast<ExportedTensor *>(self->manager_ctx) };
        }

        // Declared before m_deviceArray so that it is destroyed after it: the application must outlive the SDK buffer
        ApplicationChild m_owner;
        Zivid::DeviceArray<Format> m_deviceArray;
        std::vector<std::int64_t> m_shape;
        std::vector<std::int64_t> m_strides;
        DLManagedTensorVersioned m_managed;
    };

    template<typename Format>
    auto exportDeviceArray(const ApplicationChild &owner, Zivid::DeviceArray<Format> deviceArray)
        -> DLManagedTensorVersioned *
    {
        return ExportedTensor<Format>::create(owner, std::move(deviceArray));
    }

    template<typename Parent, typename Acquire>
    auto exportTensor(const Parent *parent, std::string_view parentName, void *streamOrQueue, Acquire acquire)
        -> DLManagedTensorVersioned *
    {
        const auto &source = deref(parent, parentName);
        return exportDeviceArray(
            source.owner, acquire(source.value, toStreamOrQueue(source.owner.computeBackend(), streamOrQueue)));
    }
} // namespace

extern "C"
{
    bool zivid_application_compute_backend(
        const zivid_application *application,
        zivid_compute_backend *out_backend,
        zivid_error **out_error)
    {
        return translateExceptions(out_error, [&] {
            deref(out_backend, "out_backend") =
                toCBackend(deref(application, "application").value.computeDevice().backend());
            return true;
        });
    }

    bool zivid_application_sdk_stream_or_queue(
        const zivid_application *application,
        void **out_stream_or_queue,
        zivid_error **out_error)
    {
        return translateExceptions(out_error, [&] {
            deref(out_stream_or_queue, "out_stream_or_queue") =
                deref(application, "application").value.computeDevice().nativeStreamHandle();
            return true;
        });
    }

    DLManagedTensorVersioned *zivid_point_cloud_device_points_xyz(
        const zivid_point_cloud *point_cloud,
        void *stream_or_queue,
        zivid_error **out_error)
    {
        return translateExceptions(out_error, [&] {
            return exportTensor(point_cloud, "point_cloud", stream_or_queue, [](const auto &value, auto stream) {
                return value.devicePointsXYZ(stream);
            });
        });
    }

    DLManagedTensorVersioned *zivid_point_cloud_device_points_z(
        const zivid_point_cloud *point_cloud,
        void *stream_or_queue,
        zivid_error **out_error)
    {
        return translateExceptions(out_error, [&] {
            return exportTensor(point_cloud, "point_cloud", stream_or_queue, [](const auto &value, auto stream) {
                return value.devicePointsZ(stream);
            });
        });
    }

    DLManagedTensorVersioned *zivid_point_cloud_device_colors_rgba_srgb(
        const zivid_point_cloud *point_cloud,
        void *stream_or_queue,
        zivid_error **out_error)
    {
        return translateExceptions(out_error, [&] {
            return exportTensor(point_cloud, "point_cloud", stream_or_queue, [](const auto &value, auto stream) {
                return value.template imageDeviceArray<Zivid::ColorRGBA_SRGB>(stream);
            });
        });
    }

    DLManagedTensorVersioned *zivid_frame_2d_device_image_rgba_srgb(
        const zivid_frame_2d *frame_2d,
        void *stream_or_queue,
        zivid_error **out_error)
    {
        return translateExceptions(out_error, [&] {
            return exportTensor(frame_2d, "frame_2d", stream_or_queue, [](const auto &value, auto stream) {
                return value.template imageDeviceArray<Zivid::ColorRGBA_SRGB>(stream);
            });
        });
    }
}
