#include "Zivid/CoreCAPI/CoreCAPI.h"

#include <Zivid/Zivid.h>

#include <algorithm>
#include <atomic>
#include <cstddef>
#include <cstdlib>
#include <functional>
#include <iostream>
#include <memory>
#include <span>
#include <stdexcept>
#include <string>
#include <string_view>
#include <tuple>
#include <type_traits>

struct zivid_error
{
    std::string message;
};

struct zivid_application
{
    Zivid::Application value;
    std::atomic<size_t> liveChildren{ 0 };
};

namespace Zivid::CoreCAPI
{
    class ApplicationChild
    {
    public:
        explicit ApplicationChild(zivid_application &application)
            : m_application{ application }
        {
            ++m_application.get().liveChildren;
        }

        ApplicationChild(const ApplicationChild &other)
            : ApplicationChild{ other.m_application.get() }
        {}

        ApplicationChild(ApplicationChild &&other) noexcept
            : ApplicationChild{ other.m_application.get() }
        {}

        ApplicationChild &operator=(const ApplicationChild &) = delete;
        ApplicationChild &operator=(ApplicationChild &&) = delete;

        ~ApplicationChild()
        {
            --m_application.get().liveChildren;
        }

    private:
        std::reference_wrapper<zivid_application> m_application;
    };
} // namespace Zivid::CoreCAPI

struct zivid_camera
{
    zivid_camera(zivid_application &application, Zivid::Camera camera)
        : owner{ application }
        , value{ std::move(camera) }
    {}

    // Declared before value so that it is destroyed after it: the application must outlive the SDK object
    Zivid::CoreCAPI::ApplicationChild owner;
    Zivid::Camera value;
};

struct zivid_settings
{
    Zivid::Settings value;
};

struct zivid_settings_2d
{
    Zivid::Settings2D value;
};

struct zivid_frame_2d
{
    zivid_frame_2d(Zivid::CoreCAPI::ApplicationChild parent, Zivid::Frame2D frame2D)
        : owner{ std::move(parent) }
        , value{ std::move(frame2D) }
    {}

    // Declared before value so that it is destroyed after it: the application must outlive the SDK object
    Zivid::CoreCAPI::ApplicationChild owner;
    Zivid::Frame2D value;
};

struct zivid_image
{
    Zivid::Image<Zivid::ColorRGBA_SRGB> value;
};

struct zivid_frame
{
    zivid_frame(Zivid::CoreCAPI::ApplicationChild parent, Zivid::Frame frame)
        : owner{ std::move(parent) }
        , value{ std::move(frame) }
    {}

    // Declared before value so that it is destroyed after it: the application must outlive the SDK object
    Zivid::CoreCAPI::ApplicationChild owner;
    Zivid::Frame value;
};

struct zivid_point_cloud
{
    zivid_point_cloud(Zivid::CoreCAPI::ApplicationChild parent, Zivid::PointCloud pointCloud)
        : owner{ std::move(parent) }
        , value{ std::move(pointCloud) }
    {}

    // Declared before value so that it is destroyed after it: the application must outlive the SDK object
    Zivid::CoreCAPI::ApplicationChild owner;
    Zivid::PointCloud value;
};

namespace
{
    template<typename Type>
    constexpr auto isPlainData() -> bool
    {
        return std::is_standard_layout_v<Type> && std::is_trivially_copyable_v<Type>;
    }

    static_assert(isPlainData<zivid_point_xyz>() && isPlainData<Zivid::PointXYZ>());
    static_assert(isPlainData<zivid_color_rgba>() && isPlainData<Zivid::ColorRGBA_SRGB>());
    static_assert(isPlainData<zivid_point_z>() && isPlainData<Zivid::PointZ>());
    static_assert(sizeof(zivid_point_z) == sizeof(Zivid::PointZ));
    static_assert(alignof(zivid_point_z) == alignof(Zivid::PointZ));
    static_assert(offsetof(zivid_point_z, z) == offsetof(Zivid::PointZ, z));
    static_assert(sizeof(zivid_point_xyz) == sizeof(Zivid::PointXYZ));
    static_assert(alignof(zivid_point_xyz) == alignof(Zivid::PointXYZ));
    static_assert(sizeof(zivid_color_rgba) == sizeof(Zivid::ColorRGBA_SRGB));
    static_assert(alignof(zivid_color_rgba) == alignof(Zivid::ColorRGBA_SRGB));
    static_assert(offsetof(zivid_point_xyz, x) == offsetof(Zivid::PointXYZ, x));
    static_assert(offsetof(zivid_point_xyz, y) == offsetof(Zivid::PointXYZ, y));
    static_assert(offsetof(zivid_point_xyz, z) == offsetof(Zivid::PointXYZ, z));
    static_assert(offsetof(zivid_color_rgba, r) == offsetof(Zivid::ColorRGBA_SRGB, r));
    static_assert(offsetof(zivid_color_rgba, g) == offsetof(Zivid::ColorRGBA_SRGB, g));
    static_assert(offsetof(zivid_color_rgba, b) == offsetof(Zivid::ColorRGBA_SRGB, b));
    static_assert(offsetof(zivid_color_rgba, a) == offsetof(Zivid::ColorRGBA_SRGB, a));

    [[noreturn]] void abortOnContractViolation(std::string_view violation)
    {
        std::cerr << "Zivid C API contract violation: " << violation << std::endl;
        std::abort();
    }

    void requireEmptyErrorSlot(const zivid_error *const *outError)
    {
        if(outError == nullptr)
        {
            abortOnContractViolation("out_error must not be NULL");
        }
        if(*outError != nullptr)
        {
            abortOnContractViolation("*out_error must be NULL on entry, destroy the previous error first");
        }
    }

    template<typename Handle>
    auto deref(Handle *handle, std::string_view name) -> Handle &
    {
        if(handle == nullptr)
        {
            throw std::invalid_argument{ std::string{ name } + " must not be NULL" };
        }
        return *handle;
    }

    auto toString(const char *text, std::string_view name) -> std::string
    {
        if(text == nullptr)
        {
            throw std::invalid_argument{ std::string{ name } + " must not be NULL" };
        }
        return std::string{ text };
    }

    auto toOwnedCString(const std::string &text) -> char *
    {
        auto copy = std::make_unique<char[]>(text.size() + 1); // NOLINT(*-avoid-c-arrays)
        std::ranges::copy(text, copy.get());
        copy[text.size()] = '\0';
        return copy.release();
    }

    template<typename Handle, typename... Args>
    auto toOwnedHandle(Args &&...args) -> Handle *
    {
        return std::make_unique<Handle>(std::forward<Args>(args)...).release();
    }

    template<typename Function>
    auto translateExceptions(zivid_error **outError, Function function) noexcept -> decltype(function())
    {
        requireEmptyErrorSlot(outError);
        try
        {
            return function();
        }
        catch(const std::exception &e)
        {
            *outError = std::make_unique<zivid_error>(zivid_error{ Zivid::toString(e) }).release();
        }
        catch(...)
        {
            *outError = std::make_unique<zivid_error>(zivid_error{ "Unknown non-std::exception error" }).release();
        }
        return {};
    }

    template<typename CType, typename ZividType>
    void copyInto(const Zivid::Array2D<ZividType> &source, CType *destination, size_t count)
    {
        static_assert(sizeof(CType) == sizeof(ZividType));
        if(destination == nullptr)
        {
            throw std::invalid_argument{ "destination must not be NULL" };
        }
        if(count != source.size())
        {
            throw std::invalid_argument{ "count is " + std::to_string(count) + ", but the source has "
                                         + std::to_string(source.size()) + " elements (width * height)" };
        }
        const auto destinationBytes = std::as_writable_bytes(std::span{ destination, count });
        const auto sourceBytes = std::as_bytes(std::span{ source.data(), source.size() });
        std::ranges::copy(sourceBytes, destinationBytes.begin());
    }

    template<typename Array>
    void writeSize(const Array &array, size_t *outWidth, size_t *outHeight)
    {
        deref(outWidth, "out_width") = array.width();
        deref(outHeight, "out_height") = array.height();
    }
} // namespace

extern "C"
{
    const char *zivid_error_message(const zivid_error *error)
    {
        if(error == nullptr)
        {
            abortOnContractViolation("zivid_error_message called with NULL error");
        }
        return error->message.c_str();
    }

    void zivid_error_destroy(zivid_error *error)
    {
        std::ignore = std::unique_ptr<zivid_error>{ error };
    }

    void zivid_string_destroy(char *string)
    {
        std::ignore = std::unique_ptr<char[]>{ string }; // NOLINT(*-avoid-c-arrays)
    }

    char *zivid_core_library_version(zivid_error **out_error)
    {
        return translateExceptions(out_error, [] { return toOwnedCString(Zivid::Version::coreLibraryVersion()); });
    }

    zivid_application *zivid_application_create(zivid_error **out_error)
    {
        return translateExceptions(out_error, [] { return toOwnedHandle<zivid_application>(); });
    }

    void zivid_application_destroy(zivid_application *application)
    {
        if(application != nullptr && application->liveChildren != 0)
        {
            abortOnContractViolation(
                "zivid_application_destroy called while " + std::to_string(application->liveChildren.load())
                + " cameras, frames, 2D frames or point clouds created from it are still alive. Destroy them first.");
        }
        std::ignore = std::unique_ptr<zivid_application>{ application };
    }

    zivid_camera *zivid_application_connect_camera(zivid_application *application, zivid_error **out_error)
    {
        return translateExceptions(out_error, [&] {
            auto &owner = deref(application, "application");
            return toOwnedHandle<zivid_camera>(owner, owner.value.connectCamera());
        });
    }

    zivid_camera *zivid_application_create_file_camera_from_zfc(
        zivid_application *application,
        const char *zfc_path,
        zivid_error **out_error)
    {
        return translateExceptions(out_error, [&] {
            auto &owner = deref(application, "application");
            return toOwnedHandle<zivid_camera>(owner, owner.value.createFileCamera(toString(zfc_path, "zfc_path")));
        });
    }

    zivid_camera *zivid_application_create_file_camera_from_zdf(
        zivid_application *application,
        const char *frame_with_diagnostics_path,
        zivid_error **out_error)
    {
        return translateExceptions(out_error, [&] {
            const auto frameWithDiagnostics =
                Zivid::Frame{ toString(frame_with_diagnostics_path, "frame_with_diagnostics_path") };
            auto &owner = deref(application, "application");
            return toOwnedHandle<zivid_camera>(owner, owner.value.createFileCamera(frameWithDiagnostics));
        });
    }

    void zivid_camera_destroy(zivid_camera *camera)
    {
        std::ignore = std::unique_ptr<zivid_camera>{ camera };
    }

    char *zivid_camera_serial_number(const zivid_camera *camera, zivid_error **out_error)
    {
        return translateExceptions(out_error, [&] {
            return toOwnedCString(deref(camera, "camera").value.info().serialNumber().value());
        });
    }

    char *zivid_camera_model_name(const zivid_camera *camera, zivid_error **out_error)
    {
        return translateExceptions(out_error, [&] {
            return toOwnedCString(deref(camera, "camera").value.info().modelName().value());
        });
    }

    bool zivid_camera_disconnect(zivid_camera *camera, zivid_error **out_error)
    {
        return translateExceptions(out_error, [&] {
            deref(camera, "camera").value.disconnect();
            return true;
        });
    }

    zivid_settings *zivid_settings_load(const char *settings_path, zivid_error **out_error)
    {
        return translateExceptions(out_error, [&] {
            return std::make_unique<zivid_settings>(
                       zivid_settings{ Zivid::Settings{ toString(settings_path, "settings_path") } })
                .release();
        });
    }

    void zivid_settings_destroy(zivid_settings *settings)
    {
        std::ignore = std::unique_ptr<zivid_settings>{ settings };
    }

    zivid_settings_2d *zivid_settings_2d_load(const char *settings_2d_path, zivid_error **out_error)
    {
        return translateExceptions(out_error, [&] {
            return std::make_unique<zivid_settings_2d>(
                       zivid_settings_2d{ Zivid::Settings2D{ toString(settings_2d_path, "settings_2d_path") } })
                .release();
        });
    }

    void zivid_settings_2d_destroy(zivid_settings_2d *settings_2d)
    {
        std::ignore = std::unique_ptr<zivid_settings_2d>{ settings_2d };
    }

    zivid_frame *
    zivid_camera_capture_2d_3d(zivid_camera *camera, const zivid_settings *settings, zivid_error **out_error)
    {
        return translateExceptions(out_error, [&] {
            auto &parent = deref(camera, "camera");
            return toOwnedHandle<zivid_frame>(
                parent.owner, parent.value.capture2D3D(deref(settings, "settings").value));
        });
    }

    zivid_frame *zivid_camera_capture_3d(zivid_camera *camera, const zivid_settings *settings, zivid_error **out_error)
    {
        return translateExceptions(out_error, [&] {
            auto &parent = deref(camera, "camera");
            return toOwnedHandle<zivid_frame>(parent.owner, parent.value.capture3D(deref(settings, "settings").value));
        });
    }

    zivid_frame_2d *
    zivid_camera_capture_2d(zivid_camera *camera, const zivid_settings_2d *settings_2d, zivid_error **out_error)
    {
        return translateExceptions(out_error, [&] {
            auto &parent = deref(camera, "camera");
            return toOwnedHandle<zivid_frame_2d>(
                parent.owner, parent.value.capture2D(deref(settings_2d, "settings_2d").value));
        });
    }

    zivid_frame *zivid_frame_load(zivid_application *application, const char *file_path, zivid_error **out_error)
    {
        return translateExceptions(out_error, [&] {
            auto &owner = deref(application, "application");
            return toOwnedHandle<zivid_frame>(
                Zivid::CoreCAPI::ApplicationChild{ owner }, Zivid::Frame{ toString(file_path, "file_path") });
        });
    }

    void zivid_frame_destroy(zivid_frame *frame)
    {
        std::ignore = std::unique_ptr<zivid_frame>{ frame };
    }

    void zivid_frame_2d_destroy(zivid_frame_2d *frame_2d)
    {
        std::ignore = std::unique_ptr<zivid_frame_2d>{ frame_2d };
    }

    zivid_image *zivid_frame_2d_image_rgba_srgb(const zivid_frame_2d *frame_2d, zivid_error **out_error)
    {
        return translateExceptions(out_error, [&] {
            return std::make_unique<zivid_image>(zivid_image{ deref(frame_2d, "frame_2d").value.imageRGBA_SRGB() })
                .release();
        });
    }

    void zivid_image_destroy(zivid_image *image)
    {
        std::ignore = std::unique_ptr<zivid_image>{ image };
    }

    bool zivid_image_size(const zivid_image *image, size_t *out_width, size_t *out_height, zivid_error **out_error)
    {
        return translateExceptions(out_error, [&] {
            writeSize(deref(image, "image").value, out_width, out_height);
            return true;
        });
    }

    bool zivid_image_copy_rgba_srgb(
        const zivid_image *image,
        zivid_color_rgba *destination,
        size_t count,
        zivid_error **out_error)
    {
        return translateExceptions(out_error, [&] {
            copyInto(deref(image, "image").value, destination, count);
            return true;
        });
    }

    bool zivid_image_save(const zivid_image *image, const char *file_path, zivid_error **out_error)
    {
        return translateExceptions(out_error, [&] {
            deref(image, "image").value.save(toString(file_path, "file_path"));
            return true;
        });
    }

    bool zivid_frame_save(const zivid_frame *frame, const char *file_path, zivid_error **out_error)
    {
        return translateExceptions(out_error, [&] {
            deref(frame, "frame").value.save(toString(file_path, "file_path"));
            return true;
        });
    }

    zivid_point_cloud *zivid_frame_point_cloud(const zivid_frame *frame, zivid_error **out_error)
    {
        return translateExceptions(out_error, [&] {
            const auto &parent = deref(frame, "frame");
            return toOwnedHandle<zivid_point_cloud>(parent.owner, parent.value.pointCloud());
        });
    }

    void zivid_point_cloud_destroy(zivid_point_cloud *point_cloud)
    {
        std::ignore = std::unique_ptr<zivid_point_cloud>{ point_cloud };
    }

    bool zivid_point_cloud_size(
        const zivid_point_cloud *point_cloud,
        size_t *out_width,
        size_t *out_height,
        zivid_error **out_error)
    {
        return translateExceptions(out_error, [&] {
            writeSize(deref(point_cloud, "point_cloud").value, out_width, out_height);
            return true;
        });
    }

    bool zivid_point_cloud_copy_points_xyz(
        const zivid_point_cloud *point_cloud,
        zivid_point_xyz *destination,
        size_t count,
        zivid_error **out_error)
    {
        return translateExceptions(out_error, [&] {
            copyInto(deref(point_cloud, "point_cloud").value.copyPointsXYZ(), destination, count);
            return true;
        });
    }

    bool zivid_point_cloud_copy_points_z(
        const zivid_point_cloud *point_cloud,
        zivid_point_z *destination,
        size_t count,
        zivid_error **out_error)
    {
        return translateExceptions(out_error, [&] {
            copyInto(deref(point_cloud, "point_cloud").value.copyPointsZ(), destination, count);
            return true;
        });
    }

    bool zivid_point_cloud_copy_colors_rgba_srgb(
        const zivid_point_cloud *point_cloud,
        zivid_color_rgba *destination,
        size_t count,
        zivid_error **out_error)
    {
        return translateExceptions(out_error, [&] {
            copyInto(deref(point_cloud, "point_cloud").value.copyColorsRGBA_SRGB(), destination, count);
            return true;
        });
    }
}
