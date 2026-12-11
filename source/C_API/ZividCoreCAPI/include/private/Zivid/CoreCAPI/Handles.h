#pragma once

#include "Zivid/CoreCAPI/CoreCAPI.h"

#include <Zivid/Zivid.h>

#include <atomic>
#include <cstddef>
#include <functional>
#include <string>
#include <utility>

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

        auto computeBackend() const -> Zivid::ComputeBackend
        {
            return m_application.get().value.computeDevice().backend();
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
