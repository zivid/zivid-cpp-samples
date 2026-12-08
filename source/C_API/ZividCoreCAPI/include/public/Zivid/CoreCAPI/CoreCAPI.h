#pragma once

// NOLINTBEGIN(modernize-use-using, modernize-deprecated-headers, hicpp-deprecated-headers)

#include <Zivid/CoreCAPI/ZividCoreCAPIExport.h>

#include <stdbool.h>
#include <stddef.h>
#include <stdint.h>

#ifdef __cplusplus
extern "C"
{
#endif

    /*
    Error handling contract:

    Every function that can fail takes `zivid_error **out_error` as its last argument. The pointer must be non-NULL
    and must point to a NULL `zivid_error *`. On success it is left NULL. On failure it is set to a new error, which
    the caller owns and must release with zivid_error_destroy(), and the function returns NULL or false.

    Breaking this contract (passing NULL, or a pointer to a non-NULL error) is a programming error, and the library
    aborts the process instead of silently leaking or overwriting an earlier error.

    All handles are owned by the caller and released with the matching zivid_<type>_destroy() function, which accepts
    NULL. Strings returned as `char *` are owned by the caller and released with zivid_string_destroy().

    Lifetime contract, the same as in the C++ API:

    Create the application before anything else, and destroy it last. Every camera, frame, 2D frame and point cloud
    created from an application, directly or through another handle, must be destroyed before the application.
    Destroying the application while any of them is alive aborts the process. Settings and images do not
    depend on the application.
    */

    typedef struct zivid_error zivid_error;
    ZIVID_CORECAPI_EXPORT const char *zivid_error_message(const zivid_error *error);
    ZIVID_CORECAPI_EXPORT void zivid_error_destroy(zivid_error *error);

    ZIVID_CORECAPI_EXPORT void zivid_string_destroy(char *string);

    ZIVID_CORECAPI_EXPORT char *zivid_core_library_version(zivid_error **out_error);

    typedef struct zivid_application zivid_application;
    ZIVID_CORECAPI_EXPORT zivid_application *zivid_application_create(zivid_error **out_error);
    ZIVID_CORECAPI_EXPORT void zivid_application_destroy(zivid_application *application);

    typedef struct zivid_camera zivid_camera;
    ZIVID_CORECAPI_EXPORT zivid_camera *zivid_application_connect_camera(
        zivid_application *application,
        zivid_error **out_error);
    ZIVID_CORECAPI_EXPORT zivid_camera *zivid_application_create_file_camera_from_zfc(
        zivid_application *application,
        const char *zfc_path,
        zivid_error **out_error);
    ZIVID_CORECAPI_EXPORT zivid_camera *zivid_application_create_file_camera_from_zdf(
        zivid_application *application,
        const char *frame_with_diagnostics_path,
        zivid_error **out_error);
    ZIVID_CORECAPI_EXPORT void zivid_camera_destroy(zivid_camera *camera);
    ZIVID_CORECAPI_EXPORT char *zivid_camera_serial_number(const zivid_camera *camera, zivid_error **out_error);
    ZIVID_CORECAPI_EXPORT char *zivid_camera_model_name(const zivid_camera *camera, zivid_error **out_error);
    ZIVID_CORECAPI_EXPORT bool zivid_camera_disconnect(zivid_camera *camera, zivid_error **out_error);

    typedef struct zivid_settings zivid_settings;
    ZIVID_CORECAPI_EXPORT zivid_settings *zivid_settings_load(const char *settings_path, zivid_error **out_error);
    ZIVID_CORECAPI_EXPORT void zivid_settings_destroy(zivid_settings *settings);

    typedef struct zivid_settings_2d zivid_settings_2d;
    ZIVID_CORECAPI_EXPORT zivid_settings_2d *zivid_settings_2d_load(
        const char *settings_2d_path,
        zivid_error **out_error);
    ZIVID_CORECAPI_EXPORT void zivid_settings_2d_destroy(zivid_settings_2d *settings_2d);

    typedef struct zivid_frame zivid_frame;
    ZIVID_CORECAPI_EXPORT zivid_frame *
    zivid_camera_capture_2d_3d(zivid_camera *camera, const zivid_settings *settings, zivid_error **out_error);
    ZIVID_CORECAPI_EXPORT zivid_frame *
    zivid_camera_capture_3d(zivid_camera *camera, const zivid_settings *settings, zivid_error **out_error);
    ZIVID_CORECAPI_EXPORT zivid_frame *
    zivid_frame_load(zivid_application *application, const char *file_path, zivid_error **out_error);
    ZIVID_CORECAPI_EXPORT void zivid_frame_destroy(zivid_frame *frame);
    ZIVID_CORECAPI_EXPORT bool
    zivid_frame_save(const zivid_frame *frame, const char *file_path, zivid_error **out_error);

    typedef struct zivid_frame_2d zivid_frame_2d;
    ZIVID_CORECAPI_EXPORT zivid_frame_2d *
    zivid_camera_capture_2d(zivid_camera *camera, const zivid_settings_2d *settings_2d, zivid_error **out_error);
    ZIVID_CORECAPI_EXPORT void zivid_frame_2d_destroy(zivid_frame_2d *frame_2d);

    typedef struct zivid_image zivid_image;
    ZIVID_CORECAPI_EXPORT zivid_image *zivid_frame_2d_image_rgba_srgb(
        const zivid_frame_2d *frame_2d,
        zivid_error **out_error);
    ZIVID_CORECAPI_EXPORT void zivid_image_destroy(zivid_image *image);
    ZIVID_CORECAPI_EXPORT bool
    zivid_image_size(const zivid_image *image, size_t *out_width, size_t *out_height, zivid_error **out_error);
    ZIVID_CORECAPI_EXPORT bool
    zivid_image_save(const zivid_image *image, const char *file_path, zivid_error **out_error);

    typedef struct zivid_point_cloud zivid_point_cloud;
    ZIVID_CORECAPI_EXPORT zivid_point_cloud *zivid_frame_point_cloud(const zivid_frame *frame, zivid_error **out_error);
    ZIVID_CORECAPI_EXPORT void zivid_point_cloud_destroy(zivid_point_cloud *point_cloud);
    ZIVID_CORECAPI_EXPORT bool zivid_point_cloud_size(
        const zivid_point_cloud *point_cloud,
        size_t *out_width,
        size_t *out_height,
        zivid_error **out_error);

    typedef struct zivid_point_xyz
    {
        float x;
        float y;
        float z;
    } zivid_point_xyz;

    typedef struct zivid_point_z
    {
        float z;
    } zivid_point_z;

    typedef struct zivid_color_rgba
    {
        uint8_t r;
        uint8_t g;
        uint8_t b;
        uint8_t a;
    } zivid_color_rgba;

    /*
    The copy functions write width * height elements, row by row, into a buffer allocated by the caller.
    `count` must equal width * height as returned by zivid_point_cloud_size() or zivid_image_size().
    Missing points (no depth) are NaN.
    */
    ZIVID_CORECAPI_EXPORT bool zivid_point_cloud_copy_points_xyz(
        const zivid_point_cloud *point_cloud,
        zivid_point_xyz *destination,
        size_t count,
        zivid_error **out_error);
    ZIVID_CORECAPI_EXPORT bool zivid_point_cloud_copy_points_z(
        const zivid_point_cloud *point_cloud,
        zivid_point_z *destination,
        size_t count,
        zivid_error **out_error);
    ZIVID_CORECAPI_EXPORT bool zivid_point_cloud_copy_colors_rgba_srgb(
        const zivid_point_cloud *point_cloud,
        zivid_color_rgba *destination,
        size_t count,
        zivid_error **out_error);
    ZIVID_CORECAPI_EXPORT bool zivid_image_copy_rgba_srgb(
        const zivid_image *image,
        zivid_color_rgba *destination,
        size_t count,
        zivid_error **out_error);

#ifdef __cplusplus
}
#endif

// NOLINTEND(modernize-use-using, modernize-deprecated-headers, hicpp-deprecated-headers)
