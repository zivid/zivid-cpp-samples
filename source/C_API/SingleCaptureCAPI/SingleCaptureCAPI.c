/*
Capture a point cloud through the Zivid C API, and save it to a ZDF file.

The Zivid SDK is a C++ library. This sample uses ZividCoreCAPI, a small C layer over the C++ API that ships as the
sample in C_API/ZividCoreCAPI. A C API makes the SDK usable from any language that can call C functions, such as
Rust, C# (.NET), Go or Zig, without waiting for official SDK support for that language. The Rust and .NET wrappers in
C_API/Rust and C_API/DotNet are built on the same C API.

The C API only covers a subset of the SDK: connecting to a camera or creating a file camera (ZFC, or ZDF with
diagnostics), loading capture settings from a YML file, capturing 2D+3D, saving the frame and copying XYZ points and
colors. Extend ZividCoreCAPI.cpp if you need more.

By default the sample connects to the first available camera and captures with Default.yml from Zivid Sample Data.
Use --file-camera <path to file camera .zfc or .zdf>, for example FileCameraZivid2PlusMR60.zfc from Zivid Sample Data,
to capture from a file camera instead, and --settings <path to .yml> to use other settings. Both the classic ZFC file
camera format and ZDF frames saved with diagnostics enabled are supported.

For more information about file cameras, check out this tutorial:
https://support.zivid.com/en/latest/camera/academy/camera/file-camera.html
*/

#include <Zivid/CoreCAPI/CoreCAPI.h>

#include <math.h>
#include <stdbool.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>

struct capture_resources
{
    zivid_application *application;
    zivid_camera *camera;
    zivid_settings *settings;
    zivid_frame *frame;
    zivid_point_cloud *point_cloud;
    zivid_point_xyz *points;
    zivid_color_rgba *colors;
};

static void destroy_resources(struct capture_resources *resources)
{
    free(resources->colors);
    free(resources->points);
    zivid_point_cloud_destroy(resources->point_cloud);
    zivid_frame_destroy(resources->frame);
    zivid_settings_destroy(resources->settings);
    zivid_camera_destroy(resources->camera);
    zivid_application_destroy(resources->application);
}

static zivid_error *print_and_destroy_string(const char *label, char *value, zivid_error *error)
{
    if(error == NULL)
    {
        printf("%s: %s\n", label, value);
        zivid_string_destroy(value);
    }
    return error;
}

static bool has_extension(const char *path, const char *extension)
{
    const size_t path_length = strlen(path);
    const size_t extension_length = strlen(extension);
    return path_length >= extension_length && strcmp(path + path_length - extension_length, extension) == 0;
}

static zivid_camera *create_file_camera(zivid_application *application, const char *path, zivid_error **out_error)
{
    if(has_extension(path, ".zfc"))
    {
        return zivid_application_create_file_camera_from_zfc(application, path, out_error);
    }
    return zivid_application_create_file_camera_from_zdf(application, path, out_error);
}

static size_t count_valid_points(const zivid_point_xyz *points, size_t count)
{
    size_t valid = 0;
    for(size_t i = 0; i < count; ++i)
    {
        if(!isnan(points[i].z))
        {
            ++valid;
        }
    }
    return valid;
}

static zivid_error *
capture(const char *file_camera_path, const char *settings_path, struct capture_resources *resources)
{
    zivid_error *error = NULL;

    char *version = zivid_core_library_version(&error);
    if(print_and_destroy_string("Zivid SDK version", version, error) != NULL)
    {
        return error;
    }

    resources->application = zivid_application_create(&error);
    if(error != NULL)
    {
        return error;
    }

    if(file_camera_path != NULL)
    {
        printf("Creating file camera from: %s\n", file_camera_path);
        resources->camera = create_file_camera(resources->application, file_camera_path, &error);
    }
    else
    {
        printf("Connecting to camera\n");
        resources->camera = zivid_application_connect_camera(resources->application, &error);
    }
    if(error != NULL)
    {
        return error;
    }

    char *model_name = zivid_camera_model_name(resources->camera, &error);
    if(print_and_destroy_string("Camera model", model_name, error) != NULL)
    {
        return error;
    }

    char *serial_number = zivid_camera_serial_number(resources->camera, &error);
    if(print_and_destroy_string("Camera serial number", serial_number, error) != NULL)
    {
        return error;
    }

    printf("Loading settings from: %s\n", settings_path);
    resources->settings = zivid_settings_load(settings_path, &error);
    if(error != NULL)
    {
        return error;
    }

    printf("Capturing frame\n");
    resources->frame = zivid_camera_capture_2d_3d(resources->camera, resources->settings, &error);
    if(error != NULL)
    {
        return error;
    }

    const char *data_file = "Frame.zdf";
    printf("Saving frame to file: %s\n", data_file);
    if(!zivid_frame_save(resources->frame, data_file, &error))
    {
        return error;
    }

    resources->point_cloud = zivid_frame_point_cloud(resources->frame, &error);
    if(error != NULL)
    {
        return error;
    }

    size_t width = 0;
    size_t height = 0;
    if(!zivid_point_cloud_size(resources->point_cloud, &width, &height, &error))
    {
        return error;
    }
    const size_t count = width * height;

    resources->points = malloc(count * sizeof(zivid_point_xyz));
    resources->colors = malloc(count * sizeof(zivid_color_rgba));
    if(resources->points == NULL || resources->colors == NULL)
    {
        fprintf(stderr, "Error: Failed to allocate memory for %zu points\n", count);
        abort();
    }

    if(!zivid_point_cloud_copy_points_xyz(resources->point_cloud, resources->points, count, &error))
    {
        return error;
    }
    if(!zivid_point_cloud_copy_colors_rgba_srgb(resources->point_cloud, resources->colors, count, &error))
    {
        return error;
    }

    printf(
        "Point cloud size: %zu x %zu (%zu valid points)\n",
        width,
        height,
        count_valid_points(resources->points, count));
    const size_t center = (height / 2) * width + width / 2;
    const zivid_point_xyz point = resources->points[center];
    const zivid_color_rgba color = resources->colors[center];
    printf(
        "Center point: XYZ = (%.2f, %.2f, %.2f) mm, RGBA = (%u, %u, %u, %u)\n",
        point.x,
        point.y,
        point.z,
        color.r,
        color.g,
        color.b,
        color.a);

    return NULL;
}

int main(int argc, char **argv)
{
    const char *file_camera_path = NULL;
    const char *settings_path = ZIVID_SAMPLE_DATA_DIR "/Settings/Default.yml";
    for(int i = 1; i < argc; ++i)
    {
        if(strcmp(argv[i], "--file-camera") == 0 && i + 1 < argc)
        {
            file_camera_path = argv[++i];
        }
        else if(strcmp(argv[i], "--settings") == 0 && i + 1 < argc)
        {
            settings_path = argv[++i];
        }
        else
        {
            fprintf(
                stderr,
                "Usage: %s [--file-camera <path to file camera .zfc or .zdf>] [--settings <path to .yml>]\n",
                argv[0]);
            return EXIT_FAILURE;
        }
    }

    if(file_camera_path != NULL && !has_extension(file_camera_path, ".zfc") && !has_extension(file_camera_path, ".zdf"))
    {
        fprintf(stderr, "Error: File camera must be a .zfc or .zdf file, got: %s\n", file_camera_path);
        return EXIT_FAILURE;
    }

    struct capture_resources resources = { 0 };
    zivid_error *error = capture(file_camera_path, settings_path, &resources);
    destroy_resources(&resources);

    if(error != NULL)
    {
        fprintf(stderr, "Error: %s\n", zivid_error_message(error));
        zivid_error_destroy(error);
        return EXIT_FAILURE;
    }
    return EXIT_SUCCESS;
}
