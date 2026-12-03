use std::ffi::c_char;

#[repr(C)]
pub struct zivid_error {
    _private: [u8; 0],
}

#[repr(C)]
pub struct zivid_application {
    _private: [u8; 0],
}

#[repr(C)]
pub struct zivid_camera {
    _private: [u8; 0],
}

#[repr(C)]
pub struct zivid_settings {
    _private: [u8; 0],
}

#[repr(C)]
pub struct zivid_settings_2d {
    _private: [u8; 0],
}

#[repr(C)]
pub struct zivid_frame_2d {
    _private: [u8; 0],
}

#[repr(C)]
pub struct zivid_image {
    _private: [u8; 0],
}

#[repr(C)]
pub struct zivid_frame {
    _private: [u8; 0],
}

#[repr(C)]
pub struct zivid_point_cloud {
    _private: [u8; 0],
}

#[repr(C)]
#[derive(Debug, Clone, Copy, Default, PartialEq)]
pub struct PointXYZ {
    pub x: f32,
    pub y: f32,
    pub z: f32,
}

#[repr(C)]
#[derive(Debug, Clone, Copy, Default, PartialEq)]
pub struct PointZ {
    pub z: f32,
}

#[repr(C)]
#[derive(Debug, Clone, Copy, Default, PartialEq, Eq)]
pub struct ColorRGBA {
    pub r: u8,
    pub g: u8,
    pub b: u8,
    pub a: u8,
}

pub type ErrorSlot = *mut *mut zivid_error;

extern "C" {
    pub fn zivid_error_message(error: *const zivid_error) -> *const c_char;
    pub fn zivid_error_destroy(error: *mut zivid_error);

    pub fn zivid_string_destroy(string: *mut c_char);

    pub fn zivid_core_library_version(out_error: ErrorSlot) -> *mut c_char;

    pub fn zivid_application_create(out_error: ErrorSlot) -> *mut zivid_application;
    pub fn zivid_application_destroy(application: *mut zivid_application);

    pub fn zivid_application_connect_camera(
        application: *mut zivid_application,
        out_error: ErrorSlot,
    ) -> *mut zivid_camera;
    pub fn zivid_application_create_file_camera_from_zfc(
        application: *mut zivid_application,
        zfc_path: *const c_char,
        out_error: ErrorSlot,
    ) -> *mut zivid_camera;
    pub fn zivid_application_create_file_camera_from_zdf(
        application: *mut zivid_application,
        frame_with_diagnostics_path: *const c_char,
        out_error: ErrorSlot,
    ) -> *mut zivid_camera;
    pub fn zivid_camera_destroy(camera: *mut zivid_camera);
    pub fn zivid_camera_serial_number(
        camera: *const zivid_camera,
        out_error: ErrorSlot,
    ) -> *mut c_char;
    pub fn zivid_camera_model_name(
        camera: *const zivid_camera,
        out_error: ErrorSlot,
    ) -> *mut c_char;
    pub fn zivid_camera_disconnect(camera: *mut zivid_camera, out_error: ErrorSlot) -> bool;

    pub fn zivid_settings_load(
        settings_path: *const c_char,
        out_error: ErrorSlot,
    ) -> *mut zivid_settings;
    pub fn zivid_settings_destroy(settings: *mut zivid_settings);

    pub fn zivid_camera_capture_2d_3d(
        camera: *mut zivid_camera,
        settings: *const zivid_settings,
        out_error: ErrorSlot,
    ) -> *mut zivid_frame;
    pub fn zivid_settings_2d_load(
        settings_2d_path: *const c_char,
        out_error: ErrorSlot,
    ) -> *mut zivid_settings_2d;
    pub fn zivid_settings_2d_destroy(settings_2d: *mut zivid_settings_2d);

    pub fn zivid_camera_capture_3d(
        camera: *mut zivid_camera,
        settings: *const zivid_settings,
        out_error: ErrorSlot,
    ) -> *mut zivid_frame;
    pub fn zivid_frame_load(
        application: *mut zivid_application,
        file_path: *const c_char,
        out_error: ErrorSlot,
    ) -> *mut zivid_frame;
    pub fn zivid_frame_destroy(frame: *mut zivid_frame);

    pub fn zivid_camera_capture_2d(
        camera: *mut zivid_camera,
        settings_2d: *const zivid_settings_2d,
        out_error: ErrorSlot,
    ) -> *mut zivid_frame_2d;
    pub fn zivid_frame_2d_destroy(frame_2d: *mut zivid_frame_2d);
    pub fn zivid_frame_2d_image_rgba_srgb(
        frame_2d: *const zivid_frame_2d,
        out_error: ErrorSlot,
    ) -> *mut zivid_image;
    pub fn zivid_image_destroy(image: *mut zivid_image);
    pub fn zivid_image_size(
        image: *const zivid_image,
        out_width: *mut usize,
        out_height: *mut usize,
        out_error: ErrorSlot,
    ) -> bool;
    pub fn zivid_image_copy_rgba_srgb(
        image: *const zivid_image,
        destination: *mut ColorRGBA,
        count: usize,
        out_error: ErrorSlot,
    ) -> bool;
    pub fn zivid_image_save(
        image: *const zivid_image,
        file_path: *const c_char,
        out_error: ErrorSlot,
    ) -> bool;
    pub fn zivid_frame_save(
        frame: *const zivid_frame,
        file_path: *const c_char,
        out_error: ErrorSlot,
    ) -> bool;

    pub fn zivid_frame_point_cloud(
        frame: *const zivid_frame,
        out_error: ErrorSlot,
    ) -> *mut zivid_point_cloud;
    pub fn zivid_point_cloud_destroy(point_cloud: *mut zivid_point_cloud);
    pub fn zivid_point_cloud_size(
        point_cloud: *const zivid_point_cloud,
        out_width: *mut usize,
        out_height: *mut usize,
        out_error: ErrorSlot,
    ) -> bool;
    pub fn zivid_point_cloud_copy_points_xyz(
        point_cloud: *const zivid_point_cloud,
        destination: *mut PointXYZ,
        count: usize,
        out_error: ErrorSlot,
    ) -> bool;
    pub fn zivid_point_cloud_copy_points_z(
        point_cloud: *const zivid_point_cloud,
        destination: *mut PointZ,
        count: usize,
        out_error: ErrorSlot,
    ) -> bool;
    pub fn zivid_point_cloud_copy_colors_rgba_srgb(
        point_cloud: *const zivid_point_cloud,
        destination: *mut ColorRGBA,
        count: usize,
        out_error: ErrorSlot,
    ) -> bool;
}
