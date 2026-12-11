//! Safe Rust wrapper for the Zivid SDK, built on the ZividCoreCAPI C API.
//!
//! Every handle releases its C resource on drop. Cameras, frames, 2D frames and point clouds
//! borrow the [`Application`] they came from, so the compiler rejects code that drops the
//! application first.

#![allow(non_camel_case_types)]

mod array2d;
pub mod dlpack;
mod ffi;

pub use array2d::Array2D;
pub use ffi::{ColorRGBA, PointXYZ, PointZ};

use std::ffi::{c_char, CStr, CString};
use std::fmt;
use std::marker::PhantomData;
use std::path::Path;
use std::ptr::{self, NonNull};

#[derive(Debug, Clone)]
pub struct Error {
    message: String,
}

impl Error {
    fn new(message: impl Into<String>) -> Self {
        Self {
            message: message.into(),
        }
    }

    pub fn message(&self) -> &str {
        &self.message
    }
}

impl fmt::Display for Error {
    fn fmt(&self, formatter: &mut fmt::Formatter<'_>) -> fmt::Result {
        formatter.write_str(&self.message)
    }
}

impl std::error::Error for Error {}

pub type Result<T> = std::result::Result<T, Error>;

fn call<T>(function: impl FnOnce(ffi::ErrorSlot) -> T) -> Result<T> {
    let mut error: *mut ffi::zivid_error = ptr::null_mut();
    let value = function(&mut error);
    if error.is_null() {
        return Ok(value);
    }
    let message = unsafe { CStr::from_ptr(ffi::zivid_error_message(error)) }
        .to_string_lossy()
        .into_owned();
    unsafe { ffi::zivid_error_destroy(error) };
    Err(Error::new(message))
}

fn call_handle<T>(function: impl FnOnce(ffi::ErrorSlot) -> *mut T) -> Result<NonNull<T>> {
    let handle = call(function)?;
    Ok(NonNull::new(handle).expect("Zivid C API returned NULL without setting an error"))
}

fn call_string(function: impl FnOnce(ffi::ErrorSlot) -> *mut c_char) -> Result<String> {
    let owned = call_handle(function)?;
    let text = unsafe { CStr::from_ptr(owned.as_ptr()) }
        .to_string_lossy()
        .into_owned();
    unsafe { ffi::zivid_string_destroy(owned.as_ptr()) };
    Ok(text)
}

fn call_bool(function: impl FnOnce(ffi::ErrorSlot) -> bool) -> Result<()> {
    let succeeded = call(function)?;
    assert!(
        succeeded,
        "Zivid C API returned false without setting an error"
    );
    Ok(())
}

fn copy_array<T: Clone + Default>(
    (width, height): (usize, usize),
    copy: impl FnOnce(*mut T, usize, ffi::ErrorSlot) -> bool,
) -> Result<Array2D<T>> {
    let mut data = vec![T::default(); width * height];
    let count = data.len();
    let destination = data.as_mut_ptr();
    call_bool(|error| copy(destination, count, error))?;
    Ok(Array2D::from_vec(data, width, height))
}

fn path_to_c_string(path: &Path) -> Result<CString> {
    let text = path
        .to_str()
        .ok_or_else(|| Error::new(format!("Path is not valid UTF-8: {}", path.display())))?;
    CString::new(text)
        .map_err(|_| Error::new(format!("Path contains a NUL byte: {}", path.display())))
}

pub fn core_library_version() -> Result<String> {
    call_string(|error| unsafe { ffi::zivid_core_library_version(error) })
}

pub struct Application {
    handle: NonNull<ffi::zivid_application>,
}

impl Application {
    pub fn new() -> Result<Self> {
        let handle = call_handle(|error| unsafe { ffi::zivid_application_create(error) })?;
        Ok(Self { handle })
    }

    pub fn connect_camera(&self) -> Result<Camera<'_>> {
        let application = self.handle.as_ptr();
        let handle = call_handle(|error| unsafe {
            ffi::zivid_application_connect_camera(application, error)
        })?;
        Ok(Camera::from_handle(handle))
    }

    pub fn create_file_camera_from_zfc(&self, zfc_path: &Path) -> Result<Camera<'_>> {
        let application = self.handle.as_ptr();
        let path = path_to_c_string(zfc_path)?;
        let handle = call_handle(|error| unsafe {
            ffi::zivid_application_create_file_camera_from_zfc(application, path.as_ptr(), error)
        })?;
        Ok(Camera::from_handle(handle))
    }

    pub fn create_file_camera_from_zdf(
        &self,
        frame_with_diagnostics_path: &Path,
    ) -> Result<Camera<'_>> {
        let application = self.handle.as_ptr();
        let path = path_to_c_string(frame_with_diagnostics_path)?;
        let handle = call_handle(|error| unsafe {
            ffi::zivid_application_create_file_camera_from_zdf(application, path.as_ptr(), error)
        })?;
        Ok(Camera::from_handle(handle))
    }

    pub fn load_frame(&self, file_path: &Path) -> Result<Frame<'_>> {
        let application = self.handle.as_ptr();
        let path = path_to_c_string(file_path)?;
        let handle = call_handle(|error| unsafe {
            ffi::zivid_frame_load(application, path.as_ptr(), error)
        })?;
        Ok(Frame {
            handle,
            application: PhantomData,
        })
    }
}

impl Drop for Application {
    fn drop(&mut self) {
        unsafe { ffi::zivid_application_destroy(self.handle.as_ptr()) };
    }
}

pub struct Camera<'app> {
    handle: NonNull<ffi::zivid_camera>,
    application: PhantomData<&'app Application>,
}

impl<'app> Camera<'app> {
    fn from_handle(handle: NonNull<ffi::zivid_camera>) -> Self {
        Self {
            handle,
            application: PhantomData,
        }
    }

    pub fn serial_number(&self) -> Result<String> {
        let camera = self.handle.as_ptr();
        call_string(|error| unsafe { ffi::zivid_camera_serial_number(camera, error) })
    }

    pub fn model_name(&self) -> Result<String> {
        let camera = self.handle.as_ptr();
        call_string(|error| unsafe { ffi::zivid_camera_model_name(camera, error) })
    }

    pub fn capture_2d_3d(&mut self, settings: &Settings) -> Result<Frame<'app>> {
        let camera = self.handle.as_ptr();
        let settings = settings.handle.as_ptr();
        let handle = call_handle(|error| unsafe {
            ffi::zivid_camera_capture_2d_3d(camera, settings, error)
        })?;
        Ok(Frame {
            handle,
            application: PhantomData,
        })
    }

    pub fn capture_3d(&mut self, settings: &Settings) -> Result<Frame<'app>> {
        let camera = self.handle.as_ptr();
        let settings = settings.handle.as_ptr();
        let handle =
            call_handle(|error| unsafe { ffi::zivid_camera_capture_3d(camera, settings, error) })?;
        Ok(Frame {
            handle,
            application: PhantomData,
        })
    }

    pub fn capture_2d(&mut self, settings_2d: &Settings2D) -> Result<Frame2D<'app>> {
        let camera = self.handle.as_ptr();
        let settings_2d = settings_2d.handle.as_ptr();
        let handle = call_handle(|error| unsafe {
            ffi::zivid_camera_capture_2d(camera, settings_2d, error)
        })?;
        Ok(Frame2D {
            handle,
            application: PhantomData,
        })
    }

    pub fn disconnect(&mut self) -> Result<()> {
        let camera = self.handle.as_ptr();
        call_bool(|error| unsafe { ffi::zivid_camera_disconnect(camera, error) })
    }
}

impl Drop for Camera<'_> {
    fn drop(&mut self) {
        unsafe { ffi::zivid_camera_destroy(self.handle.as_ptr()) };
    }
}

pub struct Settings {
    handle: NonNull<ffi::zivid_settings>,
}

impl Settings {
    pub fn load(settings_path: &Path) -> Result<Self> {
        let path = path_to_c_string(settings_path)?;
        let handle =
            call_handle(|error| unsafe { ffi::zivid_settings_load(path.as_ptr(), error) })?;
        Ok(Self { handle })
    }
}

impl Drop for Settings {
    fn drop(&mut self) {
        unsafe { ffi::zivid_settings_destroy(self.handle.as_ptr()) };
    }
}

pub struct Settings2D {
    handle: NonNull<ffi::zivid_settings_2d>,
}

impl Settings2D {
    pub fn load(settings_2d_path: &Path) -> Result<Self> {
        let path = path_to_c_string(settings_2d_path)?;
        let handle =
            call_handle(|error| unsafe { ffi::zivid_settings_2d_load(path.as_ptr(), error) })?;
        Ok(Self { handle })
    }
}

impl Drop for Settings2D {
    fn drop(&mut self) {
        unsafe { ffi::zivid_settings_2d_destroy(self.handle.as_ptr()) };
    }
}

pub struct Frame2D<'app> {
    handle: NonNull<ffi::zivid_frame_2d>,
    application: PhantomData<&'app Application>,
}

impl Frame2D<'_> {
    pub fn image_rgba_srgb(&self) -> Result<Image> {
        let frame_2d = self.handle.as_ptr();
        let handle =
            call_handle(|error| unsafe { ffi::zivid_frame_2d_image_rgba_srgb(frame_2d, error) })?;
        Image::from_handle(handle)
    }
}

impl Drop for Frame2D<'_> {
    fn drop(&mut self) {
        unsafe { ffi::zivid_frame_2d_destroy(self.handle.as_ptr()) };
    }
}

pub struct Image {
    handle: NonNull<ffi::zivid_image>,
    width: usize,
    height: usize,
}

impl Image {
    fn from_handle(handle: NonNull<ffi::zivid_image>) -> Result<Self> {
        let mut image = Self {
            handle,
            width: 0,
            height: 0,
        };
        let raw = image.handle.as_ptr();
        call_bool(|error| unsafe {
            ffi::zivid_image_size(raw, &mut image.width, &mut image.height, error)
        })?;
        Ok(image)
    }

    pub fn width(&self) -> usize {
        self.width
    }

    pub fn height(&self) -> usize {
        self.height
    }

    pub fn pixels(&self) -> Result<Array2D<ColorRGBA>> {
        let image = self.handle.as_ptr();
        copy_array(
            (self.width, self.height),
            |destination, count, error| unsafe {
                ffi::zivid_image_copy_rgba_srgb(image, destination, count, error)
            },
        )
    }

    pub fn save(&self, file_path: &Path) -> Result<()> {
        let image = self.handle.as_ptr();
        let path = path_to_c_string(file_path)?;
        call_bool(|error| unsafe { ffi::zivid_image_save(image, path.as_ptr(), error) })
    }
}

impl Drop for Image {
    fn drop(&mut self) {
        unsafe { ffi::zivid_image_destroy(self.handle.as_ptr()) };
    }
}

pub struct Frame<'app> {
    handle: NonNull<ffi::zivid_frame>,
    application: PhantomData<&'app Application>,
}

impl<'app> Frame<'app> {
    pub fn save(&self, file_path: &Path) -> Result<()> {
        let frame = self.handle.as_ptr();
        let path = path_to_c_string(file_path)?;
        call_bool(|error| unsafe { ffi::zivid_frame_save(frame, path.as_ptr(), error) })
    }

    pub fn point_cloud(&self) -> Result<PointCloud<'app>> {
        let frame = self.handle.as_ptr();
        let handle = call_handle(|error| unsafe { ffi::zivid_frame_point_cloud(frame, error) })?;
        Ok(PointCloud {
            handle,
            application: PhantomData,
        })
    }
}

impl Drop for Frame<'_> {
    fn drop(&mut self) {
        unsafe { ffi::zivid_frame_destroy(self.handle.as_ptr()) };
    }
}

pub struct PointCloud<'app> {
    handle: NonNull<ffi::zivid_point_cloud>,
    application: PhantomData<&'app Application>,
}

impl PointCloud<'_> {
    pub fn width(&self) -> Result<usize> {
        Ok(self.size()?.0)
    }

    pub fn height(&self) -> Result<usize> {
        Ok(self.size()?.1)
    }

    fn size(&self) -> Result<(usize, usize)> {
        let point_cloud = self.handle.as_ptr();
        let mut width = 0;
        let mut height = 0;
        call_bool(|error| unsafe {
            ffi::zivid_point_cloud_size(point_cloud, &mut width, &mut height, error)
        })?;
        Ok((width, height))
    }

    pub fn points_xyz(&self) -> Result<Array2D<PointXYZ>> {
        let point_cloud = self.handle.as_ptr();
        copy_array(self.size()?, |destination, count, error| unsafe {
            ffi::zivid_point_cloud_copy_points_xyz(point_cloud, destination, count, error)
        })
    }

    pub fn points_z(&self) -> Result<Array2D<PointZ>> {
        let point_cloud = self.handle.as_ptr();
        copy_array(self.size()?, |destination, count, error| unsafe {
            ffi::zivid_point_cloud_copy_points_z(point_cloud, destination, count, error)
        })
    }

    pub fn colors_rgba_srgb(&self) -> Result<Array2D<ColorRGBA>> {
        let point_cloud = self.handle.as_ptr();
        copy_array(self.size()?, |destination, count, error| unsafe {
            ffi::zivid_point_cloud_copy_colors_rgba_srgb(point_cloud, destination, count, error)
        })
    }
}

impl Drop for PointCloud<'_> {
    fn drop(&mut self) {
        unsafe { ffi::zivid_point_cloud_destroy(self.handle.as_ptr()) };
    }
}
