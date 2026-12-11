//! Zero-copy access to SDK GPU buffers through DLPack.
//!
//! Each [`DeviceTensor`] refers to a buffer owned by the SDK and keeps it alive until the tensor is
//! dropped. The tensor borrows the [`Application`] it came from, like a point cloud does. See
//! `ZividCoreCAPI/include/public/Zivid/CoreCAPI/DLPack.h` for the full contract, including what an
//! OpenCL consumer must do to use the `cl_mem` handle.

use crate::{call_bool, call_handle, Application, Frame2D, PointCloud, Result};

use std::ffi::c_void;
use std::marker::PhantomData;
use std::ptr::{self, NonNull};
use std::slice;

pub mod ffi {
    use std::ffi::c_void;

    pub const DL_CUDA: i32 = 2;
    pub const DL_OPENCL: i32 = 4;

    pub const DL_INT: u8 = 0;
    pub const DL_UINT: u8 = 1;
    pub const DL_FLOAT: u8 = 2;

    pub const DLPACK_FLAG_BITMASK_READ_ONLY: u64 = 1;

    #[repr(C)]
    #[derive(Debug, Clone, Copy, PartialEq, Eq)]
    pub struct DLPackVersion {
        pub major: u32,
        pub minor: u32,
    }

    #[repr(C)]
    #[derive(Debug, Clone, Copy, PartialEq, Eq)]
    pub struct DLDevice {
        pub device_type: i32,
        pub device_id: i32,
    }

    #[repr(C)]
    #[derive(Debug, Clone, Copy, PartialEq, Eq)]
    pub struct DLDataType {
        pub code: u8,
        pub bits: u8,
        pub lanes: u16,
    }

    #[repr(C)]
    pub struct DLTensor {
        pub data: *mut c_void,
        pub device: DLDevice,
        pub ndim: i32,
        pub dtype: DLDataType,
        pub shape: *mut i64,
        pub strides: *mut i64,
        pub byte_offset: u64,
    }

    #[repr(C)]
    pub struct DLManagedTensorVersioned {
        pub version: DLPackVersion,
        pub manager_ctx: *mut c_void,
        pub deleter: Option<unsafe extern "C" fn(*mut DLManagedTensorVersioned)>,
        pub flags: u64,
        pub dl_tensor: DLTensor,
    }

    pub const ZIVID_COMPUTE_BACKEND_CUDA: i32 = 0;
    pub const ZIVID_COMPUTE_BACKEND_OPENCL: i32 = 1;

    extern "C" {
        pub fn zivid_application_compute_backend(
            application: *const crate::ffi::zivid_application,
            out_backend: *mut i32,
            out_error: crate::ffi::ErrorSlot,
        ) -> bool;
        pub fn zivid_application_sdk_stream_or_queue(
            application: *const crate::ffi::zivid_application,
            out_stream_or_queue: *mut *mut c_void,
            out_error: crate::ffi::ErrorSlot,
        ) -> bool;
        pub fn zivid_point_cloud_device_points_xyz(
            point_cloud: *const crate::ffi::zivid_point_cloud,
            stream_or_queue: *mut c_void,
            out_error: crate::ffi::ErrorSlot,
        ) -> *mut DLManagedTensorVersioned;
        pub fn zivid_point_cloud_device_points_z(
            point_cloud: *const crate::ffi::zivid_point_cloud,
            stream_or_queue: *mut c_void,
            out_error: crate::ffi::ErrorSlot,
        ) -> *mut DLManagedTensorVersioned;
        pub fn zivid_point_cloud_device_colors_rgba_srgb(
            point_cloud: *const crate::ffi::zivid_point_cloud,
            stream_or_queue: *mut c_void,
            out_error: crate::ffi::ErrorSlot,
        ) -> *mut DLManagedTensorVersioned;
        pub fn zivid_frame_2d_device_image_rgba_srgb(
            frame_2d: *const crate::ffi::zivid_frame_2d,
            stream_or_queue: *mut c_void,
            out_error: crate::ffi::ErrorSlot,
        ) -> *mut DLManagedTensorVersioned;
    }
}

#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum ComputeBackend {
    Cuda,
    OpenCL,
}

#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum Device {
    Cuda { ordinal: i32 },
    OpenCL,
}

/// A `CUstream` (CUDA) or `cl_command_queue` (OpenCL) to order a [`DeviceTensor`] against.
///
/// `'stream` is how long the handle stays valid. A tensor acquired with a stream or queue cannot
/// outlive it, because the SDK releases the buffer on it when the tensor is dropped.
///
/// The SDK's stream or queue borrows its application, so it cannot be used after the application is
/// dropped:
///
/// ```compile_fail,E0597
/// fn use_stream_after_application() -> zivid::Result<()> {
///     let stream = {
///         let application = zivid::Application::new()?;
///         application.sdk_stream_or_queue()?
///     };
///     let other_application = zivid::Application::new()?;
///     let frame = other_application.load_frame(std::path::Path::new("Frame.zdf"))?;
///     let _tensor = frame.point_cloud()?.device_points_xyz(stream)?;
///     Ok(())
/// }
/// ```
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct StreamOrQueue<'stream> {
    handle: *mut c_void,
    lifetime: PhantomData<&'stream ()>,
}

impl<'stream> StreamOrQueue<'stream> {
    /// # Safety
    ///
    /// `handle` must be a live `CUstream` on the CUDA backend, or a live `cl_command_queue` in the
    /// SDK's OpenCL context on the OpenCL backend, and must stay alive for `'stream`.
    pub unsafe fn from_raw(handle: *mut c_void) -> Self {
        assert!(!handle.is_null(), "stream_or_queue must not be NULL");
        Self {
            handle,
            lifetime: PhantomData,
        }
    }

    pub fn as_raw(self) -> *mut c_void {
        self.handle
    }
}

impl Application {
    pub fn compute_backend(&self) -> Result<ComputeBackend> {
        let application = self.handle.as_ptr();
        let mut backend = -1;
        call_bool(|error| unsafe {
            ffi::zivid_application_compute_backend(application, &mut backend, error)
        })?;
        match backend {
            ffi::ZIVID_COMPUTE_BACKEND_CUDA => Ok(ComputeBackend::Cuda),
            ffi::ZIVID_COMPUTE_BACKEND_OPENCL => Ok(ComputeBackend::OpenCL),
            unknown => panic!("Zivid C API returned unknown compute backend {unknown}"),
        }
    }

    /// The SDK's own stream or queue. It is owned by the SDK and borrows the application.
    pub fn sdk_stream_or_queue(&self) -> Result<StreamOrQueue<'_>> {
        let application = self.handle.as_ptr();
        let mut handle = ptr::null_mut();
        call_bool(|error| unsafe {
            ffi::zivid_application_sdk_stream_or_queue(application, &mut handle, error)
        })?;
        Ok(unsafe { StreamOrQueue::from_raw(handle) })
    }
}

/// A read-only DLPack tensor that refers to an SDK GPU buffer.
///
/// The buffer is ordered against the [`StreamOrQueue`] it was acquired with: work enqueued on that
/// stream or queue afterwards sees the finished data. The tensor borrows both the application and
/// that stream or queue, so it cannot outlive either.
pub struct DeviceTensor<'borrow> {
    managed: NonNull<ffi::DLManagedTensorVersioned>,
    borrow: PhantomData<(&'borrow Application, StreamOrQueue<'borrow>)>,
}

impl DeviceTensor<'_> {
    fn from_raw(managed: NonNull<ffi::DLManagedTensorVersioned>) -> Self {
        Self {
            managed,
            borrow: PhantomData,
        }
    }

    fn tensor(&self) -> &ffi::DLTensor {
        unsafe { &self.managed.as_ref().dl_tensor }
    }

    pub fn version(&self) -> ffi::DLPackVersion {
        unsafe { self.managed.as_ref().version }
    }

    pub fn is_read_only(&self) -> bool {
        unsafe { self.managed.as_ref().flags & ffi::DLPACK_FLAG_BITMASK_READ_ONLY != 0 }
    }

    /// A CUDA device pointer on the CUDA backend, or a `cl_mem` handle on the OpenCL backend.
    pub fn data(&self) -> *mut c_void {
        self.tensor().data
    }

    pub fn device(&self) -> Device {
        let device = self.tensor().device;
        match device.device_type {
            ffi::DL_CUDA => Device::Cuda {
                ordinal: device.device_id,
            },
            ffi::DL_OPENCL => Device::OpenCL,
            unknown => panic!("Zivid C API returned unknown DLPack device type {unknown}"),
        }
    }

    pub fn dtype(&self) -> ffi::DLDataType {
        self.tensor().dtype
    }

    pub fn shape(&self) -> &[i64] {
        let tensor = self.tensor();
        unsafe { slice::from_raw_parts(tensor.shape, tensor.ndim as usize) }
    }

    /// Strides in elements, not bytes.
    pub fn strides(&self) -> &[i64] {
        let tensor = self.tensor();
        unsafe { slice::from_raw_parts(tensor.strides, tensor.ndim as usize) }
    }

    pub fn size_in_bytes(&self) -> usize {
        let element_bytes = usize::from(self.dtype().bits / 8) * usize::from(self.dtype().lanes);
        self.shape()
            .iter()
            .map(|&extent| extent as usize)
            .product::<usize>()
            * element_bytes
    }

    /// Hands the tensor to another DLPack consumer, which must call its deleter exactly once.
    ///
    /// The SDK buffer then no longer borrows the application or the stream or queue, so the
    /// consumer must call the deleter before either goes away. Dropping the application first
    /// makes the C API abort the process.
    pub fn into_raw(self) -> *mut ffi::DLManagedTensorVersioned {
        let managed = self.managed.as_ptr();
        std::mem::forget(self);
        managed
    }
}

impl Drop for DeviceTensor<'_> {
    fn drop(&mut self) {
        let managed = self.managed.as_ptr();
        let deleter = unsafe { (*managed).deleter }
            .expect("Zivid C API returned a DLPack tensor without a deleter");
        unsafe { deleter(managed) };
    }
}

fn call_tensor<'borrow>(
    function: impl FnOnce(crate::ffi::ErrorSlot) -> *mut ffi::DLManagedTensorVersioned,
) -> Result<DeviceTensor<'borrow>> {
    Ok(DeviceTensor::from_raw(call_handle(function)?))
}

impl<'app> PointCloud<'app> {
    pub fn device_points_xyz<'stream>(
        &self,
        stream_or_queue: StreamOrQueue<'stream>,
    ) -> Result<DeviceTensor<'stream>>
    where
        'app: 'stream,
    {
        let point_cloud = self.handle.as_ptr();
        call_tensor(|error| unsafe {
            ffi::zivid_point_cloud_device_points_xyz(point_cloud, stream_or_queue.as_raw(), error)
        })
    }

    pub fn device_points_z<'stream>(
        &self,
        stream_or_queue: StreamOrQueue<'stream>,
    ) -> Result<DeviceTensor<'stream>>
    where
        'app: 'stream,
    {
        let point_cloud = self.handle.as_ptr();
        call_tensor(|error| unsafe {
            ffi::zivid_point_cloud_device_points_z(point_cloud, stream_or_queue.as_raw(), error)
        })
    }

    pub fn device_colors_rgba_srgb<'stream>(
        &self,
        stream_or_queue: StreamOrQueue<'stream>,
    ) -> Result<DeviceTensor<'stream>>
    where
        'app: 'stream,
    {
        let point_cloud = self.handle.as_ptr();
        call_tensor(|error| unsafe {
            ffi::zivid_point_cloud_device_colors_rgba_srgb(
                point_cloud,
                stream_or_queue.as_raw(),
                error,
            )
        })
    }
}

impl<'app> Frame2D<'app> {
    pub fn device_image_rgba_srgb<'stream>(
        &self,
        stream_or_queue: StreamOrQueue<'stream>,
    ) -> Result<DeviceTensor<'stream>>
    where
        'app: 'stream,
    {
        let frame_2d = self.handle.as_ptr();
        call_tensor(|error| unsafe {
            ffi::zivid_frame_2d_device_image_rgba_srgb(frame_2d, stream_or_queue.as_raw(), error)
        })
    }
}
