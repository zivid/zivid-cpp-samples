//! Capture a point cloud through the Zivid C API from Rust, and read it straight from GPU memory through DLPack.
//!
//! This sample is an example of the `zivid` crate it belongs to. Build ZividCoreCAPI with CMake first, then point
//! ZIVID_CAPI_LIB_DIR at the CMake build folder.
//!
//! The SDK keeps the point cloud on the GPU. The sample gets the XYZ points as a DLPack tensor that refers to that GPU
//! buffer without copying it, then copies it to the CPU with the CUDA driver API on the SDK's CUDA stream. Any other
//! DLPack consumer could take the tensor instead. The sample checks that the GPU data equals the point cloud copied
//! through the C API. It requires the CUDA compute backend, and loads the CUDA driver library (libcuda.so.1 on Linux,
//! nvcuda.dll on Windows) when it runs.
//!
//! By default the sample connects to the first available camera and captures with Default.yml from Zivid Sample Data.
//! Use --file-camera <path to file camera .zfc or .zdf>, for example FileCameraZivid2PlusMR60.zfc from Zivid Sample Data,
//! to capture from a file camera instead, and --settings <path to .yml> to use other settings.

use std::env;
use std::path::PathBuf;
use std::process::ExitCode;

use zivid::dlpack::{ComputeBackend, Device, DeviceTensor, StreamOrQueue};
use zivid::PointXYZ;

mod cuda {
    use std::ffi::{c_void, CString};

    type CUresult = i32;
    type CUdevice = i32;
    type CUcontext = *mut c_void;

    #[cfg(unix)]
    mod library {
        use std::ffi::{c_char, c_int, c_void};

        pub const NAME: &str = "libcuda.so.1";
        const RTLD_NOW: c_int = 2;

        extern "C" {
            fn dlopen(file_name: *const c_char, flags: c_int) -> *mut c_void;
            fn dlsym(library: *mut c_void, name: *const c_char) -> *mut c_void;
        }

        pub unsafe fn open(name: *const c_char) -> *mut c_void {
            dlopen(name, RTLD_NOW)
        }

        pub unsafe fn symbol(library: *mut c_void, name: *const c_char) -> *mut c_void {
            dlsym(library, name)
        }
    }

    #[cfg(windows)]
    mod library {
        use std::ffi::{c_char, c_void};

        pub const NAME: &str = "nvcuda.dll";

        #[link(name = "kernel32")]
        extern "system" {
            fn LoadLibraryA(file_name: *const c_char) -> *mut c_void;
            fn GetProcAddress(library: *mut c_void, name: *const c_char) -> *mut c_void;
        }

        pub unsafe fn open(name: *const c_char) -> *mut c_void {
            LoadLibraryA(name)
        }

        pub unsafe fn symbol(library: *mut c_void, name: *const c_char) -> *mut c_void {
            GetProcAddress(library, name)
        }
    }

    fn c_string(text: &str) -> CString {
        CString::new(text).expect("no NUL byte in a CUDA symbol name")
    }

    unsafe fn symbol<Function: Copy>(library: *mut c_void, name: &str) -> Result<Function, String> {
        assert_eq!(
            std::mem::size_of::<Function>(),
            std::mem::size_of::<*mut c_void>()
        );
        let address = library::symbol(library, c_string(name).as_ptr());
        if address.is_null() {
            return Err(format!("{name} not found in {}", library::NAME));
        }
        Ok(std::mem::transmute_copy(&address))
    }

    /// The CUDA driver API, loaded when the sample runs so that it builds without a CUDA driver.
    pub struct Driver {
        init: unsafe extern "C" fn(u32) -> CUresult,
        device_get: unsafe extern "C" fn(*mut CUdevice, i32) -> CUresult,
        primary_context_retain: unsafe extern "C" fn(*mut CUcontext, CUdevice) -> CUresult,
        primary_context_release: unsafe extern "C" fn(CUdevice) -> CUresult,
        context_push: unsafe extern "C" fn(CUcontext) -> CUresult,
        context_pop: unsafe extern "C" fn(*mut CUcontext) -> CUresult,
        copy_to_host_async: unsafe extern "C" fn(*mut c_void, u64, usize, *mut c_void) -> CUresult,
        stream_synchronize: unsafe extern "C" fn(*mut c_void) -> CUresult,
    }

    impl Driver {
        pub fn load() -> Result<Self, String> {
            let name = c_string(library::NAME);
            let library = unsafe { library::open(name.as_ptr()) };
            if library.is_null() {
                return Err(format!("Failed to load the CUDA driver, {}", library::NAME));
            }
            unsafe {
                let driver = Self {
                    init: symbol(library, "cuInit")?,
                    device_get: symbol(library, "cuDeviceGet")?,
                    primary_context_retain: symbol(library, "cuDevicePrimaryCtxRetain")?,
                    primary_context_release: symbol(library, "cuDevicePrimaryCtxRelease_v2")?,
                    context_push: symbol(library, "cuCtxPushCurrent_v2")?,
                    context_pop: symbol(library, "cuCtxPopCurrent_v2")?,
                    copy_to_host_async: symbol(library, "cuMemcpyDtoHAsync_v2")?,
                    stream_synchronize: symbol(library, "cuStreamSynchronize")?,
                };
                check((driver.init)(0), "cuInit")?;
                Ok(driver)
            }
        }
    }

    fn check(result: CUresult, call: &str) -> Result<(), String> {
        match result {
            0 => Ok(()),
            error => Err(format!("{call} failed with CUresult {error}")),
        }
    }

    /// Makes the primary context of a device current on this thread for as long as it lives.
    pub struct PrimaryContext<'driver> {
        driver: &'driver Driver,
        device: CUdevice,
    }

    impl<'driver> PrimaryContext<'driver> {
        pub fn push(driver: &'driver Driver, ordinal: i32) -> Result<Self, String> {
            let mut device = 0;
            let mut context = std::ptr::null_mut();
            unsafe {
                check((driver.device_get)(&mut device, ordinal), "cuDeviceGet")?;
                check(
                    (driver.primary_context_retain)(&mut context, device),
                    "cuDevicePrimaryCtxRetain",
                )?;
                check((driver.context_push)(context), "cuCtxPushCurrent")?;
            }
            Ok(Self { driver, device })
        }

        /// Enqueues a device-to-host copy on `stream` and waits for it.
        pub fn copy_to_host(
            &self,
            destination: &mut [u8],
            source: *mut c_void,
            stream: *mut c_void,
        ) -> Result<(), String> {
            unsafe {
                check(
                    (self.driver.copy_to_host_async)(
                        destination.as_mut_ptr().cast(),
                        source as u64,
                        destination.len(),
                        stream,
                    ),
                    "cuMemcpyDtoHAsync",
                )?;
                check(
                    (self.driver.stream_synchronize)(stream),
                    "cuStreamSynchronize",
                )
            }
        }
    }

    impl Drop for PrimaryContext<'_> {
        fn drop(&mut self) {
            let mut popped = std::ptr::null_mut();
            unsafe {
                check((self.driver.context_pop)(&mut popped), "cuCtxPopCurrent")
                    .expect("CUDA context pop");
                check(
                    (self.driver.primary_context_release)(self.device),
                    "cuDevicePrimaryCtxRelease",
                )
                .expect("CUDA context release");
            }
        }
    }
}

struct Arguments {
    file_camera_path: Option<PathBuf>,
    settings_path: PathBuf,
}

fn sample_data_dir() -> PathBuf {
    if cfg!(windows) {
        PathBuf::from(env::var_os("PROGRAMDATA").expect("PROGRAMDATA is not set")).join("Zivid")
    } else {
        PathBuf::from("/usr/share/Zivid/data")
    }
}

fn parse_arguments() -> Result<Arguments, String> {
    let mut arguments = Arguments {
        file_camera_path: None,
        settings_path: sample_data_dir().join("Settings").join("Default.yml"),
    };
    let mut remaining = env::args().skip(1);
    while let Some(argument) = remaining.next() {
        let value = remaining.next().map(PathBuf::from);
        match (argument.as_str(), value) {
            ("--file-camera", Some(path)) => arguments.file_camera_path = Some(path),
            ("--settings", Some(path)) => arguments.settings_path = path,
            _ => {
                return Err(
                    "Usage: capture_to_gpu_with_dlpack [--file-camera <path to file camera .zfc or .zdf>] [--settings <path to .yml>]"
                        .to_string(),
                )
            }
        }
    }
    Ok(arguments)
}

fn print_tensor(tensor: &DeviceTensor) {
    let dtype = tensor.dtype();
    println!("DLPack tensor:");
    println!(
        " - version: {}.{}",
        tensor.version().major,
        tensor.version().minor
    );
    println!(" - device: {:?}", tensor.device());
    println!(
        " - dtype: code {}, {} bits, {} lanes",
        dtype.code, dtype.bits, dtype.lanes
    );
    println!(" - shape: {:?}", tensor.shape());
    println!(" - strides (elements): {:?}", tensor.strides());
    println!(" - read only: {}", tensor.is_read_only());
}

fn copy_points_to_host(
    tensor: &DeviceTensor,
    stream: StreamOrQueue,
) -> Result<Vec<PointXYZ>, String> {
    let Device::Cuda { ordinal } = tensor.device() else {
        return Err(format!("Expected a CUDA tensor, got {:?}", tensor.device()));
    };
    let count = tensor.size_in_bytes() / std::mem::size_of::<PointXYZ>();
    let mut points = vec![PointXYZ::default(); count];
    let destination = unsafe {
        std::slice::from_raw_parts_mut(
            points.as_mut_ptr().cast::<u8>(),
            std::mem::size_of_val(points.as_slice()),
        )
    };
    let driver = cuda::Driver::load()?;
    let context = cuda::PrimaryContext::push(&driver, ordinal)?;
    context.copy_to_host(destination, tensor.data(), stream.as_raw())?;
    Ok(points)
}

fn as_bytes(points: &[PointXYZ]) -> &[u8] {
    unsafe { std::slice::from_raw_parts(points.as_ptr().cast(), std::mem::size_of_val(points)) }
}

fn run() -> Result<(), Box<dyn std::error::Error>> {
    let arguments = parse_arguments()?;

    println!("Zivid SDK version: {}", zivid::core_library_version()?);
    let application = zivid::Application::new()?;
    let backend = application.compute_backend()?;
    if backend != ComputeBackend::Cuda {
        return Err(
            format!("This sample requires the CUDA compute backend, got {backend:?}").into(),
        );
    }

    let mut camera = match &arguments.file_camera_path {
        Some(path) => {
            println!("Creating file camera from: {}", path.display());
            match path.extension().and_then(|extension| extension.to_str()) {
                Some("zfc") => application.create_file_camera_from_zfc(path)?,
                Some("zdf") => application.create_file_camera_from_zdf(path)?,
                _ => {
                    return Err(format!(
                        "File camera must be a .zfc or .zdf file, got: {}",
                        path.display()
                    )
                    .into())
                }
            }
        }
        None => {
            println!("Connecting to camera");
            application.connect_camera()?
        }
    };

    println!(
        "Loading settings from: {}",
        arguments.settings_path.display()
    );
    let settings = zivid::Settings::load(&arguments.settings_path)?;

    println!("Capturing frame");
    let frame = camera.capture_2d_3d(&settings)?;
    let point_cloud = frame.point_cloud()?;

    let stream = application.sdk_stream_or_queue()?;
    println!("Getting the XYZ points as a DLPack tensor on the GPU, without copying them");
    let tensor = point_cloud.device_points_xyz(stream)?;
    print_tensor(&tensor);

    println!("Copying the tensor to the CPU with the CUDA driver API on the SDK stream");
    let gpu_points = copy_points_to_host(&tensor, stream)?;
    drop(tensor);

    let cpu_points = point_cloud.points_xyz()?;
    if as_bytes(&gpu_points) != as_bytes(cpu_points.as_slice()) {
        return Err(
            "The points read from the GPU differ from the points copied through the C API".into(),
        );
    }
    println!("The points read from the GPU equal the points copied through the C API");

    let valid_points = gpu_points.iter().filter(|point| !point.z.is_nan()).count();
    println!(
        "Point cloud size: {} x {} ({valid_points} valid points)",
        cpu_points.width(),
        cpu_points.height()
    );

    Ok(())
}

fn main() -> ExitCode {
    match run() {
        Ok(()) => ExitCode::SUCCESS,
        Err(error) => {
            eprintln!("Error: {error}");
            ExitCode::FAILURE
        }
    }
}
