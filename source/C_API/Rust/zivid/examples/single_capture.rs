//! Capture a point cloud through the Zivid C API from Rust, and save it to a ZDF file.
//!
//! This sample is an example of the `zivid` crate it belongs to, a safe Rust wrapper over ZividCoreCAPI, the C API
//! sample in C_API/ZividCoreCAPI. Build ZividCoreCAPI with CMake first, then point ZIVID_CAPI_LIB_DIR at the CMake
//! build folder.
//!
//! By default the sample connects to the first available camera and captures with Default.yml from Zivid Sample Data.
//! Use --file-camera <path to file camera .zfc or .zdf>, for example FileCameraZivid2PlusMR60.zfc from Zivid Sample Data,
//! to capture from a file camera instead, and --settings <path to .yml> to use other settings. Both the classic ZFC file
//! camera format and ZDF frames saved with diagnostics enabled are supported.
//!
//! For more information about file cameras, check out this tutorial:
//! https://support.zivid.com/en/latest/camera/academy/camera/file-camera.html

use std::env;
use std::path::PathBuf;
use std::process::ExitCode;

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
                    "Usage: single_capture [--file-camera <path to file camera .zfc or .zdf>] [--settings <path to .yml>]"
                        .to_string(),
                )
            }
        }
    }
    Ok(arguments)
}

fn run() -> Result<(), Box<dyn std::error::Error>> {
    let arguments = parse_arguments()?;

    println!("Zivid SDK version: {}", zivid::core_library_version()?);
    let application = zivid::Application::new()?;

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
    println!("Camera model: {}", camera.model_name()?);
    println!("Camera serial number: {}", camera.serial_number()?);

    println!(
        "Loading settings from: {}",
        arguments.settings_path.display()
    );
    let settings = zivid::Settings::load(&arguments.settings_path)?;

    println!("Capturing frame");
    let frame = camera.capture_2d_3d(&settings)?;

    let data_file = PathBuf::from("Frame.zdf");
    println!("Saving frame to file: {}", data_file.display());
    frame.save(&data_file)?;

    let point_cloud = frame.point_cloud()?;
    let points = point_cloud.points_xyz()?;
    let colors = point_cloud.colors_rgba_srgb()?;

    let (width, height) = (points.width(), points.height());
    let valid_points = points.iter().filter(|point| !point.z.is_nan()).count();
    println!("Point cloud size: {width} x {height} ({valid_points} valid points)");
    let center = (height / 2, width / 2);
    let point = points[center];
    let color = colors[center];
    println!(
        "Center point: XYZ = ({:.2}, {:.2}, {:.2}) mm, RGBA = ({}, {}, {}, {})",
        point.x, point.y, point.z, color.r, color.g, color.b, color.a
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
