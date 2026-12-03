# Zivid C API, with Rust and .NET wrappers

The Zivid SDK is a C++ library. This folder adds a small C API on top of it, `ZividCoreCAPI`, so that the SDK can be
used from any language that can call C functions. Two wrappers built on that C API are included:

- `Rust/zivid` is a safe Rust crate.
- `DotNet/Zivid.CAPI` is a cross-platform .NET library for Linux and Windows. The official Zivid .NET wrapper targets
  .NET Framework and only runs on Windows. This library targets modern .NET instead, but only covers what the C API
  covers.

The C API is a sample, not part of the SDK. It covers a subset of the C++ API:

- connecting to a camera
- creating a file camera from a ZFC file, or from a ZDF frame saved with diagnostics enabled
- loading 3D and 2D capture settings from YML files
- capturing 2D+3D, 3D only and 2D only
- saving a frame to a ZDF file and loading it back
- copying XYZ points, depth (Z) and sRGB colors from a point cloud
- copying the sRGB image of a 2D frame, or saving it to an image file

To use more of the SDK, extend `ZividCoreCAPI/ZividCoreCAPI.cpp` and the wrappers.

## Contents

| Path                                                     | Description                                        |
| -------------------------------------------------------- | -------------------------------------------------- |
| `ZividCoreCAPI/include/public/Zivid/CoreCAPI/CoreCAPI.h` | The C API, including its error handling contract   |
| `ZividCoreCAPI/ZividCoreCAPI.cpp`                        | The C API implemented on the Zivid C++ API         |
| `SingleCaptureCAPI/SingleCaptureCAPI.c`                  | Sample in C                                        |
| `Rust/zivid`                                             | Rust crate, sample in `examples/single_capture.rs` |
| `DotNet/Zivid.CAPI`                                      | .NET library                                       |
| `DotNet/SingleCapture`                                   | Sample in C#                                       |

All three samples work the same way. They connect to the first available camera, capture with `Default.yml` from
Zivid Sample Data, save `Frame.zdf` and print the size of the point cloud. Use `--file-camera <path to .zfc or .zdf>`
to capture from a file camera instead, and `--settings <path to .yml>` to use other settings.

## Build the C API and the C sample

`ZividCoreCAPI` and `SingleCaptureCAPI` are part of the C++ samples CMake project and are built with the other
samples. Set `-DUSE_C_API=OFF` to leave them out. The commands below build only these two targets:

```sh
cmake -S source -B build -DUSE_EIGEN3=OFF -DUSE_OPENCV=OFF -DUSE_PCL=OFF
cmake --build build --target SingleCaptureCAPI
./build/SingleCaptureCAPI --file-camera /usr/share/Zivid/data/FileCameraZivid2PlusMR60.zfc
```

The library ends up in the build folder: `libZividCoreCAPI.so` on Linux, or `ZividCoreCAPI.dll` in the
configuration subfolder (such as `build/Release`) on Windows. The Rust and .NET wrappers find it through the
`ZIVID_CAPI_LIB_DIR` environment variable.

## Rust

Requires Rust 1.70 or newer. The crate has no dependencies. Points, depth maps, colors and images come back as
`zivid::Array2D<T>`, which is indexed by `[(row, column)]` like the organized point cloud it holds.

```sh
export ZIVID_CAPI_LIB_DIR=$PWD/build
cd source/C_API/Rust/zivid
cargo run --release --example single_capture -- --file-camera /usr/share/Zivid/data/FileCameraZivid2PlusMR60.zfc
```

On Linux the build embeds `ZIVID_CAPI_LIB_DIR` as the runtime search path of the example. On Windows, put
`ZividCoreCAPI.dll` next to the executable or on `PATH`.

### Use the crate in your own project

The crate is not published on crates.io. Depend on it by path, from a checkout of the samples, or by git:

```toml
[dependencies]
zivid = { path = "<path to the samples>/source/C_API/Rust/zivid" }
# or
zivid = { git = "https://github.com/zivid/zivid-cpp-samples" }
```

Set `ZIVID_CAPI_LIB_DIR` when you build, as above. The runtime search path that the crate's build embeds only applies
to the crate's own example, so your program must find the C API library in another way when it runs:

- On Linux, set `LD_LIBRARY_PATH` to the folder with `libZividCoreCAPI.so`, copy the library into a folder the loader
  searches, or embed the folder as a runtime search path from your own `build.rs` with
  `cargo:rustc-link-arg=-Wl,-rpath,<folder>`.
- On Windows, put `ZividCoreCAPI.dll` next to your executable or on `PATH`.

## .NET

Requires the .NET 8 SDK or newer. The projects target the runtime that ships with the installed SDK, so no extra
targeting packs are downloaded.

Points, depth maps, colors and images come back as rectangular arrays, such as `PointXYZ[,]`, indexed by
`[row, column]`.

```sh
export ZIVID_CAPI_LIB_DIR=$PWD/build
cd source/C_API/DotNet/SingleCapture
dotnet run --configuration Release -- --file-camera /usr/share/Zivid/data/FileCameraZivid2PlusMR60.zfc
```

The build copies the `ZividCoreCAPI` library into the output folder.

## Error handling and lifetimes

Every C function that can fail takes `zivid_error **out_error` as its last argument, and on failure it returns NULL or
false. The C sample checks the error after each call and releases every handle before it exits. The Rust crate turns
errors into `Result`, and the .NET library throws `ZividException`. Handles are released by `Drop` in Rust and by
`Dispose` in .NET.

As in the C++ API, the application must be created first and must outlive every camera, frame, 2D frame and point
cloud created from it:

- The C API counts the live cameras, frames, 2D frames and point clouds of each application, and aborts if the application is
  destroyed while any of them is alive.
- In Rust, cameras, frames, 2D frames and point clouds borrow their `Application`, so code that drops it first does not compile.
- In .NET, disposing the `Application` before them throws `InvalidOperationException`. If `Dispose` is never called,
  the garbage collector still releases them before the application.
