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
- sharing the GPU buffers of a point cloud or 2D frame through DLPack, without copying them, see
  [GPU buffers through DLPack](#gpu-buffers-through-dlpack)

To use more of the SDK, extend `ZividCoreCAPI/ZividCoreCAPI.cpp` and the wrappers.

## Contents

| Path                                                     | Description                                        |
| -------------------------------------------------------- | -------------------------------------------------- |
| `ZividCoreCAPI/include/public/Zivid/CoreCAPI/CoreCAPI.h` | The C API, including its error handling contract   |
| `ZividCoreCAPI/include/public/Zivid/CoreCAPI/DLPack.h`   | The DLPack part of the C API                       |
| `ZividCoreCAPI/ZividCoreCAPI.cpp`                        | The C API implemented on the Zivid C++ API         |
| `ZividCoreCAPI/ZividCoreCAPIDLPack.cpp`                  | The DLPack part of the C API                       |
| `SingleCaptureCAPI/SingleCaptureCAPI.c`                  | Sample in C                                        |
| `Rust/zivid`                                             | Rust crate, sample in `examples/single_capture.rs` |
| `Rust/zivid/examples/capture_to_gpu_with_dlpack.rs`      | DLPack sample in Rust                              |
| `DotNet/Zivid.CAPI`                                      | .NET library                                       |
| `DotNet/SingleCapture`                                   | Sample in C#                                       |
| `DotNet/CaptureToGPUWithDLPack`                          | DLPack sample in C#                                |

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

## GPU buffers through DLPack

The SDK keeps point clouds and 2D images on the GPU. The functions in `DLPack.h` each return a read-only
`DLManagedTensorVersioned` that refers to an SDK GPU buffer without copying it, for the XYZ points, the depth (Z) or
the sRGB colors of a point cloud, or the sRGB image of a 2D frame. Any DLPack consumer can use the tensor, and must
call its deleter when done, before the application is destroyed. `DLPack.h` documents the full contract.

The DLPack header itself, `dlpack/dlpack.h`, is included with the samples in `3rd-party/dlpack`, and the
`ZividCoreCAPI` CMake target adds it to the include path of its users.

Each function takes the CUDA stream or OpenCL command queue on which you will read the buffer, and orders the buffer
against it. Use the SDK's own stream or queue from `zivid_application_sdk_stream_or_queue()` if you do not have one.

Both compute backends are supported:

- CUDA: the tensor holds a CUDA device pointer, and its device is `kDLCUDA` with the CUDA device ordinal.
- OpenCL: the tensor holds a `cl_mem` handle, and its device is `kDLOpenCL` with ID 0. A `cl_mem` only works in the
  OpenCL context that created it, so you must use the SDK's context. Get it from the SDK queue with
  `clGetCommandQueueInfo(queue, CL_QUEUE_CONTEXT, ...)`, and create your own queues, buffers and kernels in it. Most
  DLPack consumers, such as PyTorch and CuPy, do not accept OpenCL tensors.

### DLPack in Rust

The crate wraps the tensors in `zivid::dlpack::DeviceTensor`, which releases the tensor on drop and borrows the
`Application` like a point cloud does.

The sample `examples/capture_to_gpu_with_dlpack.rs` requires the CUDA backend. It copies the XYZ points from the GPU
to the CPU with the CUDA driver API on the SDK stream, and checks that the result equals the points copied through the
C API. It loads the CUDA driver library when it runs, so it builds on machines without an NVIDIA driver.

```sh
cd source/C_API/Rust/zivid
cargo run --release --example capture_to_gpu_with_dlpack
```

### DLPack in .NET

The library wraps the tensors in `DeviceTensor`, which releases the tensor on `Dispose`. Like a point cloud, it must
be disposed before the `Application`.

The sample `DotNet/CaptureToGPUWithDLPack` requires the CUDA backend and does the same as the Rust one. It loads the
CUDA driver library when it runs.

```sh
cd source/C_API/DotNet/CaptureToGPUWithDLPack
dotnet run --configuration Release
```

## Error handling and lifetimes

Every C function that can fail takes `zivid_error **out_error` as its last argument, and on failure it returns NULL or
false. The C sample checks the error after each call and releases every handle before it exits. The Rust crate turns
errors into `Result`, and the .NET library throws `ZividException`. Handles are released by `Drop` in Rust and by
`Dispose` in .NET.

As in the C++ API, the application must be created first and must outlive every camera, frame, 2D frame and point
cloud created from it:

- The C API counts the live cameras, frames, 2D frames, point clouds and device tensors of each application, and aborts
  if the application is destroyed while any of them is alive.
- In Rust, cameras, frames, 2D frames, point clouds and device tensors borrow their `Application`, so code that drops
  it first does not compile.
- In .NET, disposing the `Application` before them throws `InvalidOperationException`. If `Dispose` is never called,
  the garbage collector still releases them before the application.
