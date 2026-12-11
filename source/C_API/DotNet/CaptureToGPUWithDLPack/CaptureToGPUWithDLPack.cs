/*
Capture a point cloud through the Zivid C API from C# (.NET), and read it straight from GPU memory through DLPack.

This sample uses Zivid.CAPI from the sibling folder ../Zivid.CAPI, a cross-platform .NET wrapper over ZividCoreCAPI, the
C API sample in C_API/ZividCoreCAPI. Build ZividCoreCAPI with CMake first, then point ZIVID_CAPI_LIB_DIR at the CMake
build folder (on Windows, the configuration subfolder such as build/Release).

The SDK keeps the point cloud on the GPU. The sample gets the XYZ points as a DLPack tensor that refers to that GPU
buffer without copying it, then copies it to the CPU with the CUDA driver API on the SDK's CUDA stream. Any other
DLPack consumer could take the tensor instead. The sample checks that the GPU data equals the point cloud copied
through the C API. It requires the CUDA compute backend and the CUDA driver (nvcuda.dll on Windows, libcuda.so.1 on
Linux).

By default the sample connects to the first available camera and captures with Default.yml from Zivid Sample Data.
Use --file-camera <path to file camera .zfc or .zdf>, for example FileCameraZivid2PlusMR60.zfc from Zivid Sample Data,
to capture from a file camera instead, and --settings <path to .yml> to use other settings.
*/

using System;
using System.IO;
using System.Linq;
using System.Reflection;
using System.Runtime.InteropServices;
using Zivid.CAPI;

static unsafe partial class CudaDriver
{
    private const string Library = "cuda";

    static CudaDriver()
    {
        NativeLibrary.SetDllImportResolver(Assembly.GetExecutingAssembly(), (name, assembly, searchPath) =>
            name == Library
                ? NativeLibrary.Load(OperatingSystem.IsWindows() ? "nvcuda.dll" : "libcuda.so.1", assembly, searchPath)
                : IntPtr.Zero);
    }

    [LibraryImport(Library, EntryPoint = "cuInit")]
    private static partial int Init(uint flags);

    [LibraryImport(Library, EntryPoint = "cuDeviceGet")]
    private static partial int DeviceGet(out int device, int ordinal);

    [LibraryImport(Library, EntryPoint = "cuDevicePrimaryCtxRetain")]
    private static partial int DevicePrimaryCtxRetain(out IntPtr context, int device);

    [LibraryImport(Library, EntryPoint = "cuDevicePrimaryCtxRelease_v2")]
    private static partial int DevicePrimaryCtxRelease(int device);

    [LibraryImport(Library, EntryPoint = "cuCtxPushCurrent_v2")]
    private static partial int CtxPushCurrent(IntPtr context);

    [LibraryImport(Library, EntryPoint = "cuCtxPopCurrent_v2")]
    private static partial int CtxPopCurrent(out IntPtr context);

    [LibraryImport(Library, EntryPoint = "cuMemcpyDtoHAsync_v2")]
    private static partial int MemcpyDtoHAsync(void* destination, ulong source, nuint bytes, IntPtr stream);

    [LibraryImport(Library, EntryPoint = "cuStreamSynchronize")]
    private static partial int StreamSynchronize(IntPtr stream);

    private static void Check(int result, string call)
    {
        if (result != 0)
        {
            throw new InvalidOperationException($"{call} failed with CUresult {result}");
        }
    }

    public static void CopyToHost<T>(T[] destination, IntPtr source, int deviceOrdinal, IntPtr stream) where T : unmanaged
    {
        Check(Init(0), "cuInit");
        Check(DeviceGet(out var device, deviceOrdinal), "cuDeviceGet");
        Check(DevicePrimaryCtxRetain(out var context, device), "cuDevicePrimaryCtxRetain");
        try
        {
            Check(CtxPushCurrent(context), "cuCtxPushCurrent");
            try
            {
                fixed (T* pointer = destination)
                {
                    var bytes = (nuint)(destination.Length * sizeof(T));
                    Check(MemcpyDtoHAsync(pointer, (ulong)source, bytes, stream), "cuMemcpyDtoHAsync");
                    Check(StreamSynchronize(stream), "cuStreamSynchronize");
                }
            }
            finally
            {
                Check(CtxPopCurrent(out _), "cuCtxPopCurrent");
            }
        }
        finally
        {
            Check(DevicePrimaryCtxRelease(device), "cuDevicePrimaryCtxRelease");
        }
    }
}

class CaptureToGPUWithDLPack
{
    static string SampleDataDir() =>
        OperatingSystem.IsWindows()
            ? Path.Combine(Environment.GetFolderPath(Environment.SpecialFolder.CommonApplicationData), "Zivid")
            : "/usr/share/Zivid/data";

    static void PrintTensor(DeviceTensor tensor)
    {
        Console.WriteLine("DLPack tensor:");
        Console.WriteLine($" - version: {tensor.Version.Major}.{tensor.Version.Minor}");
        Console.WriteLine($" - device: {tensor.Device.DeviceType} {tensor.Device.DeviceId}");
        Console.WriteLine($" - dtype: {tensor.DataType.Code}, {tensor.DataType.Bits} bits, {tensor.DataType.Lanes} lanes");
        Console.WriteLine($" - shape: [{string.Join(", ", tensor.Shape)}]");
        Console.WriteLine($" - strides (elements): [{string.Join(", ", tensor.Strides)}]");
        Console.WriteLine($" - read only: {tensor.IsReadOnly}");
    }

    static PointXYZ[] CopyPointsToHost(DeviceTensor tensor, StreamOrQueue stream)
    {
        if (tensor.Device.DeviceType != DLDeviceType.Cuda)
        {
            throw new InvalidOperationException($"Expected a CUDA tensor, got {tensor.Device.DeviceType}");
        }
        var points = new PointXYZ[tensor.SizeInBytes / Marshal.SizeOf<PointXYZ>()];
        CudaDriver.CopyToHost(points, tensor.Data, tensor.Device.DeviceId, stream.Handle);
        return points;
    }

    static int Main(string[] args)
    {
        try
        {
            string? fileCameraPath = null;
            var settingsPath = Path.Combine(SampleDataDir(), "Settings", "Default.yml");
            for (var i = 0; i < args.Length; ++i)
            {
                if (args[i] == "--file-camera" && i + 1 < args.Length)
                {
                    fileCameraPath = args[++i];
                }
                else if (args[i] == "--settings" && i + 1 < args.Length)
                {
                    settingsPath = args[++i];
                }
                else
                {
                    throw new ArgumentException(
                        "Usage: CaptureToGPUWithDLPack [--file-camera <path to file camera .zfc or .zdf>] [--settings <path to .yml>]");
                }
            }

            Console.WriteLine("Zivid SDK version: " + Zivid.CAPI.Version.CoreLibraryVersion());
            using var zivid = new Application();
            if (zivid.ComputeBackend != ComputeBackend.Cuda)
            {
                throw new InvalidOperationException(
                    $"This sample requires the CUDA compute backend, got {zivid.ComputeBackend}");
            }

            Camera camera;
            if (fileCameraPath != null)
            {
                Console.WriteLine("Creating file camera from: " + fileCameraPath);
                camera = Path.GetExtension(fileCameraPath).ToLowerInvariant() switch
                {
                    ".zfc" => zivid.CreateFileCameraFromZFC(fileCameraPath),
                    ".zdf" => zivid.CreateFileCameraFromZDF(fileCameraPath),
                    _ => throw new ArgumentException("File camera must be a .zfc or .zdf file, got: " + fileCameraPath),
                };
            }
            else
            {
                Console.WriteLine("Connecting to camera");
                camera = zivid.ConnectCamera();
            }
            using (camera)
            {
                Console.WriteLine("Loading settings from: " + settingsPath);
                using var settings = new Settings(settingsPath);

                Console.WriteLine("Capturing frame");
                using var frame = camera.Capture2D3D(settings);
                using var pointCloud = frame.PointCloud();

                var stream = zivid.SdkStreamOrQueue;
                Console.WriteLine("Getting the XYZ points as a DLPack tensor on the GPU, without copying them");
                PointXYZ[] gpuPoints;
                using (var tensor = pointCloud.DevicePointsXYZ(stream))
                {
                    PrintTensor(tensor);
                    Console.WriteLine("Copying the tensor to the CPU with the CUDA driver API on the SDK stream");
                    gpuPoints = CopyPointsToHost(tensor, stream);
                }

                var cpuPoints = pointCloud.CopyPointsXYZ();
                if (!MemoryMarshal.AsBytes(gpuPoints.AsSpan()).SequenceEqual(
                        MemoryMarshal.AsBytes(MemoryMarshal.CreateReadOnlySpan(ref cpuPoints[0, 0], cpuPoints.Length))))
                {
                    throw new InvalidOperationException(
                        "The points read from the GPU differ from the points copied through the C API");
                }
                Console.WriteLine("The points read from the GPU equal the points copied through the C API");

                var validPoints = gpuPoints.Count(point => !float.IsNaN(point.Z));
                Console.WriteLine($"Point cloud size: {pointCloud.Width} x {pointCloud.Height} ({validPoints} valid points)");
            }
            return 0;
        }
        catch (Exception ex)
        {
            Console.Error.WriteLine("Error: " + ex.Message);
            return 1;
        }
    }
}
