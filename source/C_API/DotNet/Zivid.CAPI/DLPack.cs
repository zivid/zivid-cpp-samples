using System;
using System.Runtime.InteropServices;

namespace Zivid.CAPI
{
    public enum ComputeBackend
    {
        Cuda = 0,
        OpenCL = 1,
    }

    public enum DLDeviceType
    {
        Cuda = 2,
        OpenCL = 4,
    }

    public enum DLDataTypeCode : byte
    {
        Int = 0,
        UInt = 1,
        Float = 2,
    }

    [StructLayout(LayoutKind.Sequential)]
    public struct DLPackVersion
    {
        public uint Major;
        public uint Minor;
    }

    [StructLayout(LayoutKind.Sequential)]
    public struct DLDevice
    {
        public DLDeviceType DeviceType;
        public int DeviceId;
    }

    [StructLayout(LayoutKind.Sequential)]
    public struct DLDataType
    {
        public DLDataTypeCode Code;
        public byte Bits;
        public ushort Lanes;
    }

    [StructLayout(LayoutKind.Sequential)]
    internal unsafe struct DLTensor
    {
        public IntPtr Data;
        public DLDevice Device;
        public int NDim;
        public DLDataType DataType;
        public long* Shape;
        public long* Strides;
        public ulong ByteOffset;
    }

    [StructLayout(LayoutKind.Sequential)]
    internal unsafe struct DLManagedTensorVersioned
    {
        public DLPackVersion Version;
        public IntPtr ManagerContext;
        public delegate* unmanaged<DLManagedTensorVersioned*, void> Deleter;
        public ulong Flags;
        public DLTensor Tensor;
    }

    /// <summary>
    /// A CUstream (CUDA) or cl_command_queue (OpenCL) to order a <see cref="DeviceTensor"/> against. On OpenCL, the
    /// queue must belong to the SDK's OpenCL context.
    /// </summary>
    public readonly struct StreamOrQueue
    {
        public StreamOrQueue(IntPtr handle)
        {
            if (handle == IntPtr.Zero)
            {
                throw new ArgumentException("A stream or queue must not be NULL", nameof(handle));
            }
            Handle = handle;
        }

        public IntPtr Handle { get; }
    }

    internal sealed class DeviceTensorHandle : ZividHandle
    {
        public DeviceTensorHandle(IntPtr handle, ApplicationHandle application) : base(handle, application) { }

        protected override unsafe void Destroy(IntPtr nativeHandle)
        {
            var managed = (DLManagedTensorVersioned*)nativeHandle;
            if (managed->Deleter == null)
            {
                throw new InvalidOperationException("Zivid C API returned a DLPack tensor without a deleter");
            }
            managed->Deleter(managed);
        }
    }

    /// <summary>
    /// A read-only DLPack tensor that refers to an SDK GPU buffer without copying it. The buffer stays valid until the
    /// tensor is disposed, and the tensor must be disposed before the <see cref="Application"/>. Data is a CUDA device
    /// pointer on the CUDA backend, or a cl_mem handle on the OpenCL backend. See
    /// ZividCoreCAPI/include/public/Zivid/CoreCAPI/DLPack.h for the full contract.
    /// </summary>
    public sealed unsafe class DeviceTensor : IDisposable
    {
        private const ulong ReadOnlyFlag = 1;

        private readonly DeviceTensorHandle _handle;

        internal DeviceTensor(ApplicationHandle application, IntPtr handle)
        {
            _handle = new DeviceTensorHandle(handle, application);
        }

        private DLManagedTensorVersioned* Managed
        {
            get
            {
                ObjectDisposedException.ThrowIf(_handle.IsClosed, this);
                return (DLManagedTensorVersioned*)_handle.DangerousGetHandle();
            }
        }

        public DLPackVersion Version => Managed->Version;

        public bool IsReadOnly => (Managed->Flags & ReadOnlyFlag) != 0;

        public IntPtr Data => Managed->Tensor.Data;

        public DLDevice Device => Managed->Tensor.Device;

        public DLDataType DataType => Managed->Tensor.DataType;

        public long[] Shape => new ReadOnlySpan<long>(Managed->Tensor.Shape, Managed->Tensor.NDim).ToArray();

        /// <summary>Strides in elements, not bytes.</summary>
        public long[] Strides => new ReadOnlySpan<long>(Managed->Tensor.Strides, Managed->Tensor.NDim).ToArray();

        public long SizeInBytes
        {
            get
            {
                var dataType = DataType;
                var elements = 1L;
                foreach (var extent in Shape)
                {
                    elements = checked(elements * extent);
                }
                return checked(elements * (dataType.Bits / 8) * dataType.Lanes);
            }
        }

        public void Dispose() => _handle.Dispose();
    }

    internal static unsafe partial class NativeMethods
    {
        [LibraryImport(Library, EntryPoint = "zivid_application_compute_backend")]
        [return: MarshalAs(UnmanagedType.U1)]
        internal static partial bool ApplicationComputeBackend(ApplicationHandle application, out ComputeBackend backend, ref IntPtr error);

        [LibraryImport(Library, EntryPoint = "zivid_application_sdk_stream_or_queue")]
        [return: MarshalAs(UnmanagedType.U1)]
        internal static partial bool ApplicationSdkStreamOrQueue(ApplicationHandle application, out IntPtr streamOrQueue, ref IntPtr error);

        [LibraryImport(Library, EntryPoint = "zivid_point_cloud_device_points_xyz")]
        internal static partial IntPtr PointCloudDevicePointsXYZ(PointCloudHandle pointCloud, IntPtr streamOrQueue, ref IntPtr error);

        [LibraryImport(Library, EntryPoint = "zivid_point_cloud_device_points_z")]
        internal static partial IntPtr PointCloudDevicePointsZ(PointCloudHandle pointCloud, IntPtr streamOrQueue, ref IntPtr error);

        [LibraryImport(Library, EntryPoint = "zivid_point_cloud_device_colors_rgba_srgb")]
        internal static partial IntPtr PointCloudDeviceColorsRGBASRGB(PointCloudHandle pointCloud, IntPtr streamOrQueue, ref IntPtr error);

        [LibraryImport(Library, EntryPoint = "zivid_frame_2d_device_image_rgba_srgb")]
        internal static partial IntPtr Frame2DDeviceImageRGBASRGB(Frame2DHandle frame2D, IntPtr streamOrQueue, ref IntPtr error);
    }
}
