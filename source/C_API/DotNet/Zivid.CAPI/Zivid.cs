using System;
using System.Runtime.InteropServices;

namespace Zivid.CAPI
{
    public sealed class ZividException : Exception
    {
        public ZividException(string message) : base(message) { }
    }

    internal delegate T NativeCall<T>(ref IntPtr error);

    internal unsafe delegate bool NativeCopy<T>(T* destination, nuint count, ref IntPtr error) where T : unmanaged;

    internal static class Native
    {
        public static T Call<T>(NativeCall<T> function)
        {
            var error = IntPtr.Zero;
            var value = function(ref error);
            if (error == IntPtr.Zero)
            {
                return value;
            }
            var message = Marshal.PtrToStringUTF8(NativeMethods.ErrorMessage(error)) ?? string.Empty;
            NativeMethods.ErrorDestroy(error);
            throw new ZividException(message);
        }

        public static unsafe T[,] CopyArray<T>(int height, int width, NativeCopy<T> copy) where T : unmanaged
        {
            var array = new T[height, width];
            fixed (T* destination = array)
            {
                var pointer = destination;
                CallBool((ref IntPtr error) => copy(pointer, (nuint)array.Length, ref error));
            }
            return array;
        }

        public static void CallBool(NativeCall<bool> function)
        {
            if (!Call(function))
            {
                throw new InvalidOperationException("Zivid C API returned false without setting an error");
            }
        }

        public static string CallString(NativeCall<IntPtr> function)
        {
            var text = Call(function);
            if (text == IntPtr.Zero)
            {
                throw new InvalidOperationException("Zivid C API returned NULL without setting an error");
            }
            try
            {
                return Marshal.PtrToStringUTF8(text) ?? string.Empty;
            }
            finally
            {
                NativeMethods.StringDestroy(text);
            }
        }
    }

    public static class Version
    {
        public static string CoreLibraryVersion() =>
            Native.CallString((ref IntPtr error) => NativeMethods.CoreLibraryVersion(ref error));
    }

    public sealed class Application : IDisposable
    {
        internal ApplicationHandle Handle { get; }

        public Application()
        {
            Handle = new ApplicationHandle(Native.Call((ref IntPtr error) => NativeMethods.ApplicationCreate(ref error)));
        }

        public Camera ConnectCamera() =>
            new Camera(this, Native.Call((ref IntPtr error) => NativeMethods.ApplicationConnectCamera(Handle, ref error)));

        public Camera CreateFileCameraFromZFC(string zfcPath) =>
            new Camera(this, Native.Call((ref IntPtr error) =>
                NativeMethods.ApplicationCreateFileCameraFromZFC(Handle, zfcPath, ref error)));

        public Camera CreateFileCameraFromZDF(string frameWithDiagnosticsPath) =>
            new Camera(this, Native.Call((ref IntPtr error) =>
                NativeMethods.ApplicationCreateFileCameraFromZDF(Handle, frameWithDiagnosticsPath, ref error)));

        public Frame LoadFrame(string filePath) =>
            new Frame(this, Native.Call((ref IntPtr error) => NativeMethods.FrameLoad(Handle, filePath, ref error)));

        public ComputeBackend ComputeBackend
        {
            get
            {
                var backend = default(ComputeBackend);
                Native.CallBool((ref IntPtr error) => NativeMethods.ApplicationComputeBackend(Handle, out backend, ref error));
                if (!Enum.IsDefined(backend))
                {
                    throw new InvalidOperationException($"Zivid C API returned unknown compute backend {(int)backend}");
                }
                return backend;
            }
        }

        /// <summary>The SDK's own stream or queue. It is owned by the SDK and lives as long as the application.</summary>
        public StreamOrQueue SdkStreamOrQueue
        {
            get
            {
                var handle = IntPtr.Zero;
                Native.CallBool((ref IntPtr error) => NativeMethods.ApplicationSdkStreamOrQueue(Handle, out handle, ref error));
                return new StreamOrQueue(handle);
            }
        }

        public void Dispose()
        {
            var liveChildren = Handle.LiveChildren;
            if (liveChildren != 0)
            {
                throw new InvalidOperationException(
                    $"Cannot dispose the Zivid application while {liveChildren} cameras, frames, 2D frames, point clouds or device tensors " +
                    "created from it are not disposed. Dispose them first.");
            }
            Handle.Dispose();
        }
    }

    public sealed class Camera : IDisposable
    {
        private readonly CameraHandle _handle;
        private readonly Application _application;

        internal Camera(Application application, IntPtr handle)
        {
            _handle = new CameraHandle(handle, application.Handle);
            _application = application;
        }

        public string SerialNumber =>
            Native.CallString((ref IntPtr error) => NativeMethods.CameraSerialNumber(_handle, ref error));

        public string ModelName =>
            Native.CallString((ref IntPtr error) => NativeMethods.CameraModelName(_handle, ref error));

        public Frame Capture2D3D(Settings settings) =>
            new Frame(_application, Native.Call((ref IntPtr error) =>
                NativeMethods.CameraCapture2D3D(_handle, settings.Handle, ref error)));

        public Frame Capture3D(Settings settings) =>
            new Frame(_application, Native.Call((ref IntPtr error) =>
                NativeMethods.CameraCapture3D(_handle, settings.Handle, ref error)));

        public Frame2D Capture2D(Settings2D settings2D) =>
            new Frame2D(_application.Handle, Native.Call((ref IntPtr error) =>
                NativeMethods.CameraCapture2D(_handle, settings2D.Handle, ref error)));

        public void Disconnect() =>
            Native.CallBool((ref IntPtr error) => NativeMethods.CameraDisconnect(_handle, ref error));

        public void Dispose() => _handle.Dispose();
    }

    public sealed class Settings : IDisposable
    {
        internal SettingsHandle Handle { get; }

        public Settings(string settingsPath)
        {
            Handle = new SettingsHandle(Native.Call((ref IntPtr error) => NativeMethods.SettingsLoad(settingsPath, ref error)));
        }

        public void Dispose() => Handle.Dispose();
    }

    public sealed class Settings2D : IDisposable
    {
        internal Settings2DHandle Handle { get; }

        public Settings2D(string settings2DPath)
        {
            Handle = new Settings2DHandle(Native.Call((ref IntPtr error) => NativeMethods.Settings2DLoad(settings2DPath, ref error)));
        }

        public void Dispose() => Handle.Dispose();
    }

    public sealed class Frame2D : IDisposable
    {
        private readonly Frame2DHandle _handle;
        private readonly ApplicationHandle _application;

        internal Frame2D(ApplicationHandle application, IntPtr handle)
        {
            _handle = new Frame2DHandle(handle, application);
            _application = application;
        }

        public Image ImageRGBA_SRGB() =>
            new Image(Native.Call((ref IntPtr error) => NativeMethods.Frame2DImageRGBASRGB(_handle, ref error)));

        public DeviceTensor DeviceImageRGBA_SRGB(StreamOrQueue streamOrQueue) =>
            new DeviceTensor(_application, Native.Call((ref IntPtr error) =>
                NativeMethods.Frame2DDeviceImageRGBASRGB(_handle, streamOrQueue.Handle, ref error)));

        public void Dispose() => _handle.Dispose();
    }

    public sealed class Image : IDisposable
    {
        private readonly ImageHandle _handle;

        internal Image(IntPtr handle)
        {
            _handle = new ImageHandle(handle);
            nuint width = 0;
            nuint height = 0;
            Native.CallBool((ref IntPtr error) => NativeMethods.ImageSize(_handle, out width, out height, ref error));
            Width = checked((int)width);
            Height = checked((int)height);
        }

        public int Width { get; }

        public int Height { get; }

        public unsafe ColorRGBA[,] CopyPixels() =>
            Native.CopyArray<ColorRGBA>(Height, Width, (ColorRGBA* destination, nuint count, ref IntPtr error) =>
                NativeMethods.ImageCopyRGBASRGB(_handle, destination, count, ref error));

        public void Save(string filePath) =>
            Native.CallBool((ref IntPtr error) => NativeMethods.ImageSave(_handle, filePath, ref error));

        public void Dispose() => _handle.Dispose();
    }

    public sealed class Frame : IDisposable
    {
        private readonly FrameHandle _handle;
        private readonly Application _application;

        internal Frame(Application application, IntPtr handle)
        {
            _handle = new FrameHandle(handle, application.Handle);
            _application = application;
        }

        public void Save(string filePath) =>
            Native.CallBool((ref IntPtr error) => NativeMethods.FrameSave(_handle, filePath, ref error));

        public PointCloud PointCloud() =>
            new PointCloud(_application.Handle, Native.Call((ref IntPtr error) => NativeMethods.FramePointCloud(_handle, ref error)));

        public void Dispose() => _handle.Dispose();
    }

    public sealed class PointCloud : IDisposable
    {
        private readonly PointCloudHandle _handle;
        private readonly ApplicationHandle _application;

        internal PointCloud(ApplicationHandle application, IntPtr handle)
        {
            _handle = new PointCloudHandle(handle, application);
            _application = application;
            nuint width = 0;
            nuint height = 0;
            Native.CallBool((ref IntPtr error) => NativeMethods.PointCloudSize(_handle, out width, out height, ref error));
            Width = checked((int)width);
            Height = checked((int)height);
        }

        public int Width { get; }

        public int Height { get; }

        public unsafe PointXYZ[,] CopyPointsXYZ() =>
            Native.CopyArray<PointXYZ>(Height, Width, (PointXYZ* destination, nuint count, ref IntPtr error) =>
                NativeMethods.PointCloudCopyPointsXYZ(_handle, destination, count, ref error));

        public unsafe PointZ[,] CopyPointsZ() =>
            Native.CopyArray<PointZ>(Height, Width, (PointZ* destination, nuint count, ref IntPtr error) =>
                NativeMethods.PointCloudCopyPointsZ(_handle, destination, count, ref error));

        public unsafe ColorRGBA[,] CopyColorsRGBA_SRGB() =>
            Native.CopyArray<ColorRGBA>(Height, Width, (ColorRGBA* destination, nuint count, ref IntPtr error) =>
                NativeMethods.PointCloudCopyColorsRGBASRGB(_handle, destination, count, ref error));

        public DeviceTensor DevicePointsXYZ(StreamOrQueue streamOrQueue) =>
            new DeviceTensor(_application, Native.Call((ref IntPtr error) =>
                NativeMethods.PointCloudDevicePointsXYZ(_handle, streamOrQueue.Handle, ref error)));

        public DeviceTensor DevicePointsZ(StreamOrQueue streamOrQueue) =>
            new DeviceTensor(_application, Native.Call((ref IntPtr error) =>
                NativeMethods.PointCloudDevicePointsZ(_handle, streamOrQueue.Handle, ref error)));

        public DeviceTensor DeviceColorsRGBA_SRGB(StreamOrQueue streamOrQueue) =>
            new DeviceTensor(_application, Native.Call((ref IntPtr error) =>
                NativeMethods.PointCloudDeviceColorsRGBASRGB(_handle, streamOrQueue.Handle, ref error)));

        public void Dispose() => _handle.Dispose();
    }
}
