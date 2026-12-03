using System;
using System.Runtime.InteropServices;
using System.Threading;

namespace Zivid.CAPI
{
    internal abstract class ZividHandle : SafeHandle
    {
        private readonly ApplicationHandle? _application;

        protected ZividHandle(IntPtr handle, ApplicationHandle? application)
            : base(IntPtr.Zero, ownsHandle: true)
        {
            if (handle == IntPtr.Zero)
            {
                throw new InvalidOperationException("Zivid C API returned NULL without setting an error");
            }
            if (application != null)
            {
                var applicationReferenceAdded = false;
                application.DangerousAddRef(ref applicationReferenceAdded);
                application.AddChild();
                _application = application;
            }
            SetHandle(handle);
        }

        public override bool IsInvalid => handle == IntPtr.Zero;

        protected abstract void Destroy(IntPtr nativeHandle);

        protected sealed override bool ReleaseHandle()
        {
            Destroy(handle);
            if (_application != null)
            {
                _application.RemoveChild();
                _application.DangerousRelease();
            }
            return true;
        }
    }

    internal sealed class ApplicationHandle : ZividHandle
    {
        private int _liveChildren;

        public ApplicationHandle(IntPtr handle) : base(handle, application: null) { }

        public int LiveChildren => Volatile.Read(ref _liveChildren);

        public void AddChild() => Interlocked.Increment(ref _liveChildren);

        public void RemoveChild() => Interlocked.Decrement(ref _liveChildren);

        protected override void Destroy(IntPtr nativeHandle) => NativeMethods.ApplicationDestroy(nativeHandle);
    }

    internal sealed class CameraHandle : ZividHandle
    {
        public CameraHandle(IntPtr handle, ApplicationHandle application) : base(handle, application) { }

        protected override void Destroy(IntPtr nativeHandle) => NativeMethods.CameraDestroy(nativeHandle);
    }

    internal sealed class SettingsHandle : ZividHandle
    {
        public SettingsHandle(IntPtr handle) : base(handle, application: null) { }

        protected override void Destroy(IntPtr nativeHandle) => NativeMethods.SettingsDestroy(nativeHandle);
    }

    internal sealed class Settings2DHandle : ZividHandle
    {
        public Settings2DHandle(IntPtr handle) : base(handle, application: null) { }

        protected override void Destroy(IntPtr nativeHandle) => NativeMethods.Settings2DDestroy(nativeHandle);
    }

    internal sealed class Frame2DHandle : ZividHandle
    {
        public Frame2DHandle(IntPtr handle, ApplicationHandle application) : base(handle, application) { }

        protected override void Destroy(IntPtr nativeHandle) => NativeMethods.Frame2DDestroy(nativeHandle);
    }

    internal sealed class ImageHandle : ZividHandle
    {
        public ImageHandle(IntPtr handle) : base(handle, application: null) { }

        protected override void Destroy(IntPtr nativeHandle) => NativeMethods.ImageDestroy(nativeHandle);
    }

    internal sealed class FrameHandle : ZividHandle
    {
        public FrameHandle(IntPtr handle, ApplicationHandle application) : base(handle, application) { }

        protected override void Destroy(IntPtr nativeHandle) => NativeMethods.FrameDestroy(nativeHandle);
    }

    internal sealed class PointCloudHandle : ZividHandle
    {
        public PointCloudHandle(IntPtr handle, ApplicationHandle application) : base(handle, application) { }

        protected override void Destroy(IntPtr nativeHandle) => NativeMethods.PointCloudDestroy(nativeHandle);
    }
}
