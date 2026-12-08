using System;
using System.Runtime.InteropServices;

namespace Zivid.CAPI
{
    [StructLayout(LayoutKind.Sequential)]
    public struct PointXYZ
    {
        public float X;
        public float Y;
        public float Z;
    }

    [StructLayout(LayoutKind.Sequential)]
    public struct PointZ
    {
        public float Z;
    }

    [StructLayout(LayoutKind.Sequential)]
    public struct ColorRGBA
    {
        public byte R;
        public byte G;
        public byte B;
        public byte A;
    }

    internal static unsafe partial class NativeMethods
    {
        private const string Library = "ZividCoreCAPI";

        [LibraryImport(Library, EntryPoint = "zivid_error_message")]
        internal static partial IntPtr ErrorMessage(IntPtr error);

        [LibraryImport(Library, EntryPoint = "zivid_error_destroy")]
        internal static partial void ErrorDestroy(IntPtr error);

        [LibraryImport(Library, EntryPoint = "zivid_string_destroy")]
        internal static partial void StringDestroy(IntPtr text);

        [LibraryImport(Library, EntryPoint = "zivid_core_library_version")]
        internal static partial IntPtr CoreLibraryVersion(ref IntPtr error);

        [LibraryImport(Library, EntryPoint = "zivid_application_create")]
        internal static partial IntPtr ApplicationCreate(ref IntPtr error);

        [LibraryImport(Library, EntryPoint = "zivid_application_destroy")]
        internal static partial void ApplicationDestroy(IntPtr application);

        [LibraryImport(Library, EntryPoint = "zivid_application_connect_camera")]
        internal static partial IntPtr ApplicationConnectCamera(ApplicationHandle application, ref IntPtr error);

        [LibraryImport(Library, EntryPoint = "zivid_application_create_file_camera_from_zfc", StringMarshalling = StringMarshalling.Utf8)]
        internal static partial IntPtr ApplicationCreateFileCameraFromZFC(ApplicationHandle application, string zfcPath, ref IntPtr error);

        [LibraryImport(Library, EntryPoint = "zivid_application_create_file_camera_from_zdf", StringMarshalling = StringMarshalling.Utf8)]
        internal static partial IntPtr ApplicationCreateFileCameraFromZDF(ApplicationHandle application, string frameWithDiagnosticsPath, ref IntPtr error);

        [LibraryImport(Library, EntryPoint = "zivid_camera_destroy")]
        internal static partial void CameraDestroy(IntPtr camera);

        [LibraryImport(Library, EntryPoint = "zivid_camera_serial_number")]
        internal static partial IntPtr CameraSerialNumber(CameraHandle camera, ref IntPtr error);

        [LibraryImport(Library, EntryPoint = "zivid_camera_model_name")]
        internal static partial IntPtr CameraModelName(CameraHandle camera, ref IntPtr error);

        [LibraryImport(Library, EntryPoint = "zivid_camera_disconnect")]
        [return: MarshalAs(UnmanagedType.U1)]
        internal static partial bool CameraDisconnect(CameraHandle camera, ref IntPtr error);

        [LibraryImport(Library, EntryPoint = "zivid_settings_load", StringMarshalling = StringMarshalling.Utf8)]
        internal static partial IntPtr SettingsLoad(string settingsPath, ref IntPtr error);

        [LibraryImport(Library, EntryPoint = "zivid_settings_destroy")]
        internal static partial void SettingsDestroy(IntPtr settings);

        [LibraryImport(Library, EntryPoint = "zivid_camera_capture_2d_3d")]
        internal static partial IntPtr CameraCapture2D3D(CameraHandle camera, SettingsHandle settings, ref IntPtr error);

        [LibraryImport(Library, EntryPoint = "zivid_settings_2d_load", StringMarshalling = StringMarshalling.Utf8)]
        internal static partial IntPtr Settings2DLoad(string settings2DPath, ref IntPtr error);

        [LibraryImport(Library, EntryPoint = "zivid_settings_2d_destroy")]
        internal static partial void Settings2DDestroy(IntPtr settings2D);

        [LibraryImport(Library, EntryPoint = "zivid_camera_capture_3d")]
        internal static partial IntPtr CameraCapture3D(CameraHandle camera, SettingsHandle settings, ref IntPtr error);

        [LibraryImport(Library, EntryPoint = "zivid_camera_capture_2d")]
        internal static partial IntPtr CameraCapture2D(CameraHandle camera, Settings2DHandle settings2D, ref IntPtr error);

        [LibraryImport(Library, EntryPoint = "zivid_frame_load", StringMarshalling = StringMarshalling.Utf8)]
        internal static partial IntPtr FrameLoad(ApplicationHandle application, string filePath, ref IntPtr error);

        [LibraryImport(Library, EntryPoint = "zivid_frame_2d_destroy")]
        internal static partial void Frame2DDestroy(IntPtr frame2D);

        [LibraryImport(Library, EntryPoint = "zivid_frame_2d_image_rgba_srgb")]
        internal static partial IntPtr Frame2DImageRGBASRGB(Frame2DHandle frame2D, ref IntPtr error);

        [LibraryImport(Library, EntryPoint = "zivid_image_destroy")]
        internal static partial void ImageDestroy(IntPtr image);

        [LibraryImport(Library, EntryPoint = "zivid_image_size")]
        [return: MarshalAs(UnmanagedType.U1)]
        internal static partial bool ImageSize(ImageHandle image, out nuint width, out nuint height, ref IntPtr error);

        [LibraryImport(Library, EntryPoint = "zivid_image_copy_rgba_srgb")]
        [return: MarshalAs(UnmanagedType.U1)]
        internal static partial bool ImageCopyRGBASRGB(ImageHandle image, ColorRGBA* destination, nuint count, ref IntPtr error);

        [LibraryImport(Library, EntryPoint = "zivid_image_save", StringMarshalling = StringMarshalling.Utf8)]
        [return: MarshalAs(UnmanagedType.U1)]
        internal static partial bool ImageSave(ImageHandle image, string filePath, ref IntPtr error);

        [LibraryImport(Library, EntryPoint = "zivid_point_cloud_copy_points_z")]
        [return: MarshalAs(UnmanagedType.U1)]
        internal static partial bool PointCloudCopyPointsZ(PointCloudHandle pointCloud, PointZ* destination, nuint count, ref IntPtr error);

        [LibraryImport(Library, EntryPoint = "zivid_frame_destroy")]
        internal static partial void FrameDestroy(IntPtr frame);

        [LibraryImport(Library, EntryPoint = "zivid_frame_save", StringMarshalling = StringMarshalling.Utf8)]
        [return: MarshalAs(UnmanagedType.U1)]
        internal static partial bool FrameSave(FrameHandle frame, string filePath, ref IntPtr error);

        [LibraryImport(Library, EntryPoint = "zivid_frame_point_cloud")]
        internal static partial IntPtr FramePointCloud(FrameHandle frame, ref IntPtr error);

        [LibraryImport(Library, EntryPoint = "zivid_point_cloud_destroy")]
        internal static partial void PointCloudDestroy(IntPtr pointCloud);

        [LibraryImport(Library, EntryPoint = "zivid_point_cloud_size")]
        [return: MarshalAs(UnmanagedType.U1)]
        internal static partial bool PointCloudSize(PointCloudHandle pointCloud, out nuint width, out nuint height, ref IntPtr error);

        [LibraryImport(Library, EntryPoint = "zivid_point_cloud_copy_points_xyz")]
        [return: MarshalAs(UnmanagedType.U1)]
        internal static partial bool PointCloudCopyPointsXYZ(PointCloudHandle pointCloud, PointXYZ* destination, nuint count, ref IntPtr error);

        [LibraryImport(Library, EntryPoint = "zivid_point_cloud_copy_colors_rgba_srgb")]
        [return: MarshalAs(UnmanagedType.U1)]
        internal static partial bool PointCloudCopyColorsRGBASRGB(PointCloudHandle pointCloud, ColorRGBA* destination, nuint count, ref IntPtr error);
    }
}
