/*
Capture a point cloud through the Zivid C API from C# (.NET), and save it to a ZDF file.

This sample uses Zivid.CAPI from the sibling folder ../Zivid.CAPI, a cross-platform .NET wrapper over ZividCoreCAPI, the
C API sample in C_API/ZividCoreCAPI. It runs on Linux and Windows with any .NET 8 or newer runtime. Build ZividCoreCAPI
with CMake first, then point ZIVID_CAPI_LIB_DIR at the CMake build folder (on Windows, the configuration subfolder such
as build/Release).

By default the sample connects to the first available camera and captures with Default.yml from Zivid Sample Data.
Use --file-camera <path to file camera .zfc or .zdf>, for example FileCameraZivid2PlusMR60.zfc from Zivid Sample Data,
to capture from a file camera instead, and --settings <path to .yml> to use other settings. Both the classic ZFC file
camera format and ZDF frames saved with diagnostics enabled are supported.

For more information about file cameras, check out this tutorial:
https://support.zivid.com/en/latest/camera/academy/camera/file-camera.html
*/

using System;
using System.IO;
using System.Linq;
using Zivid.CAPI;

class SingleCapture
{
    static string SampleDataDir() =>
        OperatingSystem.IsWindows()
            ? Path.Combine(Environment.GetFolderPath(Environment.SpecialFolder.CommonApplicationData), "Zivid")
            : "/usr/share/Zivid/data";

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
                        "Usage: SingleCapture [--file-camera <path to file camera .zfc or .zdf>] [--settings <path to .yml>]");
                }
            }

            Console.WriteLine("Zivid SDK version: " + Zivid.CAPI.Version.CoreLibraryVersion());
            using var zivid = new Application();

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
                Console.WriteLine("Camera model: " + camera.ModelName);
                Console.WriteLine("Camera serial number: " + camera.SerialNumber);

                Console.WriteLine("Loading settings from: " + settingsPath);
                using var settings = new Settings(settingsPath);

                Console.WriteLine("Capturing frame");
                using var frame = camera.Capture2D3D(settings);

                var dataFile = "Frame.zdf";
                Console.WriteLine("Saving frame to file: " + dataFile);
                frame.Save(dataFile);

                using var pointCloud = frame.PointCloud();
                var points = pointCloud.CopyPointsXYZ();
                var colors = pointCloud.CopyColorsRGBA_SRGB();

                var validPoints = points.Cast<PointXYZ>().Count(point => !float.IsNaN(point.Z));
                Console.WriteLine($"Point cloud size: {pointCloud.Width} x {pointCloud.Height} ({validPoints} valid points)");
                var point = points[pointCloud.Height / 2, pointCloud.Width / 2];
                var color = colors[pointCloud.Height / 2, pointCloud.Width / 2];
                Console.WriteLine(
                    $"Center point: XYZ = ({point.X:F2}, {point.Y:F2}, {point.Z:F2}) mm, RGBA = ({color.R}, {color.G}, {color.B}, {color.A})");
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
