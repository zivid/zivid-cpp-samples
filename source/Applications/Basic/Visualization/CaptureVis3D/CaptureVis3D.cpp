/*
Capture point clouds, with color, from the Zivid camera, and visualize the point cloud and the 2D color image.

For more information on visualization, check out this tutorial:
https://support.zivid.com/en/latest/camera/academy/applications/visualization-tutorial.html
*/

#include <Zivid/Visualization/Visualizer.h>
#include <Zivid/Zivid.h>

#include <iostream>

namespace
{
    void visualizePointCloud(const Zivid::Frame &frame)
    {
        std::cout << "Setting up visualization" << std::endl;
        Zivid::Visualization::Visualizer visualizer;

        std::cout << "Visualizing point cloud" << std::endl;
        visualizer.showMaximized();
        visualizer.show(frame);
        visualizer.resetToFit();

        std::cout << "Running visualizer. Blocking until window closes." << std::endl;
        visualizer.run();
    }

    void visualizeColorImage(const Zivid::Frame2D &frame2D)
    {
        std::cout << "Setting up visualization" << std::endl;
        Zivid::Visualization::Visualizer visualizer;

        std::cout << "Visualizing 2D color image" << std::endl;
        visualizer.showMaximized();
        visualizer.show(frame2D);

        std::cout << "Running visualizer. Blocking until window closes." << std::endl;
        visualizer.run();
    }
} // namespace

int main()
{
    try
    {
        Zivid::Application zivid;

        std::cout << "Connecting to camera" << std::endl;
        auto camera = zivid.connectCamera();

        std::cout << "Creating settings" << std::endl;
        const auto settings = Zivid::Settings{
            Zivid::Settings::Acquisitions{ Zivid::Settings::Acquisition{ Zivid::Settings::Acquisition{} } },
            Zivid::Settings::Color{
                Zivid::Settings2D{ Zivid::Settings2D::Acquisitions{ Zivid::Settings2D::Acquisition{} } } }
        };

        std::cout << "Capturing frame" << std::endl;
        const auto frame = camera.capture2D3D(settings);

        visualizePointCloud(frame);

        const auto frame2D = frame.frame2D();
        if(!frame2D.has_value())
        {
            throw std::runtime_error("Captured frame does not contain a 2D image.");
        }
        visualizeColorImage(frame2D.value());
    }
    catch(const std::exception &e)
    {
        std::cerr << "Error: " << Zivid::toString(e) << std::endl;
        std::cout << "Press enter to exit." << std::endl;
        std::cin.get();
        return EXIT_FAILURE;
    }

    return EXIT_SUCCESS;
}
