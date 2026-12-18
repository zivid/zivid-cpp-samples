/*
Automatically configure the IP addresses of connected cameras to match the network of the user's PC.
 
Usage:
- By default, the program applies the new configuration directly to the cameras.
- Use the [--display-only] argument to simulate the configuration and display the
  proposed IP addresses without making actual changes. Note: camera-side Ethernet
  link speed will also be skipped, as it requires connecting to the camera.

Each camera keeps its current hostname.

For more information on network configuration, check out this tutorial:
https://support.zivid.com/en/latest/camera/getting-started/software-installation/network-configuration.html
*/

#include <Zivid/Zivid.h>
#include <clipp.h>
#include <exception>
#include <iostream>
#include <map>
#include <set>
#include <stdexcept>
#include <string>

namespace
{
    std::vector<std::string> splitIpAddress(const std::string &str, char delimiter)
    {
        std::vector<std::string> parts;
        std::istringstream userInput(str);
        for(std::string part; std::getline(userInput, part, delimiter);)
        {
            parts.push_back(part);
        }
        return parts;
    }

    struct UserNetworkInfo
    {
        std::string address;
        std::string mask;
    };

    Zivid::CameraState::Network::LocalInterface getUsersLocalInterface(const Zivid::Camera &camera)
    {
        Zivid::CameraState::Network::LocalInterfaces localInterfaces = camera.state().network().localInterfaces();

        if(localInterfaces.isEmpty())
        {
            throw std::runtime_error(
                "No user local interface detected from the camera " + camera.info().serialNumber().toString());
        }

        if(localInterfaces.size() > 1)
        {
            throw std::runtime_error(
                "More than one local interface detected from the camera " + camera.info().serialNumber().toString()
                + ". Please, reorganize your network.");
        }

        return localInterfaces.at(0);
    }

    UserNetworkInfo getUsersLocalInterfaceNetworkConfiguration(const Zivid::Camera &camera)
    {
        const auto localInterface = getUsersLocalInterface(camera);

        if(localInterface.ipv4().subnets().isEmpty())
        {
            throw std::runtime_error("No valid subnets found for camera " + camera.info().serialNumber().toString());
        }

        if(localInterface.ipv4().subnets().size() > 1)
        {
            throw std::runtime_error(
                "More than one ip address found for the local interface from the camera "
                + camera.info().serialNumber().toString());
        }

        auto subnet = localInterface.ipv4().subnets().at(0);
        return { .address = subnet.address().toString(), .mask = subnet.mask().toString() };
    }

    void printHostSideEthernetLinkSpeed(const Zivid::Camera &camera)
    {
        // Reading the host-side (local interface) Ethernet link speed does not require a connection to the camera.
        const auto localInterface = getUsersLocalInterface(camera);
        const auto localInterfaceLinkSpeed = localInterface.ethernet().linkSpeed();

        std::cout << "Camera " << camera.info().serialNumber()
                  << ": local interface Ethernet link speed=" << localInterfaceLinkSpeed << std::endl;
    }

    void printCameraSideEthernetLinkSpeed(Zivid::Camera &camera)
    {
        // Reading the camera-side Ethernet link speed requires being connected to the camera.
        camera.connect();
        try
        {
            const auto cameraLinkSpeed = camera.state().network().ethernet().linkSpeed();
            std::cout << "Camera " << camera.info().serialNumber() << ": camera Ethernet link speed=" << cameraLinkSpeed
                      << std::endl;
        }
        catch(...)
        {
            camera.disconnect();
            throw;
        }
        camera.disconnect();
    }
} // namespace

int main(int argc, char **argv)
{
    try
    {
        bool displayOnly = false;

        auto cli = clipp::group(
            clipp::option("--display-only").set(displayOnly)
            % "Only display the new network configurations of the camera(s) without applying changes");

        // Parse arguments
        if(!clipp::parse(argc, argv, cli))
        {
            // Formatting for CLI documentation
            auto fmt = clipp::doc_formatting{}.alternatives_min_split_size(1).surround_labels("\"", "\"");
            std::cout << "USAGE:" << std::endl;
            std::cout << clipp::usage_lines(cli, argv[0], fmt) << std::endl;
            std::cout << "OPTIONS:" << std::endl;
            std::cout << clipp::documentation(cli) << std::endl;
            throw std::runtime_error("Command-line parsing failed.");
        }

        Zivid::Application zivid;
        auto cameras = zivid.cameras();

        if(cameras.empty())
        {
            throw std::runtime_error("Failed to connect to camera. No cameras found.");
        }

        std::map<std::string, std::vector<Zivid::Camera>> localInterfaceIpToCameras;
        std::set<std::string> failedCameraSerialNumbers;

        for(auto &camera : cameras)
        {
            try
            {
                const auto [localInterfaceIpAddress, localInterfaceSubnetMask] =
                    getUsersLocalInterfaceNetworkConfiguration(camera);

                auto ipAddressOctets = splitIpAddress(localInterfaceIpAddress, '.');

                int nextIpAddressLastOctet = std::stoi(ipAddressOctets.back());

                // Identifying the last octet of the new ip address for the current camera
                if(!localInterfaceIpToCameras.contains(localInterfaceIpAddress))
                {
                    nextIpAddressLastOctet += 1;
                }
                else
                {
                    nextIpAddressLastOctet += localInterfaceIpToCameras[localInterfaceIpAddress].size() + 1;
                }

                localInterfaceIpToCameras[localInterfaceIpAddress].push_back(camera);

                const std::string remainingIpAddressOctets =
                    ipAddressOctets[0] + "." + ipAddressOctets[1] + "." + ipAddressOctets[2];

                const Zivid::NetworkConfiguration newConfig(
                    camera.networkConfiguration().hostname(),
                    Zivid::NetworkConfiguration::IPV4(
                        Zivid::NetworkConfiguration::IPV4::Mode::manual,
                        Zivid::NetworkConfiguration::IPV4::Address(
                            remainingIpAddressOctets + "." + std::to_string(nextIpAddressLastOctet)),
                        Zivid::NetworkConfiguration::IPV4::SubnetMask(localInterfaceSubnetMask)));

                if(displayOnly)
                {
                    std::cout << "Current camera serial number : " << camera.info().serialNumber() << "\n"
                              << "Current camera " << camera.networkConfiguration()
                              << "Current local interface detected: " << localInterfaceIpAddress
                              << "\nSimulated new camera address ip: " << remainingIpAddressOctets << "."
                              << std::to_string(nextIpAddressLastOctet) << "\n\n"
                              << std::endl;
                }
                else
                {
                    std::cout << "Applying network configuration to camera with serial number: "
                              << camera.info().serialNumber() << "\n"
                              << "Current local interface detected: " << localInterfaceIpAddress << std::endl;

                    camera.applyNetworkConfiguration(newConfig);

                    std::cout << "New camera network configuration: " << camera.networkConfiguration() << "\n\n"
                              << std::endl;
                }
            }
            catch(const std::exception &e)
            {
                std::cerr << "Failed to configure camera " << camera.info().serialNumber() << ": " << Zivid::toString(e)
                          << std::endl;
                failedCameraSerialNumbers.insert(camera.info().serialNumber().toString());
            }
        }

        for(auto &camera : cameras)
        {
            try
            {
                printHostSideEthernetLinkSpeed(camera);
                if(!displayOnly)
                {
                    printCameraSideEthernetLinkSpeed(camera);
                }
            }
            catch(const std::exception &e)
            {
                std::cerr << "Failed to read Ethernet link speed for camera " << camera.info().serialNumber() << ": "
                          << Zivid::toString(e) << std::endl;
                failedCameraSerialNumbers.insert(camera.info().serialNumber().toString());
            }
        }

        if(!failedCameraSerialNumbers.empty())
        {
            throw std::runtime_error(
                std::to_string(failedCameraSerialNumbers.size()) + " camera(s) failed, see the errors above");
        }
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
