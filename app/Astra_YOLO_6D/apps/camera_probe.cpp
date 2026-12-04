#include <OpenNI.h>

#include <algorithm>
#include <cerrno>
#include <cstdint>
#include <cstdlib>
#include <cstring>
#include <filesystem>
#include <iomanip>
#include <iostream>
#include <string>
#include <vector>

#include <fcntl.h>
#include <linux/videodev2.h>
#include <sys/ioctl.h>
#include <unistd.h>

namespace {

namespace fs = std::filesystem;

std::string pixelFormatName(openni::PixelFormat format) {
    switch (format) {
        case openni::PIXEL_FORMAT_DEPTH_1_MM:
            return "DEPTH_1_MM";
        case openni::PIXEL_FORMAT_DEPTH_100_UM:
            return "DEPTH_100_UM";
        case openni::PIXEL_FORMAT_SHIFT_9_2:
            return "SHIFT_9_2";
        case openni::PIXEL_FORMAT_SHIFT_9_3:
            return "SHIFT_9_3";
        case openni::PIXEL_FORMAT_RGB888:
            return "RGB888";
        case openni::PIXEL_FORMAT_YUV422:
            return "YUV422";
        case openni::PIXEL_FORMAT_GRAY8:
            return "GRAY8";
        case openni::PIXEL_FORMAT_GRAY16:
            return "GRAY16";
        case openni::PIXEL_FORMAT_JPEG:
            return "JPEG";
        default:
            return "UNKNOWN(" + std::to_string(static_cast<int>(format)) + ")";
    }
}

const char* sensorName(openni::SensorType sensor) {
    switch (sensor) {
        case openni::SENSOR_DEPTH:
            return "depth";
        case openni::SENSOR_COLOR:
            return "color";
        case openni::SENSOR_IR:
            return "infrared";
        default:
            return "unknown";
    }
}

void printSensorModes(openni::Device& device, openni::SensorType sensor) {
    const openni::SensorInfo* info = device.getSensorInfo(sensor);
    if (info == nullptr) {
        std::cout << "  sensor." << sensorName(sensor) << "=absent\n";
        return;
    }

    const openni::Array<openni::VideoMode>& modes = info->getSupportedVideoModes();
    std::cout << "  sensor." << sensorName(sensor) << "=present"
              << " modes=" << modes.getSize() << '\n';

    for (int index = 0; index < modes.getSize(); ++index) {
        const openni::VideoMode& mode = modes[index];
        std::cout << "    [" << index << "] "
                  << mode.getResolutionX() << 'x' << mode.getResolutionY()
                  << " @ " << mode.getFps() << " FPS "
                  << pixelFormatName(mode.getPixelFormat()) << '\n';
    }
}

void printV4l2Nodes() {
    std::vector<fs::path> nodes;
    std::error_code error;

    for (const fs::directory_entry& entry : fs::directory_iterator("/dev", error)) {
        const std::string name = entry.path().filename().string();
        if (name.rfind("video", 0) == 0) {
            nodes.push_back(entry.path());
        }
    }

    std::sort(nodes.begin(), nodes.end());
    std::cout << "v4l2_node_count=" << nodes.size() << '\n';

    for (const fs::path& node : nodes) {
        const int descriptor = open(node.c_str(), O_RDWR | O_NONBLOCK);
        if (descriptor == -1) {
            std::cout << "  " << node.string() << " open_error="
                      << std::strerror(errno) << '\n';
            continue;
        }

        v4l2_capability capability{};
        if (ioctl(descriptor, VIDIOC_QUERYCAP, &capability) == -1) {
            std::cout << "  " << node.string() << " query_error="
                      << std::strerror(errno) << '\n';
            close(descriptor);
            continue;
        }

        const std::uint32_t capabilities =
            (capability.capabilities & V4L2_CAP_DEVICE_CAPS)
                ? capability.device_caps
                : capability.capabilities;

        std::cout << "  " << node.string()
                  << " card=" << reinterpret_cast<const char*>(capability.card)
                  << " driver=" << reinterpret_cast<const char*>(capability.driver)
                  << " bus=" << reinterpret_cast<const char*>(capability.bus_info)
                  << " capabilities=0x" << std::hex << capabilities << std::dec
                  << '\n';
        close(descriptor);
    }
}

bool parseRequireDevice(int argc, char* argv[]) {
    if (argc == 1) {
        return false;
    }
    if (argc == 2 && std::string(argv[1]) == "--require-device") {
        return true;
    }

    std::cerr << "Usage: " << argv[0] << " [--require-device]\n";
    std::exit(64);
}

}  // namespace

int main(int argc, char* argv[]) {
    const bool requireDevice = parseRequireDevice(argc, argv);

    std::cout << "probe.v4l2.begin\n";
    printV4l2Nodes();
    std::cout << "probe.v4l2.end\n";

    const openni::Status initializeStatus = openni::OpenNI::initialize();
    if (initializeStatus != openni::STATUS_OK) {
        std::cerr << "openni.initialize=failed error="
                  << openni::OpenNI::getExtendedError() << '\n';
        return 2;
    }

    openni::Array<openni::DeviceInfo> devices;
    openni::OpenNI::enumerateDevices(&devices);
    std::cout << "openni.device_count=" << devices.getSize() << '\n';

    for (int index = 0; index < devices.getSize(); ++index) {
        const openni::DeviceInfo& info = devices[index];
        std::cout << "device[" << index << "]"
                  << " name=" << info.getName()
                  << " vendor=" << info.getVendor()
                  << " uri=" << info.getUri()
                  << " usb=" << std::hex << std::setfill('0')
                  << std::setw(4) << info.getUsbVendorId() << ':'
                  << std::setw(4) << info.getUsbProductId()
                  << std::dec << std::setfill(' ') << '\n';
    }

    if (devices.getSize() == 0) {
        std::cout << "openni.device=not_found\n";
        std::cout << "hint=Check Windows usbipd attachment, WSL lsusb, USB permissions, and the OpenNI2 driver directory.\n";
        openni::OpenNI::shutdown();
        return requireDevice ? 3 : 0;
    }

    openni::Device device;
    const openni::Status openStatus = device.open(devices[0].getUri());
    if (openStatus != openni::STATUS_OK) {
        std::cerr << "openni.device_open=failed error="
                  << openni::OpenNI::getExtendedError() << '\n';
        openni::OpenNI::shutdown();
        return 4;
    }

    std::cout << "openni.device_open=ok index=0\n";
    printSensorModes(device, openni::SENSOR_DEPTH);
    printSensorModes(device, openni::SENSOR_COLOR);
    printSensorModes(device, openni::SENSOR_IR);

    const bool registrationSupported = device.isImageRegistrationModeSupported(
        openni::IMAGE_REGISTRATION_DEPTH_TO_COLOR);
    std::cout << "registration.depth_to_color="
              << (registrationSupported ? "supported" : "unsupported") << '\n';

    device.close();
    openni::OpenNI::shutdown();
    return 0;
}
