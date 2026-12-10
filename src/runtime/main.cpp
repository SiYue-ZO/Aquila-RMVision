#include "runtime/application.hpp"

#include "runtime/detector_cli.hpp"

#include <exception>
#include <iostream>

int main(int argc, char* argv[]) {
    const char* keys =
        "{help h ? | | Show usage}"
        "{@image | tests/media/2color.png | Input image path}"
        "{@output | build/2color_detected.png | Annotated image path}"
        "{show | false | Display the result and wait for a key}";
    cv::CommandLineParser parser(argc, argv, std::string(keys) + rmvision::runtime::detector_cli_keys);
    parser.about("Aquila RMVision - offline armor detection");
    if (parser.has("help")) {
        parser.printMessage();
        return 0;
    }

    rmvision::runtime::ApplicationOptions options;
    options.image_path = parser.get<std::string>(0);
    options.output_path = parser.get<std::string>(1);
    options.show_window = parser.get<bool>("show");
    try {
        options.detector = rmvision::runtime::readDetectorOptions(parser);
        if (!parser.check()) {
            parser.printErrors();
            return 1;
        }
        return rmvision::runtime::Application(std::move(options)).run();
    } catch (const std::exception& error) {
        std::cerr << "Detection failed: " << error.what() << '\n';
        return 1;
    }
}
