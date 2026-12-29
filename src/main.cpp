#include "app.hpp"
#include <cmath>
#include <iostream>
#include <stdexcept>
#include <string>

int main(int argc, char ** argv) {
  try {
    std::string config = "configs/auto_aim.yaml", dump;
    double seconds = 0;
    bool config_set = false;
    for (int i = 1; i < argc; ++i) {
      const std::string arg = argv[i];
      if (arg == "--help" || arg == "-h") {
        std::cout << "Usage: standard_rdk [config.yaml] [--duration seconds] [--dump snapshot.json]\n"
          "RDK X5 + Hikrobot + BPU. No physical MCU transport in this release.\n";
        return 0;
      }
      if (arg == "--duration" && i + 1 < argc) {
        seconds = std::stod(argv[++i]);
        if (!std::isfinite(seconds) || seconds <= 0 || seconds > 86400)
          throw std::runtime_error("duration must be in (0,86400]");
      } else if (arg == "--dump" && i + 1 < argc) dump = argv[++i];
      else if (!arg.starts_with('-') && !config_set) { config = arg; config_set = true; }
      else throw std::runtime_error("Unknown or incomplete option: " + arg);
    }
    return vision::runApp(config, seconds, dump);
  } catch (const std::exception & e) {
    std::cerr << "[startup] " << e.what() << '\n';
    return 1;
  }
}
