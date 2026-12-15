#include "io/cboard.hpp"
#include <chrono>
#include <cmath>
#include <fstream>
#include <iostream>
#include <opencv2/opencv.hpp>
#include <thread>
#include "tools/exiter.hpp"

// Raw communication monitor: no camera, quaternion wait, or CAN sends.
int main(int argc, char ** argv)
{
  cv::CommandLineParser cli(argc, argv,
    "{help h||}{@config-path|configs/standard3.yaml|}"
    "{duration|60|Capture seconds}{output||JSONL output (new file)}");
  if (cli.has("help")) { cli.printMessage(); return 0; }
  const auto duration = cli.get<double>("duration");
  if (!cli.check() || !std::isfinite(duration) || duration <= 0) return 2;
  try {
    std::ofstream log;
    const auto output = cli.get<std::string>("output");
    if (!output.empty()) {
      if (std::ifstream(output).good()) throw std::runtime_error("Output already exists");
      log.open(output);
      if (!log) throw std::runtime_error("Cannot open output file");
    }
    tools::Exiter exiter;
    io::CBoard board(cli.get<std::string>(0));
    auto start = std::chrono::steady_clock::now();
    auto last_print = start;
    double last_sample = -1;
    while (!exiter.exit() && std::chrono::duration<double>(std::chrono::steady_clock::now()-start).count() < duration) {
      std::this_thread::sleep_for(std::chrono::milliseconds(20));
      const auto data = board.status();
      if (data.empty() || data.at("elapsed_s").get<double>() == last_sample) continue;
      last_sample = data.at("elapsed_s");
      if (log.is_open()) { log << data.dump() << '\n'; log.flush(); }
      if (std::chrono::steady_clock::now()-last_print >= std::chrono::seconds(1)) {
        std::cout << data.dump() << std::endl;
        last_print = std::chrono::steady_clock::now();
      }
    }
  } catch (const std::exception & e) {
    std::cerr << "Communication monitor: " << e.what() << '\n';
    return 1;
  }
}
