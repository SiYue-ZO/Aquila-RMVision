#include "tasks/bpu/bpu_detector.hpp"

#include <nlohmann/json.hpp>
#include <yaml-cpp/yaml.h>
#include <opencv2/core.hpp>

#include <cmath>
#include <cstdio>
#include <filesystem>
#include <fstream>
#include <iostream>
#include <list>
#include <stdexcept>
#include <string>
#include <unistd.h>

namespace {
using Json = nlohmann::json;
// The detector emits human-readable startup diagnostics through printf. Keep stdout machine-readable.
class DiagnosticRedirect {
public:
  DiagnosticRedirect() {
    std::fflush(stdout);
    saved_ = ::dup(STDOUT_FILENO);
    if (saved_ < 0 || ::dup2(STDERR_FILENO,STDOUT_FILENO) < 0)
      throw std::runtime_error("cannot redirect detector diagnostics");
  }
  ~DiagnosticRedirect() {
    std::fflush(stdout);
    if (saved_ >= 0) { ::dup2(saved_,STDOUT_FILENO); ::close(saved_); }
  }
private:
  int saved_ = -1;
};
int dimension(const char * input) {
  std::size_t consumed = 0;
  const int value = std::stoi(input,&consumed);
  if (consumed != std::string(input).size() || value < 2 || value > 16384 || value % 2)
    throw std::invalid_argument("dimensions must be even integers between 2 and 16384");
  return value;
}
Json serialize(const std::list<auto_aim::Armor> & armors) {
  auto result = Json::array();
  for (const auto & armor : armors) {
    auto points = Json::array();
    for (const auto & p : armor.points) points.push_back({p.x,p.y});
    result.push_back({{"name",auto_aim::ARMOR_NAMES.at(armor.name)},
      {"color",auto_aim::COLORS.at(armor.color)}, {"confidence",armor.confidence}, {"points",points}});
  }
  return result;
}
bool equal(const Json & left, const Json & right) {
  if (!left.is_array() || !right.is_array() || left.size() != right.size()) return false;
  for (std::size_t i=0;i<left.size();++i) {
    if (left[i].at("name")!=right[i].at("name") || left[i].at("color")!=right[i].at("color")) return false;
    if (std::abs(left[i].at("confidence").get<double>()-right[i].at("confidence").get<double>())>1e-5) return false;
    const auto & a=left[i].at("points");
    const auto & b=right[i].at("points");
    if (!a.is_array() || !b.is_array() || a.size()!=4 || b.size()!=4) return false;
    for (int p=0;p<4;++p) {
      if (!a[p].is_array() || !b[p].is_array() || a[p].size()!=2 || b[p].size()!=2) return false;
      for (int axis=0;axis<2;++axis)
        if (std::abs(a[p][axis].get<double>()-b[p][axis].get<double>())>1e-3) return false;
    }
  }
  return true;
}
}

int main(int argc, char ** argv) {
  if (argc<5 || argc>7) {
    std::cerr << "Usage: bpu_check CONFIG NV12 WIDTH HEIGHT [MODEL_OVERRIDE] [EXPECTED_FRAME_JSON]\n";
    return 2;
  }
  try {
    const auto config=std::filesystem::absolute(argv[1]);
    const auto source=std::filesystem::path(argv[2]);
    const int width=dimension(argv[3]), height=dimension(argv[4]);
    const std::size_t bytes=static_cast<std::size_t>(width)*height*3/2;
    if (!std::filesystem::is_regular_file(source) || std::filesystem::file_size(source)!=bytes)
      throw std::invalid_argument("NV12 file byte count does not match width*height*3/2");
    cv::Mat nv12(height*3/2,width,CV_8UC1);
    std::ifstream input(source,std::ios::binary);
    input.read(reinterpret_cast<char*>(nv12.data),static_cast<std::streamsize>(bytes));
    if (!input) throw std::runtime_error("cannot read complete NV12 file");
    const auto yaml=YAML::LoadFile(config.string());
    auto model=std::filesystem::path(argc>=6 ? argv[5] : yaml["model_path"].as<std::string>());
    if (model.is_relative()) model=config.parent_path().parent_path()/model;
    if (!std::filesystem::is_regular_file(model)) throw std::runtime_error("model file not found: "+model.string());
    Json first,second;
    {
      DiagnosticRedirect redirect;
      cv::setNumThreads(1);
      bpu::BpuDetector detector(config.string(),false,model.string());
      auto run=[&](int id) {
        const auto submitted=detector.submit(nv12,id,bpu::Attitude{},std::chrono::steady_clock::now());
        if (submitted!=bpu::SubmitStatus::ACCEPTED) throw std::runtime_error("BPU rejected offline frame");
        const auto result=detector.drain();
        if (result.state!=bpu::DetectResult::OK) throw std::runtime_error("BPU inference failed");
        return serialize(result.armors);
      };
      first=run(0);
      second=run(1);
    }
    const bool repeat_match=equal(first,second);
    std::filesystem::path expected;
    if (argc==7) expected=argv[6];
    else {
      auto prefix=source.string();
      if (prefix.ends_with(".nv12")) prefix.resize(prefix.size()-5);
      const auto candidate=std::filesystem::path(prefix+".frame.json");
      if (std::filesystem::exists(candidate)) expected=candidate;
    }
    bool expected_match=true;
    Json report{{"success",repeat_match},{"repeat_match",repeat_match},
      {"width",width},{"height",height},{"model",model.filename().string()},
      {"first",first},{"second",second},{"expected_checked",!expected.empty()}};
    if (!expected.empty()) {
      Json reference;
      std::ifstream(expected)>>reference;
      if (reference.at("width").get<int>()!=width || reference.at("height").get<int>()!=height)
        throw std::invalid_argument("expected frame metadata has different dimensions");
      expected_match=equal(first,reference.at("detections"));
      report["expected_match"]=expected_match;
      report["expected_file"]=expected.string();
    }
    report["success"]=repeat_match && expected_match;
    std::cout << report.dump(2) << '\n';
    return repeat_match && expected_match ? 0 : 1;
  } catch (const std::exception & error) {
    std::cout << Json{{"success",false},{"error",error.what()}}.dump(2) << '\n';
    return 2;
  }
}
