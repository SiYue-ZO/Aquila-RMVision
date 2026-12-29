#include "app.hpp"
#include "calibration_state.hpp"
#include "control_loop.hpp"

#include <array>
#include <atomic>
#include <csignal>
#include <filesystem>
#include <fstream>
#include <iostream>
#include <memory>
#include <nlohmann/json.hpp>
#include <opencv2/imgproc.hpp>
#include <yaml-cpp/yaml.h>

#include "io/camera.hpp"
#include "io/gimbal/pose_provider.hpp"
#include "tasks/auto_aim/solver.hpp"
#include "tasks/auto_aim/tracker.hpp"
#include "tasks/bpu/bayer_to_nv12.h"
#include "tasks/bpu/bpu_detector.hpp"
#include "web/debug_server.hpp"

namespace vision
{
namespace
{
volatile std::sig_atomic_t stopping = 0;
double elapsed(Clock::time_point time) {
  return std::chrono::duration<double,std::milli>(Clock::now() - time).count();
}
void drawQuad(cv::Mat & nv12, const std::vector<cv::Point2f> & quad, cv::Scalar chroma, int luma=235) {
  if (quad.size() != 4) return;
  const int w = nv12.cols, h = nv12.rows * 2 / 3;
  cv::Mat y(h,w,CV_8UC1,nv12.data), uv(h/2,w/2,CV_8UC2,nv12.ptr(h));
  std::vector<cv::Point> points, half;
  for (const auto & p : quad) {
    if (!std::isfinite(p.x) || !std::isfinite(p.y)) return;
    const auto x = cvRound(std::clamp(p.x, -2.f*w, 3.f*w));
    const auto z = cvRound(std::clamp(p.y, -2.f*h, 3.f*h));
    points.emplace_back(x,z); half.emplace_back(x/2,z/2);
  }
  cv::polylines(y,points,true,cv::Scalar(luma),2,cv::LINE_8);
  cv::polylines(uv,half,true,chroma,1,cv::LINE_8);
}
std::filesystem::path resource(const std::filesystem::path & config, const std::string & value) {
  auto path = std::filesystem::path(value);
  if (path.is_absolute()) return path;
  return config.parent_path().parent_path() / path;
}
struct Slot {
  cv::Mat nv12;
  io::CameraFrame frame;
  std::optional<PoseSample> pose;
  bool busy = false;
};
}

int runApp(const std::string & path, double duration_s, const std::string & dump_path)
{
  stopping = 0;
  std::signal(SIGINT, [](int) { stopping = 1; });
  std::signal(SIGTERM, [](int) { stopping = 1; });
  const auto config = std::filesystem::absolute(path);
  const auto yaml = YAML::LoadFile(config.string());
  if (!yaml["planning_only"] || !yaml["planning_only"].as<bool>())
    throw std::runtime_error("Only planning_only=true is supported until the MCU wire contract exists");
  const double ttl = yaml["target_ttl_ms"] ? yaml["target_ttl_ms"].as<double>() : 100;
  const double speed = yaml["bullet_speed_mps"] ? yaml["bullet_speed_mps"].as<double>() : 22;
  if (!std::isfinite(ttl) || ttl < 10 || ttl > 1000 || !std::isfinite(speed) || speed < 10 || speed > 25)
    throw std::runtime_error("Invalid target TTL or configured bullet speed");
  cv::setNumThreads(1);
  web::Config web_config;
  if (const auto node = yaml["web"]) {
    if (node["enabled"]) web_config.enabled = node["enabled"].as<bool>();
    if (node["port"]) web_config.port = node["port"].as<uint16_t>();
    if (node["fps"]) web_config.fps = node["fps"].as<int>();
    if (node["max_width"]) web_config.max_width = node["max_width"].as<int>();
    if (node["prefer_vpu"]) web_config.prefer_vpu = node["prefer_vpu"].as<bool>();
  }
  web::DebugServer web(web_config);
  if (!web.start()) throw std::runtime_error("Web startup failed: " + web.lastError());
  io::Camera camera(config.string());
  const auto model = resource(config, yaml["model_path"].as<std::string>());
  if (!std::filesystem::is_regular_file(model)) throw std::runtime_error("Missing BPU model: " + model.string());
  bpu::BpuDetector detector(config.string(), false, model.string());
  detector.setResizeThreads(4);
  detector.setResizeBackend(false);
  ControlLoop control(config.string(), yaml["auto_fire"].as<bool>(), ttl, speed);
  const auto started = Clock::now();
  std::unique_ptr<ReplayPoseProvider> replay;
  const std::string pose_mode = yaml["pose"] && yaml["pose"]["mode"] ?
    yaml["pose"]["mode"].as<std::string>() : "none";
  if (pose_mode == "replay")
    replay = std::make_unique<ReplayPoseProvider>(
      resource(config,yaml["pose"]["replay_file"].as<std::string>()).string(), started);
  else if (pose_mode != "none") throw std::runtime_error("pose.mode must be none or replay");

  std::unique_ptr<auto_aim::Solver> solver;
  std::unique_ptr<auto_aim::Tracker> tracker;
  std::array<Slot,2> slots;
  int sequence = 0;
  uint64_t results = 0, failures = 0, total_detections = 0;
  bool faulted = false, dump_saved = false;
  std::string error, cal_error = "not_calibrated";
  nlohmann::json detections = nlohmann::json::array();
  double frame_age = 0, process_ms = 0;
  auto last_log = started;
  nlohmann::json status;
  auto publishStatus = [&]() {
    const auto cs = camera.status();
    const auto ws = web.stats();
    status = {{"mode", "planning_only"}, {"hardware_tx", false},
      {"camera", {{"online",cs.online},{"model",cs.model},{"sn",cs.serial},
        {"width",cs.width},{"height",cs.height},{"pixel_format",cs.pixel_format},
        {"error",cs.error},{"received",cs.received},{"overwritten",cs.overwritten},
        {"reconnects",cs.reconnects},{"timestamp_source",cs.timestamp_source}}},
      {"bpu", {{"model",model.filename().string()},{"faulted",faulted},{"error",error},
        {"results",results},{"failures",failures},{"detections_total",total_detections}}},
      {"pose", {{"source",pose_mode},{"simulated",bool(replay)}}},
      {"calibration",{{"valid",cal_error.empty()},{"reason",cal_error}}},
      {"frame",{{"age_ms",frame_age},{"process_ms",process_ms},
        {"fps",results / std::max(0.001,elapsed(started)/1000.0)}}},
      {"detections",detections},
      {"preview",{{"encoded",ws.encoded},{"errors",ws.encode_failures},
        {"clients",ws.stream_clients},{"rejected",ws.rejected_clients}}}};
    web.setStatus(status.dump(),control.status().dump());
  };
  publishStatus();
  while (!stopping && (duration_s <= 0 || elapsed(started) < duration_s*1000)) {
    io::CameraFrame frame;
    const bool got_frame = camera.readFrame(frame,std::chrono::milliseconds(100));
    const auto tick = Clock::now();
    if (!got_frame) {
      control.clear("camera_timeout");
      detections = nlohmann::json::array();
      if (tracker) tracker->reset();
      if (!faulted && detector.collect() == bpu::CollectStatus::FAULTED) faulted = true;
    } else if (!faulted) {
      const int index = sequence % 2;
      if (!slots[index].busy) {
        auto & slot = slots[index];
        slot.frame = frame;
        slot.pose = replay ? replay->at(frame.timestamp) : std::nullopt;
        slot.nv12.create(frame.raw8.rows*3/2,frame.raw8.cols,CV_8UC1);
        bpu::bayer_to_nv12(frame.raw8.data,frame.raw8.step,slot.nv12.data,frame.raw8.cols,
          frame.raw8.rows,static_cast<bpu::BayerPattern>(frame.bayer));
        bpu::Attitude attitude;
        if (slot.pose) {
          const auto q = slot.pose->orientation;
          attitude.quat_w=q.w(); attitude.quat_x=q.x(); attitude.quat_y=q.y(); attitude.quat_z=q.z();
        }
        const auto submitted = detector.submit(slot.nv12,sequence,attitude,frame.timestamp);
        if (submitted == bpu::SubmitStatus::ACCEPTED) { slot.busy=true; ++sequence; }
        else if (submitted == bpu::SubmitStatus::FAULTED) faulted=true;
        else if (submitted != bpu::SubmitStatus::BUSY) { ++failures; error="submit_failed"; control.clear(error); }
      }
    }

    auto result = faulted ? bpu::DetectResult{} : detector.fetch();
    if (result.state != bpu::DetectResult::NOT_READY) {
      auto & slot = slots.at(result.frame_id % 2);
      slot.busy = false;
      if (result.state == bpu::DetectResult::FAILED) {
        ++failures; error="inference_failed"; control.clear(error);
        if (tracker) tracker->reset();
      } else {
        ++results;
        error.clear();
        frame_age = elapsed(result.timestamp);
        total_detections += result.armors.size();
        detections = nlohmann::json::array();
        cv::Mat overlay = slot.nv12.clone();
        for (const auto & armor : result.armors) {
          nlohmann::json points = nlohmann::json::array();
          for (const auto & p : armor.points) points.push_back({p.x,p.y});
          detections.push_back({{"name",auto_aim::ARMOR_NAMES.at(armor.name)},
            {"color",auto_aim::COLORS.at(armor.color)},{"confidence",armor.confidence},{"points",points}});
          drawQuad(overlay,armor.points,armor.color==auto_aim::Color::red ? cv::Scalar(90,240) : cv::Scalar(240,110));
        }
        const auto cs = camera.status();
        cal_error = calibrationError(yaml,slot.frame.camera_sn,slot.frame.raw8.cols,slot.frame.raw8.rows,
          io::bayerName(slot.frame.bayer),cs.flip,slot.frame.offset_x,slot.frame.offset_y);
        if (got_frame && cs.online && cal_error.empty() && slot.pose && frame_age <= ttl) {
          if (!solver) {
            solver=std::make_unique<auto_aim::Solver>(config.string());
            tracker=std::make_unique<auto_aim::Tracker>(config.string(),*solver);
          }
          solver->set_R_gimbal2world(slot.pose->orientation);
          tracker->set_image_size(slot.frame.raw8.size());
          auto targets = tracker->track(result.armors,result.timestamp);
          if (targets.empty()) control.clear("no_target");
          else {
            control.publish(targets.front(),slot.pose->timestamp);
            for (const auto & xyza : targets.front().armor_xyza_list())
              drawQuad(overlay,solver->reproject_armor(xyza.head<3>(),xyza[3],
                targets.front().armor_type,targets.front().name),cv::Scalar(44,21),150);
            const auto plan = control.status();
            if (plan.contains("aim_xyza") && plan.value("planned_control",false)) {
              const auto p = plan["aim_xyza"].get<std::vector<double>>();
              drawQuad(overlay,solver->reproject_armor({p[0],p[1],p[2]},p[3],
                targets.front().armor_type,targets.front().name),cv::Scalar(85,255),76);
            }
          }
        } else {
          control.clear(!got_frame || !cs.online ? "camera_timeout" :
            !cal_error.empty() ? cal_error : !slot.pose ? "no_pose" : "expired");
          if (tracker) tracker->reset();
        }
        web.publish(slot.nv12,overlay,slot.frame.frame_id);
        if (!dump_path.empty() && !dump_saved) {
          const auto parent=std::filesystem::path(dump_path).parent_path();
          if (!parent.empty()) std::filesystem::create_directories(parent);
          std::ofstream out(dump_path+".nv12",std::ios::binary);
          out.write(reinterpret_cast<const char*>(slot.nv12.data),slot.nv12.total());
          if (!out) throw std::runtime_error("Could not write diagnostic NV12 snapshot");
          std::ofstream meta(dump_path+".frame.json");
          meta << nlohmann::json{{"width",slot.nv12.cols},{"height",slot.nv12.rows*2/3},
            {"detections",detections},{"timestamp_source",slot.frame.timestamp_source}}.dump(2);
          if (!meta) throw std::runtime_error("Could not write diagnostic frame metadata");
          dump_saved=true;
        }
      }
    }
    if (faulted) {
      error="bpu_fault_restart_required"; control.clear(error);
      if (got_frame) {
        cv::Mat preview(frame.raw8.rows*3/2,frame.raw8.cols,CV_8UC1);
        bpu::bayer_to_nv12(frame.raw8.data,frame.raw8.step,preview.data,frame.raw8.cols,
          frame.raw8.rows,static_cast<bpu::BayerPattern>(frame.bayer));
        web.publish(preview,preview,frame.frame_id);
      }
    }
    process_ms=elapsed(tick);
    publishStatus();
    if (elapsed(last_log) >= 2000) {
      std::cout << "[status] " << status.dump() << std::endl;
      last_log=Clock::now();
    }
  }
  control.clear("stopped");
  publishStatus();
  if (!dump_path.empty()) {
    std::ofstream out(dump_path);
    out << status.dump(2);
    if (!out) throw std::runtime_error("Could not write final diagnostic status");
  }
  camera.stop();
  web.stop();
  return results > 0 && !faulted ? 0 : 2;
}
}  // namespace vision
