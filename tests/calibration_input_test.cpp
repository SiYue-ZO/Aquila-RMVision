#include "calibration/common.hpp"
#include <iostream>
#include <unistd.h>

namespace {
void expect(bool ok, const char * message) {
  if (!ok) throw std::runtime_error(message);
}
template <class F> void rejects(F f, const char * message) {
  bool rejected = false;
  try { f(); } catch (const std::exception &) { rejected = true; }
  expect(rejected, message);
}
void write(const std::filesystem::path & path, const std::string & text) {
  std::ofstream stream(path); stream << text;
  if (!stream) throw std::runtime_error("Could not write test fixture");
}
}

int main() {
  const auto directory = std::filesystem::temp_directory_path() /
      ("sp-calibration-input-" + std::to_string(getpid()));
  struct Cleanup { std::filesystem::path path; ~Cleanup() { std::filesystem::remove_all(path); } } cleanup{directory};
  try {
    std::filesystem::create_directories(directory);
    const auto board_path = directory / "board.yaml";
    const std::string board_text = "pattern_type: chessboard\npattern_cols: 7\npattern_rows: 5\ncenter_distance_mm: 25\n";
    const std::string camera_text = "camera:\n  sn: TEST\n  width: 640\n  height: 480\n  offset_x: 0\n  offset_y: 0\n  flip: false\n";
    const auto runtime = YAML::Load(camera_text);
    write(board_path, board_text);
    calibration::Board board(board_path.string());
    expect(board.frames == 30 && board.interval_s == 1.5 && board.min_motion_px == 40,
           "capture defaults when board omits optional keys");
    write(board_path,board_text+"frames: 12\ninterval_s: 2.25\nmin_motion_px: 55\n");
    const calibration::Board tuned_board(board_path.string());
    expect(tuned_board.frames == 12 && tuned_board.interval_s == 2.25 && tuned_board.min_motion_px == 55,
           "board capture settings are loaded");
    write(board_path,board_text);
    const auto points = board.points();
    expect(points.size() == 35 && points[1].x == 25 && points[7].y == 25,
           "board dimensions and millimeter convention");
    cv::Mat checker(480, 640, CV_8UC1, cv::Scalar(180));
    for (int y=0;y<6;++y) for(int x=0;x<8;++x)
      checker(cv::Rect(120+x*50,90+y*50,50,50)).setTo(((x+y)&1)?255:0);
    std::vector<cv::Point2f> corners;
    expect(board.detect(checker,corners) && corners.size()==35,"detect known synthetic checkerboard");
    rejects([&] { calibration::checkCapture(runtime,directory.string(),board_path.string()); },
            "missing metadata must not silently bind a calibration");
    YAML::Node metadata;
    metadata["camera"]=runtime["camera"];
    metadata["actual_sn"]="TEST";
    metadata["width"]=640; metadata["height"]=480; metadata["bayer"]="RGGB";
    metadata["offset_x"]=0; metadata["offset_y"]=0; metadata["flip"]=false;
    metadata["board"]=YAML::Load(board_text);
    write(directory/"camera.yaml",YAML::Dump(metadata));
    calibration::checkCapture(runtime,directory.string(),board_path.string());
    write(board_path,board_text+"frames: 12\ninterval_s: 2.25\nmin_motion_px: 55\n");
    calibration::checkCapture(runtime,directory.string(),board_path.string());
    write(board_path,board_text);
    auto wrong = YAML::Clone(runtime); wrong["camera"]["sn"]="OTHER";
    rejects([&] {calibration::checkCapture(wrong,directory.string(),board_path.string());},"reject other camera SN");
    wrong = YAML::Clone(runtime); wrong["camera"]["flip"]=true;
    rejects([&] {calibration::checkCapture(wrong,directory.string(),board_path.string());},"reject other flip");
    write(board_path,"pattern_type: chessboard\npattern_cols: 7\npattern_rows: 5\ncenter_distance_mm: 26\n");
    rejects([&] {calibration::checkCapture(runtime,directory.string(),board_path.string());},"reject physical board scale mismatch");
    calibration::checkGeometry(runtime,{640,480});
    calibration::checkImageGeometry(metadata,{640,480});
    rejects([&] {calibration::checkImageGeometry(metadata,{1440,1080});},
            "native geometry samples cannot impersonate a smaller captured dataset");
    rejects([&] {calibration::checkGeometry(runtime,{1280,960});},"reject source resolution mismatch");
    rejects([&] {calibration::images(directory.string());},"reject empty image set");
    cv::imwrite((directory/"1.png").string(),checker);
    cv::imwrite((directory/"3.png").string(),checker);
    rejects([&] {calibration::images(directory.string());},"reject missing sample instead of silently truncating");
    cv::imwrite((directory/"2.png").string(),checker);
    expect(calibration::images(directory.string()).size()==3,"sort complete numbered samples");
    cv::imwrite((directory/"2.jpg").string(),checker);
    rejects([&] {calibration::images(directory.string());},"reject ambiguous PNG/JPEG sample pair");

    // The real connected camera's native geometry; K is a synthetic candidate,
    // explicitly not the camera's measured calibration.
    auto native = YAML::Load("camera: {sn: DA5116210, width: 0, height: 0, offset_x: 0, offset_y: 0, flip: false}\n"
        "camera_matrix: [1200,0,720,0,1200,540,0,0,1]\n"
        "distort_coeffs: [0,0,0,0,0]\n"
        "calibration: {enabled: false, intrinsics_validated: true, camera_sn: DA5116210, width: 1440, height: 1080, bayer: RGGB, offset_x: 0, offset_y: 0, flip: false}\n");
    auto native_capture = YAML::Clone(metadata);
    native_capture["actual_sn"]="DA5116210"; native_capture["width"]=1440; native_capture["height"]=1080;
    calibration::checkIntrinsics(native,native_capture);
    auto invalid = YAML::Clone(native);
    invalid["calibration"]["intrinsics_validated"]=false;
    rejects([&] {calibration::checkIntrinsics(invalid,native_capture);},"reject unreviewed intrinsic candidate");
    invalid = YAML::Clone(native); invalid["camera_matrix"]=YAML::Load("[1,0,0,0,1,0,0,0,1]");
    rejects([&] {calibration::checkIntrinsics(invalid,native_capture);},"reject identity placeholder even if validation flag is set");
    invalid = YAML::Clone(native); invalid["calibration"]["offset_x"]=2;
    rejects([&] {calibration::checkIntrinsics(invalid,native_capture);},"reject same size but changed ROI origin");
    invalid = YAML::Clone(native); invalid["calibration"]["bayer"]="BGGR";
    rejects([&] {calibration::checkIntrinsics(invalid,native_capture);},"reject changed CFA");
    invalid = YAML::Clone(native); invalid["calibration"]["flip"]=true;
    rejects([&] {calibration::checkIntrinsics(invalid,native_capture);},"reject changed image flip");
    invalid = YAML::Clone(native); invalid["calibration"]["camera_sn"]="OTHER";
    rejects([&] {calibration::checkIntrinsics(invalid,native_capture);},"reject other camera calibration");
    invalid = YAML::Clone(native); invalid["camera_matrix"][2]=1440;
    rejects([&] {calibration::checkIntrinsics(invalid,native_capture);},"reject principal point outside native image");
    invalid = YAML::Clone(native); invalid["camera_matrix"][6]=0.5;
    rejects([&] {calibration::checkIntrinsics(invalid,native_capture);},"reject non-camera projective matrix");
    invalid = YAML::Clone(native); invalid["distort_coeffs"][0]=YAML::Load(".nan");
    rejects([&] {calibration::checkIntrinsics(invalid,native_capture);},"reject nonfinite distortion");
    std::cout << "PASS: calibration identity, capture settings, scale, native geometry, placeholder guards and input numbering\n";
    return 0;
  } catch(const std::exception & e) {std::cerr<<e.what()<<'\n';return 1;}
}
