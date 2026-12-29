add_subdirectory(planner/tinympc)
add_library(auto_aim STATIC
  armor.cpp armor_corner_refiner.cpp solver.cpp target.cpp tracker.cpp planner/planner.cpp)
target_include_directories(auto_aim PUBLIC ${PROJECT_SOURCE_DIR})
target_link_libraries(auto_aim PUBLIC tinympcstatic Eigen3::Eigen yaml-cpp ${OpenCV_LIBS} fmt::fmt spdlog::spdlog)
