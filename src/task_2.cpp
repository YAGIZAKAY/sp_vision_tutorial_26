#include <chrono>
#include <opencv2/opencv.hpp>
#include <map>

#include "io/camera.hpp"
#include "io/gimbal/gimbal.hpp"
#include "tasks/auto_aim/solver.hpp"
#include "tasks/auto_aim/yolo.hpp"
#include "tools/img_tools.hpp"
#include "tools/logger.hpp"
#include "tools/math_tools.hpp"
#include "tools/plotter.hpp"
#include "tools/recorder.hpp"
#include "tools/exiter.hpp"

const std::string keys =
  "{help h usage ? | | 输出命令行参数说明}"
  "{@config-path   | | yaml配置文件路径 }";

using namespace std::chrono_literals;

int main(int argc, char * argv[])
{
  cv::CommandLineParser cli(argc, argv, keys);
  auto config_path = cli.get<std::string>("@config-path");
  if (cli.has("help") || !cli.has("@config-path")) {
    cli.printMessage();
    return 0;
  }

  tools::Exiter exiter;
  tools::Plotter plotter;

  io::Camera camera(config_path);
  io::Gimbal gimbal(config_path);

  auto_aim::YOLO yolo(config_path, true);
  auto_aim::Solver solver(config_path);

  cv::Mat img;
  Eigen::Quaterniond q;
  std::chrono::steady_clock::time_point t;

  int frame_count = 0;
  std::map<std::pair<int, int>, int> shot_map;  

  while (!exiter.exit()) {
    camera.read(img, t);
    q = gimbal.q(t);
    solver.set_R_gimbal2world(q);

    auto armors = yolo.detect(img, frame_count++);
    if (armors.empty()) continue;

    auto target_armor = armors.front();
    solver.solve(target_armor);

    //at start a rectangle has been used for shooting however a center point proved to be more effective
    cv::Point2f center(0.f, 0.f);
    for (const auto & pt : target_armor.points) {
      center += pt;
    }
    center *= (1.f / 4.f);
    cv::circle(img, center, 5, cv::Scalar(0, 255, 0), -1); 

    Eigen::Vector3d center_world = target_armor.xyz_in_world;
    if (target_armor.type == auto_aim::ArmorType::big) {
      center_world[1] -= 0.230 / 2.0;  // BIG_ARMOR_WIDTH = 230mm
    } else {
      center_world[1] -= 0.135 / 2.0;  // SMALL_ARMOR_WIDTH = 135mm
    }

    auto yaw_pitch = tools::xyz2ypd(center_world);
    float yaw = yaw_pitch[0];
    float pitch = -yaw_pitch[1];

    //rounding yaw and pitch to get a position map of the shooting points-later learnt that such map 
    //is not needed and the operator will stop the shooting between each position-most of 
    //the code parts for it are trashed
    // int yaw_key = static_cast<int>(std::round(yaw * 10));
    // int pitch_key = static_cast<int>(std::round(pitch * 10));
    // auto key = std::make_pair(yaw_key, pitch_key);

    // int &shots = shot_map[key];

    std::cout << frame_count << std::endl;
    std::cout << "Shooting position (" << yaw_key << ", " << pitch_key << ") shot #" << shots + 1 << std::endl;
    gimbal.send(true, true, yaw, pitch);
    std::this_thread::sleep_for(500ms);
    shots++;
    

    nlohmann::json log_data;
    log_data["yaw"] = yaw;
    log_data["pitch"] = pitch;
    plotter.plot(log_data);
    //for debugging
    cv::imshow("Camera Feed with Detections", img);
    cv::waitKey(1);
  }

  return 0;
}
