#include <chrono>
#include <opencv2/opencv.hpp>
#include <unordered_map>
#include <limits>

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
#include "tools/trajectory.hpp"

const std::string keys =
  "{help h usage ? | | 输出命令行参数说明}"
  "{@config-path   | | yaml配置文件路径 }";

using namespace std::chrono_literals;

Eigen::Vector3d predict_position(
  const auto_aim::Armor &armor,
  const std::unordered_map<int, auto_aim::Armor> &history,
  double lead_time = 0.05
) {
  auto current_pos = armor.position;
  auto it = history.find(armor.id);
  if (it == history.end()) return current_pos;

  auto last_pos = it->second.position;
  auto dt = std::chrono::duration<double>(armor.timestamp - it->second.timestamp).count();
  if (dt <= 0.001) return current_pos;

  Eigen::Vector3d velocity = (current_pos - last_pos) / dt;
  return current_pos + velocity * lead_time;
}

std::pair<auto_aim::Armor, Eigen::Vector3d> select_best_predicted(
  const std::vector<std::pair<auto_aim::Armor, Eigen::Vector3d>> &predicted_armors
) {
  double min_dist = std::numeric_limits<double>::max();
  std::pair<auto_aim::Armor, Eigen::Vector3d> best = {predicted_armors.front().first, predicted_armors.front().second};

  for (const auto & [armor, pos] : predicted_armors) {
    double dist = pos.norm();
    if (dist < min_dist) {
      min_dist = dist;
      best = {armor, pos};
    }
  }

  return best;
}

int main(int argc, char * argv[])
{
  cv::CommandLineParser cli(argc, argv, keys);
  auto config_path = cli.get<std::string>("@config-path");
  if (cli.has("help") || !cli.has("@config-path")) {
    cli.printMessage();
    return 0;
  }

  // 初始化工具类
  tools::Exiter exiter;
  tools::Plotter plotter;

  // 初始化io类
  io::Camera camera(config_path);
  io::Gimbal gimbal(config_path);

  // 初始化auto_aim类
  auto_aim::YOLO yolo(config_path, true);
  auto_aim::Solver solver(config_path);

  cv::Mat img;
  Eigen::Quaterniond q;
  std::chrono::steady_clock::time_point t;

  std::unordered_map<int, auto_aim::Armor> armor_history;
  std::unordered_map<auto_aim::ArmorName, int> shots_fired_per_armor;
  static int frame_count = 0;

  while (!exiter.exit()) {
    camera.read(img, t);
    q = gimbal.q(t);
    solver.set_R_gimbal2world(q);

    auto armors = yolo.detect(img);
    if (armors.empty()) continue;

    for (auto & armor : armors) {
      armor.timestamp = t;
      armor.id = armor.class_id;  
      armor.position = armor.xyz_in_world;

      solver.solve(armor);
      armor.timestamp = t;  
    }

    std::vector<std::pair<auto_aim::Armor, Eigen::Vector3d>> predicted;
    for (auto & armor : armors) {
      auto pred = predict_position(armor, armor_history);
      predicted.emplace_back(armor, pred);
    }

    auto [target, target_pos] = select_best_predicted(predicted);
    auto yaw_pitch = tools::xyz2ypd(target_pos);
    float yaw = yaw_pitch[0];
    //using trajectory.cpp for gravity
    double dx = std::sqrt(std::pow(target_pos.x(), 2) + std::pow(target_pos.y(), 2));
    double dz = target_pos.z();  
    tools::Trajectory traj(28.0, dx, dz);  

    if (traj.unsolvable) continue;
    float pitch = traj.pitch;


    frame_count++;
    bool fire = false;
    if (shots_fired_per_armor[target.name] < 10 && frame_count % 30 == 0) {
      fire = true;
      shots_fired_per_armor[target.name]++;
    }
    
    //shoots (hopefully)
    gimbal.send(true, fire, yaw, pitch);
    cv::imshow("Camera Feed with Detections", img);
    int key = cv::waitKey(1) & 0xFF;
    std::cout << frame_count, shots_fi << std::endl;

    nlohmann::json log_data;
    log_data["yaw"] = yaw;
    log_data["pitch"] = pitch;
    plotter.plot(log_data);

    armor_history[target.id] = target;
  }

  return 0;
}
