#include <chrono>
#include <opencv2/opencv.hpp>

#include "io/camera.hpp"
#include "io/gimbal/gimbal.hpp"
#include "tasks/auto_aim/solver.hpp"
#include "tasks/auto_aim/yolo.hpp"
#include "tasks/auto_aim/target.hpp"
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

enum SpeedLevel { LOW, MEDIUM, HIGH };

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

  std::optional<auto_aim::Target> target_tracker;
  Eigen::VectorXd P0_diag(11);
  P0_diag << 1, 1, 1, 1, 1, 1, 1, 1, 1, 1, 1;
  Eigen::MatrixXd P0 = P0_diag.asDiagonal();
  
  const double bullet_speed = 21.1; //for traj
  const double fire_tolerance = 0.1; //for good fire

  while (!exiter.exit()) {
    camera.read(img, t);
    q = gimbal.q(t);
    solver.set_R_gimbal2world(q); //take the current gimball

    auto armors = yolo.detect(img);
    if (armors.empty()) continue;

    for (auto & armor : armors) {
      armor.timestamp = t;
      solver.solve(armor);
    }

    auto & armor = armors.front();
    std::cout << "[DEBUG] armor.xyz_in_world: " << armor.xyz_in_world.transpose() << std::endl; //needed debugers because of lack of knowledge of changing target.cpp


    
    if (!target_tracker.has_value()) {
      target_tracker.emplace(armor, t, P0, 0.2, 4);
      std::cout << "[DEBUG] EKF initialized." << std::endl;
    } else {
      target_tracker->predict(t);
      target_tracker->update(armor);
    }

    const auto & x = target_tracker->ekf_x();
    std::cout << "[DEBUG] EKF state: " << x.transpose() << std::endl;

    double current_angle = x[6];
    double angular_velocity = x[7];
    double r = x[8];

    if (!std::isfinite(current_angle) || !std::isfinite(angular_velocity) || !std::isfinite(r)) {
      std::cerr << "[ERROR] Invalid EKF state: angle=" << current_angle
                << ", angular_velocity=" << angular_velocity << ", r=" << r << std::endl;
      continue; 
    }

    Eigen::Vector3d centered_pos = armor.xyz_in_world;
    if (armor.type == auto_aim::ArmorType::big) {
      centered_pos[1] -= 0.230 / 2.0;
    } else {
      centered_pos[1] -= 0.135 / 2.0;
    }

    double dx = std::sqrt(std::pow(centered_pos.x(), 2) + std::pow(centered_pos.y(), 2));
    double dz = centered_pos.z();

    tools::Trajectory traj(bullet_speed, dx, dz);
    if (traj.unsolvable) {
      std::cerr << "[ERROR] Trajectory unsolvable." << std::endl;
      continue;
    }

    double flight_time = traj.fly_time;
    float corrected_pitch = -traj.pitch; //after the shooting it has shown opposite 

    std::cout << "[DEBUG] flight_time: " << flight_time << ", pitch: " << corrected_pitch << std::endl;

    double target_angle = tools::limit_rad(current_angle + angular_velocity * flight_time);
    double predicted_angle = std::atan2(centered_pos.y(), centered_pos.x());

    if (!std::isfinite(target_angle) || !std::isfinite(predicted_angle)) {
      std::cerr << "[ERROR] Invalid angle computation." << std::endl;
      continue;
    }

    bool aligned = std::abs(tools::limit_rad(predicted_angle - target_angle)) < fire_tolerance; //finding correct to shoot
    //normally the bool fire = aligned to know when to shoot however later on certain problems arose and the idea has been disbanded 
    double x_pred = centered_pos[0] - r * std::cos(target_angle);
    double y_pred = centered_pos[1] - r * std::sin(target_angle);
    double z_pred = centered_pos[2];
    Eigen::Vector3d predicted_pos(x_pred, y_pred, z_pred); //using the target angle to get a predicted position 

    std::cout << "[DEBUG] predicted_pos: " << predicted_pos.transpose() << std::endl;

    if (!predicted_pos.allFinite()) {
      std::cerr << "[ERROR] predicted_pos contains NaN or Inf." << std::endl;
      continue;
    }

    auto yaw_pitch = tools::xyz2ypd(predicted_pos);
    float yaw = yaw_pitch[0];

    if (!std::isfinite(yaw)) {
      std::cerr << "[ERROR] yaw is NaN." << std::endl;
      continue;
    }

    SpeedLevel current_level;
    if (angular_velocity < 5.0) current_level = LOW;
    else if (angular_velocity < 7.0) current_level = MEDIUM;
    else current_level = HIGH; //used this part when I assumed the homework to be continous between speeds 
    //and that the robot would need to count how many bullets it shoot

    bool fire = true; 

    gimbal.send(true, fire, yaw, corrected_pitch);

    nlohmann::json log_data;
    log_data["yaw"] = yaw;
    log_data["pitch"] = corrected_pitch;
    log_data["angular_velocity"] = angular_velocity;
    plotter.plot(log_data);
  }

  return 0;
}
