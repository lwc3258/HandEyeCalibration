#include <iostream>
#include <fstream>
#include <vector>
#include <Eigen/Dense>
#include <nlohmann/json.hpp>

using json = nlohmann::json;
using namespace Eigen;

// 结构体存机器人位姿
struct RobotPose {
    Vector3d t;
    Quaterniond q;
};

// 读取 robot_pose.txt，格式: x,y,z,qw,qx,qy,qz
bool loadRobotPoses(const std::string& filename, std::vector<RobotPose>& poses) {
    std::ifstream file(filename);
    if (!file.is_open()) return false;

    poses.clear();
    std::string line;
    while (std::getline(file, line)) {
        if (line.empty()) continue;
        std::stringstream ss(line);
        double x, y, z, qw, qx, qy, qz;
        char comma;
        if (ss >> x >> comma >> y >> comma >> z >> comma >> qw >> comma >> qx >> comma >> qy >> comma >> qz) {
            RobotPose p;
            p.t = Vector3d(x, y, z);
            p.q = Quaterniond(qw, qx, qy, qz);
            poses.push_back(p);
        }
    }
    return !poses.empty();
}

// 读取 CloudCompare 选点，格式: x y z
bool loadCloudPoints(const std::string& filename, std::vector<Vector3d>& points) {
    std::ifstream file(filename);
    if (!file.is_open()) return false;

    points.clear();
    std::string line;
    while (std::getline(file, line)) {
        if (line.empty()) continue;
        double x, y, z;
        std::stringstream ss(line);
        if (ss >> x >> y >> z) {
            points.push_back(Vector3d(x, y, z));
        }
    }
    return !points.empty();
}

// 读取手眼矩阵
bool loadHandEyeMatrix(const std::string& filename, Matrix4d& hand_eye) {
    std::ifstream file(filename);
    if (!file.is_open()) return false;

    json j;
    file >> j;
    auto mat = j["hand_eye_calibration"]["hand_eye_matrix"];
    hand_eye = Matrix4d::Identity();
    for (int i = 0;i < 4;i++)
        for (int k = 0;k < 4;k++)
            hand_eye(i, k) = mat[i][k];
    return true;
}

int main() {
    std::vector<RobotPose> robot_poses;
    std::vector<Vector3d> cloud_points;
    Matrix4d T_flange2camera;

    if (!loadRobotPoses("robot_pose.txt", robot_poses)) {
        std::cerr << "Failed to load robot poses\n";
        return -1;
    }
    if (!loadCloudPoints("cloud_point.txt", cloud_points)) {
        std::cerr << "Failed to load cloud points\n";
        return -1;
    }
    if (!loadHandEyeMatrix("calibration_report.json", T_flange2camera)) {
        std::cerr << "Failed to load hand-eye calibration\n";
        return -1;
    }

    if (robot_poses.size() != cloud_points.size()) {
        std::cerr << "Robot poses and cloud points size mismatch!\n";
        return -1;
    }

    std::cout << "=== Hand-Eye Verification ===\n";
    for (size_t i = 0;i < robot_poses.size();i++) {
        // 构造机器人末端变换矩阵
        Matrix4d T_base2flange = Matrix4d::Identity();
        T_base2flange.block<3, 3>(0, 0) = robot_poses[i].q.toRotationMatrix();
        T_base2flange.block<3, 1>(0, 3) = robot_poses[i].t;

        // 计算点在基坐标系下
        Vector4d P_cam;
        P_cam << cloud_points[i], 1.0;
        Vector4d P_base = T_base2flange * T_flange2camera * P_cam;

        std::cout << "Point " << i + 1 << " base coord: ["
            << P_base(0) << ", "
            << P_base(1) << ", "
            << P_base(2) << "]\n";
    }
    std::cout << "\n按任意键退出...";
    std::cin.get();  // 等待用户输入
    return 0;
}
