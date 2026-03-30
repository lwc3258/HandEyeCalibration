#include <iostream>
#include <vector>
#include <string>
#include <fstream> // Required for file input/output
#include <sstream> // Required for string parsing
#include <filesystem>
#include "../CalibrationCore/CalibrationCore.h"

namespace fs = std::filesystem;
using namespace std;
using namespace CalibCore;

string configFilePath = "./Data/config.txt";
string PoseFilePath = "./Data/poses.csv";
string PointCloudPath = "./Data/point_cloud_mech";  // 替换为你的文件夹路径

void printUsage() {
    std::cout << "========================================\n";
    std::cout << "  Camera Calibration Test Program\n";
    std::cout << "========================================\n\n";
    std::cout << "Usage:\n";
    std::cout << "  1. Prepare calibration images in images/ folder\n";
    std::cout << "  2. Prepare pose data poses.csv\n";
    std::cout << "  3. Run the program\n\n";
}

void loadFileNames(string folder_path, vector<string>& fileNames)
{
    try {
        for (const auto& entry : fs::directory_iterator(folder_path)) {
            
            fileNames.push_back(folder_path + "/" + entry.path().filename().string());
            
            std::cout << entry.path().filename().string() << std::endl;  // 只显示文件名
            // 如果要完整路径：entry.path().string()
        }
    }
    catch (const fs::filesystem_error& ex) {
        std::cerr << "Error accessing directory: " << ex.what() << std::endl;
    }
}

bool loadConfig(const std::string& filename, PatternConfig& config) {
    std::ifstream file(filename);
    if (!file.is_open()) {
        std::cerr << "[ERROR] Could not open config file: " << filename << std::endl;
        return false;
    }

    std::string line;
    while (std::getline(file, line)) {
        // Skip comments and empty lines
        if (line.empty() || line[0] == '#') {
            continue;
        }

        std::stringstream ss(line);
        std::string key;
        std::string value_str;

        // Split key and value by '='
        if (std::getline(ss, key, '=') && std::getline(ss, value_str)) {
            // Trim whitespace (simple approach for this example)
            key.erase(0, key.find_first_not_of(" \t"));
            key.erase(key.find_last_not_of(" \t") + 1);
            value_str.erase(0, value_str.find_first_not_of(" \t"));
            value_str.erase(value_str.find_last_not_of(" \t") + 1);

            if (key == "PATTERN_WIDTH") {
                try {
                    config.pattern_size.width = std::stoi(value_str);
                }
                catch (...) { std::cerr << "[ERROR] Invalid PATTERN_WIDTH value: " << value_str << std::endl; }
            }
            else if (key == "PATTERN_HEIGHT") {
                try {
                    config.pattern_size.height = std::stoi(value_str);
                }
                catch (...) { std::cerr << "[ERROR] Invalid PATTERN_HEIGHT value: " << value_str << std::endl; }
            }
            else if (key == "FEATURE_SIZE_MM") {
                try {
                    config.feature_size = std::stod(value_str);
                }
                catch (...) { std::cerr << "[ERROR] Invalid FEATURE_SIZE_MM value: " << value_str << std::endl; }
            }
            else if (key == "IMAGE_QUALITY_THRESHOLD") { // <--- 新增解析
                try {
                    config.quality_threshold = std::stod(value_str);
                }
                catch (...) { std::cerr << "[ERROR] Invalid IMAGE_QUALITY_THRESHOLD value: " << value_str << std::endl; }
            }
        }
    }
    std::cout << "[LOG] Configuration loaded from " << filename << std::endl;
    return true;
}

int main() {
    printUsage();

    // Create calibrator
    CameraCalibrator calibrator;

    // Set pattern configuration
    PatternConfig config;
    config.type = PatternType::CHESSBOARD;

    //config.pattern_size = cv::Size(11, 8);  // 12x9 chessboard
    //config.feature_size = 25.0;  // 25mm square

    // 加载点云文件名。
    //vector<string> cloud_paths;
    //loadFileNames(PointCloudPath, cloud_paths);

    if (!loadConfig(configFilePath, config)) 
    {

    }
    else {
        std::cout << "[WARNING] Load pattern param failed.\n";

        // Use default values if loading fails
        std::cout << "[WARNING] Using default pattern configuration.\n";
        config.pattern_size = cv::Size(11, 8); // Default: 12x9 chessboard (11x8 internal corners)
        config.feature_size = 25.0;            // Default: 25mm square

        std::cout << "[LOG] Loaded Pattern Size: " << config.pattern_size.width << "x" << config.pattern_size.height
            << " | Feature Size: " << config.feature_size << " | Quality_threshold: " << config.quality_threshold << " mm\n";
    }

    calibrator.setPatternConfig(config);

    // Set log callback
    calibrator.setLogCallback([](const std::string& msg) {
        std::cout << "[LOG] " << msg << std::endl;
        });

    // Set progress callback
    calibrator.setProgressCallback([](int current, int total, const std::string& msg) {
        std::cout << "\r[" << current << "/" << total << "] " << msg << std::flush;
        if (current == total) std::cout << std::endl;
        });

    // ========================================
    // Example 1: Calibrate camera intrinsic only
    // ========================================

    std::cout << "\n========================================\n";
    std::cout << "Example 1: Camera Intrinsic Calibration\n";
    std::cout << "========================================\n\n";

    std::vector<std::string> image_paths;

    // Method A: Manually specify image paths
    image_paths = {
        "Data/images/calib_001.png",
        "Data/images/calib_002.png",
        "Data/images/calib_003.png",
        "Data/images/calib_004.png",
        "Data/images/calib_005.png",
        "Data/images/calib_006.png",
        "Data/images/calib_007.png",
        "Data/images/calib_008.png",
        "Data/images/calib_009.png",
        "Data/images/calib_010.png"
    };

    // Method B: Auto-load from folder (if exists)
    std::vector<std::string> folder_images;
    int count = loadImagesFromFolder("./Data/images", folder_images, ".png");
    if (count > 0) {
        std::cout << "Loaded " << count << " images from folder\n";
        image_paths = folder_images;
    }

    bool success = false;
    //Execute intrinsic calibration
    //IntrinsicResult intrinsic;
    //success = calibrator.calibrateFromImages(image_paths, intrinsic);

    //if (success) {
    //    std::cout << "\n✓ Intrinsic calibration successful!\n\n";
    //    std::cout << "Camera intrinsic matrix:\n" << intrinsic.camera_matrix << "\n\n";
    //    std::cout << "Distortion coefficients:\n" << intrinsic.dist_coeffs.t() << "\n\n";
    //    std::cout << "Reprojection error: " << intrinsic.reprojection_error << " pixels\n";

    //    // Save intrinsic
    //    calibrator.saveIntrinsic("camera_intrinsic.yaml", intrinsic);
    //    std::cout << "\nIntrinsic saved to: camera_intrinsic.yaml\n";
    //}
    //else {
    //    std::cout << "\n✗ Intrinsic calibration failed!\n";
    //    std::cout << "Please check:\n";
    //    std::cout << "  1. Image paths are correct\n";
    //    std::cout << "  2. Have enough valid images (>=8)\n";
    //    std::cout << "  3. Pattern configuration is correct\n";
    //    return -1;
    //}

    // ========================================
    // Example 2: Hand-eye calibration (requires robot poses)
    // ========================================

    std::cout << "\n========================================\n";
    std::cout << "Example 2: Hand-Eye Calibration\n";
    std::cout << "========================================\n\n";

    // Load camera intrinsic.
    cv::Mat cameraMatrix, distCoeffs;

    IntrinsicResult intrinsic;
    calibrator.loadIntrinsic("./Data/camera_intrinsic.yaml", intrinsic);
    std::cout << "Camera matrix:\n" << intrinsic.camera_matrix << std::endl;
    std::cout << "\nDist coeffs:" << intrinsic.dist_coeffs << std::endl;

    //IntrinsicResult intrinsic;
    cameraMatrix = intrinsic.camera_matrix;
    distCoeffs = intrinsic.dist_coeffs;

    // Load robot poses from CSV
    std::vector<Eigen::Matrix4d> robot_poses;
    bool poses_loaded = loadRobotPosesFromCSV(PoseFilePath, robot_poses);
    if (poses_loaded && robot_poses.size() == image_paths.size()) {
        std::cout << "\nLoaded " << robot_poses.size() << " robot poses\n";

        // Execute hand-eye calibration
        HandEyeResult hand_eye;
        success = calibrator.calibrateHandEyeFromImages(
            image_paths, robot_poses, intrinsic, hand_eye
        );

        if (success) {
            std::cout << "\n✓ Hand-eye calibration successful!\n\n";
            std::cout << "Hand-eye transformation matrix (camera to flange):\n";
            std::cout << hand_eye.hand_eye_matrix << "\n\n";
            std::cout << "Calibration error: " << hand_eye.calibration_error << " mm\n";

            // 手眼矩阵用四元数表示。
            Eigen::Quaterniond quat;
            Eigen::Vector3d translation;
            calibrator.MatrixToQuaternion(hand_eye.hand_eye_matrix, quat, translation);
            std::cout << "Hand-eye quaternion:" << quat << std::endl;
            std::cout << "Hand-eye translation:" << translation.transpose() << std::endl;

            // Save complete result
            CalibrationResult full_result;
            full_result.intrinsic = intrinsic;
            full_result.hand_eye = hand_eye;
            full_result.total_frames = static_cast<int>(image_paths.size());

            calibrator.saveCalibration("./Output/calibration_result.yaml", full_result);
            std::cout << "\nComplete calibration result saved to: calibration_result.yaml\n";

            // Generate report
            generateCalibrationReport("./Output/calibration_report.json", full_result);
            std::cout << "Calibration report saved to: calibration_report.json\n";

        }
        else {
            std::cout << "\n✗ Hand-eye calibration failed!\n";
        }

    }
    else if (!poses_loaded) {
        std::cout << "poses.csv not found, skipping hand-eye calibration\n";
        std::cout << "Prepare poses.csv file for hand-eye calibration\n";
    }
    else {
        std::cout << "Warning: Image count and pose count mismatch\n";
        std::cout << "  Images: " << image_paths.size() << "\n";
        std::cout << "  Poses: " << robot_poses.size() << "\n";
    }

    // 提前返回，后面代码不执行。
    return 0;

    // ========================================
    // Example 3: One-step complete calibration (shortcut)
    // ========================================

    std::cout << "\n========================================\n";
    std::cout << "Example 3: One-Step Complete Calibration\n";
    std::cout << "========================================\n\n";

    if (poses_loaded && robot_poses.size() == image_paths.size()) {
        CalibrationResult complete_result;
        success = calibrator.calibrateComplete(
            image_paths, robot_poses, complete_result
        );

        if (success) {
            std::cout << "\n✓ Complete calibration successful!\n";
            std::cout << "Total time: " << complete_result.total_time_ms / 1000.0 << " seconds\n";
        }
    }

    // ========================================
    // Example 4: Single image detection test
    // ========================================

    std::cout << "\n========================================\n";
    std::cout << "Example 4: Single Image Detection Test\n";
    std::cout << "========================================\n\n";

    if (!image_paths.empty()) {
        cv::Mat test_image = cv::imread(image_paths[0]);
        if (!test_image.empty()) {
            std::vector<cv::Point2f> image_points;
            std::vector<cv::Point3f> object_points;

            bool detected = calibrator.detectPattern(
                test_image, image_points, object_points
            );

            std::cout << "Test image: " << image_paths[0] << "\n";
            std::cout << "Detection result: " << (detected ? "Success" : "Failed") << "\n";

            if (detected) {
                std::cout << "Detected " << image_points.size() << " corner points\n";

                // Evaluate quality
                double quality = calibrator.evaluateImageQuality(test_image, image_points);
                std::cout << "Image quality score: " << quality << "\n";

                // Visualize
                cv::Mat display = calibrator.drawDetectionResult(
                    test_image, image_points, detected
                );

                cv::imwrite("detection_result.png", display);
                std::cout << "Detection result saved to: detection_result.png\n";

                // If intrinsic is available, estimate pose
                if (intrinsic.is_valid) {
                    Eigen::Matrix4d pose;
                    bool pose_estimated = calibrator.estimatePose(
                        image_points, object_points, intrinsic, pose
                    );

                    if (pose_estimated) {
                        std::cout << "\nPattern pose (camera coordinate system):\n";
                        std::cout << pose << "\n";
                    }
                }
            }
        }
    }

    std::cout << "\n========================================\n";
    std::cout << "Test completed!\n";
    std::cout << "========================================\n\n";

    std::cout << "Press Enter to exit...";
    std::cin.get();

    return 0;
}