#include "pch.h"
#include "CalibrationCore.h"
#include <opencv2/calib3d.hpp>
#include <iostream>
#include <fstream>
#include <chrono>
#include <algorithm>
#define _USE_MATH_DEFINES
#include <cmath>
#include <nlohmann/json.hpp>

using json = nlohmann::json;
namespace fs = std::filesystem;

namespace CalibCore {

    class CameraCalibrator::Impl {
    public:
        PatternConfig pattern_config_;
        ProgressCallback progress_callback_;
        LogCallback log_callback_;

        double getQualityThreshold() const {
            return pattern_config_.quality_threshold; 
        }

        void log(const std::string& message) {
            if (log_callback_) {
                log_callback_(message);
            }
            else {
                std::cout << message << std::endl;
            }
        }

        void reportProgress(int current, int total, const std::string& message) {
            if (progress_callback_) {
                progress_callback_(current, total, message);
            }
        }

        // Generate 3D world points
        std::vector<cv::Point3f> generateObjectPoints() {
            std::vector<cv::Point3f> points;

            for (int i = 0; i < pattern_config_.pattern_size.height; ++i) {
                for (int j = 0; j < pattern_config_.pattern_size.width; ++j) {
                    points.push_back(cv::Point3f(
                        j * pattern_config_.feature_size,
                        i * pattern_config_.feature_size,
                        0.0f
                    ));
                }
            }

            return points;
        }

        // Detect calibration board
        bool detectPatternImpl(
            const cv::Mat& image,
            std::vector<cv::Point2f>& image_points
        );

        // Evaluate image quality
        double evaluateQuality(
            const cv::Mat& image,
            const std::vector<cv::Point2f>& image_points
        );
    };

    struct Point3D {
        float x, y, z;
    };

    struct ColoredPoint3D {
        float x, y, z;
        unsigned char r, g, b;
    };

    class PLYReader {
    
    public:
        std::vector<cv::Point3f> points;

    private:

        std::vector<ColoredPoint3D> colored_points;
        bool has_color = false;
        int vertex_count = 0;

    public:
        bool readPLY(const std::string& filename) {
            std::ifstream file(filename, std::ios::binary);
            if (!file.is_open()) {
                std::cerr << "无法打开文件: " << filename << std::endl;
                return false;
            }

            std::string line;
            bool in_header = true;
            bool in_vertex_element = false;

            // 读取文件头
            while (in_header && std::getline(file, line)) {
                std::istringstream iss(line);
                std::string token;
                iss >> token;

                if (token == "end_header") {
                    in_header = false;
                    break;
                }
                else if (token == "element") {
                    std::string element_type;
                    iss >> element_type;
                    if (element_type == "vertex") {
                        iss >> vertex_count;
                        in_vertex_element = true;
                    }
                    else {
                        in_vertex_element = false;
                    }
                }
                else if (token == "property" && in_vertex_element) {
                    std::string type, name;
                    iss >> type >> name;
                    if (name == "red" || name == "green" || name == "blue") {
                        has_color = true;
                    }
                }
            }

            // 读取顶点数据
            if (has_color) {
                //readColoredVertices(file);
                readVertices(file);
            }
            else {
                readVertices(file);
            }

            file.close();
            return true;
        }

    private:
        void readVertices(std::ifstream& file) {
            points.resize(vertex_count);
            for (int i = 0; i < vertex_count; ++i) {
                file.read(reinterpret_cast<char*>(&points[i].x), sizeof(float));
                file.read(reinterpret_cast<char*>(&points[i].y), sizeof(float));
                file.read(reinterpret_cast<char*>(&points[i].z), sizeof(float));
            }
        }

        void readColoredVertices(std::ifstream& file) {
            colored_points.resize(vertex_count);
            for (int i = 0; i < vertex_count; ++i) {
                file.read(reinterpret_cast<char*>(&colored_points[i].x), sizeof(float));
                file.read(reinterpret_cast<char*>(&colored_points[i].y), sizeof(float));
                file.read(reinterpret_cast<char*>(&colored_points[i].z), sizeof(float));
                file.read(reinterpret_cast<char*>(&colored_points[i].r), sizeof(unsigned char));
                file.read(reinterpret_cast<char*>(&colored_points[i].g), sizeof(unsigned char));
                file.read(reinterpret_cast<char*>(&colored_points[i].b), sizeof(unsigned char));
            }
        }

    public:
        void printInfo() const {
            if (has_color) {
                std::cout << "带颜色的点云，点数: " << colored_points.size() << std::endl;
                for (size_t i = 0; i < std::min(colored_points.size(), size_t(5)); ++i) {
                    std::cout << "点 " << i << ": ("
                        << colored_points[i].x << ", "
                        << colored_points[i].y << ", "
                        << colored_points[i].z << "), "
                        << "颜色: (" << (int)colored_points[i].r << ", "
                        << (int)colored_points[i].g << ", "
                        << (int)colored_points[i].b << ")" << std::endl;
                }
            }
            else {
                std::cout << "点云，点数: " << points.size() << std::endl;
                for (size_t i = 0; i < std::min(points.size(), size_t(5)); ++i) {
                    std::cout << "点 " << i << ": ("
                        << points[i].x << ", "
                        << points[i].y << ", "
                        << points[i].z << ")" << std::endl;
                }
            }
        }
    };

    CameraCalibrator::CameraCalibrator()
        : pImpl_(std::make_unique<Impl>())
    {
    }

    CameraCalibrator::~CameraCalibrator() = default;

    string CameraCalibrator::generateTimestampFilename(const string& prefix = "./Log/Corners",
        const string& extension = ".jpg") {
        auto now = chrono::system_clock::now();
        time_t time = chrono::system_clock::to_time_t(now);
        tm* local_time = localtime(&time);

        stringstream ss;
        ss << put_time(local_time, "%Y%m%d_%H%M%S");

        auto milliseconds = chrono::duration_cast<chrono::milliseconds>(
            now.time_since_epoch()) % 1000;
        ss << "_" << setfill('0') << setw(3) << milliseconds.count();

        return prefix + "_" + ss.str() + extension;
    }

    // Set config
    void CameraCalibrator::setPatternConfig(const PatternConfig& config) {
        pImpl_->pattern_config_ = config;
    }

    void CameraCalibrator::setProgressCallback(ProgressCallback callback) {
        pImpl_->progress_callback_ = callback;
    }

    void CameraCalibrator::setLogCallback(LogCallback callback) {
        pImpl_->log_callback_ = callback;
    }

    // ====================================================================
    // Method 1: Calibrate from image paths (most commonly used)
    // ====================================================================

    bool CameraCalibrator::calibrateFromImages(
        const std::vector<std::string>& image_paths,
        IntrinsicResult& result)
    {
        pImpl_->log("Starting camera intrinsic calibration...");

        auto start_time = std::chrono::high_resolution_clock::now();

        // Prepare data
        std::vector<std::vector<cv::Point3f>> object_points;
        std::vector<std::vector<cv::Point2f>> image_points;
        cv::Size image_size;

        auto obj_pts = pImpl_->generateObjectPoints();

        int total = static_cast<int>(image_paths.size());
        int valid_count = 0;

        const double quality_threshold = pImpl_->getQualityThreshold();

        // Process each image
        for (int i = 0; i < total; ++i) {
            pImpl_->reportProgress(i + 1, total,
                "Processing image " + std::to_string(i + 1) + "/" + std::to_string(total));

            // Load image
            cv::Mat image = cv::imread(image_paths[i]);
            if (image.empty()) {
                pImpl_->log("Warning: Cannot load image " + image_paths[i]);
                continue;
            }

            if (image_size.width == 0) {
                image_size = image.size();
            }

            // Detect calibration board
            std::vector<cv::Point2f> corners;
            if (!pImpl_->detectPatternImpl(image, corners)) {
                pImpl_->log("Warning: No calibration board detected in " + image_paths[i]);
                continue;
            }

            // Evaluate quality
            double quality = pImpl_->evaluateQuality(image, corners);

            // 使用配置的阈值进行比较
            if (quality < quality_threshold) { // <--- 更改点：使用 quality_threshold
                pImpl_->log("Warning: Image " + image_paths[i] + " has poor quality (score: " +
                    std::to_string(quality) + ", threshold: " + std::to_string(quality_threshold) + ")");
                continue;
            }

            // Save valid data
            object_points.push_back(obj_pts);
            image_points.push_back(corners);
            valid_count++;
        }

        // Check valid data count
        if (valid_count < 8) {
            pImpl_->log("Error: Insufficient valid images (" + std::to_string(valid_count) + " < 8)");
            return false;
        }

        pImpl_->log("Valid images: " + std::to_string(valid_count) + "/" + std::to_string(total));

        // Execute calibration
        pImpl_->log("Calculating camera intrinsic parameters...");

        std::vector<cv::Mat> rvecs, tvecs;
        int flags = cv::CALIB_RATIONAL_MODEL;  // Use rational distortion model

        result.reprojection_error = cv::calibrateCamera(
            object_points,
            image_points,
            image_size,
            result.camera_matrix,
            result.dist_coeffs,
            rvecs,
            tvecs,
            flags
        );

        result.image_size = image_size;
        result.is_valid = result.reprojection_error < 1.0;  // Threshold can be adjusted

        auto end_time = std::chrono::high_resolution_clock::now();
        auto duration = std::chrono::duration_cast<std::chrono::milliseconds>(end_time - start_time);

        pImpl_->log("Calibration completed, time elapsed: " + std::to_string(duration.count()) + " ms");
        pImpl_->log("Reprojection error:  " + std::to_string(result.reprojection_error) + " pixels");

        return result.is_valid;
    }

    // 获取角点对应的3D坐标。
    void CameraCalibrator::GetCornerPoints3D(int width, int height, std::vector<cv::Point2f> corners, 
        vector<cv::Point3f> pointCloud, vector<cv::Point3f>& corners3D)
    {
        for (int i = 0; i < corners.size(); i++)
        {
            int position = corners[i].y * width + corners[i].x;

            cv::Point3f pt3D = pointCloud[position];

            corners3D.push_back(pt3D);
        }
    }

    // 将3x3旋转矩阵转换为四元数
    Vec4d CameraCalibrator::rotationMatrixToQuaternion(const Mat& R) {
        CV_Assert(R.rows == 3 && R.cols == 3 && R.type() == CV_64F);

        double m00 = R.at<double>(0, 0);
        double m01 = R.at<double>(0, 1);
        double m02 = R.at<double>(0, 2);
        double m10 = R.at<double>(1, 0);
        double m11 = R.at<double>(1, 1);
        double m12 = R.at<double>(1, 2);
        double m20 = R.at<double>(2, 0);
        double m21 = R.at<double>(2, 1);
        double m22 = R.at<double>(2, 2);

        double qw, qx, qy, qz;

        double tr = m00 + m11 + m22;

        if (tr > 0) {
            double S = sqrt(tr + 1.0) * 2.0;
            qw = 0.25 * S;
            qx = (m21 - m12) / S;
            qy = (m02 - m20) / S;
            qz = (m10 - m01) / S;
        }
        else if ((m00 > m11) && (m00 > m22)) {
            double S = sqrt(1.0 + m00 - m11 - m22) * 2.0;
            qw = (m21 - m12) / S;
            qx = 0.25 * S;
            qy = (m01 + m10) / S;
            qz = (m02 + m20) / S;
        }
        else if (m11 > m22) {
            double S = sqrt(1.0 + m11 - m00 - m22) * 2.0;
            qw = (m02 - m20) / S;
            qx = (m01 + m10) / S;
            qy = 0.25 * S;
            qz = (m12 + m21) / S;
        }
        else {
            double S = sqrt(1.0 + m22 - m00 - m11) * 2.0;
            qw = (m10 - m01) / S;
            qx = (m02 + m20) / S;
            qy = (m12 + m21) / S;
            qz = 0.25 * S;
        }

        // 归一化
        double norm = sqrt(qw * qw + qx * qx + qy * qy + qz * qz);
        qw /= norm;
        qx /= norm;
        qy /= norm;
        qz /= norm;

        return Vec4d(qw, qx, qy, qz);
    }

    // 手眼矩阵转换为四元数和平移向量
    void CameraCalibrator::handEyeMatrixToQuaternion(const Mat& H, Vec4d& quaternion, Vec3d& translation) {
        CV_Assert(H.rows == 4 && H.cols == 4 && H.type() == CV_64F);

        // 提取旋转部分（3x3）
        Mat R = H(Rect(0, 0, 3, 3)).clone();

        // 提取平移部分
        translation[0] = H.at<double>(0, 3);
        translation[1] = H.at<double>(1, 3);
        translation[2] = H.at<double>(2, 3);

        // 转换旋转矩阵为四元数
        quaternion = rotationMatrixToQuaternion(R);
    }

    // 从矩阵初始化
    void CameraCalibrator::MatrixToQuaternion(const Eigen::Matrix4d& H, Eigen::Quaterniond& quaternion,
        Eigen::Vector3d& translation) {
        Eigen::Matrix4d matrix = H;

        // 提取旋转矩阵
        Eigen::Matrix3d rotation = H.block<3, 3>(0, 0);

        // 提取平移向量
        translation = H.block<3, 1>(0, 3);

        // 从旋转矩阵创建四元数
        quaternion = Eigen::Quaterniond(rotation);
        quaternion.normalize(); // 确保单位四元数
    }

    bool CameraCalibrator::calibrateHandEyeFromImages(
        const std::vector<std::string>& image_paths,
        const std::vector<Eigen::Matrix4d>& robot_poses,
        const IntrinsicResult& intrinsic,
        HandEyeResult& result)
    {
        if (image_paths.size() != robot_poses.size()) {
            pImpl_->log("错误: 图像数量与位姿数量不匹配");
            return false;
        }

        pImpl_->log("开始手眼标定 (Eye-in-Hand)...");

        // 准备数据
        std::vector<cv::Mat> R_gripper2base, t_gripper2base;
        std::vector<cv::Mat> R_target2cam, t_target2cam;

        auto obj_pts = pImpl_->generateObjectPoints();
        int total = static_cast<int>(image_paths.size());
        int valid_count = 0;

        // 收集数据
        for (int i = 0; i < total; ++i) {
            pImpl_->reportProgress(i + 1, total,
                "处理图像 " + std::to_string(i + 1) + "/" + std::to_string(total));

            // 加载图像
            cv::Mat image = cv::imread(image_paths[i]);
            if (image.empty()) continue;

            int nWidth = image.cols;
            int nHeight = image.rows;

            // 加载点云。
            //PLYReader pointReader;
            //bool bReadPointsSuccess = pointReader.readPLY(cloud_path[i]);

            //vector<cv::Point3f> pointCloud = pointReader.points;

            // 检测标定板
            std::vector<cv::Point2f> corners;
            if (!pImpl_->detectPatternImpl(image, corners)) continue;

            // 在图像上绘制角点
            drawChessboardCorners(image, cv::Size(11, 8), cv::Mat(corners), true);

            string FileName = generateTimestampFilename();
            cv::imwrite(FileName, image);

            // 获取角点的点云数据。
            //vector<cv::Point3f> corners3D;
            //GetCornerPoints3D(nWidth, nHeight, corners, pointCloud, corners3D);

            // PnP求解：标定板在相机坐标系下的位姿 (Camera -> Target)
            cv::Mat rvec, tvec;
            bool success = cv::solvePnP(
                obj_pts,
                corners,
                intrinsic.camera_matrix,
                intrinsic.dist_coeffs,
                rvec,
                tvec,
                false,
                cv::SOLVEPNP_EPNP
            );

            if (!success) continue;

            // 转换为旋转矩阵
            cv::Mat R_t2c;
            cv::Rodrigues(rvec, R_t2c);

            R_target2cam.push_back(R_t2c);
            t_target2cam.push_back(tvec);

            // 机器人位姿 (Base -> Flange)
            cv::Mat R_g2b = cv::Mat::eye(3, 3, CV_64F);
            cv::Mat t_g2b = cv::Mat::zeros(3, 1, CV_64F);

            for (int r = 0; r < 3; ++r) {
                for (int c = 0; c < 3; ++c) {
                    R_g2b.at<double>(r, c) = robot_poses[i](r, c);
                }
                t_g2b.at<double>(r) = robot_poses[i](r, 3);
            }

            R_gripper2base.push_back(R_g2b);
            t_gripper2base.push_back(t_g2b);

            valid_count++;
        }

        if (valid_count < 3) {
            pImpl_->log("错误: 有效数据不足 (" + std::to_string(valid_count) + " < 3)");
            return false;
        }

        pImpl_->log("有效数据: " + std::to_string(valid_count) + "/" + std::to_string(total));

        // ===== 尝试所有手眼标定方法，选择最佳 =====
        std::vector<cv::HandEyeCalibrationMethod> methods = {
            cv::CALIB_HAND_EYE_TSAI,
            cv::CALIB_HAND_EYE_PARK,
            cv::CALIB_HAND_EYE_HORAUD,
            cv::CALIB_HAND_EYE_ANDREFF,
            cv::CALIB_HAND_EYE_DANIILIDIS
        };

        std::vector<std::string> method_names = {
            "Tsai-Lenz", "Park-Martin", "Horaud", "Andreff", "Daniilidis"
        };

        pImpl_->log("尝试不同的手眼标定方法...");

        double best_error = 1e9;
        cv::Mat best_R, best_t;
        std::string best_method_name;

        for (size_t m = 0; m < methods.size(); ++m) {
            try {
                cv::Mat R_c2g, t_c2g;

                cv::calibrateHandEye(
                    R_gripper2base,
                    t_gripper2base,
                    R_target2cam,
                    t_target2cam,
                    R_c2g,
                    t_c2g,
                    methods[m]
                );

                // 输出手眼矩阵。
                //std::cout << "T matrix:" << t_c2g << std::endl;
                
                // 计算重投影误差
                double error = 0.0;
                for (size_t i = 0; i < R_gripper2base.size(); ++i) {
                    // 构建完整的变换矩阵
                    Eigen::Matrix4d Base_T_Flange = Eigen::Matrix4d::Identity();
                    Eigen::Matrix4d Cam_T_Target = Eigen::Matrix4d::Identity();
                    Eigen::Matrix4d Flange_T_Cam = Eigen::Matrix4d::Identity();

                    for (int r = 0; r < 3; ++r) {
                        for (int c = 0; c < 3; ++c) {
                            Base_T_Flange(r, c) = R_gripper2base[i].at<double>(r, c);
                            Cam_T_Target(r, c) = R_target2cam[i].at<double>(r, c);
                            Flange_T_Cam(r, c) = R_c2g.at<double>(r, c);
                        }
                        Base_T_Flange(r, 3) = t_gripper2base[i].at<double>(r);
                        Cam_T_Target(r, 3) = t_target2cam[i].at<double>(r);
                        Flange_T_Cam(r, 3) = t_c2g.at<double>(r);
                    }

                    // 验证：Base_T_Target 在所有帧中应该是一致的
                    // Base_T_Target = Base_T_Flange * Flange_T_Cam * Cam_T_Target
                    Eigen::Matrix4d Base_T_Target = Base_T_Flange * Flange_T_Cam * Cam_T_Target;

                    // 只计算位置误差（更稳定）
                    Eigen::Vector3d target_pos = Base_T_Target.block<3, 1>(0, 3);

                    // 第一帧作为参考
                    static Eigen::Vector3d ref_pos;
                    if (i == 0) {
                        ref_pos = target_pos;
                    }

                    error += (target_pos - ref_pos).norm();
                }

                error /= R_gripper2base.size();

                pImpl_->log("  " + method_names[m] + ": " + std::to_string(error) + " mm");

                if (error < best_error) {
                    best_error = error;
                    best_R = R_c2g.clone();
                    best_t = t_c2g.clone();
                    best_method_name = method_names[m];
                }

            }
            catch (const cv::Exception& e) {
                pImpl_->log("  " + method_names[m] + ": 失败");
            }
        }

        pImpl_->log("最佳方法: " + best_method_name);
        pImpl_->log("标定误差: " + std::to_string(best_error) + " mm");

        // 转换为 Eigen 矩阵
        result.hand_eye_matrix = Eigen::Matrix4d::Identity();
        for (int i = 0; i < 3; ++i) {
            for (int j = 0; j < 3; ++j) {
                result.hand_eye_matrix(i, j) = best_R.at<double>(i, j);
            }
            result.hand_eye_matrix(i, 3) = best_t.at<double>(i);
        }

        result.calibration_error = best_error;

        // 放宽判断标准，因为数据质量可能不够理想
        if (best_error < 10.0) {
            result.is_valid = true;
            pImpl_->log("手眼标定成功（优秀）");
        }
        else if (best_error < 50.0) {
            result.is_valid = true;
            pImpl_->log("手眼标定完成（误差较大，建议改善数据采集）");
        }
        else {
            result.is_valid = false;
            pImpl_->log("手眼标定失败（误差过大）");
        }

        return result.is_valid;
    }
    

// ====================================================================
// Method 2: Calibrate from pre-loaded images
// ====================================================================

bool CameraCalibrator::calibrateFromMats(
    const std::vector<cv::Mat>& images,
    IntrinsicResult& result)
{
    // Prepare data
    std::vector<std::vector<cv::Point3f>> object_points;
    std::vector<std::vector<cv::Point2f>> image_points;
    cv::Size image_size;

    auto obj_pts = pImpl_->generateObjectPoints();

    int total = static_cast<int>(images.size());
    int valid_count = 0;

    for (int i = 0; i < total; ++i) {
        pImpl_->reportProgress(i + 1, total, "Processing image");

        if (images[i].empty()) continue;

        if (image_size.width == 0) {
            image_size = images[i].size();
        }

        std::vector<cv::Point2f> corners;
        if (!pImpl_->detectPatternImpl(images[i], corners)) continue;

        double quality = pImpl_->evaluateQuality(images[i], corners);
        if (quality < 0.3) continue;

        object_points.push_back(obj_pts);
        image_points.push_back(corners);
        valid_count++;
    }

    if (valid_count < 8) {
        pImpl_->log("Error: Insufficient valid images");
        return false;
    }

    // Execute calibration
    std::vector<cv::Mat> rvecs, tvecs;

    result.reprojection_error = cv::calibrateCamera(
        object_points,
        image_points,
        image_size,
        result.camera_matrix,
        result.dist_coeffs,
        rvecs,
        tvecs,
        cv::CALIB_RATIONAL_MODEL
    );

    result.image_size = image_size;
    result.is_valid = result.reprojection_error < 1.0;

    return result.is_valid;
}

bool CameraCalibrator::calibrateHandEyeFromMats(
    const std::vector<cv::Mat>& images,
    const std::vector<Eigen::Matrix4d>& robot_poses,
    const IntrinsicResult& intrinsic,
    HandEyeResult& result)
{
    if (images.size() != robot_poses.size()) {
        pImpl_->log("Error: Image count and pose count mismatch");
        return false;
    }

    std::vector<cv::Mat> R_gripper2base, t_gripper2base;
    std::vector<cv::Mat> R_target2cam, t_target2cam;

    auto obj_pts = pImpl_->generateObjectPoints();

    for (size_t i = 0; i < images.size(); ++i) {
        if (images[i].empty()) continue;

        std::vector<cv::Point2f> corners;
        if (!pImpl_->detectPatternImpl(images[i], corners)) continue;

        cv::Mat rvec, tvec;
        if (!cv::solvePnP(obj_pts, corners, intrinsic.camera_matrix,
            intrinsic.dist_coeffs, rvec, tvec)) continue;

        cv::Mat R;
        cv::Rodrigues(rvec, R);

        R_target2cam.push_back(R);
        t_target2cam.push_back(tvec);

        cv::Mat R_g2b = cv::Mat::eye(3, 3, CV_64F);
        cv::Mat t_g2b = cv::Mat::zeros(3, 1, CV_64F);

        for (int r = 0; r < 3; ++r) {
            for (int c = 0; c < 3; ++c) {
                R_g2b.at<double>(r, c) = robot_poses[i](r, c);
            }
            t_g2b.at<double>(r) = robot_poses[i](r, 3);
        }

        R_gripper2base.push_back(R_g2b);
        t_gripper2base.push_back(t_g2b);
    }

    if (R_gripper2base.size() < 5) {
        pImpl_->log("Error: Insufficient valid data");
        return false;
    }

    cv::Mat R_cam2gripper, t_cam2gripper;
    cv::calibrateHandEye(
        R_gripper2base, t_gripper2base,
        R_target2cam, t_target2cam,
        R_cam2gripper, t_cam2gripper,
        cv::CALIB_HAND_EYE_TSAI
    );

    result.hand_eye_matrix = Eigen::Matrix4d::Identity();
    for (int i = 0; i < 3; ++i) {
        for (int j = 0; j < 3; ++j) {
            result.hand_eye_matrix(i, j) = R_cam2gripper.at<double>(i, j);
        }
        result.hand_eye_matrix(i, 3) = t_cam2gripper.at<double>(i);
    }

    result.calibration_error = 0.0;
    result.is_valid = true;

    return true;
}

// ====================================================================
// Method 3: Calibrate from pre-detected corner points
// ====================================================================

bool CameraCalibrator::calibrateFromFrames(
    const std::vector<CalibrationFrame>& frames,
    IntrinsicResult& result)
{
    std::vector<std::vector<cv::Point3f>> object_points;
    std::vector<std::vector<cv::Point2f>> image_points;
    cv::Size image_size;

    for (const auto& frame : frames) {
        if (!frame.is_valid || frame.image_points.empty()) continue;

        object_points.push_back(frame.object_points);
        image_points.push_back(frame.image_points);

        if (image_size.width == 0 && !frame.image.empty()) {
            image_size = frame.image.size();
        }
    }

    if (object_points.size() < 8) {
        pImpl_->log("Error: insufficient valid frames");
        return false;
    }

    std::vector<cv::Mat> rvecs, tvecs;

    result.reprojection_error = cv::calibrateCamera(
        object_points,
        image_points,
        image_size,
        result.camera_matrix,
        result.dist_coeffs,
        rvecs,
        tvecs,
        cv::CALIB_RATIONAL_MODEL
    );

    result.image_size = image_size;
    result.is_valid = result.reprojection_error < 1.0;

    return result.is_valid;
}

bool CameraCalibrator::calibrateHandEyeFromFrames(
    const std::vector<CalibrationFrame>& frames,
    const IntrinsicResult& intrinsic,
    HandEyeResult& result)
{
    std::vector<cv::Mat> R_gripper2base, t_gripper2base;
    std::vector<cv::Mat> R_target2cam, t_target2cam;

    for (const auto& frame : frames) {
        if (!frame.is_valid || !frame.has_pose) continue;
        if (frame.image_points.empty()) continue;

        cv::Mat rvec, tvec;
        if (!cv::solvePnP(frame.object_points, frame.image_points,
            intrinsic.camera_matrix, intrinsic.dist_coeffs,
            rvec, tvec)) continue;

        cv::Mat R;
        cv::Rodrigues(rvec, R);

        R_target2cam.push_back(R);
        t_target2cam.push_back(tvec);

        cv::Mat R_g2b = cv::Mat::eye(3, 3, CV_64F);
        cv::Mat t_g2b = cv::Mat::zeros(3, 1, CV_64F);

        for (int r = 0; r < 3; ++r) {
            for (int c = 0; c < 3; ++c) {
                R_g2b.at<double>(r, c) = frame.pose(r, c);
            }
            t_g2b.at<double>(r) = frame.pose(r, 3);
        }

        R_gripper2base.push_back(R_g2b);
        t_gripper2base.push_back(t_g2b);
    }

    if (R_gripper2base.size() < 5) {
        pImpl_->log("Error: Insufficient valid data");
        return false;
    }

    cv::Mat R_cam2gripper, t_cam2gripper;
    cv::calibrateHandEye(
        R_gripper2base, t_gripper2base,
        R_target2cam, t_target2cam,
        R_cam2gripper, t_cam2gripper,
        cv::CALIB_HAND_EYE_TSAI
    );

    result.hand_eye_matrix = Eigen::Matrix4d::Identity();
    for (int i = 0; i < 3; ++i) {
        for (int j = 0; j < 3; ++j) {
            result.hand_eye_matrix(i, j) = R_cam2gripper.at<double>(i, j);
        }
        result.hand_eye_matrix(i, 3) = t_cam2gripper.at<double>(i);
    }

    result.calibration_error = 0.0;
    result.is_valid = true;

    return true;
}

// ====================================================================
// One-step complete calibration
// ====================================================================

bool CameraCalibrator::calibrateComplete(
    const std::vector<std::string>& image_paths,
    const std::vector<Eigen::Matrix4d>& robot_poses,
    CalibrationResult& result)
{
    pImpl_->log("========== Starting complete calibration ==========");

    auto start_time = std::chrono::high_resolution_clock::now();

    // Step 1: Camera intrinsic calibration
    pImpl_->log("Step 1/2: Camera intrinsic calibration");
    if (!calibrateFromImages(image_paths, result.intrinsic)) {
        pImpl_->log("Error: Intrinsic calibration failed");
        return false;
    }

    // Step 2: Hand-eye calibration
    pImpl_->log("Step 2/2: Hand-eye calibration");
    if (!calibrateHandEyeFromImages(image_paths, robot_poses,
        result.intrinsic, result.hand_eye)) {
        pImpl_->log("Error: Hand-eye calibration failed");
        return false;
    }

    auto end_time = std::chrono::high_resolution_clock::now();
    auto duration = std::chrono::duration_cast<std::chrono::milliseconds>(
        end_time - start_time);

    result.total_frames = static_cast<int>(image_paths.size());
    result.valid_frames = 0;  // Need to count
    result.total_time_ms = static_cast<double>(duration.count());

    pImpl_->log("========== Calibration completed  ==========");
    pImpl_->log("Total time: " + std::to_string(result.total_time_ms / 1000.0) + " s");

    return true;
}

// ====================================================================
// Helper function implementations
// ====================================================================

bool CameraCalibrator::detectPattern(
    const cv::Mat& image,
    std::vector<cv::Point2f>& image_points,
    std::vector<cv::Point3f>& object_points)
{
    bool found = pImpl_->detectPatternImpl(image, image_points);

    if (found) {
        object_points = pImpl_->generateObjectPoints();
    }

    return found;
}

bool CameraCalibrator::Impl::detectPatternImpl(
    const cv::Mat& image,
    std::vector<cv::Point2f>& image_points)
{
    // Convert to grayscale
    cv::Mat gray;
    if (image.channels() == 3) {
        cv::cvtColor(image, gray, cv::COLOR_BGR2GRAY);
    }
    else {
        gray = image.clone();
    }

    bool found = false;

    switch (pattern_config_.type) {
    case PatternType::CHESSBOARD: {
        found = cv::findChessboardCorners(
            gray,
            pattern_config_.pattern_size,
            image_points,
            cv::CALIB_CB_ADAPTIVE_THRESH |
            cv::CALIB_CB_NORMALIZE_IMAGE |
            cv::CALIB_CB_FAST_CHECK
        );

        if (found) {
            // Sub-pixel refinement
            cv::cornerSubPix(
                gray,
                image_points,
                cv::Size(11, 11),
                cv::Size(-1, -1),
                cv::TermCriteria(cv::TermCriteria::EPS +
                    cv::TermCriteria::MAX_ITER, 30, 0.001)
            );
        }
        break;
    }

    case PatternType::CIRCLES_GRID: {
        found = cv::findCirclesGrid(
            gray,
            pattern_config_.pattern_size,
            image_points,
            cv::CALIB_CB_SYMMETRIC_GRID
        );
        break;
    }

    case PatternType::ASYMMETRIC_CIRCLES: {
        found = cv::findCirclesGrid(
            gray,
            pattern_config_.pattern_size,
            image_points,
            cv::CALIB_CB_ASYMMETRIC_GRID
        );
        break;
    }
    }

    return found;
}

bool CameraCalibrator::estimatePose(
    const std::vector<cv::Point2f>& image_points,
    const std::vector<cv::Point3f>& object_points,
    const IntrinsicResult& intrinsic,
    Eigen::Matrix4d& pose)
{
    cv::Mat rvec, tvec;

    bool success = cv::solvePnP(
        object_points,
        image_points,
        intrinsic.camera_matrix,
        intrinsic.dist_coeffs,
        rvec,
        tvec,
        false,
        cv::SOLVEPNP_ITERATIVE
    );

    if (!success) return false;

    // Convert to transformation matrix
    cv::Mat R;
    cv::Rodrigues(rvec, R);

    pose = Eigen::Matrix4d::Identity();
    for (int i = 0; i < 3; ++i) {
        for (int j = 0; j < 3; ++j) {
            pose(i, j) = R.at<double>(i, j);
        }
        pose(i, 3) = tvec.at<double>(i);
    }

    return true;
}

double CameraCalibrator::evaluateImageQuality(
    const cv::Mat& image,
    const std::vector<cv::Point2f>& image_points)
{
    return pImpl_->evaluateQuality(image, image_points);
}

double CameraCalibrator::Impl::evaluateQuality(
    const cv::Mat& image,
    const std::vector<cv::Point2f>& image_points)
{
    if (image_points.empty()) return 0.0;

    // Convert to grayscale
    cv::Mat gray;
    if (image.channels() == 3) {
        cv::cvtColor(image, gray, cv::COLOR_BGR2GRAY);
    }
    else {
        gray = image.clone();
    }

    // 1. Calculate sharpness (Laplacian variance)
    cv::Mat laplacian;
    cv::Laplacian(gray, laplacian, CV_64F);
    cv::Scalar mean, stddev;
    cv::meanStdDev(laplacian, mean, stddev);
    double sharpness = stddev[0] * stddev[0];

    // 2. Calculate coverage
    cv::Rect bbox = cv::boundingRect(image_points);
    double coverage = static_cast<double>(bbox.width * bbox.height) /
        (image.cols * image.rows);

    // 3. Comprehensive score
    double sharpness_score = std::min(sharpness / 200.0, 1.0);
    double coverage_score = 1.0;

    if (coverage < 0.2 || coverage > 0.8) {
        coverage_score = 0.5;
    }

    return sharpness_score * coverage_score;
}

cv::Mat CameraCalibrator::drawDetectionResult(
    const cv::Mat& image,
    const std::vector<cv::Point2f>& image_points,
    bool found)
{
    cv::Mat display = image.clone();

    if (found && !image_points.empty()) {
            cv::drawChessboardCorners(
                display,
                pImpl_->pattern_config_.pattern_size,
                image_points,
                found
            );

            // Add text
            std::string text = "Detected: " + std::to_string(image_points.size()) + " points";
        cv::putText(display, text, cv::Point(10, 30),
            cv::FONT_HERSHEY_SIMPLEX, 0.8, cv::Scalar(0, 255, 0), 2);
    }
    else {
        cv::putText(display, "Pattern NOT detected", cv::Point(10, 30),
            cv::FONT_HERSHEY_SIMPLEX, 0.8, cv::Scalar(0, 0, 255), 2);
    }

    return display;
}

// ====================================================================
// Save and load
// ====================================================================

bool CameraCalibrator::saveCalibration(
    const std::string& filename,
    const CalibrationResult& result)
{
    try {
        cv::FileStorage fs(filename, cv::FileStorage::WRITE);
        if (!fs.isOpened()) return false;

        // Camera intrinsic
        fs << "camera_matrix" << result.intrinsic.camera_matrix;
        fs << "dist_coeffs" << result.intrinsic.dist_coeffs;
        fs << "reprojection_error" << result.intrinsic.reprojection_error;
        fs << "image_width" << result.intrinsic.image_size.width;
        fs << "image_height" << result.intrinsic.image_size.height;

        // Hand-eye calibration
        cv::Mat hand_eye_mat(4, 4, CV_64F);
        for (int i = 0; i < 4; ++i) {
            for (int j = 0; j < 4; ++j) {
                hand_eye_mat.at<double>(i, j) = result.hand_eye.hand_eye_matrix(i, j);
            }
        }
        fs << "hand_eye_matrix" << hand_eye_mat;
        fs << "hand_eye_error" << result.hand_eye.calibration_error;

        // Statistics
        fs << "total_frames" << result.total_frames;
        fs << "valid_frames" << result.valid_frames;
        fs << "total_time_ms" << result.total_time_ms;

        fs.release();
        return true;

    }
    catch (...) {
        return false;
    }
}

bool CameraCalibrator::loadCalibration(
    const std::string& filename,
    CalibrationResult& result)
{
    try {
        cv::FileStorage fs(filename, cv::FileStorage::READ);
        if (!fs.isOpened()) return false;

        // Camera intrinsic
        fs["camera_matrix"] >> result.intrinsic.camera_matrix;
        fs["dist_coeffs"] >> result.intrinsic.dist_coeffs;
        fs["reprojection_error"] >> result.intrinsic.reprojection_error;

        int width, height;
        fs["image_width"] >> width;
        fs["image_height"] >> height;
        result.intrinsic.image_size = cv::Size(width, height);
        result.intrinsic.is_valid = true;

        // Hand-eye calibration
        cv::Mat hand_eye_mat;
        fs["hand_eye_matrix"] >> hand_eye_mat;

        for (int i = 0; i < 4; ++i) {
            for (int j = 0; j < 4; ++j) {
                result.hand_eye.hand_eye_matrix(i, j) = hand_eye_mat.at<double>(i, j);
            }
        }

        fs["hand_eye_error"] >> result.hand_eye.calibration_error;
        result.hand_eye.is_valid = true;

        // Statistics
        fs["total_frames"] >> result.total_frames;
        fs["valid_frames"] >> result.valid_frames;
        fs["total_time_ms"] >> result.total_time_ms;

        fs.release();
        return true;

    }
    catch (...) {
        return false;
    }
}

bool CameraCalibrator::saveIntrinsic(
    const std::string& filename,
    const IntrinsicResult& intrinsic)
{
    try {
        cv::FileStorage fs(filename, cv::FileStorage::WRITE);
        if (!fs.isOpened()) return false;

        fs << "camera_matrix" << intrinsic.camera_matrix;
        fs << "dist_coeffs" << intrinsic.dist_coeffs;
        fs << "reprojection_error" << intrinsic.reprojection_error;
        fs << "image_width" << intrinsic.image_size.width;
        fs << "image_height" << intrinsic.image_size.height;

        fs.release();
        return true;
    }
    catch (...) {
        return false;
    }
}

bool CameraCalibrator::loadIntrinsic(
    const std::string& filename,
    IntrinsicResult& intrinsic)
{
    try {
        cv::FileStorage fs(filename, cv::FileStorage::READ);
        if (!fs.isOpened()) return false;

        fs["camera_matrix"] >> intrinsic.camera_matrix;
        fs["dist_coeffs"] >> intrinsic.dist_coeffs;
        fs["reprojection_error"] >> intrinsic.reprojection_error;

        int width, height;
        fs["image_width"] >> width;
        fs["image_height"] >> height;
        intrinsic.image_size = cv::Size(width, height);
        intrinsic.is_valid = true;

        fs.release();
        return true;
    }
    catch (...) {
        return false;
    }
}
// 读取直接参数格式
bool CameraCalibrator::readDirectFormatIntrinsic(const std::string& filename,
    cv::Mat& cameraMatrix,
    cv::Mat& distCoeffs) {

    try {
        std::ifstream file(filename);
        if (!file.is_open()) {
            return false;
        }

        json j;
        file >> j;
        file.close();

        double fx = j["fx"].get<double>();
        double fy = j["fy"].get<double>();
        double cx = j["cx"].get<double>();
        double cy = j["cy"].get<double>();

        // 创建内参矩阵
        cameraMatrix = (cv::Mat_<double>(3, 3) <<
            fx, 0, cx,
            0, fy, cy,
            0, 0, 1);

        // 读取畸变系数
        if (j.contains("k1")) {
            double k1 = j["k1"].get<double>();
            double k2 = j["k2"].get<double>();
            double p1 = j["p1"].get<double>();
            double p2 = j["p2"].get<double>();
            double k3 = j.contains("k3") ? j["k3"].get<double>() : 0.0;

            distCoeffs = (cv::Mat_<double>(5, 1) << k1, k2, p1, p2, k3);
        }
        else {
            distCoeffs = cv::Mat::zeros(5, 1, CV_64F);
        }


    }
    catch (const json::exception& e) {
        std::cerr << "JSON解析错误: " << e.what() << std::endl;
        return false;
    }


    return true;
}

#define M_PI 3.14159265358979323846

struct Quaternion {
    double w, x, y, z;

    Quaternion(double w = 1, double x = 0, double y = 0, double z = 0)
        : w(w), x(x), y(y), z(z) {
    }
};

// 从欧拉角（弧度）创建四元数（XYZ顺序）
Quaternion fromEulerXYZ(double x, double y, double z) {
    double cx = std::cos(x * 0.5);
    double sx = std::sin(x * 0.5);
    double cy = std::cos(y * 0.5);
    double sy = std::sin(y * 0.5);
    double cz = std::cos(z * 0.5);
    double sz = std::sin(z * 0.5);

    Quaternion q;
    q.w = cx * cy * cz + sx * sy * sz;
    q.x = sx * cy * cz - cx * sy * sz;
    q.y = cx * sy * cz + sx * cy * sz;
    q.z = cx * cy * sz - sx * sy * cz;

    return q;
}
// ====================================================================
// Helper function implementations
// ====================================================================

// 从 CSV 文件加载机械臂位姿：x, y, z, qw, qx, qy, qz
bool loadRobotPosesFromCSV(
    const std::string& filename,
    std::vector<Eigen::Matrix4d>& poses)
{
    std::ifstream file(filename);
    if (!file.is_open()) {
        std::cerr << "无法打开文件: " << filename << std::endl;
        return false;
    }

    poses.clear();
    std::string line;

    // 跳过表头（可选）
    if (std::getline(file, line)) {
        // header
    }

    while (std::getline(file, line)) {
        if (line.empty() || line[0] == '#') continue;

        std::stringstream ss(line);

        // CSV的数据为欧拉角。
        double x, y, z, rx, ry, rz;
        char comma;  // 用于跳过逗号

        if (ss >> x >> comma >> y >> comma >> z >> comma
            >> rx >> comma >> ry >> comma >> rz )
        {
            //欧拉角xyz转四元数。
            //将度转弧度用于数据格式转换。
            Quaternion quat = fromEulerXYZ(rx * M_PI / 180, ry * M_PI / 180, rz * M_PI / 180);

            Eigen::Matrix4d pose = Eigen::Matrix4d::Identity();
            Eigen::Quaterniond q(quat.w, quat.x, quat.y, quat.z);
            q.normalize();  // 防止数据存在数值误差
            pose.block<3, 3>(0, 0) = q.toRotationMatrix();
            pose(0, 3) = x;
            pose(1, 3) = y;
            pose(2, 3) = z;

            poses.push_back(pose);
        }
        else {
            std::cerr << "解析失败: " << line << std::endl;
        }
    }

    file.close();
    return !poses.empty();
}

int loadImagesFromFolder(
    const std::string& folder_path,
    std::vector<std::string>& image_paths,
    const std::string& extension)
{
    image_paths.clear();

    try {
        for (const auto& entry : fs::directory_iterator(folder_path)) {
            if (entry.is_regular_file()) {
                std::string path = entry.path().string();
                if (path.substr(path.length() - extension.length()) == extension) {
                    image_paths.push_back(path);
                }
            }
        }

        // Sort
        std::sort(image_paths.begin(), image_paths.end());

    }
    catch (...) {
        return 0;
    }

    return static_cast<int>(image_paths.size());
}

bool generateCalibrationReport(
    const std::string& filename,
    const CalibrationResult& result)
{
    try {
        json report;

        // 基本信息
        report["summary"] = {
            {"total_frames", result.total_frames},
            {"valid_frames", result.valid_frames},
            {"processing_time_sec", result.total_time_ms / 1000.0}
        };

        // 相机内参
        json intrinsic;
        intrinsic["camera_matrix"] = json::array();
        for (int i = 0; i < 3; ++i) {
            json row = json::array();
            for (int j = 0; j < 3; ++j) {
                row.push_back(result.intrinsic.camera_matrix.at<double>(i, j));
            }
            intrinsic["camera_matrix"].push_back(row);
        }

        intrinsic["distortion_coefficients"] = json::array();
        for (int i = 0; i < result.intrinsic.dist_coeffs.rows; ++i) {
            intrinsic["distortion_coefficients"].push_back(
                result.intrinsic.dist_coeffs.at<double>(i));
        }

        intrinsic["reprojection_error"] = result.intrinsic.reprojection_error;
        intrinsic["image_size"] = {
            {"width", result.intrinsic.image_size.width},
            {"height", result.intrinsic.image_size.height}
        };

        report["camera_intrinsic"] = intrinsic;

        // 手眼标定
        json handeye;
        handeye["hand_eye_matrix"] = json::array();
        for (int i = 0; i < 4; ++i) {
            json row = json::array();
            for (int j = 0; j < 4; ++j) {
                row.push_back(result.hand_eye.hand_eye_matrix(i, j));
            }
            handeye["hand_eye_matrix"].push_back(row);
        }
        handeye["calibration_error_mm"] = result.hand_eye.calibration_error;

        report["hand_eye_calibration"] = handeye;

        // 保存到文件
        std::ofstream file(filename);
        if (!file.is_open()) return false;

        file << std::setw(4) << report << std::endl; // 美化输出（缩进4个空格）

        file.close();
        return true;
    }
    catch (...) {
        return false;
    }
}
} // namespace CalibCore