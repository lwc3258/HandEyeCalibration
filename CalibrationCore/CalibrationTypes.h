#pragma once
#include "CalibrationExport.h"
#include <opencv2/opencv.hpp>
#include <Eigen/Dense>
#include <vector>
#include <string>

namespace CalibCore {

    // 标定板类型
    enum class CALIB_API PatternType {
        CHESSBOARD,      // 棋盘格
        CIRCLES_GRID,    // 圆点阵列
        ASYMMETRIC_CIRCLES  // 非对称圆点
    };

    // 标定板配置
    struct CALIB_API PatternConfig {
        PatternType type;           // 标定板类型
        cv::Size pattern_size;      // 图案尺寸（内角点或圆点数）
        double feature_size;        // 特征尺寸（方格大小或圆点间距，单位：mm）
        double quality_threshold;   // 质量分数（0.0-1.0），低于此值将被忽略

        PatternConfig()
            : type(PatternType::CHESSBOARD)
            , pattern_size(9, 6)
            , feature_size(20.0)
            , quality_threshold(0.3)
        {
        }
    };

    // 单帧标定数据
    struct CALIB_API CalibrationFrame {
        std::string image_path;                  // 图像路径
        cv::Mat image;                           // 图像数据（可选）
        std::vector<cv::Point2f> image_points;   // 2D图像点（检测到的角点）
        std::vector<cv::Point3f> object_points;  // 3D世界坐标点
        Eigen::Matrix4d pose;                    // 外参位姿（如果已知）
        bool has_pose;                           // 是否提供了位姿

        // 质量信息
        bool is_valid;
        double sharpness;
        double coverage;

        CalibrationFrame()
            : pose(Eigen::Matrix4d::Identity())
            , has_pose(false)
            , is_valid(false)
            , sharpness(0.0)
            , coverage(0.0)
        {
        }
    };

    // 相机内参结果
    struct CALIB_API IntrinsicResult {
        cv::Mat camera_matrix;         // 3×3 内参矩阵
        cv::Mat dist_coeffs;           // 畸变系数（5个或更多）
        double reprojection_error;     // 重投影误差（像素）
        cv::Size image_size;           // 图像尺寸
        bool is_valid;

        IntrinsicResult()
            : reprojection_error(0.0)
            , is_valid(false)
        {
        }
    };

    // 手眼标定结果
    struct CALIB_API HandEyeResult {
        Eigen::Matrix4d hand_eye_matrix;  // 4×4 手眼变换矩阵（相机到法兰）
        double calibration_error;         // 标定误差（mm）
        bool is_valid;

        HandEyeResult()
            : hand_eye_matrix(Eigen::Matrix4d::Identity())
            , calibration_error(0.0)
            , is_valid(false)
        {
        }
    };

    // 完整标定结果
    struct CALIB_API CalibrationResult {
        IntrinsicResult intrinsic;
        HandEyeResult hand_eye;

        // 统计信息
        int total_frames;
        int valid_frames;
        double total_time_ms;

        CalibrationResult()
            : total_frames(0)
            , valid_frames(0)
            , total_time_ms(0.0)
        {
        }
    };

} // namespace CalibCore