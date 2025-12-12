#pragma once
#include "CalibrationTypes.h"
#include <vector>
#include <string>
#include <functional>

using namespace cv;
using namespace std;

namespace CalibCore {

    // 进度回调：(当前进度, 总数, 消息)
    using ProgressCallback = std::function<void(int, int, const std::string&)>;

    // 日志回调
    using LogCallback = std::function<void(const std::string&)>;

    // ====================================================================
    // 核心标定类
    // ====================================================================
    class CALIB_API CameraCalibrator {
    public:
        CameraCalibrator();
        ~CameraCalibrator();

        // 生成带时间戳的文件名。
        string generateTimestampFilename(const string& prefix,
            const string& extension);

        // 设置标定板配置
        void setPatternConfig(const PatternConfig& config);

        // 设置回调函数（可选）
        void setProgressCallback(ProgressCallback callback);
        void setLogCallback(LogCallback callback);

        std::vector<cv::Point3f> readPLY(const std::string& filename);
        // ================================================================
        // 方法1：从图像路径批量标定（推荐，最简单）
        // ================================================================

        /**
         * @brief 从图像文件批量标定相机内参
         * @param image_paths 图像文件路径列表
         * @param result 输出：标定结果
         * @return 成功返回true
         */
        bool calibrateFromImages(
            const std::vector<std::string>& image_paths,
            IntrinsicResult& result
        );

        /// <summary>
        /// 获取角点对应的3D坐标。
        /// </summary>
        void GetCornerPoints3D(int width, int height, std::vector<cv::Point2f> corners,
            vector<cv::Point3f> pointCloud, vector<cv::Point3f>& corners3D);

        Vec4d rotationMatrixToQuaternion(const Mat& R);

        void handEyeMatrixToQuaternion(const Mat& H, Vec4d& quaternion, Vec3d& translation);

        void MatrixToQuaternion(const Eigen::Matrix4d& H, Eigen::Quaterniond& quaternion,
            Eigen::Vector3d& translation);
        /**
         * @brief 从图像文件批量标定手眼关系
         * @param image_paths 图像文件路径列表
         * @param robot_poses 对应的机器人位姿列表（基座到法兰的变换）
         * @param intrinsic 相机内参（已标定）
         * @param result 输出：手眼标定结果
         * @return 成功返回true
         */
        bool calibrateHandEyeFromImages(
            const std::vector<std::string>& image_paths,
            vector<string>& cloud_path,
            const std::vector<Eigen::Matrix4d>& robot_poses,
            const IntrinsicResult& intrinsic,
            HandEyeResult& result
        );

        // ================================================================
        // 方法2：从已加载的图像标定（内存操作更快）
        // ================================================================

        /**
         * @brief 从cv::Mat批量标定相机内参
         * @param images 图像列表
         * @param result 输出：标定结果
         * @return 成功返回true
         */
        bool calibrateFromMats(
            const std::vector<cv::Mat>& images,
            IntrinsicResult& result
        );

        /**
         * @brief 从cv::Mat批量标定手眼关系
         * @param images 图像列表
         * @param robot_poses 机器人位姿列表
         * @param intrinsic 相机内参
         * @param result 输出：手眼标定结果
         * @return 成功返回true
         */
        bool calibrateHandEyeFromMats(
            const std::vector<cv::Mat>& images,
            const std::vector<Eigen::Matrix4d>& robot_poses,
            const IntrinsicResult& intrinsic,
            HandEyeResult& result
        );

        // ================================================================
        // 方法3：使用已检测的角点（最灵活，适合自定义检测）
        // ================================================================

        /**
         * @brief 从已检测的角点标定相机内参
         * @param frames 包含角点的帧列表
         * @param result 输出：标定结果
         * @return 成功返回true
         */
        bool calibrateFromFrames(
            const std::vector<CalibrationFrame>& frames,
            IntrinsicResult& result
        );

        /**
         * @brief 从已检测的角点标定手眼关系
         * @param frames 包含角点和位姿的帧列表
         * @param intrinsic 相机内参
         * @param result 输出：手眼标定结果
         * @return 成功返回true
         */
        bool calibrateHandEyeFromFrames(
            const std::vector<CalibrationFrame>& frames,
            const IntrinsicResult& intrinsic,
            HandEyeResult& result
        );

        // ================================================================
        // 一步完成：完整标定（内参+手眼）
        // ================================================================

        /**
         * @brief 一步完成内参和手眼标定
         * @param image_paths 图像路径列表
         * @param robot_poses 机器人位姿列表
         * @param result 输出：完整标定结果
         * @return 成功返回true
         */
        bool calibrateComplete(
            const std::vector<std::string>& image_paths,
            vector<string>& cloud_path,
            const std::vector<Eigen::Matrix4d>& robot_poses,
            CalibrationResult& result
        );

        // ================================================================
        // 辅助功能
        // ================================================================

        /**
         * @brief 检测单张图像中的标定板
         * @param image 输入图像
         * @param image_points 输出：检测到的2D角点
         * @param object_points 输出：对应的3D世界坐标
         * @return 成功返回true
         */
        bool detectPattern(
            const cv::Mat& image,
            std::vector<cv::Point2f>& image_points,
            std::vector<cv::Point3f>& object_points
        );

        /**
         * @brief 估计标定板位姿（需要已标定的内参）
         * @param image_points 图像角点
         * @param object_points 世界坐标点
         * @param intrinsic 相机内参
         * @param pose 输出：标定板位姿（相机到标定板的变换）
         * @return 成功返回true
         */
        bool estimatePose(
            const std::vector<cv::Point2f>& image_points,
            const std::vector<cv::Point3f>& object_points,
            const IntrinsicResult& intrinsic,
            Eigen::Matrix4d& pose
        );

        /**
         * @brief 评估图像质量
         * @param image 输入图像
         * @param image_points 检测到的角点
         * @return 质量评分（0-1，越高越好）
         */
        double evaluateImageQuality(
            const cv::Mat& image,
            const std::vector<cv::Point2f>& image_points
        );

        /**
         * @brief 绘制检测结果（用于可视化调试）
         * @param image 输入图像
         * @param image_points 角点
         * @param found 是否检测成功
         * @return 绘制后的图像
         */
        cv::Mat drawDetectionResult(
            const cv::Mat& image,
            const std::vector<cv::Point2f>& image_points,
            bool found
        );

        // ================================================================
        // 保存和加载
        // ================================================================

        /**
         * @brief 保存标定结果到文件
         * @param filename 文件路径（.yaml或.xml）
         * @param result 标定结果
         * @return 成功返回true
         */
        static bool saveCalibration(
            const std::string& filename,
            const CalibrationResult& result
        );

        /**
         * @brief 从文件加载标定结果
         * @param filename 文件路径
         * @param result 输出：标定结果
         * @return 成功返回true
         */
        static bool loadCalibration(
            const std::string& filename,
            CalibrationResult& result
        );

        /**
         * @brief 保存相机内参
         */
        static bool saveIntrinsic(
            const std::string& filename,
            const IntrinsicResult& intrinsic
        );

        /**
         * @brief 加载相机内参
         */
        static bool loadIntrinsic(
            const std::string& filename,
            IntrinsicResult& intrinsic
        );

        // 读取直接参数格式
        bool readDirectFormatIntrinsic(const std::string& filename,
            cv::Mat& cameraMatrix,
            cv::Mat& distCoeffs);

    private:
        class Impl;
        std::unique_ptr<Impl> pImpl_;
    };

    // ====================================================================
    // 辅助函数
    // ====================================================================

    /**
     * @brief 从CSV文件加载机器人位姿
     * @param filename CSV文件路径
     * @param poses 输出：位姿列表
     * @return 成功返回true
     *
     * CSV格式：x, y, z, rx, ry, rz（位置单位：mm，角度单位：度）
     */
    CALIB_API bool loadRobotPosesFromCSV(
        const std::string& filename,
        std::vector<Eigen::Matrix4d>& poses
    );

    /**
     * @brief 从文件夹批量加载图像
     * @param folder_path 文件夹路径
     * @param image_paths 输出：图像路径列表
     * @param extension 图像扩展名（默认".png"）
     * @return 加载的图像数量
     */
    CALIB_API int loadImagesFromFolder(
        const std::string& folder_path,
        std::vector<std::string>& image_paths,
        const std::string& extension = ".png"
    );

    /**
     * @brief 生成标定报告（文本格式）
     * @param filename 输出文件路径
     * @param result 标定结果
     * @return 成功返回true
     */
    CALIB_API bool generateCalibrationReport(
        const std::string& filename,
        const CalibrationResult& result
    );

} // namespace CalibCore