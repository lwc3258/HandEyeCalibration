#define _USE_MATH_DEFINES  // 激活 MSVC 编译器的 M_PI 定义
#include <cmath>           // 包含数学常数头文件
#ifndef M_PI
#define M_PI 3.14159265358979323846f  // 单精度 π（适配 float 类型）
#endif

#include <Eigen/Core>
#include <Eigen/Geometry>
#include <iostream>
#include <cmath>
#include <limits>  // 用于输入验证

/**
 * @brief 安全读取浮点数（处理无效输入）
 * @param prompt 输入提示信息
 * @return 读取到的有效浮点数
 */
float safeReadFloat(const std::string& prompt)
{
    float value;
    while (true)
    {
        std::cout << prompt;
        std::cin >> value;
        if (std::cin.good())  // 输入有效
        {
            break;
        }
        // 输入无效，清除错误状态并忽略缓冲区
        std::cin.clear();
        std::cin.ignore(std::numeric_limits<std::streamsize>::max(), '\n');
        std::cerr << "输入错误！请输入一个有效的数字。" << std::endl;
    }
    return value;
}

/**
 * @brief 读取旋转轴（验证非零向量）
 * @return 有效的3D旋转轴向量
 */
Eigen::Vector3f readRotationAxis()
{
    Eigen::Vector3f axis;
    while (true)
    {
        std::cout << "\n===== 输入旋转轴（3D向量，x y z 分量）=====" << std::endl;
        axis.x() = safeReadFloat("旋转轴 x 分量：");
        axis.y() = safeReadFloat("旋转轴 y 分量：");
        axis.z() = safeReadFloat("旋转轴 z 分量：");

        // 验证旋转轴非零向量
        if (axis.norm() < 1e-6)
        {
            std::cerr << "错误：旋转轴不能是零向量！请重新输入。" << std::endl;
            continue;
        }
        break;
    }
    return axis;
}

/**
 * @brief 读取旋转角（支持角度/弧度，自动转换为弧度）
 * @return 旋转角（弧度）
 */
float readRotationAngle()
{
    float angle;
    int unit_choice;
    std::cout << "\n===== 输入旋转角 =====" << std::endl;
    std::cout << "1. 角度（°）" << std::endl;
    std::cout << "2. 弧度（rad）" << std::endl;

    // 选择单位（处理无效选择）
    while (true)
    {
        std::cout << "请选择角度单位（输入1或2）：";
        std::cin >> unit_choice;
        if (std::cin.good() && (unit_choice == 1 || unit_choice == 2))
        {
            break;
        }
        std::cin.clear();
        std::cin.ignore(std::numeric_limits<std::streamsize>::max(), '\n');
        std::cerr << "输入错误！请输入1（角度）或2（弧度）。" << std::endl;
    }

    // 读取角度值并转换
    if (unit_choice == 1)
    {
        angle = safeReadFloat("输入旋转角度（°）：");
        float angle_rad = angle * M_PI / 180.0f;  // 角度转弧度
        std::cout << "已转换为弧度：" << angle_rad << " rad" << std::endl;
        return angle_rad;
    }
    else
    {
        angle = safeReadFloat("输入旋转角度（rad）：");
        std::cout << "旋转角度（rad）：" << angle << std::endl;
        return angle;
    }
}

/**
 * @brief 读取平移向量
 * @return 3D平移向量
 */
Eigen::Vector3f readTranslation()
{
    Eigen::Vector3f trans;
    std::cout << "\n===== 输入平移向量（x y z 分量）=====" << std::endl;
    trans.x() = safeReadFloat("平移 x 分量：");
    trans.y() = safeReadFloat("平移 y 分量：");
    trans.z() = safeReadFloat("平移 z 分量：");
    return trans;
}

/**
 * @brief 将「旋转轴+旋转角+平移」转换为 4x4 齐次变换矩阵
 * @param rotation_axis 旋转轴（3D向量，函数内部会自动归一化）
 * @param rotation_angle 旋转角（单位：弧度）
 * @param translation 平移向量（3D向量）
 * @return Eigen::Matrix4f 4x4 齐次变换矩阵（兼容PCL）
 */
Eigen::Matrix4f getTransformMatrix(const Eigen::Vector3f& rotation_axis,
    float rotation_angle,
    const Eigen::Vector3f& translation)
{
    // 1. 归一化旋转轴（罗德里格斯公式要求单位向量）
    Eigen::Vector3f normalized_axis = rotation_axis.normalized();
    std::cout << "\n旋转轴归一化后：(" << normalized_axis.x()
        << ", " << normalized_axis.y() << ", " << normalized_axis.z() << ")" << std::endl;

    // 2. 罗德里格斯公式计算3x3旋转矩阵
    Eigen::AngleAxisf rotation(rotation_angle, normalized_axis);
    Eigen::Matrix3f rotation_matrix = rotation.toRotationMatrix();

    // 3. 构造4x4齐次变换矩阵
    Eigen::Matrix4f transform_matrix = Eigen::Matrix4f::Identity();
    transform_matrix.block<3, 3>(0, 0) = rotation_matrix;  // 旋转部分
    transform_matrix.block<3, 1>(0, 3) = translation;      // 平移部分

    return transform_matrix;
}

// -------------------------- 主函数（交互式流程）--------------------------
int main()
{
    std::cout << "========================================" << std::endl;
    std::cout << "         旋转+平移 → 变换矩阵转换       " << std::endl;
    std::cout << "========================================" << std::endl;

    // 1. 读取用户输入
    Eigen::Vector3f rotation_axis = readRotationAxis();
    float rotation_angle = readRotationAngle();
    Eigen::Vector3f translation = readTranslation();

    // 2. 计算变换矩阵
    Eigen::Matrix4f transform_matrix = getTransformMatrix(rotation_axis, rotation_angle, translation);

    // 3. 输出结果
    std::cout << "\n========================================" << std::endl;
    std::cout << "           最终 4x4 齐次变换矩阵          " << std::endl;
    std::cout << "========================================" << std::endl;
    std::cout << transform_matrix << std::endl;

    // -------------------------- 新增：防止窗口闪退 --------------------------
    std::cout << "\n\n按任意键关闭窗口..." << std::endl;
    system("pause");  // Windows 环境专用（推荐）
    return 0;
}