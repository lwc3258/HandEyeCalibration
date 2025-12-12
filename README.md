##更新说明
（1）2025年12月12日：将opencv的内参标定去除，使用相机的内参进行相机外参的估计，达到手眼标定精度要求。


CameraCalibrationTool 使用说明
=================================



功能简介
---------------------------------
该工具包含两个主要功能模块：
1. CalibrationTest.exe — 相机标定与手眼标定计算
2. CalibrationVerify.exe — 手眼标定验证与机器人空间点验证


使用步骤
---------------------------------

Step 1️：准备标定图像和机器人位姿
1. 将标定过程中拍摄的图片放入 images 文件夹中，命名为：
   calib_001.png, calib_002.png, ..., calib_020.png
2. 在 poses.csv 中记录对应图片的末端位姿：
   x,y,z,qw,qx,qy,qz
   504.940,-229.080,400,0.000077,0.149039,-0.988831,-0.000011

Step 2️：运行标定程序
运行：
   CalibrationTest.exe
程序会输出：
- calibration_report.json
- camera_intrinsic.yaml
- calibration_result.yaml
- detection_result.png

Step 3️：拍摄靶点并导出点云
1. 拍摄验证靶点（针尖或标志球）。
2. 将点云导入 CloudCompare，使用 Point Picking 工具选择靶点，记录坐标到 cloud_point.txt。
3. 拍摄该靶点时的末端位姿保存为 robot_pose.txt。

Step 4️：运行验证程序
运行：
   CalibrationVerify.exe
程序会输出：
   === Hand-Eye Verification ===
   Point 1 base coord: [364.347, 325.335, -314.94]

Step 5️：机器人实测验证
1. 让机器人移动到输出的基坐标点。
2. 检查 TCP 是否准确对准物理靶点。
3. 若误差 ≤1mm，则标定成功；若误差较大，请重新采集样本点重标定。


文件说明汇总
---------------------------------
CalibrationTest.exe       - 相机+手眼标定程序
CalibrationVerify.exe     - 标定结果验证程序
poses.csv                 - 标定图像对应的机器人位姿
cloud_point.txt           - 从点云选取的验证点坐标
robot_pose.txt            - 拍摄验证点时的机器人位姿
calibration_report.json   - 标定计算结果报告
detection_result.png      - 棋盘格检测可视化图

