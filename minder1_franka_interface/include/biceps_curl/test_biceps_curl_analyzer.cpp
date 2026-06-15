#include <iostream>
#include <vector>
#include "biceps_curl_analyzer.hpp"

int main() {
    std::cout << "=== Biceps Curl Trajectory Analyzer Test ===" << std::endl;

    // 定义真实参数
    Point3D trueElbowPosition(0.3, -0.2, 0.1);  // 肘关节位置 (m)
    double trueRadius = 0.28;                    // 前臂长度 (m)
    Point3D planeNormal(0.1, 1, 0);              // 运动平面近似垂直于Y轴

    // 测试1：有停留点的轨迹
    std::cout << "\n--- Test 1: Trajectory with start/end stay ---" << std::endl;
    {
        auto trajectory = generateSimulatedTrajectory(
            trueElbowPosition,
            trueRadius,
            planeNormal,
            -0.5,           // 起始角度
            1.5,            // 结束角度
            500,            // 总点数
            0.002,          // 2mm噪声
            100,            // 开始停留100个点
            80,             // 结束停留80个点
            0.001           // 停留时1mm抖动
        );

        BicepsCurlTrajectoryAnalyzer analyzer;
        analyzer.setTrajectory(trajectory);

        // 配置过滤参数
        FilterConfig filterConfig;
        filterConfig.minVelocity = 0.02;
        filterConfig.useVelocityFilter = true;
        filterConfig.useDensityFilter = true;
        filterConfig.useVelocityWeighting = true;
        analyzer.setFilterConfig(filterConfig);

        // 配置RANSAC参数
        RansacConfig ransacConfig;
        ransacConfig.inlierThreshold = 0.005;  // 5mm
        ransacConfig.maxIterations = 1000;
        analyzer.setRansacConfig(ransacConfig);

        CircleFitResult result = analyzer.analyze();
        printResult(result, trueElbowPosition, trueRadius);
    }

    // 测试2：较大噪声
    std::cout << "\n--- Test 2: Higher noise level ---" << std::endl;
    {
        auto trajectory = generateSimulatedTrajectory(
            trueElbowPosition,
            trueRadius,
            planeNormal,
            -0.5, 1.5, 400,
            0.01,          // 5mm噪声
            80, 60, 0.002
        );

        BicepsCurlTrajectoryAnalyzer analyzer;
        analyzer.setTrajectory(trajectory);

        RansacConfig ransacConfig;
        ransacConfig.inlierThreshold = 0.01;  // 放宽到10mm
        analyzer.setRansacConfig(ransacConfig);

        CircleFitResult result = analyzer.analyze();
        printResult(result, trueElbowPosition, trueRadius);
    }

    // 测试3：不同的人体参数
    std::cout << "\n--- Test 3: Different body parameters ---" << std::endl;
    {
        Point3D differentElbow(0.25, -0.15, 0.08);
        double differentRadius = 0.32;  // 较长的前臂

        auto trajectory = generateSimulatedTrajectory(
            differentElbow,
            differentRadius,
            Point3D(0, 1, 0.1),
            -0.3, 1.8, 600,
            0.003, 120, 100, 0.0015
        );

        BicepsCurlTrajectoryAnalyzer analyzer;
        analyzer.setTrajectory(trajectory);

        CircleFitResult result = analyzer.analyze();
        printResult(result, differentElbow, differentRadius);
    }

    // 测试4：禁用过滤作为对比
    std::cout << "\n--- Test 4: Without filtering (for comparison) ---" << std::endl;
    {
        auto trajectory = generateSimulatedTrajectory(
            trueElbowPosition,
            trueRadius,
            planeNormal,
            -0.5, 1.5, 500,
            0.002, 100, 80, 0.001
        );

        BicepsCurlTrajectoryAnalyzer analyzer;
        analyzer.setTrajectory(trajectory);

        FilterConfig filterConfig;
        filterConfig.useVelocityFilter = false;
        filterConfig.useDensityFilter = false;
        filterConfig.useVelocityWeighting = false;
        analyzer.setFilterConfig(filterConfig);

        CircleFitResult result = analyzer.analyze();
        printResult(result, trueElbowPosition, trueRadius);
    }

    std::cout << "=== All tests completed ===" << std::endl;

    return 0;
}