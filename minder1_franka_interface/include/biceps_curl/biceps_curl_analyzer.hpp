#ifndef BICEPS_CURL_ANALYZER_HPP
#define BICEPS_CURL_ANALYZER_HPP

#include <iostream>
#include <vector>
#include <cmath>
#include <algorithm>
#include <random>
#include <numeric>
#include <Eigen/Dense>

// 3D点结构
struct Point3D {
    double x, y, z;
    double timestamp;  // 时间戳，用于计算速度
    
    Point3D(double x = 0, double y = 0, double z = 0, double t = 0)
        : x(x), y(y), z(z), timestamp(t) {}
    
    Point3D operator-(const Point3D& other) const {
        return Point3D(x - other.x, y - other.y, z - other.z);
    }
    
    Point3D operator+(const Point3D& other) const {
        return Point3D(x + other.x, y + other.y, z + other.z);
    }
    
    Point3D operator*(double scalar) const {
        return Point3D(x * scalar, y * scalar, z * scalar);
    }
    
    double norm() const {
        return std::sqrt(x * x + y * y + z * z);
    }
    
    double squaredNorm() const {
        return x * x + y * y + z * z;
    }
    
    Point3D normalized() const {
        double n = norm();
        if (n < 1e-10) return Point3D(0, 0, 0);
        return Point3D(x / n, y / n, z / n);
    }
    
    double dot(const Point3D& other) const {
        return x * other.x + y * other.y + z * other.z;
    }
    
    Point3D cross(const Point3D& other) const {
        return Point3D(
            y * other.z - z * other.y,
            z * other.x - x * other.z,
            x * other.y - y * other.x
        );
    }

    Eigen::Matrix<double,3,1> toEigen() const {
        return Eigen::Matrix<double,3,1>(x, y, z);
      }
};

// 拟合结果结构
struct CircleFitResult {
    Point3D center;          // 圆心（肘关节位置）
    double radius;           // 半径
    Point3D normal;          // 圆所在平面的法向量
    double fitError;         // 拟合误差（均方根误差）
    int inlierCount;         // 内点数量
    bool isValid;            // 拟合是否有效
    
    CircleFitResult() : radius(0), fitError(0), inlierCount(0), isValid(false) {}
};

// 轨迹过滤配置
struct FilterConfig {
    double minVelocity = 0.01;           // 最小速度阈值 (m/s)
    double maxVelocity = 2.0;            // 最大速度阈值 (m/s)
    double spatialDensityRadius = 0.005; // 空间密度过滤半径 (m)
    int maxPointsInRadius = 3;           // 密度阈值
    bool useVelocityFilter = true;
    bool useDensityFilter = true;
    bool useVelocityWeighting = true;    // 在拟合时使用速度加权
};

// RANSAC配置
struct RansacConfig {
    int maxIterations = 1000;
    double inlierThreshold = 0.005;  // 内点距离阈值 (m)
    double minInlierRatio = 0.6;     // 最小内点比例
    int minSampleSize = 5;           // 最小采样点数
};

/**
 * 二头弯举轨迹分析类
 * 用于从示教轨迹中提取肘关节位置和弯举半径
 */
class BicepsCurlTrajectoryAnalyzer {
public:
    BicepsCurlTrajectoryAnalyzer() = default;
    
    /**
     * 设置过滤配置
     */
    void setFilterConfig(const FilterConfig& config) {
        filterConfig_ = config;
    }
    
    /**
     * 设置RANSAC配置
     */
    void setRansacConfig(const RansacConfig& config) {
        ransacConfig_ = config;
    }
    
    /**
     * 添加轨迹点
     */
    void addPoint(const Point3D& point) {
        rawTrajectory_.push_back(point);
    }
    
    /**
     * 添加轨迹点（便捷方法）
     */
    void addPoint(double x, double y, double z, double timestamp) {
        rawTrajectory_.emplace_back(x, y, z, timestamp);
    }
    
    /**
     * 批量设置轨迹
     */
    void setTrajectory(const std::vector<Point3D>& trajectory) {
        rawTrajectory_ = trajectory;
    }
    
    /**
     * 清空轨迹数据
     */
    void clear() {
        rawTrajectory_.clear();
        filteredTrajectory_.clear();
        velocities_.clear();
    }
    
    /**
     * 执行完整分析流程
     */
    CircleFitResult analyze() {
        if (rawTrajectory_.size() < 10) {
            std::cerr << "Error: Not enough trajectory points (need at least 10)" << std::endl;
            return CircleFitResult();
        }
        
        // 1. 计算速度
        computeVelocities();
        
        // 2. 过滤轨迹
        filterTrajectory();
        
        if (filteredTrajectory_.size() < static_cast<size_t>(ransacConfig_.minSampleSize)) {
            std::cerr << "Error: Not enough points after filtering" << std::endl;
            return CircleFitResult();
        }
        
        // 3. 使用RANSAC拟合3D圆
        CircleFitResult result = fitCircle3DRANSAC();
        
        // 4. 使用内点进行精细拟合
        if (result.isValid) {
            result = refineFit(result);
        }
        
        return result;
    }
    
    /**
     * 获取过滤后的轨迹
     */
    const std::vector<Point3D>& getFilteredTrajectory() const {
        return filteredTrajectory_;
    }
    
    /**
     * 获取原始轨迹
     */
    const std::vector<Point3D>& getRawTrajectory() const {
        return rawTrajectory_;
    }
    
    /**
     * 获取速度数据
     */
    const std::vector<double>& getVelocities() const {
        return velocities_;
    }

private:
    std::vector<Point3D> rawTrajectory_;
    std::vector<Point3D> filteredTrajectory_;
    std::vector<double> velocities_;
    std::vector<double> filteredWeights_;
    FilterConfig filterConfig_;
    RansacConfig ransacConfig_;
    std::mt19937 rng_{std::random_device{}()};
    
    /**
     * 计算每个点的速度
     */
    void computeVelocities() {
        velocities_.clear();
        velocities_.resize(rawTrajectory_.size(), 0.0);
        
        for (size_t i = 1; i < rawTrajectory_.size(); ++i) {
            double dt = rawTrajectory_[i].timestamp - rawTrajectory_[i-1].timestamp;
            if (dt > 1e-6) {
                Point3D diff = rawTrajectory_[i] - rawTrajectory_[i-1];
                velocities_[i] = diff.norm() / dt;
            }
        }
        
        // 处理第一个点，使用下一个点的速度
        if (velocities_.size() > 1) {
            velocities_[0] = velocities_[1];
        }
        
        // 应用中值滤波平滑速度
        smoothVelocities(5);
    }
    
    /**
     * 对速度进行中值滤波
     */
    void smoothVelocities(int windowSize) {
        if (velocities_.size() < static_cast<size_t>(windowSize)) return;
        
        std::vector<double> smoothed(velocities_.size());
        int halfWindow = windowSize / 2;
        
        for (size_t i = 0; i < velocities_.size(); ++i) {
            std::vector<double> window;
            for (int j = -halfWindow; j <= halfWindow; ++j) {
                int idx = static_cast<int>(i) + j;
                if (idx >= 0 && idx < static_cast<int>(velocities_.size())) {
                    window.push_back(velocities_[idx]);
                }
            }
            std::sort(window.begin(), window.end());
            smoothed[i] = window[window.size() / 2];
        }
        
        velocities_ = smoothed;
    }
    
    /**
     * 过滤轨迹点
     */
    void filterTrajectory() {
        filteredTrajectory_.clear();
        filteredWeights_.clear();
        
        // 标记要保留的点
        std::vector<bool> keepPoint(rawTrajectory_.size(), true);
        
        // 1. 速度过滤
        if (filterConfig_.useVelocityFilter) {
            for (size_t i = 0; i < rawTrajectory_.size(); ++i) {
                if (velocities_[i] < filterConfig_.minVelocity ||
                    velocities_[i] > filterConfig_.maxVelocity) {
                    keepPoint[i] = false;
                }
            }
        }
        
        // 2. 收集通过速度过滤的点
        std::vector<size_t> candidateIndices;
        for (size_t i = 0; i < rawTrajectory_.size(); ++i) {
            if (keepPoint[i]) {
                candidateIndices.push_back(i);
            }
        }
        
        // 3. 密度过滤（在候选点中进行）
        if (filterConfig_.useDensityFilter && candidateIndices.size() > 10) {
            std::vector<bool> densityKeep(candidateIndices.size(), true);
            
            for (size_t i = 0; i < candidateIndices.size(); ++i) {
                if (!densityKeep[i]) continue;
                
                int nearbyCount = 0;
                const Point3D& pi = rawTrajectory_[candidateIndices[i]];
                
                for (size_t j = i + 1; j < candidateIndices.size(); ++j) {
                    if (!densityKeep[j]) continue;
                    
                    const Point3D& pj = rawTrajectory_[candidateIndices[j]];
                    double dist = (pi - pj).norm();
                    
                    if (dist < filterConfig_.spatialDensityRadius) {
                        nearbyCount++;
                        if (nearbyCount > filterConfig_.maxPointsInRadius) {
                            // 保留速度较大的点
                            if (velocities_[candidateIndices[j]] > velocities_[candidateIndices[i]]) {
                                densityKeep[i] = false;
                                break;
                            } else {
                                densityKeep[j] = false;
                            }
                        }
                    }
                }
            }
            
            // 更新候选点
            std::vector<size_t> newCandidates;
            for (size_t i = 0; i < candidateIndices.size(); ++i) {
                if (densityKeep[i]) {
                    newCandidates.push_back(candidateIndices[i]);
                }
            }
            candidateIndices = newCandidates;
        }
        
        // 4. 构建过滤后的轨迹和权重
        for (size_t idx : candidateIndices) {
            filteredTrajectory_.push_back(rawTrajectory_[idx]);
            
            // 使用速度作为权重
            if (filterConfig_.useVelocityWeighting) {
                filteredWeights_.push_back(velocities_[idx]);
            } else {
                filteredWeights_.push_back(1.0);
            }
        }
        
        // 归一化权重
        if (!filteredWeights_.empty()) {
            double maxWeight = *std::max_element(filteredWeights_.begin(), filteredWeights_.end());
            if (maxWeight > 1e-6) {
                for (double& w : filteredWeights_) {
                    w /= maxWeight;
                }
            }
        }
        
        std::cout << "Filtering: " << rawTrajectory_.size() << " -> " 
                  << filteredTrajectory_.size() << " points" << std::endl;
    }
    
    /**
     * 使用RANSAC拟合3D圆
     */
    CircleFitResult fitCircle3DRANSAC() {
        CircleFitResult bestResult;
        int bestInlierCount = 0;
        
        int n = static_cast<int>(filteredTrajectory_.size());
        std::uniform_int_distribution<int> dist(0, n - 1);
        
        for (int iter = 0; iter < ransacConfig_.maxIterations; ++iter) {
            // 随机选择点
            std::vector<int> sampleIndices;
            while (sampleIndices.size() < static_cast<size_t>(ransacConfig_.minSampleSize)) {
                int idx = dist(rng_);
                if (std::find(sampleIndices.begin(), sampleIndices.end(), idx) == sampleIndices.end()) {
                    sampleIndices.push_back(idx);
                }
            }
            
            // 收集采样点
            std::vector<Point3D> samplePoints;
            for (int idx : sampleIndices) {
                samplePoints.push_back(filteredTrajectory_[idx]);
            }
            
            // 拟合圆
            auto result = fitCircle3DAlgebraic(samplePoints);
            if (!result.isValid) continue;
            
            // 计算内点
            std::vector<int> inliers;
            for (int i = 0; i < n; ++i) {
                double error = computePointToCircleDistance(filteredTrajectory_[i], result);
                if (error < ransacConfig_.inlierThreshold) {
                    inliers.push_back(i);
                }
            }
            
            // 更新最佳结果
            if (static_cast<int>(inliers.size()) > bestInlierCount) {
                bestInlierCount = static_cast<int>(inliers.size());
                bestResult = result;
                bestResult.inlierCount = bestInlierCount;
            }
            
            // 检查是否找到足够好的结果
            double inlierRatio = static_cast<double>(bestInlierCount) / n;
            if (inlierRatio > 0.9) break;
        }
        
        double inlierRatio = static_cast<double>(bestInlierCount) / n;
        bestResult.isValid = (inlierRatio >= ransacConfig_.minInlierRatio);
        
        if (!bestResult.isValid) {
            std::cerr << "Warning: Inlier ratio too low: " << inlierRatio << std::endl;
        }
        
        return bestResult;
    }
    
    /**
     * 使用代数方法拟合3D圆
     */
    CircleFitResult fitCircle3DAlgebraic(const std::vector<Point3D>& points) {
        CircleFitResult result;
        
        if (points.size() < 5) {
            return result;
        }
        
        // 1. 计算质心
        Point3D centroid(0, 0, 0);
        for (const auto& p : points) {
            centroid = centroid + p;
        }
        centroid = centroid * (1.0 / points.size());
        
        // 2. 使用PCA拟合平面
        Eigen::MatrixXd A(points.size(), 3);
        for (size_t i = 0; i < points.size(); ++i) {
            A(i, 0) = points[i].x - centroid.x;
            A(i, 1) = points[i].y - centroid.y;
            A(i, 2) = points[i].z - centroid.z;
        }
        
        Eigen::JacobiSVD<Eigen::MatrixXd> svd(A, Eigen::ComputeThinV);
        Eigen::Vector3d normal = svd.matrixV().col(2);
        result.normal = Point3D(normal(0), normal(1), normal(2));
        
        // 3. 建立局部坐标系
        Eigen::Vector3d n = normal.normalized();
        Eigen::Vector3d u, v;
        
        if (std::abs(n(0)) < 0.9) {
            u = Eigen::Vector3d(1, 0, 0).cross(n).normalized();
        } else {
            u = Eigen::Vector3d(0, 1, 0).cross(n).normalized();
        }
        v = n.cross(u);
        
        // 4. 将点投影到局部2D平面
        std::vector<Eigen::Vector2d> points2D;
        for (const auto& p : points) {
            Eigen::Vector3d pp(p.x - centroid.x, p.y - centroid.y, p.z - centroid.z);
            double px = pp.dot(u);
            double py = pp.dot(v);
            points2D.emplace_back(px, py);
        }
        
        // 5. 在2D平面上拟合圆 (Kasa方法)
        Eigen::MatrixXd B(points2D.size(), 3);
        Eigen::VectorXd d(points2D.size());
        
        for (size_t i = 0; i < points2D.size(); ++i) {
            double x = points2D[i](0);
            double y = points2D[i](1);
            B(i, 0) = x;
            B(i, 1) = y;
            B(i, 2) = 1.0;
            d(i) = x * x + y * y;
        }
        
        Eigen::Vector3d params = B.colPivHouseholderQr().solve(d);
        
        double cx2D = params(0) / 2.0;
        double cy2D = params(1) / 2.0;
        double r2 = params(2) + cx2D * cx2D + cy2D * cy2D;
        
        if (r2 <= 0) {
            return result;
        }
        
        result.radius = std::sqrt(r2);
        
        // 6. 将圆心转换回3D坐标
        Eigen::Vector3d center3D = Eigen::Vector3d(centroid.x, centroid.y, centroid.z)
                                   + cx2D * u + cy2D * v;
        result.center = Point3D(center3D(0), center3D(1), center3D(2));
        
        // 7. 计算拟合误差
        double totalError = 0;
        for (const auto& p : points) {
            double error = computePointToCircleDistance(p, result);
            totalError += error * error;
        }
        result.fitError = std::sqrt(totalError / points.size());
        result.isValid = true;
        
        return result;
    }
    
    /**
     * 计算点到圆的距离
     */
    double computePointToCircleDistance(const Point3D& point, const CircleFitResult& circle) {
        // 将点投影到平面
        Point3D pc = point - circle.center;
        double distToPlane = pc.dot(circle.normal);
        
        // 点在平面上的投影到圆心的距离
        Point3D projectedVec = pc - circle.normal * distToPlane;
        double distToCenter = projectedVec.norm();
        
        // 到圆的距离
        double distToCircle = std::abs(distToCenter - circle.radius);
        
        // 总距离（考虑到平面的距离）
        return std::sqrt(distToCircle * distToCircle + distToPlane * distToPlane);
    }
    
    /**
     * 使用内点进行精细拟合
     */
    CircleFitResult refineFit(const CircleFitResult& initialResult) {
        // 收集内点
        std::vector<Point3D> inlierPoints;
        std::vector<double> inlierWeights;
        
        for (size_t i = 0; i < filteredTrajectory_.size(); ++i) {
            double error = computePointToCircleDistance(filteredTrajectory_[i], initialResult);
            if (error < ransacConfig_.inlierThreshold * 2) {
                inlierPoints.push_back(filteredTrajectory_[i]);
                inlierWeights.push_back(filteredWeights_[i]);
            }
        }
        
        if (inlierPoints.size() < 10) {
            return initialResult;
        }
        
        return fitCircle3DWeighted(inlierPoints, inlierWeights);
    }
    
    /**
     * 加权3D圆拟合
     */
    CircleFitResult fitCircle3DWeighted(const std::vector<Point3D>& points,
                                         const std::vector<double>& weights) {
        CircleFitResult result;
        
        // 1. 加权质心
        Point3D centroid(0, 0, 0);
        double totalWeight = 0;
        for (size_t i = 0; i < points.size(); ++i) {
            centroid = centroid + points[i] * weights[i];
            totalWeight += weights[i];
        }
        centroid = centroid * (1.0 / totalWeight);
        
        // 2. 加权PCA
        Eigen::MatrixXd A(points.size(), 3);
        
        for (size_t i = 0; i < points.size(); ++i) {
            double w = std::sqrt(weights[i]);
            A(i, 0) = (points[i].x - centroid.x) * w;
            A(i, 1) = (points[i].y - centroid.y) * w;
            A(i, 2) = (points[i].z - centroid.z) * w;
        }
        
        Eigen::JacobiSVD<Eigen::MatrixXd> svd(A, Eigen::ComputeThinV);
        Eigen::Vector3d normal = svd.matrixV().col(2);
        result.normal = Point3D(normal(0), normal(1), normal(2));
        
        // 3. 建立局部坐标系
        Eigen::Vector3d n = normal.normalized();
        Eigen::Vector3d u, v;
        
        if (std::abs(n(0)) < 0.9) {
            u = Eigen::Vector3d(1, 0, 0).cross(n).normalized();
        } else {
            u = Eigen::Vector3d(0, 1, 0).cross(n).normalized();
        }
        v = n.cross(u);
        
        // 4. 投影到2D并加权拟合
        Eigen::MatrixXd B(points.size(), 3);
        Eigen::VectorXd d(points.size());
        
        for (size_t i = 0; i < points.size(); ++i) {
            Eigen::Vector3d pp(points[i].x - centroid.x, 
                              points[i].y - centroid.y, 
                              points[i].z - centroid.z);
            double px = pp.dot(u);
            double py = pp.dot(v);
            double w = std::sqrt(weights[i]);
            
            B(i, 0) = px * w;
            B(i, 1) = py * w;
            B(i, 2) = w;
            d(i) = (px * px + py * py) * w;
        }
        
        Eigen::Vector3d params = B.colPivHouseholderQr().solve(d);
        
        double cx2D = params(0) / 2.0;
        double cy2D = params(1) / 2.0;
        double r2 = params(2) + cx2D * cx2D + cy2D * cy2D;
        
        if (r2 <= 0) {
            return result;
        }
        
        result.radius = std::sqrt(r2);
        
        Eigen::Vector3d center3D = Eigen::Vector3d(centroid.x, centroid.y, centroid.z)
                                   + cx2D * u + cy2D * v;
        result.center = Point3D(center3D(0), center3D(1), center3D(2));
        
        // 计算加权拟合误差
        double totalError = 0;
        double totalW = 0;
        for (size_t i = 0; i < points.size(); ++i) {
            double error = computePointToCircleDistance(points[i], result);
            totalError += weights[i] * error * error;
            totalW += weights[i];
        }
        result.fitError = std::sqrt(totalError / totalW);
        result.inlierCount = static_cast<int>(points.size());
        result.isValid = true;
        
        return result;
    }
};

// ==================== 辅助函数 ====================

/**
 * 生成模拟的二头弯举轨迹数据（用于测试）
 */
inline std::vector<Point3D> generateSimulatedTrajectory(
    const Point3D& elbowPosition,
    double radius,
    const Point3D& normal,
    double startAngle,
    double endAngle,
    int numPoints,
    double noiseLevel,
    int startStayPoints,
    int endStayPoints,
    double stayNoise
) {
    std::vector<Point3D> trajectory;
    std::mt19937 rng(42);
    std::normal_distribution<double> noise(0, noiseLevel);
    std::normal_distribution<double> stayNoiseGen(0, stayNoise);
    
    // 建立局部坐标系
    Eigen::Vector3d n(normal.x, normal.y, normal.z);
    n.normalize();
    Eigen::Vector3d u, v;
    
    if (std::abs(n(0)) < 0.9) {
        u = Eigen::Vector3d(1, 0, 0).cross(n).normalized();
    } else {
        u = Eigen::Vector3d(0, 1, 0).cross(n).normalized();
    }
    v = n.cross(u);
    
    double timestamp = 0;
    double dt = 0.01;
    
    // 起始停留点
    Point3D startPoint;
    {
        double angle = startAngle;
        Eigen::Vector3d pos = Eigen::Vector3d(elbowPosition.x, elbowPosition.y, elbowPosition.z)
                            + radius * (std::cos(angle) * u + std::sin(angle) * v);
        startPoint = Point3D(pos(0), pos(1), pos(2));
    }
    
    for (int i = 0; i < startStayPoints; ++i) {
        Point3D p = startPoint;
        p.x += stayNoiseGen(rng);
        p.y += stayNoiseGen(rng);
        p.z += stayNoiseGen(rng);
        p.timestamp = timestamp;
        trajectory.push_back(p);
        timestamp += dt;
    }
    
    // 运动轨迹
    int motionPoints = numPoints - startStayPoints - endStayPoints;
    for (int i = 0; i < motionPoints; ++i) {
        double t = static_cast<double>(i) / (motionPoints - 1);
        double angle = startAngle + t * (endAngle - startAngle);
        
        Eigen::Vector3d pos = Eigen::Vector3d(elbowPosition.x, elbowPosition.y, elbowPosition.z)
                            + radius * (std::cos(angle) * u + std::sin(angle) * v);
        
        Point3D p(pos(0) + noise(rng), pos(1) + noise(rng), pos(2) + noise(rng), timestamp);
        trajectory.push_back(p);
        timestamp += dt;
    }
    
    // 结束停留点
    Point3D endPoint;
    {
        double angle = endAngle;
        Eigen::Vector3d pos = Eigen::Vector3d(elbowPosition.x, elbowPosition.y, elbowPosition.z)
                            + radius * (std::cos(angle) * u + std::sin(angle) * v);
        endPoint = Point3D(pos(0), pos(1), pos(2));
    }
    
    for (int i = 0; i < endStayPoints; ++i) {
        Point3D p = endPoint;
        p.x += stayNoiseGen(rng);
        p.y += stayNoiseGen(rng);
        p.z += stayNoiseGen(rng);
        p.timestamp = timestamp;
        trajectory.push_back(p);
        timestamp += dt;
    }
    
    return trajectory;
}

/**
 * 打印结果
 */
inline void printResult(const CircleFitResult& result, const Point3D& trueCenter, double trueRadius) {
    std::cout << "\n========== Fitting Result ==========" << std::endl;
    
    if (!result.isValid) {
        std::cout << "Fitting FAILED!" << std::endl;
        return;
    }
    
    std::cout << "Estimated elbow position: (" 
              << result.center.x << ", " 
              << result.center.y << ", " 
              << result.center.z << ")" << std::endl;
    
    std::cout << "True elbow position: (" 
              << trueCenter.x << ", " 
              << trueCenter.y << ", " 
              << trueCenter.z << ")" << std::endl;
    
    double centerError = (result.center - trueCenter).norm();
    std::cout << "Center error: " << centerError * 1000 << " mm" << std::endl;
    
    std::cout << "\nEstimated radius: " << result.radius * 100 << " cm" << std::endl;
    std::cout << "True radius: " << trueRadius * 100 << " cm" << std::endl;
    std::cout << "Radius error: " << std::abs(result.radius - trueRadius) * 1000 << " mm" << std::endl;
    
    std::cout << "\nPlane normal: (" 
              << result.normal.x << ", " 
              << result.normal.y << ", " 
              << result.normal.z << ")" << std::endl;
    
    std::cout << "Fit RMSE: " << result.fitError * 1000 << " mm" << std::endl;
    std::cout << "Inlier count: " << result.inlierCount << std::endl;
    std::cout << "====================================\n" << std::endl;
}

#endif // BICEPS_CURL_ANALYZER_HPP