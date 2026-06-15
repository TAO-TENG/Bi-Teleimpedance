#ifndef TEST_FRAMEWORK_HPP
#define TEST_FRAMEWORK_HPP

#include "inertia_projection.hpp"
#include <iostream>
#include <iomanip>
#include <vector>
#include <random>
#include <algorithm>

namespace inertia {
namespace test {

using namespace Eigen;

// ========================= 综合评估指标 =========================

struct ComprehensiveMetrics {
    // 基本结果
    ProjectionResult projection_result;
    VectorXd desired_projections;
    
    // 需求1: 期望方向精度
    double max_desired_deviation;
    double mean_desired_deviation;
    double desired_directions_score;
    
    // 需求2: 非期望方向保真度
    VectorXd original_other_projections;
    VectorXd final_other_projections;
    double max_preservation_error;
    double mean_preservation_error;
    double preservation_score;
    
    // 需求3: 边界约束
    double alpha;
    double beta;
    int random_tests_count;
    int bound_violations;
    double min_random_projection;
    double max_random_projection;
    double worst_lower_violation;
    double worst_upper_violation;
    double bounds_score;
    
    // 综合得分
    double overall_score;
};

// ========================= 测试用例 =========================

struct TestCase {
    std::string name;
    std::string description;
    MatrixXd M;
    MatrixXd Q;
    VectorXd desired;
    double alpha;
    double beta;
};

// ========================= 测试评估器 =========================

class TestEvaluator {
public:
    static ComprehensiveMetrics evaluate(
        const MatrixXd& M_original,
        const ProjectionResult& result,
        const MatrixXd& Q_desired,
        const VectorXd& desired_values,
        double alpha,
        double beta,
        int num_random_tests = 1000);
    
    static void print_result(const ComprehensiveMetrics& metrics);
    static void print_comparison_table(const std::vector<ComprehensiveMetrics>& results);
    
    // 测试用例生成器
    static TestCase generate_simple_case();
    static TestCase generate_tight_constraints_case();
    static TestCase generate_many_directions_case();
};

// ========================= 实现 =========================

inline ComprehensiveMetrics TestEvaluator::evaluate(
    const MatrixXd& M_original,
    const ProjectionResult& result,
    const MatrixXd& Q_desired,
    const VectorXd& desired_values,
    double alpha,
    double beta,
    int num_random_tests) {
    
    ComprehensiveMetrics metrics;
    metrics.projection_result = result;
    metrics.desired_projections = desired_values;
    metrics.alpha = alpha;
    metrics.beta = beta;
    metrics.random_tests_count = num_random_tests;
    
    int n = M_original.rows();
    int m = Q_desired.cols();
    
    MatrixXd M_sym = symmetrize(M_original);
    MatrixXd X_sym = symmetrize(result.X_final);
    
    // ========== 需求1: 期望方向精度 ==========
    VectorXd errors = result.achieved_projections - desired_values;
    
    double sum_rel_error = 0.0;
    double max_rel_error = 0.0;
    
    for (int i = 0; i < m; i++) {
        double abs_error = std::abs(errors(i));
        double rel_error = abs_error / std::abs(desired_values(i));
        sum_rel_error += rel_error;
        max_rel_error = std::max(max_rel_error, rel_error);
    }
    
    metrics.max_desired_deviation = max_rel_error;
    metrics.mean_desired_deviation = sum_rel_error / m;
    metrics.desired_directions_score = std::max(0.0, 100.0 - metrics.mean_desired_deviation * 100.0);
    
    // ========== 需求2: 非期望方向保真度 ==========
    std::mt19937 rng(42);
    std::normal_distribution<double> dist(0.0, 1.0);
    
    std::vector<VectorXd> orthogonal_directions;
    
    for (int test = 0; test < num_random_tests; test++) {
        VectorXd v(n);
        for (int i = 0; i < n; i++) {
            v(i) = dist(rng);
        }
        
        // Gram-Schmidt正交化
        for (int j = 0; j < m; j++) {
            v = v - v.dot(Q_desired.col(j)) * Q_desired.col(j);
        }
        
        double norm = v.norm();
        if (norm > 1e-6) {
            v.normalize();
            orthogonal_directions.push_back(v);
        }
    }
    
    int valid_tests = orthogonal_directions.size();
    metrics.original_other_projections = VectorXd(valid_tests);
    metrics.final_other_projections = VectorXd(valid_tests);
    
    double sum_preservation_error = 0.0;
    double max_preservation_error = 0.0;
    
    for (int i = 0; i < valid_tests; i++) {
        const VectorXd& v = orthogonal_directions[i];
        
        double proj_original = v.dot(M_sym * v);
        double proj_final = v.dot(X_sym * v);
        
        metrics.original_other_projections(i) = proj_original;
        metrics.final_other_projections(i) = proj_final;
        
        double abs_change = std::abs(proj_final - proj_original);
        double rel_change = abs_change / (std::abs(proj_original) + 1e-10);
        
        sum_preservation_error += rel_change;
        max_preservation_error = std::max(max_preservation_error, rel_change);
    }
    
    metrics.max_preservation_error = max_preservation_error;
    metrics.mean_preservation_error = sum_preservation_error / valid_tests;
    metrics.preservation_score = std::max(0.0, 100.0 - 2.0 * metrics.mean_preservation_error * 100.0);
    
    // ========== 需求3: 边界约束 ==========
    metrics.min_random_projection = std::numeric_limits<double>::infinity();
    metrics.max_random_projection = -std::numeric_limits<double>::infinity();
    metrics.bound_violations = 0;
    metrics.worst_lower_violation = 0.0;
    metrics.worst_upper_violation = 0.0;
    
    std::mt19937 rng2(1000);
    for (int test = 0; test < num_random_tests; test++) {
        VectorXd v(n);
        for (int i = 0; i < n; i++) {
            v(i) = dist(rng2);
        }
        v.normalize();
        
        double proj = v.dot(X_sym * v);
        metrics.min_random_projection = std::min(metrics.min_random_projection, proj);
        metrics.max_random_projection = std::max(metrics.max_random_projection, proj);
        
        if (proj < alpha - 1e-9) {
            metrics.bound_violations++;
            metrics.worst_lower_violation = std::max(metrics.worst_lower_violation, alpha - proj);
        }
        if (proj > beta + 1e-9) {
            metrics.bound_violations++;
            metrics.worst_upper_violation = std::max(metrics.worst_upper_violation, proj - beta);
        }
    }
    
    if (metrics.bound_violations == 0) {
        metrics.bounds_score = 100.0;
    } else {
        double violation_rate = (double)metrics.bound_violations / num_random_tests;
        double max_violation = std::max(metrics.worst_lower_violation, metrics.worst_upper_violation);
        double range = beta - alpha;
        double violation_severity = max_violation / range;
        metrics.bounds_score = std::max(0.0, 100.0 - 100.0 * violation_rate - 50.0 * violation_severity);
    }
    
    // ========== 综合得分 ==========
    metrics.overall_score = (metrics.desired_directions_score +
                            metrics.preservation_score +
                            metrics.bounds_score) / 3.0;
    
    return metrics;
}

inline void TestEvaluator::print_result(const ComprehensiveMetrics& metrics) {
    std::cout << "\n╔═══════════════════════════════════════════════════════════════════════════════╗\n";
    std::cout << "║  Method: " << std::left << std::setw(68) << metrics.projection_result.method_used << "║\n";
    std::cout << "╠═══════════════════════════════════════════════════════════════════════════════╣\n";
    std::cout << "║  📊 OVERALL SCORE: " << std::fixed << std::setprecision(1)
              << std::setw(50) << metrics.overall_score << "/100  ║\n";
    std::cout << "╠═══════════════════════════════════════════════════════════════════════════════╣\n";
    
    // 需求1
    std::cout << "║  ✓ Requirement 1: Desired Directions (Score: " << std::setw(5) << metrics.desired_directions_score << "/100)   ║\n";
    std::cout << std::scientific << std::setprecision(3);
    std::cout << "║    Mean Deviation: " << std::setw(50) << metrics.mean_desired_deviation * 100 << "%     ║\n";
    
    // 需求2
    std::cout << "║  ✓ Requirement 2: Preservation (Score: " << std::fixed << std::setprecision(1)
              << std::setw(5) << metrics.preservation_score << "/100)         ║\n";
    std::cout << std::scientific << std::setprecision(3);
    std::cout << "║    Mean Change:    " << std::setw(50) << metrics.mean_preservation_error * 100 << "%     ║\n";
    
    // 需求3
    std::cout << "║  ✓ Requirement 3: Bounds (Score: " << std::fixed << std::setprecision(1)
              << std::setw(5) << metrics.bounds_score << "/100)               ║\n";
    std::cout << "║    Violations:     " << std::setw(50) << metrics.bound_violations << " / " << metrics.random_tests_count << "  ║\n";
    
    // 性能
    std::cout << "╠═══════════════════════════════════════════════════════════════════════════════╣\n";
    std::cout << std::fixed << std::setprecision(3);
    std::cout << "║  Time: " << std::setw(8) << metrics.projection_result.computation_time_ms
              << " ms  |  Iterations: " << std::setw(4) << metrics.projection_result.iterations << "                              ║\n";
    std::cout << "╚═══════════════════════════════════════════════════════════════════════════════╝\n";
}

inline void TestEvaluator::print_comparison_table(const std::vector<ComprehensiveMetrics>& results) {
    std::cout << "\n╔═══════════════════════════════════════════════════════════════════════════════════════════════════════════╗\n";
    std::cout << "║                                       COMPREHENSIVE COMPARISON                                           ║\n";
    std::cout << "╠═══════════════════════════════════════════════════════════════════════════════════════════════════════════╣\n";
    std::cout << "║ Method            │ Overall │ Req1:Desired │ Req2:Preserve │ Req3:Bounds │ Time(ms) │ Violations │ Rank ║\n";
    std::cout << "╠═══════════════════╪═════════╪══════════════╪═══════════════╪═════════════╪══════════╪════════════╪══════╣\n";
    
    std::vector<std::pair<double, int>> scores;
    for (size_t i = 0; i < results.size(); i++) {
        scores.push_back({results[i].overall_score, i});
    }
    std::sort(scores.begin(), scores.end(), std::greater<std::pair<double, int>>());
    
    for (size_t rank = 0; rank < scores.size(); rank++) {
        const auto& m = results[scores[rank].second];
        
        std::cout << std::fixed << std::setprecision(1);
        std::cout << "║ " << std::left << std::setw(17) << m.projection_result.method_used << " │ ";
        std::cout << std::setw(7) << std::right << m.overall_score << " │ ";
        std::cout << std::setw(12) << m.desired_directions_score << " │ ";
        std::cout << std::setw(13) << m.preservation_score << " │ ";
        std::cout << std::setw(11) << m.bounds_score << " │ ";
        std::cout << std::fixed << std::setprecision(2);
        std::cout << std::setw(8) << m.projection_result.computation_time_ms << " │ ";
        std::cout << std::setw(10) << m.bound_violations << " │ ";
        
        std::string rank_str;
        if (rank == 0) rank_str = "🥇";
        else if (rank == 1) rank_str = "🥈";
        else if (rank == 2) rank_str = "🥉";
        else rank_str = std::to_string(rank + 1);
        std::cout << " " << std::setw(4) << std::left << rank_str << " ║\n";
    }
    
    std::cout << "╚═══════════════════════════════════════════════════════════════════════════════════════════════════════════╝\n";
}

// ========== 测试用例生成器 ==========

inline TestCase TestEvaluator::generate_simple_case() {
    TestCase tc;
    tc.name = "Simple Feasible";
    tc.description = "标准正交方向，可行目标值，宽松约束";
    
    int n = 6, m = 2;
    tc.alpha = 1.0;
    tc.beta = 10.0;
    
    tc.M = 5.0 * MatrixXd::Identity(n, n);
    tc.M(0, 1) = tc.M(1, 0) = 0.5;
    tc.M(2, 3) = tc.M(3, 2) = 0.3;
    
    tc.Q = MatrixXd::Zero(n, m);
    tc.Q(0, 0) = 1.0;
    tc.Q(1, 1) = 1.0;
    
    tc.desired = VectorXd(m);
    tc.desired << 6.0, 4.0;
    
    return tc;
}

inline TestCase TestEvaluator::generate_tight_constraints_case() {
    TestCase tc;
    tc.name = "Tight Constraints";
    tc.description = "紧约束，目标值接近边界";
    
    int n = 6, m = 2;
    tc.alpha = 3.0;
    tc.beta = 8.0;
    
    std::mt19937 rng(42);
    std::normal_distribution<double> dist(0.0, 1.0);
    
    MatrixXd G(n, n);
    for (int i = 0; i < n; i++) {
        for (int j = 0; j < n; j++) {
            G(i, j) = dist(rng);
        }
    }
    tc.M = G.transpose() * G + 5.0 * MatrixXd::Identity(n, n);
    
    VectorXd v1(n), v2(n);
    for (int i = 0; i < n; i++) {
        v1(i) = dist(rng);
        v2(i) = dist(rng);
    }
    v1.normalize();
    v2 = v2 - v2.dot(v1) * v1;
    v2.normalize();
    
    tc.Q = MatrixXd(n, m);
    tc.Q.col(0) = v1;
    tc.Q.col(1) = v2;
    
    tc.desired = VectorXd(m);
    tc.desired << 7.5, 3.5;
    
    return tc;
}

inline TestCase TestEvaluator::generate_many_directions_case() {
    TestCase tc;
    tc.name = "Many Directions";
    tc.description = "多个随机方向 (m=5)";
    
    int n = 8, m = 5;
    tc.alpha = 2.0;
    tc.beta = 15.0;
    
    std::mt19937 rng(123);
    std::normal_distribution<double> dist(0.0, 1.0);
    
    MatrixXd G(n, n);
    for (int i = 0; i < n; i++) {
        for (int j = 0; j < n; j++) {
            G(i, j) = dist(rng);
        }
    }
    tc.M = G.transpose() * G + 5.0 * MatrixXd::Identity(n, n);
    
    tc.Q = MatrixXd(n, m);
    for (int i = 0; i < m; i++) {
        VectorXd v(n);
        for (int j = 0; j < n; j++) {
            v(j) = dist(rng);
        }
        for (int k = 0; k < i; k++) {
            v = v - v.dot(tc.Q.col(k)) * tc.Q.col(k);
        }
        v.normalize();
        tc.Q.col(i) = v;
    }
    
    tc.desired = VectorXd(m);
    tc.desired << 8.0, 6.0, 10.0, 5.0, 12.0;
    
    return tc;
}

} // namespace test
} // namespace inertia

#endif // TEST_FRAMEWORK_HPP