#include "inertia_projection.hpp"
#include "inertia_projection_test.hpp"
#include <iostream>
#include <vector>
#include <string>
#include <sstream>

using namespace inertia;
using namespace inertia::test;

void print_usage(const char* prog_name) {
    std::cout << "\n╔═══════════════════════════════════════════════════════════════╗\n";
    std::cout << "║        INERTIA PROJECTION - Comprehensive Test Suite         ║\n";
    std::cout << "╚═══════════════════════════════════════════════════════════════╝\n\n";

    std::cout << "Usage: " << prog_name << " [options]\n\n";
    std::cout << "Options:\n";
    std::cout << "  -m, --method <name>     Select method(s) (comma-separated)\n";
    std::cout << "  -t, --test <name>       Select test case(s)\n";
    std::cout << "  -h, --help              Show this help\n\n";

    std::cout << "Available Methods:\n";
    std::cout << "  rank1      - Rank-1 Update (fastest)\n";
    std::cout << "  alternating- Alternating Projection (most robust)\n";
    std::cout << "  decouple   - Decouple+Original (best balance)\n";
    std::cout << "  dykstra    - Decouple+Dykstra (highest accuracy)\n";
    std::cout << "  adaptive   - Adaptive selection\n";
    std::cout << "  all        - All methods\n\n";

    std::cout << "Available Tests:\n";
    std::cout << "  simple     - Simple feasible case\n";
    std::cout << "  tight      - Tight constraints\n";
    std::cout << "  many       - Many directions (m=5)\n";
    std::cout << "  all        - All tests\n\n";

    std::cout << "Examples:\n";
    std::cout << "  " << prog_name << " -m rank1 -t simple\n";
    std::cout << "  " << prog_name << " -m all -t tight\n";
    std::cout << "  " << prog_name << " -m alternating,decouple -t all\n\n";

    std::cout << "📖 Method Descriptions:\n\n";
    std::cout << "  Rank-1 Update:\n";
    std::cout << "    " << InertiaProjector::method_description(ProjectionMethod::RANK1_UPDATE) << "\n\n";
    std::cout << "  Alternating Projection:\n";
    std::cout << "    " << InertiaProjector::method_description(ProjectionMethod::ALTERNATING) << "\n\n";
    std::cout << "  Decouple+Original:\n";
    std::cout << "    " << InertiaProjector::method_description(ProjectionMethod::DECOUPLE_ORIGINAL) << "\n\n";
    std::cout << "  Decouple+Dykstra:\n";
    std::cout << "    " << InertiaProjector::method_description(ProjectionMethod::DECOUPLE_DYKSTRA) << "\n\n";
    std::cout << "  Adaptive:\n";
    std::cout << "    " << InertiaProjector::method_description(ProjectionMethod::ADAPTIVE) << "\n\n";
}

std::vector<std::string> parse_list(const std::string& str) {
    std::vector<std::string> result;
    std::stringstream ss(str);
    std::string item;
    while (std::getline(ss, item, ',')) {
        result.push_back(item);
    }
    return result;
}

ProjectionMethod string_to_method(const std::string& str) {
    if (str == "rank1") return ProjectionMethod::RANK1_UPDATE;
    if (str == "alternating") return ProjectionMethod::ALTERNATING;
    if (str == "decouple") return ProjectionMethod::DECOUPLE_ORIGINAL;
    if (str == "dykstra") return ProjectionMethod::DECOUPLE_DYKSTRA;
    if (str == "adaptive") return ProjectionMethod::ADAPTIVE;
    throw std::invalid_argument("Unknown method: " + str);
}

void run_test_case(
    const TestCase& tc,
    const std::vector<ProjectionMethod>& methods) {

    std::cout << "\n" << std::string(100, '=') << "\n";
    std::cout << "TEST CASE: " << tc.name << "\n";
    std::cout << "Description: " << tc.description << "\n";
    std::cout << std::string(100, '=') << "\n";

    // 打印问题设置
    int n = tc.M.rows();
    int m = tc.Q.cols();

    std::cout << "\nProblem Setup:\n";
    std::cout << "  Matrix size: " << n << "×" << n << "\n";
    std::cout << "  Desired directions: " << m << "\n";
    std::cout << "  Bounds: [" << tc.alpha << ", " << tc.beta << "]\n";

    // 创建投影器
    InertiaProjector projector;
    projector.enable_diagnostics(true);

    // 运行所有方法
    std::vector<ComprehensiveMetrics> results;

    for (auto method : methods) {
        try {
            auto result = projector.project(tc.M, tc.Q, tc.desired, tc.alpha, tc.beta, method);
            auto metrics = TestEvaluator::evaluate(tc.M, result, tc.Q, tc.desired, tc.alpha, tc.beta);
            results.push_back(metrics);
            TestEvaluator::print_result(metrics);
        } catch (const std::exception& e) {
            std::cerr << "Error in method " << InertiaProjector::method_name(method)
                      << ": " << e.what() << "\n";
        }
    }

    // 打印对比表
    if (results.size() > 1) {
        TestEvaluator::print_comparison_table(results);
    }
}

int main(int argc, char* argv[]) {
    try {
        // 默认参数
        std::vector<std::string> method_strs = {"all"};
        std::vector<std::string> test_strs = {"all"};

        // 解析命令行参数
        for (int i = 1; i < argc; i++) {
            std::string arg = argv[i];
            if (arg == "-h" || arg == "--help") {
                print_usage(argv[0]);
                return 0;
            } else if (arg == "-m" || arg == "--method") {
                if (i + 1 < argc) {
                    method_strs = parse_list(argv[++i]);
                }
            } else if (arg == "-t" || arg == "--test") {
                if (i + 1 < argc) {
                    test_strs = parse_list(argv[++i]);
                }
            }
        }

        // 转换方法
        std::vector<ProjectionMethod> methods;
        for (const auto& str : method_strs) {
            if (str == "all") {
                methods = {
                    ProjectionMethod::RANK1_UPDATE,
                    ProjectionMethod::ALTERNATING,
                    ProjectionMethod::DECOUPLE_ORIGINAL,
                    ProjectionMethod::DECOUPLE_DYKSTRA
                };
                break;
            } else {
                methods.push_back(string_to_method(str));
            }
        }

        // 生成测试用例
        std::vector<TestCase> test_cases;
        for (const auto& str : test_strs) {
            if (str == "all") {
                test_cases.push_back(TestEvaluator::generate_simple_case());
                test_cases.push_back(TestEvaluator::generate_tight_constraints_case());
                test_cases.push_back(TestEvaluator::generate_many_directions_case());
                break;
            } else if (str == "simple") {
                test_cases.push_back(TestEvaluator::generate_simple_case());
            } else if (str == "tight") {
                test_cases.push_back(TestEvaluator::generate_tight_constraints_case());
            } else if (str == "many") {
                test_cases.push_back(TestEvaluator::generate_many_directions_case());
            }
        }

        // 运行测试
        for (const auto& tc : test_cases) {
            run_test_case(tc, methods);
        }

        std::cout << "\n✅ All tests completed successfully!\n\n";

    } catch (const std::exception& e) {
        std::cerr << "❌ Error: " << e.what() << "\n";
        return 1;
    }

    return 0;
}