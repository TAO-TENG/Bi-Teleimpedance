#include "exp_spline.hpp"
#include <iostream>
#include <fstream>
#include <iomanip>
#include <chrono>
#include <cmath>
#include <sys/stat.h>
#include <sys/types.h>

using namespace std;

// 创建输出目录
void create_output_directory(const string& dir_name) {
#ifdef _WIN32
    _mkdir(dir_name.c_str());
#else
    mkdir(dir_name.c_str(), 0777);
#endif
}

// 输出目录路径
const string OUTPUT_DIR = "exp_spline_output";

// 绘图辅助函数
void plot_results(const string& test_name, const ExponentialSpline& spline,
                  const vector<double>& x_plot, const string& filename) {
    const vector<double>& X = spline.get_X();
    const vector<double>& r_nodes = spline.get_r_nodes();

    // 生成数据文件（放在output目录下）
    ofstream data_y(OUTPUT_DIR + "/data_y.txt");
    ofstream data_z(OUTPUT_DIR + "/data_z.txt");
    ofstream data_r(OUTPUT_DIR + "/data_r.txt");
    ofstream nodes_y(OUTPUT_DIR + "/nodes_y.txt");
    ofstream nodes_z(OUTPUT_DIR + "/nodes_z.txt");
    ofstream nodes_r(OUTPUT_DIR + "/nodes_r.txt");

    for (double x : x_plot) {
        data_y << x << " " << spline.eval_y(x) << "\n";
        data_z << x << " " << spline.eval_z(x) << "\n";
        data_r << x << " " << spline.eval_r(x) << "\n";
    }

    for (size_t i = 0; i < X.size(); i++) {
        nodes_y << X[i] << " " << spline.eval_y(X[i]) << "\n";
        nodes_z << X[i] << " " << spline.eval_z(X[i]) << "\n";
        nodes_r << X[i] << " " << r_nodes[i] << "\n";
    }

    data_y.close(); data_z.close(); data_r.close();
    nodes_y.close(); nodes_z.close(); nodes_r.close();

    // 生成gnuplot脚本（放在output目录下）
    ofstream gp(OUTPUT_DIR + "/plot.gp");
    gp << "set terminal pngcairo size 1200,400 font 'Arial,10'\n";
    gp << "set output '" << filename << "'\n";
    gp << "set multiplot layout 1,3 title '" << test_name << "'\n";
    gp << "set grid\n";

    gp << "set title 'y(x) = y_0 * e^{z(x)}'\n";
    gp << "set xlabel 'x'\n";
    gp << "set ylabel 'y(x)'\n";
    gp << "plot 'data_y.txt' with lines lw 2 title 'y(x)', ";
    gp << "'nodes_y.txt' with points pt 7 ps 1.5 lc rgb 'red' title 'nodes'\n";

    gp << "set title 'z(x) = ln(y)'\n";
    gp << "set xlabel 'x'\n";
    gp << "set ylabel 'z(x)'\n";
    gp << "plot 'data_z.txt' with lines lw 2 title 'z(x)', ";
    gp << "'nodes_z.txt' with points pt 7 ps 1.5 lc rgb 'red' title 'nodes'\n";

    gp << "set title 'r(x) = z''(x) Growth Rate'\n";
    gp << "set xlabel 'x'\n";
    gp << "set ylabel 'r(x)'\n";
    gp << "plot 'data_r.txt' with lines lw 2 title 'r(x)', ";
    gp << "'nodes_r.txt' with points pt 7 ps 1.5 lc rgb 'red' title 'nodes'\n";

    gp << "unset multiplot\n";
    gp.close();

    // 切换到output目录执行gnuplot
    string cmd = "cd " + OUTPUT_DIR + " && gnuplot plot.gp";
    system(cmd.c_str());
}

// 绘制反函数测试结果
void plot_inverse_test(const string& test_name, const ExponentialSpline& spline,
                       const vector<double>& y_test, const vector<double>& x_recovered,
                       const string& filename) {
    // 生成数据文件（放在output目录下）
    ofstream data_forward(OUTPUT_DIR + "/data_forward.txt");
    ofstream data_points(OUTPUT_DIR + "/data_inverse_points.txt");

    const vector<double>& X = spline.get_X();
    vector<double> x_plot;
    for (double x = X[0]; x <= X[X.size()-1]; x += (X[X.size()-1] - X[0]) / 500) {
        x_plot.push_back(x);
    }

    for (double x : x_plot) {
        data_forward << x << " " << spline.eval_y(x) << "\n";
    }

    for (size_t i = 0; i < y_test.size(); i++) {
        if (!isnan(x_recovered[i])) {
            data_points << x_recovered[i] << " " << y_test[i] << "\n";
        }
    }

    data_forward.close();
    data_points.close();

    // 生成gnuplot脚本（放在output目录下）
    ofstream gp(OUTPUT_DIR + "/plot_inv.gp");
    gp << "set terminal pngcairo size 800,600 font 'Arial,10'\n";
    gp << "set output '" << filename << "'\n";
    gp << "set title '" << test_name << "'\n";
    gp << "set xlabel 'x'\n";
    gp << "set ylabel 'y'\n";
    gp << "set grid\n";
    gp << "plot 'data_forward.txt' with lines lw 2 title 'y(x) forward', ";
    gp << "'data_inverse_points.txt' with points pt 7 ps 1.5 lc rgb 'red' title 'inverse(y) -> x'\n";
    gp.close();

    // 切换到output目录执行gnuplot
    string cmd = "cd " + OUTPUT_DIR + " && gnuplot plot_inv.gp";
    system(cmd.c_str());
}

// 生成绘图点
vector<double> linspace(double start, double end, int num) {
    vector<double> result(num);
    double step = (end - start) / (num - 1);
    for (int i = 0; i < num; i++) {
        result[i] = start + i * step;
    }
    return result;
}

// 验证函数
void verify_nodes(const ExponentialSpline& spline, double y0, const string& test_name) {
    const vector<double>& X = spline.get_X();
    cout << "\n========== " << test_name << " ==========\n";
    cout << "Node validation:\n";

    double max_error = 0;
    for (size_t i = 0; i < X.size(); i++) {
        double y_val = spline.eval_y(X[i]);
        double expected = y0 * pow(2.0, i);
        double error = abs(y_val - expected);
        max_error = max(max_error, error);

        cout << fixed << setprecision(6);
        cout << "  x=" << X[i] << ": y=" << y_val
             << ", expected=" << expected
             << ", error=" << scientific << error << "\n";
    }
    cout << "Maximum error: " << scientific << max_error << "\n";
}

// 检查非负性
void check_nonnegativity(const ExponentialSpline& spline, const string& test_name) {
    const vector<double>& X = spline.get_X();
    vector<double> x_fine = linspace(X[0], X[X.size()-1], 10000);

    double min_r = 1e10;
    for (double x : x_fine) {
        min_r = min(min_r, spline.eval_r(x));
    }

    cout << "  " << test_name << ": r_min = " << scientific << min_r;
    if (min_r < 0) {
        cout << " *** WARNING: r(x) has negative values! ***";
    }
    cout << "\n";
}

// 测试反函数
void test_inverse_function() {
    cout << "\n" << string(70, '=') << "\n";
    cout << "INVERSE FUNCTION TESTS\n";
    cout << string(70, '=') << "\n";

    // 测试1：均匀节点
    {
        cout << "\n========== Inverse Test 1: Uniform Nodes ==========\n";
        vector<double> X = {0, 1, 2, 3, 4, 5};
        ExponentialSpline spline(X, 1.0);

        vector<double> y_test = {1.0, 1.5, 2.0, 3.0, 4.0, 6.0, 8.0, 12.0, 16.0, 24.0, 32.0};

        cout << "\nInverse function test (y -> x):\n";
        cout << fixed << setprecision(8);

        vector<double> x_recovered;
        for (double y : y_test) {
            try {
                double x = spline.inverse(y);
                x_recovered.push_back(x);
                double y_check = spline.eval_y(x);
                double error = abs(y_check - y);

                cout << "  y=" << setw(12) << y
                     << " -> x=" << setw(12) << x
                     << " -> y_check=" << setw(12) << y_check
                     << ", error=" << scientific << setw(12) << error << fixed << "\n";
            } catch (const exception& e) {
                cout << "  y=" << setw(12) << y << " -> Error: " << e.what() << "\n";
                x_recovered.push_back(NAN);
            }
        }

        plot_inverse_test("Inverse Test 1: Uniform Nodes", spline, y_test, x_recovered, "inverse_test1.png");
    }

    // 测试2：非均匀节点
    {
        cout << "\n========== Inverse Test 2: Non-uniform Nodes ==========\n";
        vector<double> X = {0, 1, 3, 6, 10};
        ExponentialSpline spline(X, 1.0);

        double y_min = spline.eval_y(X[0]);
        double y_max = spline.eval_y(X[X.size()-1]);
        vector<double> y_test = linspace(y_min + 0.1, y_max - 0.1, 15);

        cout << "\nInverse function test:\n";
        cout << fixed << setprecision(8);

        vector<double> x_recovered;
        double max_error = 0;
        for (double y : y_test) {
            try {
                double x = spline.inverse(y);
                x_recovered.push_back(x);
                double y_check = spline.eval_y(x);
                double error = abs(y_check - y);
                max_error = max(max_error, error);

                cout << "  y=" << setw(12) << y
                     << " -> x=" << setw(12) << x
                     << " -> y_check=" << setw(12) << y_check
                     << ", error=" << scientific << setw(12) << error << fixed << "\n";
            } catch (const exception& e) {
                cout << "  y=" << setw(12) << y << " -> Error: " << e.what() << "\n";
                x_recovered.push_back(NAN);
            }
        }

        cout << "\nMaximum inverse error: " << scientific << max_error << fixed << "\n";
        plot_inverse_test("Inverse Test 2: Non-uniform Nodes", spline, y_test, x_recovered, "inverse_test2.png");
    }

    // 测试3：节点处的精确反函数
    {
        cout << "\n========== Inverse Test 3: Exact Inverse at Nodes ==========\n";
        vector<double> X = {0, 1, 3, 6, 10};
        double y0 = 1.0;
        ExponentialSpline spline(X, y0);

        cout << "\nTesting inverse at node points (should recover exact x values):\n";
        cout << fixed << setprecision(10);

        for (size_t i = 0; i < X.size(); i++) {
            double x_original = X[i];
            double y_target = y0 * pow(2.0, i);

            try {
                double x_recovered = spline.inverse(y_target);
                double error = abs(x_recovered - x_original);

                cout << "  Node " << i << ": x_original=" << setw(12) << x_original
                     << ", y=" << setw(12) << y_target
                     << " -> x_recovered=" << setw(12) << x_recovered
                     << ", error=" << scientific << setw(12) << error << fixed << "\n";
            } catch (const exception& e) {
                cout << "  Node " << i << ": Error - " << e.what() << "\n";
            }
        }
    }

    // 测试4：边界情况
    {
        cout << "\n========== Inverse Test 4: Boundary Cases ==========\n";
        vector<double> X = {0, 1, 2, 3, 4, 5};
        ExponentialSpline spline(X, 1.0);

        double y_min = spline.eval_y(X[0]);
        double y_max = spline.eval_y(X[X.size()-1]);

        cout << fixed << setprecision(8);
        cout << "Valid y range: [" << y_min << ", " << y_max << "]\n\n";

        vector<double> y_boundary = {y_min, y_min + 0.001, y_max - 0.001, y_max};

        for (double y : y_boundary) {
            try {
                double x = spline.inverse(y);
                double y_check = spline.eval_y(x);
                cout << "  y=" << setw(12) << y
                     << " -> x=" << setw(12) << x
                     << " -> y_check=" << setw(12) << y_check << "\n";
            } catch (const exception& e) {
                cout << "  y=" << setw(12) << y << " -> Error: " << e.what() << "\n";
            }
        }

        cout << "\nTesting out-of-range values (should throw exceptions):\n";
        vector<double> y_invalid = {y_min - 1.0, y_max + 1.0, -1.0, 0.0};

        for (double y : y_invalid) {
            try {
                double x = spline.inverse(y);
                cout << "  y=" << setw(12) << y << " -> x=" << setw(12) << x
                     << " (Should have thrown exception!)\n";
            } catch (const exception& e) {
                cout << "  y=" << setw(12) << y << " -> Correctly caught: " << e.what() << "\n";
            }
        }
    }

    // 测试5：批量反函数计算
    {
        cout << "\n========== Inverse Test 5: Batch Inverse Computation ==========\n";
        vector<double> X = {0, 1, 2, 3, 4, 5};
        ExponentialSpline spline(X, 1.0);

        vector<double> y_batch = {1.5, 2.5, 4.5, 8.5, 16.5, 25.0};
        vector<double> x_batch = spline.inverse_batch(y_batch);

        cout << fixed << setprecision(8);
        cout << "\nBatch inverse results:\n";
        for (size_t i = 0; i < y_batch.size(); i++) {
            if (!isnan(x_batch[i])) {
                double y_check = spline.eval_y(x_batch[i]);
                cout << "  y=" << setw(12) << y_batch[i]
                     << " -> x=" << setw(12) << x_batch[i]
                     << " -> y_check=" << setw(12) << y_check << "\n";
            }
        }
    }

    // 测试6：性能测试
    {
        cout << "\n========== Inverse Test 6: Performance Test ==========\n";
        vector<double> X = {0, 1, 2, 3, 4, 5};
        ExponentialSpline spline(X, 1.0);

        int n_tests = 1000;
        double y_min = spline.eval_y(X[0]);
        double y_max = spline.eval_y(X[X.size()-1]);

        vector<double> y_random;
        for (int i = 0; i < n_tests; i++) {
            double t = (double)i / (n_tests - 1);
            y_random.push_back(y_min + t * (y_max - y_min));
        }

        auto start = chrono::high_resolution_clock::now();
        vector<double> x_results = spline.inverse_batch(y_random);
        auto end = chrono::high_resolution_clock::now();

        chrono::duration<double, milli> elapsed = end - start;

        double max_error = 0;
        double avg_error = 0;
        int valid_count = 0;

        for (size_t i = 0; i < y_random.size(); i++) {
            if (!isnan(x_results[i])) {
                double y_check = spline.eval_y(x_results[i]);
                double error = abs(y_check - y_random[i]);
                max_error = max(max_error, error);
                avg_error += error;
                valid_count++;
            }
        }

        if (valid_count > 0) {
            avg_error /= valid_count;
        }

        cout << fixed << setprecision(6);
        cout << "Computed " << n_tests << " inverse values in " << elapsed.count() << " ms\n";
        cout << "Average time per inverse: " << elapsed.count() / n_tests << " ms\n";
        cout << scientific;
        cout << "Maximum error: " << max_error << "\n";
        cout << "Average error: " << avg_error << "\n";
        cout << "Success rate: " << (100.0 * valid_count / n_tests) << "%\n";
    }
}

int main() {
    // 创建输出目录
    create_output_directory(OUTPUT_DIR);

    cout << fixed << setprecision(6);
    cout << "\nAll output files will be saved to: " << OUTPUT_DIR << "/\n";

    // 原有的正向测试
    cout << "\n" << string(70, '=') << "\n";
    cout << "FORWARD FUNCTION TESTS\n";
    cout << string(70, '=') << "\n";

    // 测试1：均匀节点
    {
        vector<double> X1 = {0, 1, 2, 3, 4, 5};
        ExponentialSpline spline(X1, 1.0);
        verify_nodes(spline, 1.0, "Test 1: Uniform Nodes");

        vector<double> x_plot = linspace(X1[0], X1[X1.size()-1], 500);
        plot_results("Test 1: Uniform Nodes", spline, x_plot, "test1.png");
    }

    // 测试2：非均匀节点
    {
        vector<double> X2 = {0, 1, 3, 6, 10};
        ExponentialSpline spline(X2, 1.0);
        verify_nodes(spline, 1.0, "Test 2: Non-uniform Nodes");

        vector<double> x_plot = linspace(X2[0], X2[X2.size()-1], 500);
        plot_results("Test 2: Non-uniform Nodes", spline, x_plot, "test2.png");
    }

    // 测试3：极端非均匀节点
    {
        vector<double> X3 = {0, 1, 3, 4, 5, 7, 10, 11, 12, 100};
        ExponentialSpline spline(X3, 1.0);
        verify_nodes(spline, 1.0, "Test 3: Extremely Non-uniform Nodes");

        vector<double> x_plot = linspace(X3[0], X3[X3.size()-1], 500);
        plot_results("Test 3: Extremely Non-uniform Nodes", spline, x_plot, "test3.png");
    }

    // 测试4：两个节点
    {
        vector<double> X4 = {0, 5};
        ExponentialSpline spline(X4, 10.0);
        verify_nodes(spline, 10.0, "Test 4: Two Nodes");
    }

    // 测试5：更多节点
    {
        vector<double> X5 = {0, 0.5, 1.5, 2, 4, 5, 8, 10};
        ExponentialSpline spline(X5, 1.0);
        verify_nodes(spline, 1.0, "Test 5: More Nodes");

        vector<double> x_plot = linspace(X5[0], X5[X5.size()-1], 500);
        plot_results("Test 5: More Nodes", spline, x_plot, "test5.png");
    }

    // 测试6：非负性检查
    cout << "\n========== Test 6: r(x) Non-negativity Check ==========\n";
    {
        vector<vector<double>> test_cases = {
            {0, 1, 2, 3, 4, 5},
            {0, 1, 3, 6, 10},
            {0, 1, 3, 4, 5, 7, 10, 11, 12, 100},
            {0, 0.5, 1.5, 2, 4, 5, 8, 10}
        };
        vector<string> names = {"Uniform", "Non-uniform", "Extremely Non-uniform", "More Nodes"};

        for (size_t i = 0; i < test_cases.size(); i++) {
            ExponentialSpline spline(test_cases[i], 1.0);
            check_nonnegativity(spline, names[i]);
        }
    }

    // 反函数测试
    test_inverse_function();

    cout << "\n========== All Tests Completed ==========\n";
    cout << "\nAll output files are saved in: " << OUTPUT_DIR << "/\n";
    cout << "\nGenerated files:\n";
    cout << "  Forward tests: test1.png, test2.png, test3.png, test5.png\n";
    cout << "  Inverse tests: inverse_test1.png, inverse_test2.png\n";
    cout << "  Data files: *.txt\n";
    cout << "  Gnuplot scripts: *.gp\n";
    cout << "\nMake sure you have gnuplot installed to view the plots.\n";
    
    return 0;
}