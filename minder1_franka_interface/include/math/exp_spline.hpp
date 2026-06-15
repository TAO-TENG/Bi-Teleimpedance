#ifndef EXPONENTIAL_SPLINE_HPP
#define EXPONENTIAL_SPLINE_HPP

#include <vector>
#include <string>
#include <stdexcept>
#include <cmath>
#include <algorithm>
#include <iostream>

// 系数结构体，用于存储每段的Hermite系数
struct Coeffs {
    double a, b, c, d;  // z(t) = a + b*t + c*t^2 + d*t^3
};

// 指数样条类
class ExponentialSpline {
private:
    std::vector<double> X;           // 节点位置
    std::vector<double> z_nodes;     // z的节点值
    std::vector<double> r_nodes;     // r的节点值(导数)
    std::vector<double> h;           // 段长度
    std::vector<Coeffs> coeffs;      // 每段的系数
    double y0;                       // 初始值
    int N;                          // 段数

    // 计算满足单调性的节点斜率
    void compute_monotone_spline_slopes() {
        r_nodes.resize(N + 1);

        // 计算平均斜率
        std::vector<double> delta(N);
        for (int i = 0; i < N; i++) {
            delta[i] = (z_nodes[i + 1] - z_nodes[i]) / h[i];
        }

        // 端点斜率
        r_nodes[0] = delta[0];
        r_nodes[N] = delta[N - 1];

        // 内部节点斜率（调和平均）
        for (int i = 1; i < N; i++) {
            if (delta[i - 1] * delta[i] <= 0) {
                r_nodes[i] = 0;
            } else {
                double w1 = 2 * h[i] + h[i - 1];
                double w2 = h[i] + 2 * h[i - 1];
                r_nodes[i] = (w1 + w2) / (w1 / delta[i - 1] + w2 / delta[i]);
            }
        }

        // Fritsch-Carlson约束
        for (int i = 0; i < N; i++) {
            if (delta[i] > 0) {
                double alpha = r_nodes[i] / delta[i];
                double beta = r_nodes[i + 1] / delta[i];

                if (alpha * alpha + beta * beta > 9) {
                    double tau = 3.0 / std::sqrt(alpha * alpha + beta * beta);
                    r_nodes[i] = tau * alpha * delta[i];
                    r_nodes[i + 1] = tau * beta * delta[i];
                }

                r_nodes[i] = std::min(r_nodes[i], 3.0 * delta[i]);
                r_nodes[i + 1] = std::min(r_nodes[i + 1], 3.0 * delta[i]);
            }
        }

        // 平滑端点处理
        if (N >= 2) {
            r_nodes[0] = std::max(0.0, (2 * delta[0] * h[1] + delta[1] * h[0]) / (h[0] + h[1]));
            r_nodes[0] = std::min(r_nodes[0], 3.0 * delta[0]);

            r_nodes[N] = std::max(0.0, (2 * delta[N - 1] * h[N - 2] + delta[N - 2] * h[N - 1]) / (h[N - 2] + h[N - 1]));
            r_nodes[N] = std::min(r_nodes[N], 3.0 * delta[N - 1]);
        }
    }

    // 构建Hermite三次样条系数
    void build_hermite_coefficients() {
        coeffs.resize(N);

        for (int i = 0; i < N; i++) {
            double z0 = z_nodes[i];
            double z1 = z_nodes[i + 1];
            double r0 = r_nodes[i];
            double r1 = r_nodes[i + 1];
            double hi = h[i];

            // Hermite插值
            coeffs[i].a = z0;
            coeffs[i].b = r0;
            coeffs[i].c = (3 * (z1 - z0) / hi - 2 * r0 - r1) / hi;
            coeffs[i].d = (r0 + r1 - 2 * (z1 - z0) / hi) / (hi * hi);
        }
    }

    // 确保导数非负
    void enforce_nonnegative_derivative() {
        for (int i = 0; i < N; i++) {
            double b = coeffs[i].b;
            double c = coeffs[i].c;
            double d = coeffs[i].d;
            double hi = h[i];

            // 检查端点和临界点
            double min_r = std::min(b, b + 2 * c * hi + 3 * d * hi * hi);

            if (std::abs(d) > 1e-15) {
                double t_crit = -c / (3 * d);
                if (t_crit > 0 && t_crit < hi) {
                    double r_crit = b + 2 * c * t_crit + 3 * d * t_crit * t_crit;
                    min_r = std::min(min_r, r_crit);
                }
            }

            if (min_r < -1e-10) {
                // 使用线性插值
                double slope = (z_nodes[i + 1] - z_nodes[i]) / hi;
                coeffs[i].a = z_nodes[i];
                coeffs[i].b = slope;
                coeffs[i].c = 0;
                coeffs[i].d = 0;
            }
        }
    }

public:
    // 构造函数
    ExponentialSpline(const std::vector<double>& X_input, double y0_input) {
        X = X_input;
        y0 = y0_input;
        N = X.size() - 1;

        // 计算段长度
        h.resize(N);
        for (int i = 0; i < N; i++) {
            h[i] = X[i + 1] - X[i];
        }

        // 计算z节点值
        double ln2 = std::log(2.0);
        z_nodes.resize(N + 1);
        for (int i = 0; i <= N; i++) {
            z_nodes[i] = i * ln2;
        }

        // 特殊情况：只有两个节点
        if (N == 1) {
            double r_const = ln2 / h[0];
            r_nodes = {r_const, r_const};

            coeffs.resize(1);
            coeffs[0].a = 0;
            coeffs[0].b = r_const;
            coeffs[0].c = 0;
            coeffs[0].d = 0;
            return;
        }

        // 一般情况
        compute_monotone_spline_slopes();
        build_hermite_coefficients();
        enforce_nonnegative_derivative();
    }

    // 计算z(x)
    double eval_z(double x) const {
        if (x <= X[0]) return z_nodes[0];
        if (x >= X[N]) return z_nodes[N];

        // 找到所在区间
        int idx = 0;
        for (int i = 0; i < N; i++) {
            if (x >= X[i] && x < X[i + 1]) {
                idx = i;
                break;
            }
        }
        if (x == X[N]) idx = N - 1;

        double t = x - X[idx];
        const Coeffs& c = coeffs[idx];
        return c.a + c.b * t + c.c * t * t + c.d * t * t * t;
    }

    // 计算r(x) = z'(x)
    double eval_r(double x) const {
        if (x <= X[0]) return r_nodes[0];
        if (x >= X[N]) return r_nodes[N];

        int idx = 0;
        for (int i = 0; i < N; i++) {
            if (x >= X[i] && x < X[i + 1]) {
                idx = i;
                break;
            }
        }
        if (x == X[N]) idx = N - 1;

        double t = x - X[idx];
        const Coeffs& c = coeffs[idx];
        double r = c.b + 2 * c.c * t + 3 * c.d * t * t;
        return std::max(r, 0.0);
    }

    // 计算y(x)
    double eval_y(double x) const {
        return y0 * std::exp(eval_z(x));
    }

    // 使用二分查找获得初始猜测
    double find_initial_guess(double y_target) const {
        double left = X[0];
        double right = X[N];

        // 二分查找
        while (right - left > 1e-6) {
            double mid = (left + right) / 2.0;
            double y_mid = eval_y(mid);

            if (y_mid < y_target) {
                left = mid;
            } else {
                right = mid;
            }
        }

        return (left + right) / 2.0;
    }

    // 反函数：从y值求x值（使用Newton-Raphson方法）
    double inverse(double y_target, double x_init = -1,
                   double tol = 1e-12, int max_iter = 100) const {
        // 检查y_target是否在有效范围内
        double y_min = eval_y(X[0]);
        double y_max = eval_y(X[N]);

      if (y_target <= y_min) {
        return X[0];
      } else if (y_target >= y_max) {
        return X[N];
      }

        // if (y_target < y_min || y_target > y_max) {
        //
        //     // throw std::out_of_range("y_target is outside the valid range [" +
        //     //                  std::to_string(y_min) + ", " + std::to_string(y_max) + "]");
        // }

        // 如果没有提供初始值，使用二分查找获得好的初始猜测
        double x_guess;
        if (x_init < 0) {
            x_guess = find_initial_guess(y_target);
        } else {
            x_guess = x_init;
        }

        // Newton-Raphson迭代: x_{n+1} = x_n - f(x_n)/f'(x_n)
        // 其中 f(x) = y(x) - y_target
        // f'(x) = y'(x) = y(x) * z'(x) = y(x) * r(x)

        for (int iter = 0; iter < max_iter; iter++) {
            double y_current = eval_y(x_guess);
            double error = y_current - y_target;

            if (std::abs(error) < tol * std::abs(y_target)) {
                return x_guess;
            }

            double r_current = eval_r(x_guess);
            double dy_dx = y_current * r_current;

            if (std::abs(dy_dx) < 1e-15) {
                throw std::runtime_error("Derivative too small in Newton iteration");
            }

            double dx = -error / dy_dx;
            x_guess += dx;

            // 确保x_guess在有效范围内
            x_guess = std::max(X[0], std::min(X[N], x_guess));

            if (std::abs(dx) < tol) {
                return x_guess;
            }
        }

        throw std::runtime_error("Newton-Raphson method did not converge");
    }

    // 批量反函数计算
    std::vector<double> inverse_batch(const std::vector<double>& y_values) const {
        std::vector<double> x_values;
        x_values.reserve(y_values.size());

        for (double y : y_values) {
            try {
                x_values.push_back(inverse(y));
            } catch (const std::exception& e) {
                std::cerr << "Warning: Failed to compute inverse for y=" << y
                         << ", error: " << e.what() << std::endl;
                x_values.push_back(NAN);
            }
        }

        return x_values;
    }

    // Getter方法
    const std::vector<double>& get_r_nodes() const { return r_nodes; }
    const std::vector<double>& get_X() const { return X; }
    int get_N() const { return N; }
    double get_y0() const { return y0; }
};

#endif // EXPONENTIAL_SPLINE_HPP