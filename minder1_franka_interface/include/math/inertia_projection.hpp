#ifndef INERTIA_PROJECTION_HPP
#define INERTIA_PROJECTION_HPP

#include <Eigen/Dense>
#include <Eigen/Eigenvalues>
#include <string>
#include <stdexcept>
#include <chrono>

namespace inertia {

using namespace Eigen;
using namespace std::chrono;

// ========================= 辅助函数 =========================

inline MatrixXd symmetrize(const MatrixXd& M) {
    return 0.5 * (M + M.transpose());
}

// ========================= 投影方法枚举 =========================

enum class ProjectionMethod {
    RANK1_UPDATE,           // 秩1更新（最快）
    ALTERNATING,            // 交替投影（最稳健）
    DECOUPLE_ORIGINAL,      // 解耦+原始投影（平衡）
    DECOUPLE_DYKSTRA,       // 解耦+Dykstra（高精度）
    ADAPTIVE                // 自适应选择
};

// ========================= 投影结果结构 =========================

struct ProjectionResult {
    MatrixXd X_final;                  // 最终投影矩阵
    VectorXd achieved_projections;     // 实际投影值
    VectorXd eigenvalues;              // 最终特征值
    
    double computation_time_ms;        // 计算时间（毫秒）
    int iterations;                    // 迭代次数
    std::string method_used;           // 使用的方法
    
    // 可选：详细诊断信息
    bool has_diagnostics;
    double max_projection_error;       // 最大投影误差
    double mean_projection_error;      // 平均投影误差
    double matrix_change;              // ||X - M||_F
    double subspace_coupling;          // 子空间耦合（仅Decouple方法）
    
    ProjectionResult() : has_diagnostics(false) {}
};

// ========================= 主类：惯性投影器 =========================

class InertiaProjector {
public:
    // ==================== 构造函数 ====================
    
    /**
     * @brief 构造函数
     * @param method 默认投影方法
     * @param max_iter 最大迭代次数（用于迭代方法）
     * @param tolerance 收敛容差
     */
    InertiaProjector(
        ProjectionMethod method = ProjectionMethod::ADAPTIVE,
        int max_iter = 100,
        double tolerance = 1e-8)
        : default_method_(method)
        , max_iterations_(max_iter)
        , tolerance_(tolerance)
        , enable_diagnostics_(false)
    {}
    
    // ==================== 核心接口 ====================
    
    /**
     * @brief 主投影函数
     * @param M 原始对称正定矩阵 (n×n)
     * @param Q 期望方向矩阵 (n×m, 正交列)
     * @param desired_projections 期望投影值 (m×1)
     * @param alpha 下界约束
     * @param beta 上界约束
     * @param method 投影方法（可选，默认使用构造函数指定的方法）
     * @return ProjectionResult 包含结果矩阵和诊断信息
     */
    ProjectionResult project(
        const MatrixXd& M,
        const MatrixXd& Q,
        const VectorXd& desired_projections,
        double alpha,
        double beta,
        ProjectionMethod method = ProjectionMethod::ADAPTIVE) const;
    
    // ==================== 配置接口 ====================
    
    void set_default_method(ProjectionMethod method) { default_method_ = method; }
    void set_max_iterations(int max_iter) { max_iterations_ = max_iter; }
    void set_tolerance(double tol) { tolerance_ = tol; }
    void enable_diagnostics(bool enable) { enable_diagnostics_ = enable; }
    
    // ==================== 静态辅助函数 ====================
    
    static std::string method_name(ProjectionMethod method);
    static std::string method_description(ProjectionMethod method);
    
private:
    // ==================== 配置参数 ====================
    
    ProjectionMethod default_method_;
    int max_iterations_;
    double tolerance_;
    bool enable_diagnostics_;
    
    // ==================== 私有投影方法实现 ====================
    
    ProjectionResult project_rank1_update(
        const MatrixXd& M,
        const MatrixXd& Q,
        const VectorXd& desired_projections,
        double alpha,
        double beta) const;
    
    ProjectionResult project_alternating(
        const MatrixXd& M,
        const MatrixXd& Q,
        const VectorXd& desired_projections,
        double alpha,
        double beta) const;
    
    ProjectionResult project_decouple_original(
        const MatrixXd& M,
        const MatrixXd& Q,
        const VectorXd& desired_projections,
        double alpha,
        double beta) const;
    
    ProjectionResult project_decouple_dykstra(
        const MatrixXd& M,
        const MatrixXd& Q,
        const VectorXd& desired_projections,
        double alpha,
        double beta) const;
    
    ProjectionMethod select_adaptive_method(
        int n, int m, double alpha, double beta) const;
    
    // ==================== 辅助函数 ====================
    
    void compute_diagnostics(
        ProjectionResult& result,
        const MatrixXd& M,
        const MatrixXd& Q,
        const VectorXd& desired_projections) const;
    
    // ==================== Decouple 内部实现 ====================
    
    static MatrixXd decouple_subspace(const MatrixXd& X, const MatrixXd& Q1);
    static MatrixXd set_subspace_diagonal(const MatrixXd& X, const MatrixXd& Q1,
                                          const VectorXd& target_diag);
    static MatrixXd project_eigenvalues_original(const MatrixXd& X, const MatrixXd& A,
                                                 double alpha, double beta);
    static MatrixXd project_eigenvalues_dykstra(const MatrixXd& X, const MatrixXd& A,
                                                double alpha, double beta,
                                                int& iterations, int max_iter, double tol);
};

// ========================= 实现 =========================

// ---------- 方法名称 ----------

inline std::string InertiaProjector::method_name(ProjectionMethod method) {
    switch (method) {
        case ProjectionMethod::RANK1_UPDATE:      return "Rank-1 Update";
        case ProjectionMethod::ALTERNATING:       return "Alternating Projection";
        case ProjectionMethod::DECOUPLE_ORIGINAL: return "Decouple+Original";
        case ProjectionMethod::DECOUPLE_DYKSTRA:  return "Decouple+Dykstra";
        case ProjectionMethod::ADAPTIVE:          return "Adaptive";
        default: return "Unknown";
    }
}

inline std::string InertiaProjector::method_description(ProjectionMethod method) {
    switch (method) {
        case ProjectionMethod::RANK1_UPDATE:
            return "Fast rank-1 update + eigenvalue clipping (best for loose constraints)";
        case ProjectionMethod::ALTERNATING:
            return "Alternating projection with Dykstra correction (most robust)";
        case ProjectionMethod::DECOUPLE_ORIGINAL:
            return "Subspace decoupling + eigenvalue projection (best balance for m<n/2)";
        case ProjectionMethod::DECOUPLE_DYKSTRA:
            return "Subspace decoupling + Dykstra (highest accuracy)";
        case ProjectionMethod::ADAPTIVE:
            return "Automatically selects best method based on problem characteristics";
        default:
            return "Unknown method";
    }
}

// ---------- 自适应方法选择 ----------

inline ProjectionMethod InertiaProjector::select_adaptive_method(
    int n, int m, double alpha, double beta) const {
    
    double constraint_tightness = beta / alpha;
    double direction_ratio = static_cast<double>(m) / n;
    
    // 规则1：宽松约束 → Rank-1（最快）
    if (constraint_tightness > 3.0) {
        return ProjectionMethod::RANK1_UPDATE;
    }
    
    // 规则2：紧约束 + 少方向 → Decouple（最佳平衡）
    if (direction_ratio < 0.5) {
        return ProjectionMethod::DECOUPLE_ORIGINAL;
    }
    
    // 规则3：紧约束 + 多方向 → Alternating（最稳健）
    return ProjectionMethod::ALTERNATING;
}

// ---------- 主投影接口 ----------

inline ProjectionResult InertiaProjector::project(
    const MatrixXd& M,
    const MatrixXd& Q,
    const VectorXd& desired_projections,
    double alpha,
    double beta,
    ProjectionMethod method) const {
    
    // 参数验证
    int n = M.rows();
    int m = Q.cols();
    
    if (M.cols() != n) {
        throw std::invalid_argument("M must be square matrix");
    }
    if (Q.rows() != n) {
        throw std::invalid_argument("Q must have same row dimension as M");
    }
    if (desired_projections.size() != m) {
        throw std::invalid_argument("desired_projections size must match Q columns");
    }
    if (alpha >= beta) {
        throw std::invalid_argument("alpha must be less than beta");
    }
    
    // 自适应方法选择
    ProjectionMethod actual_method = method;
    if (method == ProjectionMethod::ADAPTIVE) {
        actual_method = (default_method_ == ProjectionMethod::ADAPTIVE)
            ? select_adaptive_method(n, m, alpha, beta)
            : default_method_;
    }
    
    // 调用具体方法
    ProjectionResult result;
    
    switch (actual_method) {
        case ProjectionMethod::RANK1_UPDATE:
            result = project_rank1_update(M, Q, desired_projections, alpha, beta);
            break;
        case ProjectionMethod::ALTERNATING:
            result = project_alternating(M, Q, desired_projections, alpha, beta);
            break;
        case ProjectionMethod::DECOUPLE_ORIGINAL:
            result = project_decouple_original(M, Q, desired_projections, alpha, beta);
            break;
        case ProjectionMethod::DECOUPLE_DYKSTRA:
            result = project_decouple_dykstra(M, Q, desired_projections, alpha, beta);
            break;
        default:
            throw std::runtime_error("Unknown projection method");
    }
    
    // 计算诊断信息
    if (enable_diagnostics_) {
        compute_diagnostics(result, M, Q, desired_projections);
    }
    
    return result;
}

// ---------- Rank-1 Update ----------

inline ProjectionResult InertiaProjector::project_rank1_update(
    const MatrixXd& M,
    const MatrixXd& Q,
    const VectorXd& desired_projections,
    double alpha,
    double beta) const {
    
    auto start = high_resolution_clock::now();
    
    int n = M.rows();
    int m = Q.cols();
    
    MatrixXd M_sym = symmetrize(M);
    MatrixXd X = M_sym;
    
    // Rank-1 修正
    for (int i = 0; i < m; i++) {
        VectorXd qi = Q.col(i);
        double current = qi.dot(X * qi);
        double delta = desired_projections(i) - current;
        X += delta * qi * qi.transpose();
    }
    X = symmetrize(X);
    
    // 特征值裁剪
    SelfAdjointEigenSolver<MatrixXd> es(X);
    VectorXd eigs = es.eigenvalues();
    MatrixXd V = es.eigenvectors();
    
    VectorXd eigs_clipped(n);
    for (int i = 0; i < n; i++) {
        eigs_clipped(i) = std::min(std::max(eigs(i), alpha), beta);
    }
    
    MatrixXd D = MatrixXd::Zero(n, n);
    D.diagonal() = eigs_clipped;
    MatrixXd X_final = symmetrize(V * D * V.transpose());
    
    auto end = high_resolution_clock::now();
    
    // 构建结果
    ProjectionResult result;
    result.X_final = X_final;
    result.eigenvalues = eigs_clipped;
    result.achieved_projections = VectorXd(m);
    for (int i = 0; i < m; i++) {
        result.achieved_projections(i) = Q.col(i).dot(X_final * Q.col(i));
    }
    result.computation_time_ms = duration_cast<microseconds>(end - start).count() / 1000.0;
    result.iterations = 1;
    result.method_used = method_name(ProjectionMethod::RANK1_UPDATE);
    
    return result;
}

// ---------- Alternating Projection ----------

inline ProjectionResult InertiaProjector::project_alternating(
    const MatrixXd& M,
    const MatrixXd& Q,
    const VectorXd& desired_projections,
    double alpha,
    double beta) const {
    
    auto start = high_resolution_clock::now();
    
    int n = M.rows();
    int m = Q.cols();
    
    MatrixXd M_sym = symmetrize(M);
    MatrixXd X = M_sym;
    MatrixXd P = MatrixXd::Zero(n, n);
    MatrixXd R = MatrixXd::Zero(n, n);
    
    double prev_error = std::numeric_limits<double>::infinity();
    int iterations = 0;
    
    for (int iter = 0; iter < max_iterations_; iter++) {
        // 投影到方向约束
        MatrixXd Y1 = X - P;
        MatrixXd Z1 = Y1;
        
        for (int i = 0; i < m; i++) {
            VectorXd qi = Q.col(i);
            double current_proj = qi.dot(Z1 * qi);
            double delta = desired_projections(i) - current_proj;
            Z1 += delta * (qi * qi.transpose());
        }
        Z1 = symmetrize(Z1);
        P = Z1 - Y1;
        
        // 投影到特征值约束
        MatrixXd Y2 = Z1 - R;
        SelfAdjointEigenSolver<MatrixXd> es(Y2);
        VectorXd eigs = es.eigenvalues();
        MatrixXd V = es.eigenvectors();
        
        VectorXd eigs_clipped(n);
        for (int i = 0; i < n; i++) {
            eigs_clipped(i) = std::min(std::max(eigs(i), alpha), beta);
        }
        
        MatrixXd D = MatrixXd::Zero(n, n);
        D.diagonal() = eigs_clipped;
        MatrixXd Z2 = symmetrize(V * D * V.transpose());
        R = Z2 - Y2;
        
        MatrixXd X_new = Z2;
        
        // 检查收敛
        double error = (X_new - X).norm();
        if (error < tolerance_ || std::abs(error - prev_error) < tolerance_ * 1e-3) {
            X = X_new;
            iterations = iter + 1;
            break;
        }
        
        X = X_new;
        prev_error = error;
        iterations = iter + 1;
    }
    
    auto end = high_resolution_clock::now();
    
    // 构建结果
    ProjectionResult result;
    result.X_final = X;
    
    SelfAdjointEigenSolver<MatrixXd> es_final(X);
    result.eigenvalues = es_final.eigenvalues();
    
    result.achieved_projections = VectorXd(m);
    for (int i = 0; i < m; i++) {
        result.achieved_projections(i) = Q.col(i).dot(X * Q.col(i));
    }
    
    result.computation_time_ms = duration_cast<microseconds>(end - start).count() / 1000.0;
    result.iterations = iterations;
    result.method_used = method_name(ProjectionMethod::ALTERNATING);
    
    return result;
}

// ---------- Decouple 辅助函数 ----------

inline MatrixXd InertiaProjector::decouple_subspace(const MatrixXd& X, const MatrixXd& Q1) {
    int n = X.rows();
    int m = Q1.cols();
    
    FullPivLU<MatrixXd> lu(Q1.transpose());
    MatrixXd Q2 = lu.kernel();
    
    MatrixXd Q(n, n);
    Q.leftCols(m) = Q1;
    Q.rightCols(n - m) = Q2;

    // std::cout << " Q1 " << Q1 << std::endl;
    // std::cout << " Q2 " << Q2 << std::endl;
    // std::cout << " Q " << Q << std::endl;
    
    MatrixXd X_sym = symmetrize(X);
    MatrixXd Xtil = symmetrize(Q.transpose() * X_sym * Q);

    // std::cout << " X " << X << std::endl;
    // std::cout << " Xtil " << Xtil << std::endl;
    
    Xtil.topRightCorner(m, n - m).setZero();
    Xtil.bottomLeftCorner(n - m, m).setZero();

    // std::cout << " Xtil2 " << Xtil << std::endl;
    
    return symmetrize(Q * Xtil * Q.transpose());
}

inline MatrixXd InertiaProjector::set_subspace_diagonal(
    const MatrixXd& X, const MatrixXd& Q1, const VectorXd& target_diag) {
    
    int n = X.rows();
    int m = Q1.cols();
    
    FullPivLU<MatrixXd> lu(Q1.transpose());
    MatrixXd Q2 = lu.kernel();
    MatrixXd Q(n, n);
    Q.leftCols(m) = Q1;
    Q.rightCols(n - m) = Q2;
    
    MatrixXd X_sym = symmetrize(X);
    MatrixXd Xtil = symmetrize(Q.transpose() * X_sym * Q);

    Xtil.topRightCorner(m, n - m).setZero();
    Xtil.bottomLeftCorner(n - m, m).setZero();

    // std::cout << " Xtil3 " << Xtil << std::endl;
    
    MatrixXd B = MatrixXd::Zero(m, m);
    B.diagonal() = target_diag;
    Xtil.topLeftCorner(m, m) = B;

    // std::cout << " Xtil4 " << Xtil << std::endl;
    //
    // std::cout << " Q * Xtil * Q.transpose() " << Q * Xtil * Q.transpose() << std::endl;
    
    return symmetrize(Q * Xtil * Q.transpose());
}

inline MatrixXd InertiaProjector::project_eigenvalues_original(
    const MatrixXd& X, const MatrixXd& M, double alpha, double beta) {
    
    int n = X.rows();
    MatrixXd X_sym = symmetrize(X);
    MatrixXd M_sym = symmetrize(M);
    
    LLT<MatrixXd> llt(M_sym);
    MatrixXd L = llt.matrixL();

    MatrixXd L_inv_X = L.triangularView<Lower>().solve(X_sym);
    MatrixXd Y = L.triangularView<Lower>().solve(L_inv_X.transpose()).transpose();
    Y = symmetrize(Y);
    
    SelfAdjointEigenSolver<MatrixXd> es(Y);
    VectorXd eigenvalues = es.eigenvalues();
    MatrixXd eigenvectors = es.eigenvectors();

   // std::cout << " eigenvalues " << eigenvalues << std::endl;
    
    VectorXd eigenvalues_clipped(n);
    for (int i = 0; i < n; i++) {
        eigenvalues_clipped(i) = std::min(std::max(eigenvalues(i), alpha), beta);
    }
    
    MatrixXd D = MatrixXd::Zero(n, n);
    D.diagonal() = eigenvalues_clipped;
    MatrixXd Y_projected = symmetrize(eigenvectors * D * eigenvectors.transpose());
    
    return symmetrize(L * Y_projected * L.transpose());
}

inline MatrixXd InertiaProjector::project_eigenvalues_dykstra(
    const MatrixXd& X, const MatrixXd& A, double alpha, double beta,
    int& iterations, int max_iter, double tol) {
    
    int n = X.rows();
    MatrixXd X_sym = symmetrize(X);
    MatrixXd A_sym = symmetrize(A);
    
    LLT<MatrixXd> llt(A_sym);
    MatrixXd L = llt.matrixL();
    
    MatrixXd L_inv_X = L.triangularView<Lower>().solve(X_sym);
    MatrixXd Y0 = L.triangularView<Lower>().solve(L_inv_X.transpose()).transpose();
    Y0 = symmetrize(Y0);
    
    MatrixXd Y_k = Y0;
    MatrixXd P_k = MatrixXd::Zero(n, n);
    MatrixXd Q_k = MatrixXd::Zero(n, n);
    
    double prev_dist = std::numeric_limits<double>::infinity();
    
    for (int iter = 0; iter < max_iter; iter++) {
        MatrixXd Y_temp1 = Y_k - P_k;
        SelfAdjointEigenSolver<MatrixXd> es1(Y_temp1);
        VectorXd eig1 = es1.eigenvalues();
        MatrixXd V1 = es1.eigenvectors();
        
        for (int i = 0; i < n; i++) {
            if (eig1(i) < alpha) eig1(i) = alpha;
        }
        MatrixXd D1 = MatrixXd::Zero(n, n);
        D1.diagonal() = eig1;
        MatrixXd Z_k = symmetrize(V1 * D1 * V1.transpose());
        P_k = Z_k - Y_temp1;
        
        MatrixXd Y_temp2 = Z_k - Q_k;
        SelfAdjointEigenSolver<MatrixXd> es2(Y_temp2);
        VectorXd eig2 = es2.eigenvalues();
        MatrixXd V2 = es2.eigenvectors();
        
        for (int i = 0; i < n; i++) {
            if (eig2(i) > beta) eig2(i) = beta;
        }
        MatrixXd D2 = MatrixXd::Zero(n, n);
        D2.diagonal() = eig2;
        MatrixXd Y_next = symmetrize(V2 * D2 * V2.transpose());
        Q_k = Y_next - Y_temp2;
        
        double dist = (Y_next - Y_k).norm();
        if (dist < tol || std::abs(dist - prev_dist) < tol * 1e-3) {
            Y_k = Y_next;
            iterations = iter + 1;
            break;
        }
        
        Y_k = Y_next;
        prev_dist = dist;
        iterations = iter + 1;
    }
    
    return symmetrize(L * Y_k * L.transpose());
}

// ---------- Decouple+Original ----------

inline ProjectionResult InertiaProjector::project_decouple_original(
    const MatrixXd& M,
    const MatrixXd& Q,
    const VectorXd& desired_projections,
    double alpha,
    double beta) const {
    
    auto start = high_resolution_clock::now();
    
    int n = M.rows();
    int m = Q.cols();
    
    MatrixXd M_sym = symmetrize(M);
    
    // // Step 1: Decouple
    // MatrixXd X0 = decouple_subspace(M_sym, Q);
    //
    // // Step 2: Set diagonal
    // MatrixXd X0_des = set_subspace_diagonal(X0, Q, desired_projections);

    MatrixXd X0_des = set_subspace_diagonal(M_sym, Q, desired_projections);

    // Step 3: Project bounds
    MatrixXd X_final = project_eigenvalues_original(X0_des, M_sym, alpha, beta);

    // std::cout << " X_final  " << X_final << std::endl;
    
    auto end = high_resolution_clock::now();
    
    // 构建结果
    ProjectionResult result;
    result.X_final = X_final;
    
    SelfAdjointEigenSolver<MatrixXd> es_final(X_final);
    result.eigenvalues = es_final.eigenvalues();
    
    result.achieved_projections = VectorXd(m);
    for (int i = 0; i < m; i++) {
        result.achieved_projections(i) = Q.col(i).dot(X_final * Q.col(i));
    }
    
    result.computation_time_ms = duration_cast<microseconds>(end - start).count() / 1000.0;
    result.iterations = 1;
    result.method_used = method_name(ProjectionMethod::DECOUPLE_ORIGINAL);
    
    return result;
}

// ---------- Decouple+Dykstra ----------

inline ProjectionResult InertiaProjector::project_decouple_dykstra(
    const MatrixXd& M,
    const MatrixXd& Q,
    const VectorXd& desired_projections,
    double alpha,
    double beta) const {
    
    auto start = high_resolution_clock::now();
    
    int n = M.rows();
    int m = Q.cols();
    
    MatrixXd M_sym = symmetrize(M);
    
    // Step 1: Decouple
    MatrixXd X0 = decouple_subspace(M_sym, Q);
    
    // Step 2: Set diagonal
    MatrixXd X0_des = set_subspace_diagonal(X0, Q, desired_projections);
    
    // Step 3: Project bounds (Dykstra)
    MatrixXd A = MatrixXd::Identity(n, n);
    int iterations = 0;
    MatrixXd X_final = project_eigenvalues_dykstra(
        X0_des, A, alpha, beta, iterations, max_iterations_, tolerance_);
    
    auto end = high_resolution_clock::now();
    
    // 构建结果
    ProjectionResult result;
    result.X_final = X_final;
    
    SelfAdjointEigenSolver<MatrixXd> es_final(X_final);
    result.eigenvalues = es_final.eigenvalues();
    
    result.achieved_projections = VectorXd(m);
    for (int i = 0; i < m; i++) {
        result.achieved_projections(i) = Q.col(i).dot(X_final * Q.col(i));
    }
    
    result.computation_time_ms = duration_cast<microseconds>(end - start).count() / 1000.0;
    result.iterations = iterations;
    result.method_used = method_name(ProjectionMethod::DECOUPLE_DYKSTRA);
    
    return result;
}

// ---------- 诊断信息计算 ----------

inline void InertiaProjector::compute_diagnostics(
    ProjectionResult& result,
    const MatrixXd& M,
    const MatrixXd& Q,
    const VectorXd& desired_projections) const {
    
    int n = M.rows();
    int m = Q.cols();
    
    MatrixXd M_sym = symmetrize(M);
    MatrixXd X_sym = symmetrize(result.X_final);
    
    // 投影误差
    VectorXd errors = result.achieved_projections - desired_projections;
    result.max_projection_error = errors.cwiseAbs().maxCoeff();
    result.mean_projection_error = errors.cwiseAbs().mean();
    
    // 矩阵变化
    result.matrix_change = (X_sym - M_sym).norm();
    
    // 子空间耦合（仅Decouple方法）
    if (result.method_used.find("Decouple") != std::string::npos && m > 0 && m < n) {
        FullPivLU<MatrixXd> lu(Q.transpose());
        MatrixXd Q2 = lu.kernel();
        
        if (Q2.cols() > 0) {
            MatrixXd Q_full(n, n);
            Q_full.leftCols(m) = Q;
            Q_full.rightCols(n - m) = Q2;
            
            MatrixXd Xtil = symmetrize(Q_full.transpose() * X_sym * Q_full);
            result.subspace_coupling = Xtil.topRightCorner(m, n - m).norm();
        }
    }
    
    result.has_diagnostics = true;
}

} // namespace inertia

#endif // INERTIA_PROJECTION_HPP