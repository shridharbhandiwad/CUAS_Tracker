/**
 * @file matrix.hpp
 * @brief Lightweight matrix operations for Kalman filtering
 * 
 * Provides fixed-size matrix operations optimized for the tracker's needs:
 * - 6x6 state covariance matrices
 * - 6x1 state vectors
 * - 3x6 measurement matrices
 * - Matrix inversion, multiplication, transpose
 * 
 * Uses compile-time dimensions for efficiency. No dynamic allocation.
 * 
 * @copyright Defense-grade CUAS Radar Tracker System
 */

#ifndef CUAS_TRACKER_CORE_MATRIX_HPP
#define CUAS_TRACKER_CORE_MATRIX_HPP

#include <array>
#include <cmath>
#include <cstring>
#include <algorithm>
#include <stdexcept>

// Define M_PI if not available (Windows MSVC)
#ifndef M_PI
    #define M_PI 3.14159265358979323846
#endif

namespace cuas {
namespace tracker {
namespace math {

//=============================================================================
// FIXED-SIZE MATRIX TEMPLATE
//=============================================================================

/**
 * @brief Fixed-size matrix with compile-time dimensions
 * 
 * Row-major storage for cache efficiency.
 */
template<size_t ROWS, size_t COLS>
class Matrix {
public:
    static constexpr size_t rows = ROWS;
    static constexpr size_t cols = COLS;
    static constexpr size_t size = ROWS * COLS;
    
    std::array<double, size> data{};
    
    Matrix() { data.fill(0.0); }
    
    // Initialize from initializer list (row-major)
    Matrix(std::initializer_list<double> init) {
        data.fill(0.0);
        size_t i = 0;
        for (double v : init) {
            if (i >= size) break;
            data[i++] = v;
        }
    }
    
    // Element access
    double& operator()(size_t row, size_t col) {
        return data[row * COLS + col];
    }
    
    const double& operator()(size_t row, size_t col) const {
        return data[row * COLS + col];
    }
    
    // Row/column access
    std::array<double, COLS> row(size_t r) const {
        std::array<double, COLS> result;
        for (size_t c = 0; c < COLS; ++c) {
            result[c] = (*this)(r, c);
        }
        return result;
    }
    
    std::array<double, ROWS> col(size_t c) const {
        std::array<double, ROWS> result;
        for (size_t r = 0; r < ROWS; ++r) {
            result[r] = (*this)(r, c);
        }
        return result;
    }
    
    // Set row/column
    void setRow(size_t r, const std::array<double, COLS>& values) {
        for (size_t c = 0; c < COLS; ++c) {
            (*this)(r, c) = values[c];
        }
    }
    
    void setCol(size_t c, const std::array<double, ROWS>& values) {
        for (size_t r = 0; r < ROWS; ++r) {
            (*this)(r, c) = values[r];
        }
    }
    
    // Identity matrix (only for square matrices)
    static Matrix identity() {
        static_assert(ROWS == COLS, "Identity requires square matrix");
        Matrix result;
        for (size_t i = 0; i < ROWS; ++i) {
            result(i, i) = 1.0;
        }
        return result;
    }
    
    // Zero matrix
    static Matrix zero() {
        return Matrix();
    }
    
    // Diagonal matrix
    static Matrix diagonal(const std::array<double, ROWS>& diag) {
        static_assert(ROWS == COLS, "Diagonal requires square matrix");
        Matrix result;
        for (size_t i = 0; i < ROWS; ++i) {
            result(i, i) = diag[i];
        }
        return result;
    }
    
    // Get diagonal
    std::array<double, (ROWS < COLS ? ROWS : COLS)> diagonal() const {
        constexpr size_t min_dim = ROWS < COLS ? ROWS : COLS;
        std::array<double, min_dim> result;
        for (size_t i = 0; i < min_dim; ++i) {
            result[i] = (*this)(i, i);
        }
        return result;
    }
    
    // Transpose
    Matrix<COLS, ROWS> transpose() const {
        Matrix<COLS, ROWS> result;
        for (size_t r = 0; r < ROWS; ++r) {
            for (size_t c = 0; c < COLS; ++c) {
                result(c, r) = (*this)(r, c);
            }
        }
        return result;
    }
    
    // Matrix addition
    Matrix operator+(const Matrix& other) const {
        Matrix result;
        for (size_t i = 0; i < size; ++i) {
            result.data[i] = data[i] + other.data[i];
        }
        return result;
    }
    
    Matrix& operator+=(const Matrix& other) {
        for (size_t i = 0; i < size; ++i) {
            data[i] += other.data[i];
        }
        return *this;
    }
    
    // Matrix subtraction
    Matrix operator-(const Matrix& other) const {
        Matrix result;
        for (size_t i = 0; i < size; ++i) {
            result.data[i] = data[i] - other.data[i];
        }
        return result;
    }
    
    Matrix& operator-=(const Matrix& other) {
        for (size_t i = 0; i < size; ++i) {
            data[i] -= other.data[i];
        }
        return *this;
    }
    
    // Scalar multiplication
    Matrix operator*(double scalar) const {
        Matrix result;
        for (size_t i = 0; i < size; ++i) {
            result.data[i] = data[i] * scalar;
        }
        return result;
    }
    
    Matrix& operator*=(double scalar) {
        for (size_t i = 0; i < size; ++i) {
            data[i] *= scalar;
        }
        return *this;
    }
    
    // Matrix multiplication
    template<size_t OTHER_COLS>
    Matrix<ROWS, OTHER_COLS> operator*(const Matrix<COLS, OTHER_COLS>& other) const {
        Matrix<ROWS, OTHER_COLS> result;
        for (size_t r = 0; r < ROWS; ++r) {
            for (size_t c = 0; c < OTHER_COLS; ++c) {
                double sum = 0.0;
                for (size_t k = 0; k < COLS; ++k) {
                    sum += (*this)(r, k) * other(k, c);
                }
                result(r, c) = sum;
            }
        }
        return result;
    }
    
    // Trace (sum of diagonal elements)
    double trace() const {
        static_assert(ROWS == COLS, "Trace requires square matrix");
        double sum = 0.0;
        for (size_t i = 0; i < ROWS; ++i) {
            sum += (*this)(i, i);
        }
        return sum;
    }
    
    // Frobenius norm
    double frobeniusNorm() const {
        double sum = 0.0;
        for (const auto& v : data) {
            sum += v * v;
        }
        return std::sqrt(sum);
    }
    
    // Make symmetric (average with transpose)
    void makeSymmetric() {
        static_assert(ROWS == COLS, "makeSymmetric requires square matrix");
        for (size_t r = 0; r < ROWS; ++r) {
            for (size_t c = r + 1; c < COLS; ++c) {
                double avg = 0.5 * ((*this)(r, c) + (*this)(c, r));
                (*this)(r, c) = avg;
                (*this)(c, r) = avg;
            }
        }
    }
    
    // Ensure positive semi-definite (for covariance matrices)
    void ensurePositiveSemiDefinite(double min_eigenvalue = 1e-10) {
        static_assert(ROWS == COLS, "ensurePositiveSemiDefinite requires square matrix");
        // Simple approach: ensure diagonal elements are positive
        for (size_t i = 0; i < ROWS; ++i) {
            if ((*this)(i, i) < min_eigenvalue) {
                (*this)(i, i) = min_eigenvalue;
            }
        }
        makeSymmetric();
    }
};

// Scalar * Matrix
template<size_t ROWS, size_t COLS>
Matrix<ROWS, COLS> operator*(double scalar, const Matrix<ROWS, COLS>& mat) {
    return mat * scalar;
}

//=============================================================================
// TYPE ALIASES FOR COMMON MATRIX SIZES
//=============================================================================

using Mat2 = Matrix<2, 2>;
using Mat3 = Matrix<3, 3>;
using Mat4 = Matrix<4, 4>;
using Mat6 = Matrix<6, 6>;

using Vec2 = Matrix<2, 1>;
using Vec3M = Matrix<3, 1>;  // "M" suffix to avoid conflict with Vec3 struct
using Vec4 = Matrix<4, 1>;
using Vec6 = Matrix<6, 1>;

using Mat3x6 = Matrix<3, 6>;
using Mat6x3 = Matrix<6, 3>;
using Mat6x6 = Matrix<6, 6>;

//=============================================================================
// MATRIX INVERSION
//=============================================================================

/**
 * @brief Invert a 2x2 matrix
 */
inline Mat2 invert2x2(const Mat2& m) {
    double det = m(0,0) * m(1,1) - m(0,1) * m(1,0);
    if (std::abs(det) < 1e-15) {
        throw std::runtime_error("Matrix inversion failed: singular 2x2 matrix");
    }
    
    Mat2 result;
    result(0,0) = m(1,1) / det;
    result(0,1) = -m(0,1) / det;
    result(1,0) = -m(1,0) / det;
    result(1,1) = m(0,0) / det;
    return result;
}

/**
 * @brief Invert a 3x3 matrix
 */
inline Mat3 invert3x3(const Mat3& m) {
    // Calculate determinant
    double det = m(0,0) * (m(1,1) * m(2,2) - m(1,2) * m(2,1))
               - m(0,1) * (m(1,0) * m(2,2) - m(1,2) * m(2,0))
               + m(0,2) * (m(1,0) * m(2,1) - m(1,1) * m(2,0));
    
    if (std::abs(det) < 1e-15) {
        throw std::runtime_error("Matrix inversion failed: singular 3x3 matrix");
    }
    
    Mat3 result;
    result(0,0) = (m(1,1) * m(2,2) - m(1,2) * m(2,1)) / det;
    result(0,1) = (m(0,2) * m(2,1) - m(0,1) * m(2,2)) / det;
    result(0,2) = (m(0,1) * m(1,2) - m(0,2) * m(1,1)) / det;
    result(1,0) = (m(1,2) * m(2,0) - m(1,0) * m(2,2)) / det;
    result(1,1) = (m(0,0) * m(2,2) - m(0,2) * m(2,0)) / det;
    result(1,2) = (m(0,2) * m(1,0) - m(0,0) * m(1,2)) / det;
    result(2,0) = (m(1,0) * m(2,1) - m(1,1) * m(2,0)) / det;
    result(2,1) = (m(0,1) * m(2,0) - m(0,0) * m(2,1)) / det;
    result(2,2) = (m(0,0) * m(1,1) - m(0,1) * m(1,0)) / det;
    
    return result;
}

/**
 * @brief Invert a 6x6 matrix using block inversion
 * 
 * For a block matrix [A B; C D], the inverse is computed as:
 * [A B]^-1 = [A^-1 + A^-1*B*S^-1*C*A^-1   -A^-1*B*S^-1]
 * [C D]      [-S^-1*C*A^-1                 S^-1        ]
 * where S = D - C*A^-1*B (Schur complement)
 */
inline Mat6 invert6x6(const Mat6& m) {
    // Extract blocks
    Mat3 A, B, C, D;
    for (int i = 0; i < 3; ++i) {
        for (int j = 0; j < 3; ++j) {
            A(i, j) = m(i, j);
            B(i, j) = m(i, j + 3);
            C(i, j) = m(i + 3, j);
            D(i, j) = m(i + 3, j + 3);
        }
    }
    
    // Compute A^-1
    Mat3 Ainv = invert3x3(A);
    
    // Compute Schur complement S = D - C*A^-1*B
    Mat3 CAinv = C * Ainv;
    Mat3 S = D - CAinv * B;
    
    // Compute S^-1
    Mat3 Sinv = invert3x3(S);
    
    // Compute blocks of the inverse
    Mat3 AinvB = Ainv * B;
    Mat3 SinvCAinv = Sinv * CAinv;
    
    Mat3 topLeft = Ainv + AinvB * SinvCAinv;
    Mat3 topRight = AinvB * Sinv * (-1.0);
    Mat3 bottomLeft = SinvCAinv * (-1.0);
    Mat3 bottomRight = Sinv;
    
    // Assemble result
    Mat6 result;
    for (int i = 0; i < 3; ++i) {
        for (int j = 0; j < 3; ++j) {
            result(i, j) = topLeft(i, j);
            result(i, j + 3) = topRight(i, j);
            result(i + 3, j) = bottomLeft(i, j);
            result(i + 3, j + 3) = bottomRight(i, j);
        }
    }
    
    return result;
}

/**
 * @brief General matrix inversion using LU decomposition with partial pivoting
 */
template<size_t N>
Matrix<N, N> invertLU(const Matrix<N, N>& m) {
    // Copy matrix for in-place LU decomposition
    Matrix<N, N> lu = m;
    std::array<size_t, N> pivot;
    
    // LU decomposition with partial pivoting
    for (size_t i = 0; i < N; ++i) {
        pivot[i] = i;
    }
    
    for (size_t k = 0; k < N; ++k) {
        // Find pivot
        double max_val = std::abs(lu(k, k));
        size_t max_row = k;
        for (size_t i = k + 1; i < N; ++i) {
            if (std::abs(lu(i, k)) > max_val) {
                max_val = std::abs(lu(i, k));
                max_row = i;
            }
        }
        
        if (max_val < 1e-15) {
            throw std::runtime_error("Matrix inversion failed: singular matrix");
        }
        
        // Swap rows
        if (max_row != k) {
            std::swap(pivot[k], pivot[max_row]);
            for (size_t j = 0; j < N; ++j) {
                std::swap(lu(k, j), lu(max_row, j));
            }
        }
        
        // Elimination
        for (size_t i = k + 1; i < N; ++i) {
            lu(i, k) /= lu(k, k);
            for (size_t j = k + 1; j < N; ++j) {
                lu(i, j) -= lu(i, k) * lu(k, j);
            }
        }
    }
    
    // Solve for inverse using back-substitution
    Matrix<N, N> inv;
    for (size_t col = 0; col < N; ++col) {
        // Solve Ly = e_col
        std::array<double, N> y{};
        for (size_t i = 0; i < N; ++i) {
            y[i] = (pivot[i] == col) ? 1.0 : 0.0;
            for (size_t j = 0; j < i; ++j) {
                y[i] -= lu(i, j) * y[j];
            }
        }
        
        // Solve Ux = y
        for (int i = static_cast<int>(N) - 1; i >= 0; --i) {
            inv(i, col) = y[i];
            for (size_t j = i + 1; j < N; ++j) {
                inv(i, col) -= lu(i, j) * inv(j, col);
            }
            inv(i, col) /= lu(i, i);
        }
    }
    
    return inv;
}

//=============================================================================
// CHOLESKY DECOMPOSITION (for sampling from covariance)
//=============================================================================

/**
 * @brief Cholesky decomposition: A = L * L^T
 * 
 * Returns lower triangular matrix L.
 * Input must be symmetric positive definite.
 */
template<size_t N>
Matrix<N, N> cholesky(const Matrix<N, N>& m) {
    Matrix<N, N> L;
    
    for (size_t i = 0; i < N; ++i) {
        for (size_t j = 0; j <= i; ++j) {
            double sum = 0.0;
            
            if (i == j) {
                for (size_t k = 0; k < j; ++k) {
                    sum += L(j, k) * L(j, k);
                }
                double diag = m(j, j) - sum;
                if (diag <= 0.0) {
                    // Matrix is not positive definite, apply regularization
                    diag = 1e-10;
                }
                L(j, j) = std::sqrt(diag);
            } else {
                for (size_t k = 0; k < j; ++k) {
                    sum += L(i, k) * L(j, k);
                }
                L(i, j) = (m(i, j) - sum) / L(j, j);
            }
        }
    }
    
    return L;
}

//=============================================================================
// MAHALANOBIS DISTANCE
//=============================================================================

/**
 * @brief Compute Mahalanobis distance: d^2 = (x - mu)^T * S^-1 * (x - mu)
 * 
 * @param diff Difference vector (x - mu)
 * @param cov_inv Inverse covariance matrix
 * @return Squared Mahalanobis distance
 */
template<size_t N>
double mahalanobisDistanceSq(const Matrix<N, 1>& diff, const Matrix<N, N>& cov_inv) {
    Matrix<1, N> diff_t = diff.transpose();
    Matrix<1, 1> result = diff_t * cov_inv * diff;
    return result(0, 0);
}

/**
 * @brief Compute Mahalanobis distance for 3D position
 */
inline double mahalanobis3DSq(const std::array<double, 3>& diff, const Mat3& cov_inv) {
    Vec3M v;
    v(0, 0) = diff[0];
    v(1, 0) = diff[1];
    v(2, 0) = diff[2];
    return mahalanobisDistanceSq(v, cov_inv);
}

//=============================================================================
// STATE TRANSITION MATRIX FOR KALMAN FILTER
//=============================================================================

/**
 * @brief Create constant velocity state transition matrix
 * 
 * State: [x, y, z, vx, vy, vz]
 * x(k+1) = F * x(k)
 */
inline Mat6 createCVTransitionMatrix(double dt) {
    Mat6 F = Mat6::identity();
    F(0, 3) = dt;  // x += vx * dt
    F(1, 4) = dt;  // y += vy * dt
    F(2, 5) = dt;  // z += vz * dt
    return F;
}

/**
 * @brief Create process noise covariance for CV model
 * 
 * Continuous white noise acceleration model.
 * @param dt Time step
 * @param sigma_a Process noise intensity (acceleration standard deviation)
 */
inline Mat6 createCVProcessNoise(double dt, double sigma_a) {
    double dt2 = dt * dt;
    double dt3 = dt2 * dt;
    double dt4 = dt3 * dt;
    double q = sigma_a * sigma_a;
    
    Mat6 Q;
    // Position-position blocks
    Q(0, 0) = Q(1, 1) = Q(2, 2) = q * dt4 / 4.0;
    // Position-velocity blocks
    Q(0, 3) = Q(3, 0) = q * dt3 / 2.0;
    Q(1, 4) = Q(4, 1) = q * dt3 / 2.0;
    Q(2, 5) = Q(5, 2) = q * dt3 / 2.0;
    // Velocity-velocity blocks
    Q(3, 3) = Q(4, 4) = Q(5, 5) = q * dt2;
    
    return Q;
}

/**
 * @brief Create measurement matrix for position-only observations
 * 
 * z = H * x where z = [x, y, z] measured positions
 */
inline Mat3x6 createPositionMeasurementMatrix() {
    Mat3x6 H;
    H(0, 0) = 1.0;  // Observe x
    H(1, 1) = 1.0;  // Observe y
    H(2, 2) = 1.0;  // Observe z
    return H;
}

/**
 * @brief Create measurement noise covariance
 * 
 * @param sigma_r Range measurement standard deviation
 * @param sigma_az Azimuth measurement standard deviation
 * @param sigma_el Elevation measurement standard deviation
 * @param range Current range (for bearing-dependent noise)
 */
inline Mat3 createMeasurementNoise(double sigma_r, double sigma_az, double sigma_el, double range) {
    // Convert angular errors to position errors at given range
    double sigma_cross = range * sigma_az;  // Cross-range error
    double sigma_vert = range * sigma_el;   // Vertical error
    
    Mat3 R;
    R(0, 0) = sigma_r * sigma_r;
    R(1, 1) = sigma_cross * sigma_cross;
    R(2, 2) = sigma_vert * sigma_vert;
    
    return R;
}

} // namespace math
} // namespace tracker
} // namespace cuas

#endif // CUAS_TRACKER_CORE_MATRIX_HPP
