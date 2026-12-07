#ifndef BITSIM_TYPES_H
#define BITSIM_TYPES_H

/**
 * \file
 * \brief The basic types of bitsim. Code outside this file names Eigen's matrix and vector
 * types only through the aliases defined here.
 */

#include "Eigen/Core"

#include <cstddef>

namespace bitsim
{

///
/// \brief real_t
///
using real_t = double;

///
/// \brief float
///
using float_t = float;

///
/// \brief integer type
///
using int_t = int;

///
/// \brief long int type
///
using lint_t = long int;

///
/// \brief uint_t
///
using uint_t = std::size_t;

///
/// \brief The type Eigen indexes and sizes matrices and vectors with
///
using index_t = Eigen::Index;

///
/// \brief Dynamically sized matrix to use
/// around the library
///
template <typename T> using DynMat = Eigen::MatrixX<T>;

///
/// \brief Dynamically sized matrix of type double
///
using RealMat = DynMat<real_t>;

///
/// \brief Square matrix with elements of type T
///
template <typename T, uint_t N> using SquareMat = Eigen::Matrix<T, N, N>;

///
/// \brief General fixed size matrix
///
template <typename T, uint_t N, uint_t M> using Mat = Eigen::Matrix<T, N, M>;

///
/// \brief General fixed size matrix that Eigen does not align. Use it for a fixed size
/// member of a class that is allocated with new or kept in a std::vector, where the
/// alignment Eigen asks for is not guaranteed
///
template <typename T, uint_t N, uint_t M>
using UnalignedMat =
    Eigen::Matrix<T, N, M,
                  Eigen::DontAlign | (N == 1 && M != 1 ? Eigen::RowMajor : Eigen::ColMajor)>;

///
/// \brief 2×2 matrix of type double.
///
using RealMat2d = Eigen::Matrix2<real_t>;

///
/// \brief 3×3 matrix of type double.
///
using RealMat3d = Eigen::Matrix3<real_t>;

///
/// \brief 4×4 matrix of type double.
///
using RealMat4d = Eigen::Matrix4<real_t>;

///
/// \brief Dynamically sized row vector
///
template <typename T> using DynVec = Eigen::RowVectorX<T>;

///
/// \brief double precision floating point vector
///
using RealVec = DynVec<real_t>;

///
/// \brief Column vector. Some maths operations
/// are easier using column vectors rather than DynVec
///
template <typename T> using ColVec = Eigen::VectorX<T>;

///
/// \brief Dynamically sized column vector
///
using RealColVec = ColVec<real_t>;

///
/// \brief 2D column vector
///
using RealColVec2d = Eigen::Vector2d;

///
/// \brief 3D column vector
///
using RealColVec3d = Eigen::Vector3d;

///
/// \brief 4D column vector
///
using RealColVec4d = Eigen::Vector4d;

///
/// \brief Any Eigen matrix or vector expression, such as a product or a column, for functions that
/// take one without evaluating it into a matrix first
///
template <typename Derived> using MatExpr = Eigen::MatrixBase<Derived>;

///
/// \struct Null
/// \brief Null placeholder
///
struct Null
{
};

} // namespace bitsim

#endif // BITSIM_TYPES_H
