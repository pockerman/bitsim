#ifndef BITSIM_UTILS_IO_PRINT_UTILS_H
#define BITSIM_UTILS_IO_PRINT_UTILS_H

/**
 * \file
 * \brief Print labelled values, one per line, as the examples do: two spaces, the label padded
 * to a width, and the value. Numbers smaller than 5e-4 print as 0, so that round-off does not
 * show as -0.000. The overloads for Chrono vectors, matrices and frames need bitsim built with
 * Chrono; those for RealColVec3d and RealMat3d do not. write_vector(out, values) and
 * print_time_point write on a stream instead.
 */

#include "bitsim/bitsim_config.h"
#include "bitsim/bitsim_types.h"

#include <chrono>
#include <ostream>
#include <string>
#include <vector>

#ifdef BITSIM_CHRONO
#include <chrono/core/ChFrame.h>
#include <chrono/core/ChMatrix33.h>
#include <chrono/core/ChVector3.h>
#endif

namespace bitsim
{
namespace utils
{
namespace io
{

///
/// @brief Write the values on one line, separated by commas, then a newline; "[]" if there are
/// none
///
template <typename T> std::ostream &write_vector(std::ostream &out, const std::vector<T> &values)
{
    if (values.empty())
    {
        return out << "[]" << std::endl;
    }
    out << std::to_string(values[0]);
    for (std::size_t i = 1; i < values.size(); ++i)
    {
        out << "," << std::to_string(values[i]);
    }
    return out << std::endl;
}

///
/// @brief Write the vectors one per line, as write_vector does each; nested deeper, each
/// innermost vector gets a line
///
template <typename T>
std::ostream &write_vector(std::ostream &out, const std::vector<std::vector<T>> &values)
{
    for (const auto &v : values)
    {
        write_vector(out, v);
    }
    return out;
}

///
/// @brief Write the time as local time, "YYYY-MM-DD HH:MM:SS"
///
std::ostream &print_time_point(std::ostream &out, const std::chrono::system_clock::time_point &tp);

///
/// @brief x, or 0 when \f$|x| <\f$ zero
///
real_t clean(real_t x, real_t zero = 5.0e-4);

///
/// @brief An empty line and then the title
///
void print_title(const std::string &title, std::ostream &out);
void print_title(const std::string &title);

///
/// @brief The label and the value, with 3 decimals
///
void print_number(const std::string &label, real_t value, int width = 26);

///
/// @brief The label and true or false
///
void print_flag(const std::string &label, bool value, int width = 26);

///
/// @brief The label and the value in scientific notation with one decimal, for small errors
///
void print_error(const std::string &label, real_t value, int width = 26);

///
/// @brief The label, the value right-aligned with the given decimals, and the unit
///
void print_value(const std::string &label, real_t value, const std::string &unit, int precision = 3,
                 int width = 30);

namespace detail
{
std::string vector_string(const RealColVec3d &v);
void print_line(const std::string &label, const std::string &text, int width);
void write_matrix(const std::string &label, const RealMat3d &R);
} // namespace detail

///
/// @brief A 3-vector, such as a RealColVec3d or a column of a matrix, as "(x, y, z)" with 3
/// decimals
///
template <typename Derived> std::string to_string(const MatExpr<Derived> &v)
{
    return detail::vector_string(v);
}

#ifdef BITSIM_CHRONO
///
/// @brief A chrono::ChVector3d as "(x, y, z)" with 3 decimals
///
std::string to_string(const chrono::ChVector3d &v);
#endif

///
/// @brief The label and the 3-vector as "(x, y, z)", the vector given as to_string() takes it: a
/// RealColVec3d, a column of a matrix or any other 3-vector of Eigen, or, in bitsim built with
/// Chrono, a chrono::ChVector3d
///
template <typename Vector>
void print_vector(const std::string &label, const Vector &v, int width = 26)
{
    detail::print_line(label, to_string(v), width);
}

///
/// @brief The label on a line of its own, then the three rows of the 3 x 3 matrix: a RealMat3d, a
/// product of matrices or any other 3 x 3 matrix of Eigen, chrono::ChMatrix33d included
///
template <typename Derived> void print_matrix(const std::string &label, const MatExpr<Derived> &R)
{
    detail::write_matrix(label, R);
}

#ifdef BITSIM_CHRONO

///
/// @brief The label, the origin of the frame and its three axes, as seen from its parent: the
/// columns of its rotation matrix
///
void print_frame(const std::string &label, const chrono::ChFrame<> &frame, int width = 14);

#endif // BITSIM_CHRONO

} // namespace io
} // namespace utils

///
/// @brief Write "null" for the Null placeholder. It is in namespace bitsim, with Null, so that
/// argument-dependent lookup finds it
///
std::ostream &operator<<(std::ostream &out, const Null &);

} // namespace bitsim

#endif // BITSIM_UTILS_IO_PRINT_UTILS_H
