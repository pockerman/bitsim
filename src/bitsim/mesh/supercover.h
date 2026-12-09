#ifndef BITSIM_MESH_SUPERCOVER_H
#define BITSIM_MESH_SUPERCOVER_H

#include "bitsim/bitsim_types.h"
#include "bitsim/mesh/quad_mesh.h"

#include <cstdlib>

namespace bitsim
{
namespace mesh
{

/**
 * @ingroup bitsim_mesh
 * @brief Visit, in order from a to b, every cell of a structured array that the straight line
 * between the centres of cells a and b passes through: its supercover.
 *
 * Each step moves to the next cell across a column or a row. Where the line passes exactly
 * through a corner shared by four cells, it steps diagonally from one cell to the opposite one,
 * and corner is first called with the other two cells that touch that corner, for a caller that
 * must not let the line slip between two of them, such as a line-of-sight test.
 *
 * @param a The first cell, which is visited first
 * @param b The last cell, which is visited last
 * @param visit visit(cell) is called for each cell; return false to stop the walk there
 * @param corner corner(cell_1, cell_2) is called at each corner crossing with the two cells
 * beside it, neither of which is visited; return false to stop the walk there
 * @return true if the walk reached b, false if visit or corner stopped it
 *
 * The cells need not be in the array: the walk is over cell indices only.
 */
template <typename Visit, typename Corner>
bool supercover(const CellIndex &a, const CellIndex &b, Visit &&visit, Corner &&corner)
{
    int_t x = a.col;
    int_t y = a.row;
    const int_t dx = std::abs(b.col - a.col);
    const int_t dy = std::abs(b.row - a.row);
    const int_t x_inc = b.col > a.col ? 1 : -1;
    const int_t y_inc = b.row > a.row ? 1 : -1;
    int_t error = dx - dy;

    for (int_t n = 1 + dx + dy; n > 0; --n)
    {
        if (!visit(CellIndex{x, y}))
        {
            return false;
        }
        if (x == b.col && y == b.row)
        {
            break; // reached the end; do not step past it
        }
        if (error > 0)
        {
            x += x_inc;
            error -= 2 * dy;
        }
        else if (error < 0)
        {
            y += y_inc;
            error += 2 * dx;
        }
        else
        {
            // straight through a corner: the two cells either side of it are not visited
            if (!corner(CellIndex{x + x_inc, y}, CellIndex{x, y + y_inc}))
            {
                return false;
            }
            x += x_inc;
            y += y_inc;
            error += 2 * dx - 2 * dy;
            --n; // this step crossed both a column and a row
        }
    }
    return true;
}

///
/// @ingroup bitsim_mesh
/// @brief supercover() without a corner callback: the walk steps through every corner
///
template <typename Visit> bool supercover(const CellIndex &a, const CellIndex &b, Visit &&visit)
{
    return supercover(a, b, visit, [](const CellIndex &, const CellIndex &) { return true; });
}

} // namespace mesh
} // namespace bitsim

#endif // BITSIM_MESH_SUPERCOVER_H
