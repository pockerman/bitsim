// Steady heat conduction in a plate, solved with finite elements. A chip on an aluminium plate
// dissipates 5 W; two edges of the plate are held at 25 C by heat sinks and the other two are
// insulated. The temperature satisfies -div(k grad T) = f, with f the heat the chip puts into the
// plate. The example solves it on uniform meshes and on meshes refined only around the chip, and
// compares how many unknowns each needs to get the chip's temperature right.
//
// Usage: heat_conduction

#include "bitsim/bitsim_types.h"
#include "bitsim/fem/fe_function.h"
#include "bitsim/fem/poisson.h"
#include "bitsim/mesh/node_field.h"
#include "bitsim/mesh/quad_mesh.h"
#include "bitsim/utils/io/print_utils.h"

#include <algorithm>
#include <cmath>
#include <iomanip>
#include <iostream>
#include <sstream>
#include <string>
#include <vector>

namespace heat_conduction
{

using bitsim::real_t;
using bitsim::uint_t;
using bitsim::mesh::NodeField;
using bitsim::mesh::Point;
using bitsim::mesh::QuadMesh;
using bitsim::mesh::Side;

const real_t PI = 3.14159265358979323846;
const real_t SIZE = 0.2;        // the side of the square plate [m]
const real_t CONDUCTANCE = 0.4; // the conductivity of aluminium, 200 W/(m K), times 2 mm [W/K]
const real_t SINK = 25.0;       // the temperature of the heat sinks [C]
const real_t POWER = 5.0;       // the heat the chip dissipates [W]
const real_t SIGMA = 0.004;     // the size of the chip: the spread of its heat [m]
const Point CHIP{0.07, 0.1};    // where it is [m]

// The heat the chip puts into the plate [W/m^2]: a Gaussian with a total of POWER
real_t source(const Point &p)
{
    const real_t r2 = (p[0] - CHIP[0]) * (p[0] - CHIP[0]) + (p[1] - CHIP[1]) * (p[1] - CHIP[1]);
    return POWER / (2.0 * PI * SIGMA * SIGMA) * std::exp(-r2 / (2.0 * SIGMA * SIGMA));
}

NodeField<real_t> solve(const QuadMesh &mesh)
{
    bitsim::fem::PoissonProblem problem(mesh);
    problem.set_conductivity([](const Point &) { return CONDUCTANCE; });
    problem.set_source(source);
    problem.set_quadrature_order(3);
    // the heat sinks on the left and right; the top and bottom are insulated, the default
    problem.set_dirichlet(Side::X_MIN, [](const Point &) { return SINK; });
    problem.set_dirichlet(Side::X_MAX, [](const Point &) { return SINK; });
    return problem.solve();
}

// A mesh graded towards the chip: from 8 x 8 elements, an element is split while it is wider
// than grading times its distance from the chip plus SIGMA, so the elements are small at the
// chip and grow in proportion to the distance from it
QuadMesh graded_towards_chip(real_t grading)
{
    QuadMesh mesh = QuadMesh::rectangle(8, 8, SIZE / 8, SIZE / 8);
    for (;;)
    {
        std::vector<uint_t> split;
        for (uint_t e = 0; e < mesh.n_elements(); ++e)
        {
            const auto b = mesh.bounds(e);
            const real_t dx = std::max({b[0][0] - CHIP[0], 0.0, CHIP[0] - b[1][0]});
            const real_t dy = std::max({b[0][1] - CHIP[1], 0.0, CHIP[1] - b[1][1]});
            if (b[1][0] - b[0][0] > grading * (std::hypot(dx, dy) + SIGMA))
            {
                split.push_back(e);
            }
        }
        if (split.empty())
        {
            return mesh;
        }
        mesh.refine(split);
    }
}

uint_t n_unknowns(const QuadMesh &mesh)
{
    // the nodes that are neither hanging nor on a heat sink
    uint_t on_sinks = 0;
    for (uint_t n = 0; n < mesh.n_nodes(); ++n)
    {
        const Point &p = mesh.node(n);
        on_sinks += (p[0] == 0.0 || p[0] == SIZE) ? 1 : 0;
    }
    return mesh.n_nodes() - static_cast<uint_t>(mesh.hanging_nodes().size()) - on_sinks;
}

void report(const std::string &name, const QuadMesh &mesh, real_t reference)
{
    const NodeField<real_t> t = solve(mesh);
    const real_t peak = bitsim::fem::evaluate(mesh, t, CHIP);
    std::cout << "  " << std::left << std::setw(24) << name << std::right << std::setw(8)
              << n_unknowns(mesh) << std::fixed << std::setprecision(3) << std::setw(11) << peak
              << std::setw(11) << peak - reference << "\n";
}

// The plate from above, a character 5 mm wide and 10 mm high: the temperature rise over the
// sinks, in whole degrees, 9 for 9 or more
void draw(const QuadMesh &mesh, const NodeField<real_t> &t)
{
    const int cols = 40;
    const int rows = 20;
    for (int r = rows - 1; r >= 0; --r)
    {
        std::cout << "  |";
        for (int c = 0; c < cols; ++c)
        {
            const Point p{(c + 0.5) * SIZE / cols, (r + 0.5) * SIZE / rows};
            const real_t rise = bitsim::fem::evaluate(mesh, t, p) - SINK;
            const int digit = static_cast<int>(std::min(std::floor(rise), 9.0));
            std::cout << static_cast<char>('0' + std::max(digit, 0));
        }
        std::cout << "|\n";
    }
}

void run()
{
    // the reference: a uniform mesh far finer than the others, 256 x 256
    const QuadMesh fine = QuadMesh::rectangle(256, 256, SIZE / 256, SIZE / 256);
    const NodeField<real_t> t_fine = solve(fine);
    const real_t reference = bitsim::fem::evaluate(fine, t_fine, CHIP);

    bitsim::utils::io::print_title("1. The temperature of the plate");
    std::cout << "  20 x 20 cm, the sinks on the left and right at " << SINK << " C, the chip of "
              << POWER << " W at (" << CHIP[0] << ", " << CHIP[1] << ") m\n";
    std::cout << "  the rise over the sinks, in degrees:\n\n";
    draw(fine, t_fine);
    std::cout << std::fixed << std::setprecision(3) << "\n  the chip reaches " << reference
              << " C on the 256 x 256 reference mesh, " << n_unknowns(fine) << " unknowns\n";

    bitsim::utils::io::print_title("2. Uniform meshes");
    std::cout << "  mesh                    unknowns  chip [C]  error [C]\n";
    for (const uint_t n : {16u, 32u, 64u, 128u})
    {
        const std::string name = std::to_string(n) + " x " + std::to_string(n);
        report(name, QuadMesh::rectangle(n, n, SIZE / n, SIZE / n), reference);
    }

    bitsim::utils::io::print_title("3. Meshes graded towards the chip");
    std::cout << "  grading                 unknowns  chip [C]  error [C]\n";
    for (const real_t grading : {1.0, 0.5, 0.25, 0.125})
    {
        const QuadMesh mesh = graded_towards_chip(grading);
        std::ostringstream name;
        name << std::fixed << std::setprecision(3) << grading << ", " << mesh.max_level()
             << " levels";
        report(name.str(), mesh, reference);
    }
}

} // namespace heat_conduction

int main()
{
    heat_conduction::run();
    return 0;
}
