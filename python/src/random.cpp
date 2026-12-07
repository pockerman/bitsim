// bitsim.random: the C++ standard library's random generators, so that a Python example draws
// the numbers its C++ version draws
#include "common.h"

#include <cstdint>
#include <random>

namespace bitsim::python
{

void bind_random(py::module_ m)
{
    py::class_<std::mt19937>(m, "MT19937",
                             "std::mt19937: the 32-bit Mersenne Twister, as the C++ examples seed "
                             "it. Calling it gives the next number")
        .def(py::init<std::uint32_t>(), py::arg("seed") = 5489u)
        .def("__call__", [](std::mt19937 &g) { return g(); })
        .def(
            "seed", [](std::mt19937 &g, std::uint32_t seed) { g.seed(seed); }, py::arg("seed"))
        .def(
            "discard", [](std::mt19937 &g, unsigned long long n) { g.discard(n); }, py::arg("n"));

    using Normal = std::normal_distribution<real_t>;
    py::class_<Normal>(m, "NormalDistribution",
                       "std::normal_distribution<double>: called with an MT19937, it gives the "
                       "next number, as d(rng) does in C++. Like the C++ one it makes numbers in "
                       "pairs and keeps the second for the next call, so a distribution made "
                       "afresh gives other numbers than one used again")
        .def(py::init<real_t, real_t>(), py::arg("mean") = 0.0, py::arg("stddev") = 1.0)
        .def(
            "__call__", [](Normal &d, std::mt19937 &g) { return d(g); }, py::arg("rng"))
        .def("reset", &Normal::reset, "Forget the number kept for the next call")
        .def_property_readonly("mean", &Normal::mean)
        .def_property_readonly("stddev", &Normal::stddev);

    using Uniform = std::uniform_real_distribution<real_t>;
    py::class_<Uniform>(m, "UniformRealDistribution",
                        "std::uniform_real_distribution<double>: called with an MT19937, a number "
                        "in [a, b)")
        .def(py::init<real_t, real_t>(), py::arg("a") = 0.0, py::arg("b") = 1.0)
        .def(
            "__call__", [](Uniform &d, std::mt19937 &g) { return d(g); }, py::arg("rng"));
}

} // namespace bitsim::python
