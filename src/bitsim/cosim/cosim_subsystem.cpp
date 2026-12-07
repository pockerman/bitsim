#include "bitsim/cosim/cosim_subsystem.h"
#include "bitsim/maths/math_utils.h"

#include <algorithm>
#include <stdexcept>
#include <utility>

namespace bitsim
{
namespace cosim
{

OdeSubsystem::OdeSubsystem(std::vector<real_t> x0, uint_t n_inputs, uint_t n_outputs, rhs_type f,
                           output_type h, uint_t n_substeps)
    : x_(std::move(x0)), saved_(x_), n_inputs_(n_inputs), n_outputs_(n_outputs), f_(std::move(f)),
      h_(std::move(h)), n_substeps_(n_substeps)
{
    if (!f_ || !h_ || n_substeps_ == 0)
    {
        throw std::invalid_argument("OdeSubsystem: needs f, h and at least one substep");
    }
}

std::vector<real_t> OdeSubsystem::outputs(const std::vector<real_t> &inputs) const
{
    auto y = h_(x_, inputs);
    if (y.size() != n_outputs_)
    {
        throw std::runtime_error("OdeSubsystem: h gave the wrong number of outputs");
    }
    return y;
}

void OdeSubsystem::do_step(real_t t, real_t H, const std::vector<real_t> &u_begin,
                           const std::vector<real_t> &u_end)
{
    if (u_begin.size() != n_inputs_ || u_end.size() != n_inputs_)
    {
        throw std::invalid_argument("OdeSubsystem: wrong number of inputs");
    }
    const real_t h = H / static_cast<real_t>(n_substeps_);
    const std::size_t n = x_.size();
    std::vector<real_t> u(n_inputs_), x_of_f(n);

    // the inputs at time s of the macro step
    auto inputs_at = [&](real_t s)
    {
        const real_t a = H > 0.0 ? (s - t) / H : 0.0;
        for (uint_t i = 0; i < n_inputs_; ++i)
        {
            u[i] = u_begin[i] + a * (u_end[i] - u_begin[i]);
        }
        return u;
    };
    // f on a vector that maths::rk4_step can do arithmetic with
    auto f = [&](real_t s, const RealColVec &x)
    {
        std::copy(x.begin(), x.end(), x_of_f.begin());
        const auto dx = f_(s, x_of_f, inputs_at(s));
        RealColVec k(static_cast<index_t>(n));
        std::copy(dx.begin(), dx.end(), k.begin());
        return k;
    };

    RealColVec x(static_cast<index_t>(n));
    std::copy(x_.begin(), x_.end(), x.begin());
    for (uint_t s = 0; s < n_substeps_; ++s)
    {
        x = maths::rk4_step(f, t + s * h, x, h);
    }
    std::copy(x.begin(), x.end(), x_.begin());
}

} // namespace cosim
} // namespace bitsim
