#ifndef BITSIM_RUNTIME_IMPL_THREAD_USAGE_H
#define BITSIM_RUNTIME_IMPL_THREAD_USAGE_H

/**
 * \file
 * \brief What the operating system counted for the calling thread.
 */

#include "bitsim/bitsim_types.h"
#include "bitsim/runtime/impl/stack_time.h"

namespace bitsim
{
namespace runtime
{
namespace impl
{

///
/// @brief The time the calling thread has had the CPU since it started
///
Time thread_cpu_time();

///
/// @brief How many times the calling thread left the CPU, to wait or because it was preempted
///
uint_t thread_context_switches();

} // namespace impl
} // namespace runtime
} // namespace bitsim

#endif // BITSIM_RUNTIME_IMPL_THREAD_USAGE_H
