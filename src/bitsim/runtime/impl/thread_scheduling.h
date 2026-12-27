#ifndef BITSIM_RUNTIME_IMPL_THREAD_SCHEDULING_H
#define BITSIM_RUNTIME_IMPL_THREAD_SCHEDULING_H

/**
 * \file
 * \brief Giving the threads of this program the scheduling a stack describes.
 */

#include "bitsim/bitsim_types.h"
#include "bitsim/runtime/impl/stack_scheduling.h"
#include "bitsim/runtime/process_config.h"

#include <string>
#include <vector>

namespace bitsim
{
namespace runtime
{
namespace impl
{

///
/// @brief How the operating system is to schedule a thread
///
struct ThreadScheduling
{
    // the scheduling of a stack's thread, whose core must have a CPU
    ThreadScheduling(const Thread &thread, const Process &process, const Core &core);

    // the process of the stack the thread is of, for the errors
    std::string process;
    uint_t cpu;
    SchedulingPolicy policy;
    // for a real-time policy
    int_t priority;
    // for NORMAL
    int_t nice;
};

///
/// @brief The scheduling of each of a stack's threads
/// @throws std::invalid_argument for a core with a process and no CPU, two such cores with the same
/// CPU, or a CPU this program may not run on
///
std::vector<ThreadScheduling> read_scheduling(const std::vector<Thread> &threads,
                                              const std::vector<Process> &processes,
                                              const std::vector<Core> &cores);

///
/// @brief Schedule the calling thread so
/// @throws std::runtime_error if the operating system does not allow it, saying what it needs
///
void apply_scheduling(const ThreadScheduling &scheduling);

///
/// @brief Check that the operating system allows every scheduling, by applying each to a thread
/// that then ends
/// @throws as apply_scheduling()
///
void check_scheduling_allowed(const std::vector<ThreadScheduling> &schedulings);

///
/// @brief Name the calling thread, as top -H and a debugger show it: the first 15 characters
///
void name_thread(const std::string &name);

} // namespace impl
} // namespace runtime
} // namespace bitsim

#endif // BITSIM_RUNTIME_IMPL_THREAD_SCHEDULING_H
