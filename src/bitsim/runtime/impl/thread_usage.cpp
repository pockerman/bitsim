#include "bitsim/runtime/impl/thread_usage.h"

#include <ctime>
#include <sys/resource.h>

namespace bitsim
{
namespace runtime
{
namespace impl
{

namespace
{

constexpr Time NANOSECONDS_PER_SECOND = 1000000000;

} // namespace

Time thread_cpu_time()
{
    timespec time{};
    clock_gettime(CLOCK_THREAD_CPUTIME_ID, &time);
    return static_cast<Time>(time.tv_sec) * NANOSECONDS_PER_SECOND + time.tv_nsec;
}

uint_t thread_context_switches()
{
    rusage usage{};
    getrusage(RUSAGE_THREAD, &usage);
    return static_cast<uint_t>(usage.ru_nvcsw + usage.ru_nivcsw);
}

} // namespace impl
} // namespace runtime
} // namespace bitsim
