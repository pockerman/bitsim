#ifndef BITSIM_RUNTIME_IMPL_MERGED_REPORT_H
#define BITSIM_RUNTIME_IMPL_MERGED_REPORT_H

#include "bitsim/runtime/stack_report.h"

#include <string>
#include <vector>

namespace bitsim
{
namespace runtime
{
namespace impl
{

///
/// @brief One report of a stack, from those of its processes, whose times are of one clock
///
/// @details The trace is in the order things happened. What the processes counted on the same core
/// or topic is added up, with the values of each process after those of the one before. The chains
/// are left to chain_stats().
///
/// @param reports A report of each process
/// @param tasks The names of the stack's tasks, in the order the report is to have them
///
StackReport merged_report(const std::vector<StackReport> &reports,
                          const std::vector<std::string> &tasks);

} // namespace impl
} // namespace runtime
} // namespace bitsim

#endif // BITSIM_RUNTIME_IMPL_MERGED_REPORT_H
