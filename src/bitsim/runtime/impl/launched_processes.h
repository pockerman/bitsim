#ifndef BITSIM_RUNTIME_IMPL_LAUNCHED_PROCESSES_H
#define BITSIM_RUNTIME_IMPL_LAUNCHED_PROCESSES_H

#include "bitsim/bitsim_types.h"
#include "bitsim/extern/nlohmann/json/json.hpp"
#include "bitsim/runtime/impl/process_channel.h"

#include <boost/noncopyable.hpp>

#include <chrono>
#include <csignal>
#include <functional>
#include <map>
#include <memory>
#include <optional>
#include <string>
#include <vector>

#include <sys/types.h>

namespace bitsim
{
namespace runtime
{
namespace impl
{

///
/// @brief While it exists, Ctrl-C does not end this program: it can be waited for, with poll(), as
/// a descriptor that has something to read
///
class InterruptWatch : private boost::noncopyable
{
  public:
    InterruptWatch();
    ~InterruptWatch();

    int descriptor() const noexcept { return descriptor_; }

    // Take the Ctrl-C that made the descriptor readable
    void take() const;

    // Give a process just started the signals as they were: Ctrl-C is for this program to handle
    void leave_to_parent() const;

  private:
    sigset_t before_;
    int descriptor_;
};

///
/// @brief The processes a StackLauncher started
///
/// @details It listens to them all at once. When one fails, by an "error" it sends or by ending
/// before it sent its last value, the others are told to stop, and what waits throws once they have
/// ended, with the first failure. One that does not end in time is killed. None outlives this
/// object, nor this program.
///
class LaunchedProcesses : private boost::noncopyable
{
  public:
    using TimePoint = std::chrono::steady_clock::time_point;

    ///
    /// @brief What a process does, with its end of the channel; what it returns is its exit code
    ///
    using Body = std::function<int(ProcessChannel &)>;

    ///
    /// @param last The key of the value a process sends last: one that ends without it has failed
    ///
    explicit LaunchedProcesses(std::string last);
    ~LaunchedProcesses();

    ///
    /// @brief Start a process, a copy of this one, that runs the body and ends
    /// @throws std::runtime_error if the operating system starts none
    ///
    void launch(const std::string &name, const Body &body);

    ///
    /// @brief Wait until each has sent a value with the key; the values, in the order of launch().
    /// After a Ctrl-C, that of a process that ended without one is null
    /// @throws std::runtime_error if one failed
    ///
    std::vector<nlohmann::json> gather(const std::string &key);

    ///
    /// @brief Wait until all have ended
    /// @throws as gather()
    ///
    void wait();

    void tell(const nlohmann::json &value);

    ///
    /// @brief Tell them to stop, and kill those that have not ended soon after. It is no failure
    /// then if one has not sent its last value
    ///
    void stop();

    ///
    /// @brief Kill those that have not ended at the time given
    ///
    void set_deadline(TimePoint deadline) { deadline_ = deadline; }

    ///
    /// @brief Whether there was a Ctrl-C, which tells them to stop
    ///
    bool interrupted() const noexcept { return interrupted_; }

  private:
    struct Process
    {
        Process(std::string name, pid_t pid, std::unique_ptr<ProcessChannel> channel);

        std::string name;
        pid_t pid;
        std::unique_ptr<ProcessChannel> channel;
        // what it sent, by key
        std::map<std::string, nlohmann::json> values;
        bool ended{false};
    };

    int run_child_(const std::string &name, ProcessChannel &channel,
                   const Body &body) const noexcept;
    void wait_until_(const std::function<bool(const Process &)> &done);
    void listen_();
    void hear_(Process &process);
    void reap_(Process &process);
    void kill_late_();
    void fail_(const Process &process, const std::string &what);

    std::string last_;
    InterruptWatch interrupt_;
    std::vector<Process> processes_;
    std::optional<TimePoint> deadline_;
    bool interrupted_{false};
    bool stopped_{false};
    // the first failure; empty for none
    std::string failure_;
};

///
/// @brief Check that this program has one thread. fork() copies only the thread that calls it: a
/// lock another one holds would stay locked in the copy
/// @throws std::logic_error if it has more
///
void check_single_threaded();

} // namespace impl
} // namespace runtime
} // namespace bitsim

#endif // BITSIM_RUNTIME_IMPL_LAUNCHED_PROCESSES_H
