#include "bitsim/runtime/impl/launched_processes.h"
#include "bitsim/runtime/impl/thread_scheduling.h"

#include <algorithm>
#include <cerrno>
#include <cstdio>
#include <cstring>
#include <filesystem>
#include <iostream>
#include <iterator>
#include <stdexcept>
#include <system_error>
#include <thread>
#include <utility>

#include <poll.h>
#include <sys/prctl.h>
#include <sys/signalfd.h>
#include <sys/wait.h>
#include <unistd.h>

namespace bitsim
{
namespace runtime
{
namespace impl
{

namespace
{

// How long the processes have to end, once told to
constexpr auto STOP_TIMEOUT = std::chrono::seconds(5);

// Linux lists a thread for a moment after it was joined: how long to look again, and how often
constexpr auto THREADS_TIMEOUT = std::chrono::milliseconds(200);
constexpr auto THREADS_INTERVAL = std::chrono::milliseconds(1);

uint_t n_threads()
{
    return static_cast<uint_t>(std::distance(std::filesystem::directory_iterator("/proc/self/task"),
                                             std::filesystem::directory_iterator()));
}

[[noreturn]] void fail_system(const std::string &what)
{
    throw std::runtime_error("StackLauncher: " + what + ": " +
                             std::generic_category().message(errno));
}

// Otherwise what waits in the buffers is written by the copy of the program too
void flush_output()
{
    std::cout.flush();
    std::cerr.flush();
    std::clog.flush();
    std::fflush(nullptr);
}

// How a process ended, from what waitpid() says; nothing if all went well
std::string bad_end(int status)
{
    if (WIFSIGNALED(status))
    {
        return "was ended by signal " + std::to_string(WTERMSIG(status)) + ", " +
               strsignal(WTERMSIG(status));
    }
    if (WIFEXITED(status) && WEXITSTATUS(status) != 0)
    {
        return "ended with exit code " + std::to_string(WEXITSTATUS(status));
    }
    return {};
}

} // namespace

void check_single_threaded()
{
    const auto until = std::chrono::steady_clock::now() + THREADS_TIMEOUT;
    while (n_threads() > 1)
    {
        if (std::chrono::steady_clock::now() > until)
        {
            throw std::logic_error("StackLauncher: the program has other threads, and the "
                                   "processes are copies of it that would lack them: launch the "
                                   "stack before anything that starts threads, such as an MQTT "
                                   "client or a simulation whose matrix products use OpenMP, and "
                                   "make the robot in the function that makes a "
                                   "process's context");
        }
        std::this_thread::sleep_for(THREADS_INTERVAL);
    }
}

InterruptWatch::InterruptWatch()
{
    sigset_t interrupt;
    sigemptyset(&interrupt);
    sigaddset(&interrupt, SIGINT);
    descriptor_ = signalfd(-1, &interrupt, SFD_CLOEXEC | SFD_NONBLOCK);
    if (descriptor_ < 0)
    {
        fail_system("cannot watch for Ctrl-C");
    }
    pthread_sigmask(SIG_BLOCK, &interrupt, &before_);
}

InterruptWatch::~InterruptWatch()
{
    // One that came too late to be waited for has nothing left to stop
    take();
    pthread_sigmask(SIG_SETMASK, &before_, nullptr);
    close(descriptor_);
}

void InterruptWatch::take() const
{
    signalfd_siginfo signal{};
    while (read(descriptor_, &signal, sizeof(signal)) > 0)
    {
    }
}

void InterruptWatch::leave_to_parent() const
{
    // The terminal sends it to every process of the program
    std::signal(SIGINT, SIG_IGN);
    pthread_sigmask(SIG_SETMASK, &before_, nullptr);
}

LaunchedProcesses::Process::Process(std::string name, pid_t pid,
                                    std::unique_ptr<ProcessChannel> channel)
    : name(std::move(name)), pid(pid), channel(std::move(channel))
{
}

LaunchedProcesses::LaunchedProcesses(std::string last) : last_(std::move(last)) {}

LaunchedProcesses::~LaunchedProcesses()
{
    for (const auto &process : processes_)
    {
        if (!process.ended)
        {
            kill(process.pid, SIGKILL);
            waitpid(process.pid, nullptr, 0);
        }
    }
}

void LaunchedProcesses::launch(const std::string &name, const Body &body)
{
    auto [ours, theirs] = ProcessChannel::make();
    const pid_t launcher = getpid();
    flush_output();
    const pid_t pid = fork();
    if (pid < 0)
    {
        fail_system("cannot start process " + name);
    }
    if (pid == 0)
    {
        // It ends with the launcher, even one that is killed; and if that ended already, now
        prctl(PR_SET_PDEATHSIG, SIGKILL);
        if (getppid() != launcher)
        {
            _exit(EXIT_FAILURE);
        }
        // The launcher's ends of the channels: open here too, they would hide that it closed them
        ours.reset();
        for (auto &process : processes_)
        {
            process.channel.reset();
        }
        const int code = run_child_(name, *theirs, body);
        flush_output();
        // Without destroying what the launcher's program has, which is not the process's
        _exit(code);
    }
    processes_.emplace_back(name, pid, std::move(ours));
}

// What escapes it ends the process: it must not go on as the launcher
int LaunchedProcesses::run_child_(const std::string &name, ProcessChannel &channel,
                                  const Body &body) const noexcept
{
    interrupt_.leave_to_parent();
    name_thread(name);
    return body(channel);
}

std::vector<nlohmann::json> LaunchedProcesses::gather(const std::string &key)
{
    wait_until_([&](const Process &process) { return process.values.count(key) > 0; });
    std::vector<nlohmann::json> values;
    for (const auto &process : processes_)
    {
        const auto found = process.values.find(key);
        values.push_back(found == process.values.end() ? nlohmann::json() : found->second);
    }
    return values;
}

void LaunchedProcesses::wait()
{
    wait_until_([](const Process &) { return false; });
}

void LaunchedProcesses::tell(const nlohmann::json &value)
{
    for (const auto &process : processes_)
    {
        if (!process.ended)
        {
            // One that is gone is noticed when it is listened to
            process.channel->send(value);
        }
    }
}

void LaunchedProcesses::stop()
{
    stopped_ = true;
    tell({{"stop", true}});
    set_deadline(std::chrono::steady_clock::now() + STOP_TIMEOUT);
}

// Listen until each process is done, or has ended; all have ended when one failed
void LaunchedProcesses::wait_until_(const std::function<bool(const Process &)> &done)
{
    const auto waits_for = [&](const Process &process)
    { return !process.ended && (!failure_.empty() || !done(process)); };
    while (std::any_of(processes_.begin(), processes_.end(), waits_for))
    {
        listen_();
    }
    if (!failure_.empty())
    {
        throw std::runtime_error("StackLauncher: " + failure_);
    }
}

// Wait for the next thing to happen, and deal with it
void LaunchedProcesses::listen_()
{
    std::vector<pollfd> waiting{{interrupt_.descriptor(), POLLIN, 0}};
    for (const auto &process : processes_)
    {
        // poll() passes over a negative descriptor
        waiting.push_back({process.ended ? -1 : process.channel->descriptor(), POLLIN, 0});
    }
    int timeout = -1;
    if (deadline_)
    {
        const auto left = std::chrono::ceil<std::chrono::milliseconds>(
            *deadline_ - std::chrono::steady_clock::now());
        timeout = static_cast<int>(std::max<std::int64_t>(left.count(), 0));
    }
    const int n_ready = poll(waiting.data(), waiting.size(), timeout);
    if (n_ready < 0 && errno != EINTR)
    {
        fail_system("cannot listen to the processes");
    }
    if (n_ready == 0)
    {
        kill_late_();
    }
    if (n_ready <= 0)
    {
        return;
    }
    if (waiting.front().revents != 0)
    {
        interrupt_.take();
        interrupted_ = true;
        stop();
    }
    for (uint_t i = 0; i < processes_.size(); ++i)
    {
        if (waiting[i + 1].revents != 0)
        {
            hear_(processes_[i]);
        }
    }
}

// Take what a process sent, or its end
void LaunchedProcesses::hear_(Process &process)
{
    const auto message = process.channel->receive();
    if (!message)
    {
        reap_(process);
        return;
    }
    for (const auto &item : message->items())
    {
        process.values[item.key()] = item.value();
    }
    if (message->contains("error"))
    {
        fail_(process, message->at("error").get<std::string>());
    }
}

void LaunchedProcesses::reap_(Process &process)
{
    int status = 0;
    waitpid(process.pid, &status, 0);
    process.ended = true;
    const auto how = bad_end(status);
    if (!how.empty())
    {
        fail_(process, how);
    }
    else if (process.values.count(last_) == 0 && !stopped_)
    {
        fail_(process, "ended before the run did");
    }
}

// The deadline has passed
void LaunchedProcesses::kill_late_()
{
    for (auto &process : processes_)
    {
        if (!process.ended)
        {
            fail_(process, "did not end when it was to, and was killed");
            kill(process.pid, SIGKILL);
            reap_(process);
        }
    }
}

void LaunchedProcesses::fail_(const Process &process, const std::string &what)
{
    if (failure_.empty())
    {
        failure_ = "process " + process.name + ": " + what;
        stop();
    }
}

} // namespace impl
} // namespace runtime
} // namespace bitsim
