// Tests of the transports between processes, the same for each: Unix sockets, and MQTT where a
// broker answers, at BITSIM_TEST_BROKER or this computer's.

#include "bitsim/bitsim_types.h"
#include "bitsim/distributed/message_transport_registry.h"
#include "bitsim/distributed/unix_socket_transport.h"

#include <gtest/gtest.h>

#include <chrono>
#include <cstdlib>
#include <filesystem>
#include <memory>
#include <optional>
#include <stdexcept>
#include <string>

#include <sys/wait.h>
#include <unistd.h>

namespace
{

using bitsim::uint_t;
using bitsim::distributed::InProcessBus;
using bitsim::distributed::Transport;
using bitsim::distributed::MessageTransportRegistry;
using bitsim::distributed::UnixSocketTransport;
using json = nlohmann::json;

// Long enough for a busy computer; a test that passes does not wait for it
const auto PATIENCE = std::chrono::milliseconds(5000);
const auto SHORT = std::chrono::milliseconds(50);

std::string broker()
{
    const char *given = std::getenv("BITSIM_TEST_BROKER");
    return given != nullptr ? given : "tcp://localhost:1883";
}

// Why there is no broker to test with, or nothing: asked once, as connecting takes a second
const std::string &no_broker()
{
    static const std::string reason = []() -> std::string
    {
        try
        {
            MessageTransportRegistry::create({{"type", "mqtt"}, {"broker", broker()}}, "bitsim-test");
        }
        catch (const std::runtime_error &error)
        {
            return error.what();
        }
        return {};
    }();
    return reason;
}

// A world of this test and process alone
std::string new_world()
{
    static uint_t n_made = 0;
    return "bitsim-test-" + std::to_string(getpid()) + "-" + std::to_string(n_made++);
}

class TestTransports : public ::testing::TestWithParam<std::string>
{
  protected:
    void SetUp() override;
    std::unique_ptr<Transport> join() const { return MessageTransportRegistry::create(transport_, world_); }

    json transport_;
    std::string world_{new_world()};
};

void TestTransports::SetUp()
{
    transport_["type"] = GetParam();
    if (GetParam() != "mqtt")
    {
        return;
    }
    transport_["broker"] = broker();
    if (!no_broker().empty())
    {
        GTEST_SKIP() << no_broker();
    }
}

// The next message another participant sent: MQTT gives back a participant's own
std::optional<std::string> next(Transport &transport, const std::string &own = {})
{
    auto bytes = transport.receive(PATIENCE);
    while (bytes && !own.empty() && *bytes == own)
    {
        bytes = transport.receive(PATIENCE);
    }
    return bytes;
}

} // namespace

TEST_P(TestTransports, EveryOtherParticipantReceives)
{
    const auto a = join();
    const auto b = join();
    const auto c = join();
    // Bytes, zeros and all
    const std::string bytes("\x00\x01\xff text \x00", 10);
    a->publish(bytes);
    EXPECT_EQ(next(*b), bytes);
    EXPECT_EQ(next(*c), bytes);
    b->publish("answer");
    EXPECT_EQ(next(*a, bytes), "answer");
}

TEST_P(TestTransports, MessagesArriveInOrder)
{
    const auto a = join();
    const auto b = join();
    for (uint_t i = 0; i < 100; ++i)
    {
        a->publish(std::to_string(i));
    }
    for (uint_t i = 0; i < 100; ++i)
    {
        ASSERT_EQ(next(*b), std::to_string(i));
    }
}

TEST_P(TestTransports, WorldsDoNotMeet)
{
    const auto a = join();
    const auto other = MessageTransportRegistry::create(transport_, new_world());
    a->publish("hello");
    EXPECT_FALSE(other->receive(SHORT));
}

TEST_P(TestTransports, ALargeMessage)
{
    const auto a = join();
    const auto b = join();
    const std::string bytes(100000, 'x');
    a->publish(bytes);
    EXPECT_EQ(next(*b), bytes);
}

INSTANTIATE_TEST_SUITE_P(Types, TestTransports, ::testing::Values("unix_socket", "mqtt"),
                         [](const auto &info) { return info.param; });

TEST(TestUnixSocketTransport, ReceiveWaitsForItsTimeout)
{
    UnixSocketTransport alone(new_world());
    const auto start = std::chrono::steady_clock::now();
    EXPECT_FALSE(alone.receive(SHORT));
    EXPECT_GE(std::chrono::steady_clock::now() - start, SHORT);
}

// One that does not read fills its own queue: publishing does not wait, and the others miss nothing
TEST(TestUnixSocketTransport, AFullQueueLosesOnlyItsOwn)
{
    const auto world = new_world();
    UnixSocketTransport sender(world);
    UnixSocketTransport silent(world);
    UnixSocketTransport reader(world);
    for (uint_t i = 0; i < 5000; ++i)
    {
        sender.publish(std::to_string(i));
        ASSERT_EQ(reader.receive(PATIENCE), std::to_string(i));
    }
    uint_t n_kept = 0;
    while (silent.receive(std::chrono::milliseconds(0)))
    {
        ++n_kept;
    }
    EXPECT_GT(n_kept, 0u);
    EXPECT_LT(n_kept, 5000u);
}

// A process that dies leaves its socket behind: publishing goes on, and removes it
TEST(TestUnixSocketTransport, AProcessThatDied)
{
    const auto world = new_world();
    const auto directory = UnixSocketTransport::directory(world);
    const auto n_sockets = [&]
    {
        return std::distance(std::filesystem::directory_iterator(directory),
                             std::filesystem::directory_iterator());
    };
    {
        UnixSocketTransport here(world);
        const auto child = fork();
        if (child == 0)
        {
            const auto *left = new UnixSocketTransport(world);
            _exit(left != nullptr ? 0 : 1);
        }
        int status = 0;
        ASSERT_EQ(waitpid(child, &status, 0), child);
        ASSERT_EQ(status, 0);
        EXPECT_EQ(n_sockets(), 2);
        here.publish("anyone?");
        EXPECT_EQ(n_sockets(), 1);
    }
    // The last to leave cleans up
    EXPECT_FALSE(std::filesystem::exists(directory));
}

TEST(TestUnixSocketTransport, ChecksTheWorldsName)
{
    EXPECT_THROW(UnixSocketTransport(""), std::invalid_argument);
    EXPECT_THROW(UnixSocketTransport(".."), std::invalid_argument);
    EXPECT_THROW(UnixSocketTransport("a/b"), std::invalid_argument);
    EXPECT_THROW(UnixSocketTransport(std::string(200, 'x')), std::invalid_argument);
}

TEST(TestMessageTransportRegistry, ChecksTheDescription)
{
    EXPECT_NO_THROW(MessageTransportRegistry::check({{"type", "mqtt"}, {"broker", "tcp://robot:1883"}}));
    EXPECT_NO_THROW(MessageTransportRegistry::check({{"type", "unix_socket"}}));
    EXPECT_THROW(MessageTransportRegistry::check("mqtt"), std::invalid_argument);
    EXPECT_THROW(MessageTransportRegistry::check({{"broker", "tcp://robot:1883"}}), std::invalid_argument);
    EXPECT_THROW(MessageTransportRegistry::check({{"type", "pigeon"}}), std::invalid_argument);
    EXPECT_THROW(MessageTransportRegistry::check({{"type", "mqtt"}, {"brocker", "x"}}),
                 std::invalid_argument);
    EXPECT_THROW(MessageTransportRegistry::check({{"type", "unix_socket"}, {"broker", "x"}}),
                 std::invalid_argument);
    EXPECT_THROW(MessageTransportRegistry::create({{"type", "mqtt"}, {"broker", 1883}}, "world"),
                 std::invalid_argument);
}

// No broker at port 1, or no MQTT in this build: said, and not replaced by a socket
TEST(TestMessageTransportRegistry, NoBroker)
{
    try
    {
        MessageTransportRegistry::create({{"type", "mqtt"}, {"broker", "tcp://localhost:1"}}, new_world());
        FAIL() << "it connected";
    }
    catch (const std::runtime_error &error)
    {
        EXPECT_NE(std::string(error.what()).find("tcp://localhost:1"), std::string::npos);
    }
}

TEST(TestMessageTransportRegistry, ClientsRegisterTheirOwn)
{
    InProcessBus bus;
    MessageTransportRegistry::register_type(
        "test_bus", {[&](const json &, const std::string &) { return bus.connect(); }, {}});
    EXPECT_TRUE(MessageTransportRegistry::is_registered("test_bus"));
    const auto a = MessageTransportRegistry::create({{"type", "test_bus"}}, "world");
    const auto b = MessageTransportRegistry::create({{"type", "test_bus"}}, "world");
    a->publish("hello");
    EXPECT_EQ(b->receive(PATIENCE), "hello");
    EXPECT_THROW(MessageTransportRegistry::register_type("", {}), std::invalid_argument);
    EXPECT_THROW(MessageTransportRegistry::register_type("no_builder", {}), std::invalid_argument);
}
