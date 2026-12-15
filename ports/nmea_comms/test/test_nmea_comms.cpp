// The tests of the nmea_comms nodes. The three socket tests are the upstream tests of
// test/test_socket_node.cpp, with the same values and the same expected results. The other tests
// are new: they replay test/data/sample.nmea into each node, and check the transmit path.
//
// Each node runs as its own process with its TOML file, on the bus of this test's domain (ctest
// gives every test a domain of its own). The test process joins the bus as a node of its own.

#include <hypha/hypha.h>
#include <hypha/testing/bus.h>
#include <nmea_msgs/Sentence.h>

#include <gtest/gtest.h>

#include <arpa/inet.h>
#include <fcntl.h>
#include <netinet/in.h>
#include <poll.h>
#include <signal.h>
#include <spawn.h>
#include <stdlib.h>
#include <sys/socket.h>
#include <sys/time.h>
#include <sys/wait.h>
#include <unistd.h>

#include <chrono>
#include <cstdio>
#include <cstring>
#include <fstream>
#include <memory>
#include <sstream>
#include <string>
#include <thread>
#include <vector>

extern char** environ;

namespace {

using Sentence = nmea_msgs::Sentence;

// socket_node's port in config/nmea_socket_node.toml.
constexpr int kSocketPort = 29500;

/// The sentences a test node has received on /nmea_sentence, in arrival order.
class SentenceLog
{
  public:
    void onSentence(const nmea_msgs::SentenceConstPtr& message)
    {
        this->sentences.push_back(message->sentence);
    }

    std::vector<std::string> sentences;
};

/// A node of this port, started as a process with its TOML file. stop() sends SIGINT, which ends
/// the run as Ctrl-C does.
class NodeProcess
{
  public:
    NodeProcess(const char* program, const std::string& config)
    {
        // The node gets the default SIGINT disposition, whatever the test inherited.
        posix_spawnattr_t attributes;
        posix_spawnattr_init(&attributes);
        sigset_t interrupt;
        sigemptyset(&interrupt);
        sigaddset(&interrupt, SIGINT);
        posix_spawnattr_setsigdefault(&attributes, &interrupt);
        posix_spawnattr_setflags(&attributes, POSIX_SPAWN_SETSIGDEF);
        char* argv[] = {const_cast<char*>(program), const_cast<char*>(config.c_str()), nullptr};
        this->running = posix_spawn(&this->pid, program, nullptr, &attributes, argv, environ) == 0;
        posix_spawnattr_destroy(&attributes);
    }

    ~NodeProcess()
    {
        this->stop();
    }

    /// @return The exit status of the node, or -1 when it did not exit by itself.
    int stop()
    {
        if (!this->running) {
            return -1;
        }
        kill(this->pid, SIGINT);
        for (int waited = 0; waited < 100; ++waited) {
            int status = 0;
            if (waitpid(this->pid, &status, WNOHANG) == this->pid) {
                this->running = false;
                return WIFEXITED(status) ? WEXITSTATUS(status) : -1;
            }
            std::this_thread::sleep_for(std::chrono::milliseconds(100));
        }
        kill(this->pid, SIGKILL);
        waitpid(this->pid, nullptr, 0);
        this->running = false;
        return -1;
    }

  private:
    pid_t pid = 0;
    bool  running = false;
};

/// The contents of test/data/sample.nmea.
std::string sample_text()
{
    std::ifstream file(std::string(NMEA_COMMS_TEST_DIR) + "/data/sample.nmea", std::ios::binary);
    std::stringstream contents;
    contents << file.rdbuf();
    return contents.str();
}

/// The lines of test/data/sample.nmea, without their line ends.
std::vector<std::string> sample_lines()
{
    const std::string text = sample_text();
    std::vector<std::string> lines;
    std::size_t             start = 0;
    while (start < text.size()) {
        const std::size_t end = text.find("\r\n", start);
        lines.push_back(text.substr(start, end - start));
        start = end + 2;
    }
    return lines;
}

/// Writes every byte of @p data to @p fd.
void write_all(int fd, const std::string& data)
{
    std::size_t written = 0;
    while (written < data.size()) {
        const ssize_t count = write(fd, data.data() + written, data.size() - written);
        if (count <= 0) {
            return;
        }
        written += static_cast<std::size_t>(count);
    }
}

class PortTest : public ::testing::Test
{
  protected:
    void SetUp() override
    {
        this->bus = std::make_unique<hypha::testing::Bus>("nmea_comms_test");
        this->received = this->bus->subscribe<Sentence>(
            hypha::Topic{"/nmea_sentence"}, hypha::bind<&SentenceLog::onSentence>(this->log)
        );
        this->published = this->bus->advertise<Sentence>(hypha::Topic{"/nmea_sentence_out"});
    }

    /// Runs the test's bus for @p seconds, so that the sentences of the node arrive.
    void pump(double seconds)
    {
        const hypha::RunResult result = this->bus->runFor(hypha::Duration::fromSeconds(seconds));
        EXPECT_TRUE(result.ok());
    }

    /// Publishes @p text on /nmea_sentence_out.
    void publish_sentence(const std::string& text)
    {
        Sentence message;
        message.sentence = text;
        EXPECT_TRUE(this->published.publish(message));
    }

    // Declared in the order of their use: each endpoint is destroyed before the node it belongs to.
    SentenceLog                  log;
    std::unique_ptr<hypha::testing::Bus> bus;
    hypha::testing::Subscriber<Sentence>  received;
    hypha::testing::Publisher<Sentence>   published;
};

class NMEASocketTest : public PortTest
{
  protected:
    void SetUp() override
    {
        PortTest::SetUp();
        this->node = std::make_unique<NodeProcess>(
            NMEA_SOCKET_NODE, std::string(NMEA_COMMS_CONFIG_DIR) + "/nmea_socket_node.toml"
        );
    }

    void TearDown() override
    {
        EXPECT_EQ(0, this->node->stop());
    }

    /// Connects a client to socket_node, which may still be starting up.
    int connect_client()
    {
        for (int attempt = 0; attempt < 100; ++attempt) {
            const int fd = socket(AF_INET, SOCK_STREAM, 0);
            struct sockaddr_in address;
            std::memset(&address, 0, sizeof(address));
            address.sin_family = AF_INET;
            address.sin_addr.s_addr = htonl(INADDR_LOOPBACK);  // 127.0.0.1
            address.sin_port = htons(kSocketPort);
            if (connect(fd, reinterpret_cast<struct sockaddr*>(&address), sizeof(address)) == 0) {
                return fd;
            }
            close(fd);
            this->pump(0.1);
        }
        return -1;
    }

    std::unique_ptr<NodeProcess> node;
};

class NMEASerialTest : public PortTest
{
  protected:
    void SetUp() override
    {
        PortTest::SetUp();
        // The device of the node is the slave end of a pseudo-terminal; the test keeps the master.
        this->master = posix_openpt(O_RDWR | O_NOCTTY);
        ASSERT_GE(this->master, 0);
        ASSERT_EQ(0, grantpt(this->master));
        ASSERT_EQ(0, unlockpt(this->master));
        setenv("NMEA_COMMS_TEST_PORT", ptsname(this->master), 1);
        this->node = std::make_unique<NodeProcess>(
            NMEA_SERIAL_NODE, std::string(NMEA_COMMS_TEST_DIR) + "/nmea_serial_test.toml"
        );
        // The node opens the device on the first tick of its 1 s timer.
        this->pump(2.5);
    }

    void TearDown() override
    {
        EXPECT_EQ(0, this->node->stop());
        close(this->master);
    }

    int                          master = -1;
    std::unique_ptr<NodeProcess> node;
};

}  // namespace

// Upstream: basic_rx_test. One sentence written to the socket arrives as one message.
TEST_F(NMEASocketTest, basic_rx_test)
{
    const int dev = this->connect_client();
    ASSERT_GE(dev, 0);

    // Time for publisher and subscriber to link up.
    this->pump(1.0);

    char buffer[40];
    const int len = std::snprintf(buffer, sizeof(buffer), "%s%s", "$JUST,a,test*00", "\r\n");
    EXPECT_EQ(len, write(dev, buffer, len));

    // Time for message to arrive.
    this->pump(0.1);

    ASSERT_EQ(1U, this->log.sentences.size());
    EXPECT_EQ("$JUST,a,test*00", this->log.sentences.back());
    close(dev);
}

// Upstream: multi_rx_test. Five clients, ten sentences each, all arrive.
TEST_F(NMEASocketTest, multi_rx_test)
{
    const int num_devs = 5;
    const int msgs_per_dev = 10;
    int devs[num_devs];

    for (int i = 0; i < num_devs; i++) {
        devs[i] = this->connect_client();
        ASSERT_GE(devs[i], 0);
    }

    // Time for publishers and subscribers to link up.
    this->pump(2.0);

    for (int m = 0; m < msgs_per_dev; m++) {
        for (int i = 0; i < num_devs; i++) {
            char buffer[40];
            const int len = std::snprintf(buffer, sizeof(buffer), "$MSG,blah,%d,%d*00%s", i, m, "\r\n");
            EXPECT_EQ(len, write(devs[i], buffer, len));

            this->pump(0.01);
        }
    }

    // Time for final messages to arrive.
    this->pump(0.1);

    EXPECT_EQ(static_cast<std::size_t>(num_devs * msgs_per_dev), this->log.sentences.size());

    for (int i = 0; i < num_devs; i++) {
        close(devs[i]);
    }
}

// Upstream: basic_tx_test. A sentence published on /nmea_sentence_out is written to the client.
TEST_F(NMEASocketTest, basic_tx_test)
{
    const int dev = this->connect_client();
    ASSERT_GE(dev, 0);

    // Time for publisher and subscriber to link up.
    this->pump(1.0);

    const char* mock_sentence = "$JUST,a,test*00";
    this->publish_sentence(mock_sentence);

    // If this fails, the read gives up after 10 s.
    struct timeval timeout = {10, 0};
    setsockopt(dev, SOL_SOCKET, SO_RCVTIMEO, &timeout, sizeof(timeout));
    char buffer[40] = {};
    ASSERT_EQ(static_cast<ssize_t>(std::strlen(mock_sentence)),
              read(dev, buffer, std::strlen(mock_sentence)));

    ASSERT_STREQ(mock_sentence, buffer);
    close(dev);
}

// New: sample.nmea written over TCP arrives as one message per sentence, in order.
TEST_F(NMEASocketTest, replay_count_and_order)
{
    const std::vector<std::string> lines = sample_lines();
    ASSERT_EQ(12U, lines.size());
    const int dev = this->connect_client();
    ASSERT_GE(dev, 0);
    this->pump(1.0);

    write_all(dev, sample_text());
    this->pump(1.0);

    ASSERT_EQ(lines.size(), this->log.sentences.size());
    for (std::size_t i = 0; i < lines.size(); ++i) {
        EXPECT_TRUE(this->log.sentences[i].starts_with(lines[i])) << "message " << i;
    }
    close(dev);
}

// The same replay, each message being the sentence alone without its line end.
TEST_F(NMEASocketTest, replayed_sentence_is_the_sentence_alone)
{
    const std::vector<std::string> lines = sample_lines();
    const int dev = this->connect_client();
    ASSERT_GE(dev, 0);
    this->pump(1.0);

    write_all(dev, sample_text());
    this->pump(1.0);

    ASSERT_EQ(lines.size(), this->log.sentences.size());
    for (std::size_t i = 0; i < lines.size(); ++i) {
        EXPECT_EQ(lines[i], this->log.sentences[i]) << "message " << i;
    }
    close(dev);
}

// New: sample.nmea written to the device arrives as one message per sentence, in order.
TEST_F(NMEASerialTest, replay_count_and_order)
{
    const std::vector<std::string> lines = sample_lines();
    ASSERT_EQ(12U, lines.size());

    write_all(this->master, sample_text());
    this->pump(1.0);

    ASSERT_EQ(lines.size(), this->log.sentences.size());
    for (std::size_t i = 0; i < lines.size(); ++i) {
        EXPECT_TRUE(this->log.sentences[i].starts_with(lines[i])) << "message " << i;
    }
}

// The same replay through the device, each message being the sentence alone.
TEST_F(NMEASerialTest, replayed_sentence_is_the_sentence_alone)
{
    const std::vector<std::string> lines = sample_lines();

    write_all(this->master, sample_text());
    this->pump(1.0);

    ASSERT_EQ(lines.size(), this->log.sentences.size());
    for (std::size_t i = 0; i < lines.size(); ++i) {
        EXPECT_EQ(lines[i], this->log.sentences[i]) << "message " << i;
    }
}

// New: a sentence published on /nmea_sentence_out is written to the device with its line end.
TEST_F(NMEASerialTest, tx_reaches_the_device)
{
    const std::vector<std::string> lines = sample_lines();
    this->pump(1.0);
    this->publish_sentence(lines.front());

    const std::string expected = lines.front() + "\r\n";
    std::string       received;
    for (int attempt = 0; attempt < 50 && received.size() < expected.size(); ++attempt) {
        struct pollfd pollfds[] = {{this->master, POLLIN, 0}};
        if (poll(pollfds, 1, 100) > 0) {
            char buffer[256];
            const ssize_t count = read(this->master, buffer, sizeof(buffer));
            if (count > 0) {
                received.append(buffer, static_cast<std::size_t>(count));
            }
        }
    }
    EXPECT_EQ(expected, received);
}
