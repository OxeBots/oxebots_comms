#include <gtest/gtest.h>

#include <fcntl.h>
#include <poll.h>
#include <stdlib.h>
#include <unistd.h>

#include <atomic>
#include <chrono>
#include <string>
#include <thread>
#include <vector>

#include "oxebots_comms/base_station_client.hpp"

using oxebots_comms::BaseStationClient;

namespace
{

// Base Station simulada em um pseudo-terminal: responde PING com INFO até ser "desplugada".
class FakeBase
{
public:
    FakeBase()
    {
        master_ = posix_openpt(O_RDWR | O_NOCTTY | O_NONBLOCK);
        if (master_ < 0 || grantpt(master_) != 0 || unlockpt(master_) != 0) return;
        path_ = ptsname(master_);
        worker_ = std::thread([this] { run(); });
    }

    ~FakeBase() { unplug(); }

    const std::string& path() const { return path_; }

    void unplug()
    {
        stop_ = true;
        if (worker_.joinable()) worker_.join();
        if (master_ >= 0) close(master_);
        master_ = -1;
    }

private:
    void run()
    {
        oxebots_comms::BaseFrameDecoder decoder;
        while (!stop_) {
            struct pollfd pfd = {master_, POLLIN, 0};
            poll(&pfd, 1, 5);
            uint8_t buf[256];
            const ssize_t n = read(master_, buf, sizeof(buf));
            if (n <= 0) {
                std::this_thread::sleep_for(std::chrono::milliseconds(1));
                continue;
            }
            decoder.feed(
                buf, static_cast<std::size_t>(n),
                [this](const oxebots_comms::DecodedBaseFrame& frame) {
                    if (frame.msg_type != BS_MSG_PING) return;
                    struct BaseInfo info = {};
                    info.protocol_version = BS_PROTO_VERSION;
                    uint8_t raw[BYTES_LENGTH_BASE_INFO] = {};
                    EncodeBaseInfo(&info, raw);
                    const auto out = oxebots_comms::encode_base_frame(BS_MSG_INFO, raw, sizeof(raw));
                    EXPECT_EQ(write(master_, out.data(), out.size()), static_cast<ssize_t>(out.size()));
                });
        }
    }

    int master_ = -1;
    std::string path_;
    std::atomic<bool> stop_{false};
    std::thread worker_;
};

int64_t elapsed_ms(std::chrono::steady_clock::time_point since)
{
    return std::chrono::duration_cast<std::chrono::milliseconds>(
               std::chrono::steady_clock::now() - since)
        .count();
}

}  // namespace

TEST(BaseStationClientTest, WriteAfterUnplugReturnsAndMarksDisconnected)
{
    FakeBase base;
    ASSERT_FALSE(base.path().empty());
    BaseStationClient client;
    ASSERT_TRUE(client.connect(base.path())) << client.last_error();

    base.unplug();
    const uint8_t payload[4] = {1, 2, 3, 4};
    const auto start = std::chrono::steady_clock::now();
    EXPECT_FALSE(client.send_rf_packet(0, payload, sizeof(payload), 0, nullptr, 2000));
    EXPECT_LT(elapsed_ms(start), 500);
    EXPECT_FALSE(client.is_connected());
    EXPECT_NE(client.last_error().find("conexao perdida"), std::string::npos);
}

TEST(BaseStationClientTest, ReadAfterUnplugMarksDisconnectedWithoutWaitingTimeout)
{
    FakeBase base;
    ASSERT_FALSE(base.path().empty());
    BaseStationClient client;
    ASSERT_TRUE(client.connect(base.path())) << client.last_error();

    base.unplug();
    const auto start = std::chrono::steady_clock::now();
    EXPECT_FALSE(client.wait_rf_rx(nullptr, 2000));
    EXPECT_LT(elapsed_ms(start), 500);
    EXPECT_FALSE(client.is_connected());
}

TEST(BaseStationClientTest, SilenceDoesNotDropConnection)
{
    FakeBase base;
    ASSERT_FALSE(base.path().empty());
    BaseStationClient client;
    ASSERT_TRUE(client.connect(base.path())) << client.last_error();

    EXPECT_FALSE(client.wait_rf_rx(nullptr, 50));
    EXPECT_TRUE(client.is_connected());
    EXPECT_TRUE(client.ping(nullptr, 1000));
}

TEST(BaseStationClientTest, ReconnectsAfterUnplug)
{
    BaseStationClient client;
    {
        FakeBase first;
        ASSERT_FALSE(first.path().empty());
        ASSERT_TRUE(client.connect(first.path())) << client.last_error();
    }
    client.poll_available(10);
    ASSERT_FALSE(client.is_connected());

    FakeBase second;
    ASSERT_FALSE(second.path().empty());
    ASSERT_TRUE(client.connect(second.path())) << client.last_error();
    EXPECT_TRUE(client.ping(nullptr, 1000));
}
