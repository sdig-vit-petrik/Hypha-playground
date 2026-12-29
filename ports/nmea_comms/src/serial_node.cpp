/**
Software License Agreement (BSD)

\file      serial_node.cpp
\authors   Mike Purvis <mpurvis@clearpathrobotics.com>
\copyright Copyright (c) 2014, Clearpath Robotics, Inc., All rights reserved.

Redistribution and use in source and binary forms, with or without modification, are permitted provided that
the following conditions are met:
 * Redistributions of source code must retain the above copyright notice, this list of conditions and the
   following disclaimer.
 * Redistributions in binary form must reproduce the above copyright notice, this list of conditions and the
   following disclaimer in the documentation and/or other materials provided with the distribution.
 * Neither the name of Clearpath Robotics nor the names of its contributors may be used to endorse or promote
   products derived from this software without specific prior written permission.

THIS SOFTWARE IS PROVIDED BY THE COPYRIGHT HOLDERS AND CONTRIBUTORS "AS IS" AND ANY EXPRESS OR IMPLIED WAR-
RANTIES, INCLUDING, BUT NOT LIMITED TO, THE IMPLIED WARRANTIES OF MERCHANTABILITY AND FITNESS FOR A PARTICULAR
PURPOSE ARE DISCLAIMED. IN NO EVENT SHALL THE COPYRIGHT HOLDER OR CONTRIBUTORS BE LIABLE FOR ANY DIRECT, IN-
DIRECT, INCIDENTAL, SPECIAL, EXEMPLARY, OR CONSEQUENTIAL DAMAGES (INCLUDING, BUT NOT LIMITED TO, PROCUREMENT
OF SUBSTITUTE GOODS OR SERVICES; LOSS OF USE, DATA, OR PROFITS; OR BUSINESS INTERRUPTION) HOWEVER CAUSED AND
ON ANY THEORY OF LIABILITY, WHETHER IN CONTRACT, STRICT LIABILITY, OR TORT (INCLUDING NEGLIGENCE OR OTHERWISE)
ARISING IN ANY WAY OUT OF THE USE OF THIS SOFTWARE, EVEN IF ADVISED OF THE POSSIBILITY OF SUCH DAMAGE.
*/

#include <hypha/hypha.h>
#include "nmea_msgs/Sentence.h"

#include <unistd.h>
#include <fcntl.h>
#include <termios.h>

#include "nmea_comms/rx.h"
#include "nmea_comms/tx.h"

HYPHA_LOG_MODULE_INIT("nmea_serial_node")

// The serial node. The device is opened and read by a reader thread (rx.cpp); the sentences of
// nmea_sentence_out are written to it (tx.cpp). The 1 s timer retries the connection.
class NmeaSerialNode final : public hypha::ApplicationNode
{
  public:
    NmeaSerialNode()
        : port_(hypha::config().required<std::string>("port", hypha::constraints::nonempty())),
          baud_(hypha::config().required<int32_t>("baud", hypha::constraints::range(9600, 115200))),
          frame_id_(hypha::config().required<std::string>("frame_id")),
          fail_(hypha::bind<&NmeaSerialNode::fail>(*this))
    {
    }

    // The reader thread uses sentence_, so it is joined before the members are destroyed.
    ~NmeaSerialNode() override
    {
        rx_stop_all();
    }

    void setup(hypha::Node& node) override
    {
        this->sentence_ = node.advertise<nmea_msgs::Sentence>("nmea_sentence");
        this->sentence_out_ = node.subscribe<nmea_msgs::Sentence>(
            "nmea_sentence_out", hypha::bind<&NmeaSerialNode::transmit>(*this)
        );
        this->timer_ = node.timer(
            hypha::Duration::fromSeconds(1.0), hypha::bind<&NmeaSerialNode::manage_connection>(*this)
        );
    }

  private:
    // Every sentence of nmea_sentence_out is written to the device.
    void transmit(const hypha::MessagePtr<nmea_msgs::Sentence>& sentence)
    {
        tx_msg_broadcast(sentence, this->fail_);
    }

    // The failure path of the reader and writer threads: the run ends as failed.
    void fail(const std::string& reason)
    {
        this->failRun(reason);
    }

    // One attempt for each tick of the timer. The retry loop of the ROS node is the timer.
    void manage_connection()
    {
        if (rx_prune_threads() > 0)
        {
            // Serial thread already active. Nothing to do here.
            return;
        }

        // Only output error messages when things were previously peachy.
        static int previous_success = 1;

        HYPHA_LOG_DEBUG("Opening serial port: {}", this->port_);
        int serial_fd = open(this->port_.c_str(), O_RDWR | O_NOCTTY | O_NDELAY | O_NONBLOCK);

        if (serial_fd == -1)
        {
            if (previous_success)
            {
                HYPHA_LOG_ERROR("Could not open {}.", this->port_);
            }
            goto retry_connection;
        }

        if (!isatty(serial_fd))
        {
            if (previous_success)
            {
                HYPHA_LOG_ERROR("File {} is not a tty.", this->port_);
            }
            goto close_serial;
        }

        struct termios options;
        tcgetattr(serial_fd, &options);
        options.c_cflag = 0;
        options.c_cflag |= CS8;

        options.c_cflag |= (CLOCAL | CREAD);

        HYPHA_LOG_DEBUG("Setting baud rate: {}", this->baud_);
        switch (this->baud_)
        {
        case 9600:
            cfsetispeed(&options, B9600);
            cfsetospeed(&options, B9600);
            break;
        case 19200:
            cfsetispeed(&options, B19200);
            cfsetospeed(&options, B19200);
            break;
        case 38400:
            cfsetispeed(&options, B38400);
            cfsetospeed(&options, B38400);
            break;
        case 57600:
            cfsetispeed(&options, B57600);
            cfsetospeed(&options, B57600);
            break;
        case 115200:
            cfsetispeed(&options, B115200);
            cfsetospeed(&options, B115200);
            break;
        default:
            HYPHA_LOG_FATAL("Unsupported baud rate: {}", this->baud_);
            this->fail("unsupported baud rate " + std::to_string(this->baud_));
            close(serial_fd);
            return;
        }
        options.c_iflag = 0;
        options.c_oflag = 0;
        options.c_lflag = 0;
        options.c_cc[VMIN]  = 0;
        options.c_cc[VTIME] = 1;
        tcsetattr(serial_fd, TCSAFLUSH, &options);

        // Successful connection setup; kick off servicing thread.
        HYPHA_LOG_INFO("Successfully connected on {}.", this->port_);
        previous_success = 1;
        rx_thread_start(this->sentence_, serial_fd, this->frame_id_, this->fail_, 1000000000 / this->baud_ * 10);
        hypha::setState(hypha::ready());
        return;

close_serial:
        close(serial_fd);

retry_connection:
        hypha::setState(hypha::degraded("no connection to " + this->port_));
        if (previous_success)
        {
            HYPHA_LOG_ERROR("Retrying connection every 1 second.");
            previous_success = 0;
        }
    }

    std::string                         port_;
    int32_t                             baud_;
    std::string                         frame_id_;
    FailFunction                        fail_;
    hypha::Publisher<nmea_msgs::Sentence>  sentence_;
    hypha::Subscriber<nmea_msgs::Sentence> sentence_out_;
    hypha::Timer                        timer_;
};

int main(int argc, char** argv)
{
    return hypha::runNode<NmeaSerialNode>(argc, argv, "nmea_serial_node");
}
