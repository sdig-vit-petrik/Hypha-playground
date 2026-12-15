/**
Software License Agreement (BSD)

\file      socket_node.cpp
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

#include "nmea_comms/rx.h"
#include "nmea_comms/tx.h"

#include <poll.h>
#include <sys/socket.h>
#include <unistd.h>
#include <netinet/in.h>

#include <atomic>
#include <chrono>
#include <thread>

HYPHA_LOG_MODULE_INIT("nmea_socket_node")

// The socket node. A listener thread accepts TCP clients, and each client is read by a reader
// thread (rx.cpp). The sentences of nmea_sentence_out are written to every connected client.
class NmeaSocketNode final : public hypha::Node
{
  public:
    NmeaSocketNode()
        : port_(hypha::config().required<int>("port", hypha::constraints::range(1, 65535))),
          frame_id_(hypha::config().required<std::string>("frame_id")),
          fail_(hypha::bind<&NmeaSocketNode::fail>(*this))
    {
    }

    // The listener starts reader threads, so it is stopped and joined first; then the readers.
    ~NmeaSocketNode() override
    {
        this->stopping_ = true;
        if (this->listener_.joinable())
        {
            this->listener_.join();
        }
        rx_stop_all();
    }

    void setup() override
    {
        // A sentence to write steps the node at once; the readers' sentences ring the bell.
        this->setTrigger(this->sentence_out_);
        this->bell_ = this->addBell();
    }

    void started() override
    {
        this->listener_ = std::thread(&NmeaSocketNode::listen_loop, this);
    }

    // Sends what the reader threads queued and writes each sentence of nmea_sentence_out to every
    // connected client. The one thread that calls hypha.
    void step(const hypha::CycleTime& /*time*/) override
    {
        for (nmea_msgs::Sentence& sentence : this->queue_.take(kSentencesPerStep))
        {
            this->sentence_.send(sentence);
        }
        if (this->queue_.size() > 0)
        {
            static_cast<void>(this->bell_.ring());
        }
        for (const nmea_msgs::Sentence& sentence : this->sentence_out_.samples())
        {
            this->transmit(sentence);
        }
    }

  private:
    // Every sentence of nmea_sentence_out is written to every connected client.
    void transmit(const nmea_msgs::Sentence& sentence)
    {
        tx_msg_broadcast(sentence, this->fail_);
    }

    // The failure path of the listener and reader threads: the run ends as failed.
    void fail(const std::string& reason)
    {
        this->failRun(reason);
    }

    void listen_loop()
    {
        int listener_fd = socket(AF_INET, SOCK_STREAM, 0);
        if (listener_fd < 0)
        {
            HYPHA_LOG_FATAL("ERROR opening socket");
            this->fail("could not open the socket");
            return;
        }

        /* Initialize socket structure */
        struct sockaddr_in serv_addr, cli_addr;
        bzero((char *) &serv_addr, sizeof(serv_addr));
        serv_addr.sin_family = AF_INET;
        serv_addr.sin_addr.s_addr = INADDR_ANY;
        serv_addr.sin_port = htons(this->port_);

        /* Now bind the host address using bind() call.*/
        int previous_success = 1;
        while (!this->stopping_)
        {
            if (bind(listener_fd, (struct sockaddr *) &serv_addr,
                     sizeof(serv_addr)) < 0)
            {
                if (previous_success)
                {
                    HYPHA_LOG_ERROR("Unable to bind socket. Is port {} in use? Retrying every 1s.", this->port_);
                    previous_success = 0;
                }
                std::this_thread::sleep_for(std::chrono::seconds(1));
            }
            else
            {
                break;
            }
        }

        // Now start listening for the clients, here
        // process will go in sleep mode and will wait
        // for the incoming connection
        listen(listener_fd, 5);

        unsigned int clilen = sizeof(cli_addr);

        HYPHA_LOG_INFO("Now listening for connections on port {}.", this->port_);
        struct pollfd pollfds[] = { { listener_fd, POLLIN, 0 } };
        while (!this->stopping_)
        {
            int retval = poll(pollfds, 1, 500);
            if (retval > 0)
            {
                int new_client_fd = accept(listener_fd, (struct sockaddr *) &cli_addr, &clilen);
                if (new_client_fd < 0)
                {
                    // Error of some kind?
                }
                else
                {
                    rx_thread_start(this->sink(), new_client_fd, this->frame_id_, this->fail_);
                }
            }
            else
            {
                // just in case
                std::this_thread::sleep_for(std::chrono::milliseconds(200));
            }
        }

        close(listener_fd);
    }

    // What a reader thread does with a sentence: queue it and ring. An error of the ring means the node
    // is gone, which the destructor's join of the readers follows.
    SentenceSink sink()
    {
        return [this](nmea_msgs::Sentence&& sentence) {
            this->queue_.push(std::move(sentence));
            static_cast<void>(this->bell_.ring());
        };
    }

    // The sentences one step sends, and the bound of the queue between the readers and the step.
    static constexpr uint32_t kSentencesPerStep = 64;
    static constexpr size_t   kQueueDepth = 1024;

    int                                    port_;
    std::string                            frame_id_;
    FailFunction                           fail_;
    std::atomic<bool>                      stopping_{false};
    std::thread                            listener_;
    Output<nmea_msgs::Sentence>            sentence_{*this, "nmea_sentence", perStep(kSentencesPerStep)};
    Arrivals<nmea_msgs::Sentence>          sentence_out_{*this, "nmea_sentence_out", unsupervised, perStep(kSentencesPerStep)};
    SentenceQueue                          queue_{kQueueDepth};
    hypha::Bell                            bell_;
};

int main(int argc, char** argv)
{
    return hypha::runNode<NmeaSocketNode>(argc, argv, "nmea_socket_node");
}
