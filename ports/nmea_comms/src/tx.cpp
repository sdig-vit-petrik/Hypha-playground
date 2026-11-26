/**
Software License Agreement (BSD)

\file      tx.cpp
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

#include "nmea_comms/tx.h"

#include <stdio.h>
#include <poll.h>
#include <unistd.h>
#include <mutex>
#include <vector>

#include <hypha/hypha.h>
#include "nmea_msgs/Sentence.h"

HYPHA_LOG_MODULE_INIT("nmea_comms")

// The device fds of the live connections. A sentence goes to every one of them, as it did when
// each connection had a subscriber of its own. The lock keeps a connection from closing its fd
// while a sentence is being written to it.
static std::mutex transmit_mutex;
static std::vector<int> transmit_fds;

void tx_link_add(int fd)
{
  const std::lock_guard<std::mutex> lock(transmit_mutex);
  transmit_fds.push_back(fd);
}

void tx_link_remove(int fd)
{
  const std::lock_guard<std::mutex> lock(transmit_mutex);
  std::erase(transmit_fds, fd);
}

void tx_msg_broadcast(const nmea_msgs::SentenceConstPtr& sentence_msg_ptr, const FailFunction& fail)
{
  const std::lock_guard<std::mutex> lock(transmit_mutex);
  for (const int fd : transmit_fds)
  {
    tx_msg_callback(sentence_msg_ptr, fd, fail);
  }
}


void tx_msg_callback(const nmea_msgs::SentenceConstPtr sentence_msg_ptr, int fd, const FailFunction& fail)
{
  static int consecutive_errors = 0;

  char buffer[256];
  int buffer_length = snprintf(buffer, 256, "%s\r\n", sentence_msg_ptr->sentence.c_str());

  // No guarantee that write() will write everything, so we use poll() to block
  // on the availability of the fd for writing until the whole message has been
  // written out.
  const char* buffer_write = buffer;
  struct pollfd pollfds[] = { { fd, POLLOUT, 0 } };
  while (hypha::ok())
  {
    int retval = poll(pollfds, 1, 1000);

    if (pollfds[0].revents & POLLHUP)
    {
      HYPHA_LOG_INFO("Device hangup occurred on attempted write.");
      return;
    }

    if (pollfds[0].revents & POLLERR)
    {
      HYPHA_LOG_FATAL("Killing node due to device error.");
      fail("device error on write");
      return;
    }

    retval = write(fd, buffer_write, buffer_length - (buffer_write - buffer));
    if (retval > 0)
    {
      buffer_write += retval;
    }
    else
    {
      HYPHA_LOG_WARN("Device write error; abandoning message ({}).",
                     sentence_msg_ptr->sentence);
      if (++consecutive_errors >= 10)
      {
        HYPHA_LOG_FATAL("Killing node due to {} consecutive write errors.", consecutive_errors);
        fail("consecutive write errors on the device");
        return;
      }
      break;
    }
    if (buffer_write - buffer >= buffer_length)
    {
      consecutive_errors = 0;
      break;
    }
  }
}
