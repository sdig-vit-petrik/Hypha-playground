/**
Software License Agreement (BSD)

\file      rx.cpp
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

#include "nmea_comms/rx.h"
#include "nmea_comms/tx.h"

#include <poll.h>
#include <sys/ioctl.h>
#include <unistd.h>
#include <atomic>
#include <list>
#include <memory>
#include <mutex>
#include <thread>

#include <hypha/hypha.h>
#include "nmea_msgs/Sentence.h"

HYPHA_LOG_MODULE_INIT("nmea_comms")

#define RX_INITIAL_LENGTH 40
#define RX_SUCCESSIVE_LENGTH 8

void SentenceQueue::push(nmea_msgs::Sentence&& sentence)
{
  const std::lock_guard<std::mutex> lock(this->mutex_);
  if (this->sentences_.size() >= this->depth_)
  {
    this->sentences_.pop_front();
    ++this->dropped_;
    HYPHA_LOG_WARN_THROTTLE(1.0, "sentence queue full: dropped the oldest ({} so far)", this->dropped_);
  }
  this->sentences_.push_back(std::move(sentence));
}

std::deque<nmea_msgs::Sentence> SentenceQueue::take(size_t limit)
{
  const std::lock_guard<std::mutex> lock(this->mutex_);
  std::deque<nmea_msgs::Sentence> taken;
  while (taken.size() < limit && !this->sentences_.empty())
  {
    taken.push_back(std::move(this->sentences_.front()));
    this->sentences_.pop_front();
  }
  return taken;
}

size_t SentenceQueue::size() const
{
  const std::lock_guard<std::mutex> lock(this->mutex_);
  return this->sentences_.size();
}

uint64_t SentenceQueue::dropped() const
{
  const std::lock_guard<std::mutex> lock(this->mutex_);
  return this->dropped_;
}

static void _handle_sentence(const SentenceSink& sink, hypha::Time& stamp, const char* sentence, const char* frame_id)
{
  HYPHA_LOG_DEBUG("Sentence RX: {}", sentence);

  nmea_msgs::Sentence sentence_msg;
  sentence_msg.sentence = sentence;
  sentence_msg.header.stamp = hypha::toRosTime(stamp);
  sentence_msg.header.frame_id = frame_id;
  sink(std::move(sentence_msg));
}


static std::atomic<int> threads_active{1};

static void _thread_func(const SentenceSink& sink, int fd, std::string frame_id, const FailFunction& fail, uint32_t byte_time_ns = 0)
{
  HYPHA_LOG_DEBUG("New connection handler thread beginning.");

  tx_link_add(fd);

  struct pollfd pollfds[] = { { fd, POLLIN, 0 } };
  char buffer[2048];
  char* buffer_write = buffer;
  char* buffer_end = &buffer[sizeof(buffer)];

  while (threads_active)
  {
    errno = 0;
    int retval = poll(pollfds, 1, 500);
    HYPHA_LOG_DEBUG("Poll retval={}, errno={}, revents={}", retval, errno, pollfds[0].revents);

    if (retval == 0)
    {
      // No event, just 1 sec timeout.
      continue;
    }
    else if (retval < 0)
    {
      HYPHA_LOG_FATAL("Error polling device. Terminating node.");
      fail("error polling the device");
      tx_link_remove(fd);
      close(fd);
      return;
    }
    else if (pollfds[0].revents & (POLLHUP | POLLERR | POLLNVAL))
    {
      HYPHA_LOG_INFO("Device error/hangup.");
      HYPHA_LOG_DEBUG("Removing the connection from transmit.");
      tx_link_remove(fd);
      HYPHA_LOG_DEBUG("Closing file descriptor.");
      close(fd);
      HYPHA_LOG_DEBUG("Exiting handler thread.");
      return;
    }

    // We can save some CPU by sleeping if the number waiting bytes is really small
    if (byte_time_ns > 0)
    {
      int waiting_bytes;
      errno = ioctl(fd, FIONREAD, &waiting_bytes);
      if (errno == 0)
      {
        int wait_for = 0;
        int buffer_plus_waiting = (buffer_write - buffer) + waiting_bytes;
        if (buffer_plus_waiting < RX_INITIAL_LENGTH)
        {
          wait_for = RX_INITIAL_LENGTH - buffer_plus_waiting;
        }
        else if (waiting_bytes < RX_SUCCESSIVE_LENGTH)
        {
          wait_for = RX_SUCCESSIVE_LENGTH - waiting_bytes;
        }
        if (wait_for > 0)
        {
          struct timespec req = { 0, wait_for * byte_time_ns }, rem;
          HYPHA_LOG_DEBUG("Sleeping for {} bytes ({} ns)", wait_for, byte_time_ns);
          nanosleep(&req, &rem);
        }
      }
    }

    // Read in contents of buffer and null-terminate it.
    hypha::Time now = hypha::now();
    errno = 0;
    retval = read(fd, buffer_write, buffer_end - buffer_write - 1);
    HYPHA_LOG_DEBUG("Read retval={}, errno={}", retval, errno);
    if (retval < 0)
    {
      HYPHA_LOG_DEBUG("Read error: {}", strerror(errno));
    }
    if (retval > 0)
    {
      if (strnlen(buffer_write, retval) != retval)
      {
        HYPHA_LOG_WARN("Null byte received from serial port, flushing buffer.");
        buffer_write = buffer;
        continue;
      }
      buffer_write += retval;
    }
    else if (retval == 0)
    {
      HYPHA_LOG_INFO("Device stream ended.");
      HYPHA_LOG_DEBUG("Removing the connection from transmit.");
      tx_link_remove(fd);
      HYPHA_LOG_DEBUG("Closing file descriptor.");
      close(fd);
      HYPHA_LOG_DEBUG("Exiting handler thread.");
      return;
    }
    else
    {
      // retval < 0, indicating an error of some kind.
      if (errno == EAGAIN)
      {
        // Can't read from the device, try again.
        continue;
      }
      else
      {
        HYPHA_LOG_FATAL("Error reading from device. retval={}, errno={}, revents={}", retval, errno, pollfds[0].revents);
        fail("error reading from the device, errno " + std::to_string(errno));
        tx_link_remove(fd);
        close(fd);
        return;
      }
    }
    HYPHA_LOG_DEBUG("Buffer size after reading from fd: {}", buffer_write - buffer);
    *buffer_write = '\0';

    char* buffer_read = buffer;
    while (1)
    {
      char* sentence = strchr(buffer_read, '$');
      if (sentence == NULL) break;
      char* sentence_end = strchr(sentence, '\r');
      if (sentence_end == NULL) break;
      *sentence_end = '\0';
      _handle_sentence(sink, now, sentence, frame_id.c_str());
      buffer_read = sentence_end + 1;
    }

    int remainder = buffer_write - buffer_read;
    if (remainder > 2000)
    {
      HYPHA_LOG_WARN("Buffer size >2000 bytes, resetting buffer.");
      remainder = 0;
    }
    HYPHA_LOG_DEBUG("Remainder in buffer is: {}", remainder);
    memmove(buffer, buffer_read, remainder);
    buffer_write = buffer + remainder;
  }
  tx_link_remove(fd);
  close(fd);
}


// One reader thread per connection. rx_prune_threads() joins a thread once it has finished.
struct ReaderThread
{
    std::thread       thread;
    std::atomic<bool> finished{false};
};

static std::list<std::unique_ptr<ReaderThread>> rx_threads;

static void _thread_main(ReaderThread& reader, SentenceSink sink, int fd, std::string frame_id, FailFunction fail, uint32_t byte_time_ns)
{
  _thread_func(sink, fd, frame_id, fail, byte_time_ns);
  reader.finished = true;
}

int rx_prune_threads()
{
  std::list<std::unique_ptr<ReaderThread>>::iterator thread_iter = rx_threads.begin();
  while (thread_iter != rx_threads.end())
  {
    if ((**thread_iter).finished)
    {
      (**thread_iter).thread.join();
      thread_iter = rx_threads.erase(thread_iter);
    }
    else
    {
      ++thread_iter;
    }
  }
  return rx_threads.size();
}

void rx_stop_all()
{
  threads_active = 0;
  int thread_close_i = 0;
  for (const std::unique_ptr<ReaderThread>& reader : rx_threads)
  {
    // Every reader polls with a 500 ms timeout and leaves its loop when threads_active is 0.
    reader->thread.join();
    thread_close_i++;
  }
  rx_threads.clear();
  HYPHA_LOG_INFO("Closed {} thread(s) cleanly.", thread_close_i);
}

void rx_thread_start(SentenceSink sink, int fd, std::string frame_id, FailFunction fail, uint32_t byte_time_ns)
{
  rx_prune_threads();
  std::unique_ptr<ReaderThread> reader = std::make_unique<ReaderThread>();
  reader->thread = std::thread(_thread_main, std::ref(*reader), std::move(sink), fd, frame_id, fail, byte_time_ns);
  rx_threads.push_back(std::move(reader));
}
