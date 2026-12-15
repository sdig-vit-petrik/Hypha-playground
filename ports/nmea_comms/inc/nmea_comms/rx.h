/**
Software License Agreement (BSD)

\file      rx.h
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

#pragma once

#include <deque>
#include <functional>
#include <mutex>
#include <string>
#include <stdint.h>

#include <hypha/hypha.h>
#include <nmea_msgs/Sentence.h>

// A fatal failure of a reader or writer ends the run as failed: fail is hypha::Node::failRun.
using FailFunction = std::function<void(const std::string&)>;

// What a reader thread does with a sentence it read: it never calls hypha, except to read the clock and
// ring the bell of the node. The node's sink queues the sentence and rings; its step sends it.
using SentenceSink = std::function<void(nmea_msgs::Sentence&&)>;

// The sentences of the reader threads that the step has not sent. Bounded: a full queue drops its oldest
// sentence and counts it. Thread-safe: push() from any reader, take() from the step.
class SentenceQueue
{
public:
  explicit SentenceQueue(size_t depth) : depth_(depth) {}

  void push(nmea_msgs::Sentence&& sentence);
  // At most @p limit sentences, the oldest first.
  std::deque<nmea_msgs::Sentence> take(size_t limit);
  size_t size() const;
  uint64_t dropped() const;

private:
  const size_t depth_;
  mutable std::mutex mutex_;
  std::deque<nmea_msgs::Sentence> sentences_;
  uint64_t dropped_ = 0;
};

void rx_thread_start(SentenceSink sink, int fd, std::string frame_id, FailFunction fail, uint32_t byte_time_ns = 0);
void rx_stop_all();
int rx_prune_threads();
