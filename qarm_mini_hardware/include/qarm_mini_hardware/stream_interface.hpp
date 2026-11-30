// Copyright 2026 Quanser Consulting Inc.
//
// Licensed under the Apache License, Version 2.0 (the "License");
// you may not use this file except in compliance with the License.
// You may obtain a copy of the License at
//
//     http://www.apache.org/licenses/LICENSE-2.0
//
// Unless required by applicable law or agreed to in writing, software
// distributed under the License is distributed on an "AS IS" BASIS,
// WITHOUT WARRANTIES OR CONDITIONS OF ANY KIND, either express or implied.
// See the License for the specific language governing permissions and
// limitations under the License.

// Thin wrapper over the Quanser Persistent Stream client API.
// Quanser headers are included only in stream_interface.cpp.

#ifndef QARM_MINI_HARDWARE__STREAM_INTERFACE_HPP_
#define QARM_MINI_HARDWARE__STREAM_INTERFACE_HPP_

#include <memory>
#include <string>

#include "qarm_mini_hardware/stream_protocol.hpp"

namespace qarm_mini_hardware
{

enum class IoStatus
{
  OK,           // data transferred (pstream_* returned >= 0)
  WOULD_BLOCK,  // pstream_* returned -QERR_WOULD_BLOCK (no new data / not yet sent)
  ERROR,        // any other negative code; pstream retries the connection itself
};

enum class LinkState
{
  NOT_CONNECTED,
  CONNECTING,
  CONNECTED,
  CLOSING,
  UNKNOWN,
};

class StreamInterface
{
public:
  StreamInterface();
  ~StreamInterface();

  StreamInterface(const StreamInterface &) = delete;
  StreamInterface & operator=(const StreamInterface &) = delete;

  // pstream_connect. Returns 0 on success, otherwise the negative Quanser error code.
  // pstream_connect returns immediately; the link completes on later send/receive calls.
  int open(const std::string & uri);

  // pstream_receive. Never blocks. last_error() holds the raw code.
  IoStatus receive(protocol::FeedbackPacket & packet);

  // pstream_send. Never blocks. last_error() holds the raw code.
  IoStatus send(const protocol::CommandPacket & packet);

  // pstream_get_state.
  LinkState state() const;

  // pstream_close. Safe to call more than once.
  void close();

  bool is_open() const;
  int last_error() const {return last_error_;}

private:
  struct Impl;
  std::unique_ptr<Impl> impl_;
  int last_error_{0};
};

const char * to_string(LinkState state);

}  // namespace qarm_mini_hardware

#endif  // QARM_MINI_HARDWARE__STREAM_INTERFACE_HPP_
