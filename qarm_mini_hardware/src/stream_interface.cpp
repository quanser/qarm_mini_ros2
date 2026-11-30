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

#include "qarm_mini_hardware/stream_interface.hpp"

#include <cstring>

// The Linux Quanser SDK installs headers under include/quanser/; the Windows QUARC
// install puts them directly in include/.
#if __has_include("quanser/quanser_persistent_stream.h")
#include "quanser/quanser_thread.h"
#include "quanser/quanser_persistent_stream.h"
#include "quanser/quanser_errors.h"
#else
#include "quanser_thread.h"
#include "quanser_persistent_stream.h"
#include "quanser_errors.h"
#endif

namespace qarm_mini_hardware
{

static_assert(sizeof(t_double) == sizeof(double), "t_double must be an IEEE-754 double");

struct StreamInterface::Impl
{
  t_pstream client{nullptr};
  bool open{false};
  t_double send_buffer[protocol::NUM_SEND_UNITS] = {0.0};
  t_double receive_buffer[protocol::NUM_RECEIVE_UNITS] = {0.0};
};

StreamInterface::StreamInterface()
: impl_(std::make_unique<Impl>())
{
}

StreamInterface::~StreamInterface()
{
  close();
}

int StreamInterface::open(const std::string & uri)
{
  if (impl_->open) {
    return 0;
  }

  // Byte order is set explicitly to match the model's Stream Server
  // (byte_order = little endian).
  t_pstream_options options;
  std::memset(&options, 0, sizeof(options));
  options.size = sizeof(options);

  options.flags = 0;
  options.flags |= PSTREAM_FLAG_LITTLE_ENDIAN;
  options.flags |= PSTREAM_FLAG_MULTITHREADED;
  options.flags |= PSTREAM_FLAG_MINIMIZE_LATENCY;
  options.flags |= PSTREAM_FLAG_SEND_MOST_RECENT;
  options.flags |= PSTREAM_FLAG_RECEIVE_MOST_RECENT;

  options.send_unit_size = sizeof(t_double);
  options.num_send_units = static_cast<t_int>(protocol::NUM_SEND_UNITS);
  options.send_buffer_size = 1460;      // model send/receive_buffer_size
  options.send_fifo_size = 1000;        // model send_fifo_size
  options.send_thread_attributes = NULL;

  options.receive_unit_size = sizeof(t_double);
  options.num_receive_units = static_cast<t_int>(protocol::NUM_RECEIVE_UNITS);
  options.receive_buffer_size = 1460;
  options.receive_fifo_size = 1000;
  options.receive_thread_attributes = NULL;

  // Fixed-size signals: model send_dimensions/receive_dimensions are off.
  options.max_send_dimensions = NULL;
  options.num_send_dimensions = 0;
  options.max_receive_dimensions = NULL;
  options.num_receive_dimensions = 0;

  const t_error result = pstream_connect(uri.c_str(), &options, &impl_->client);
  last_error_ = static_cast<int>(result);
  if (result != 0) {
    impl_->client = nullptr;
    return last_error_;
  }
  impl_->open = true;
  return 0;
}

IoStatus StreamInterface::receive(protocol::FeedbackPacket & packet)
{
  if (!impl_->open) {
    last_error_ = 0;
    return IoStatus::ERROR;
  }
  const t_int result = pstream_receive(impl_->client, impl_->receive_buffer);
  last_error_ = static_cast<int>(result);
  // Any non-negative return value is success.
  if (result >= 0) {
    for (std::size_t i = 0; i < protocol::NUM_RECEIVE_UNITS; ++i) {
      packet[i] = static_cast<double>(impl_->receive_buffer[i]);
    }
    return IoStatus::OK;
  }
  if (result == -QERR_WOULD_BLOCK) {
    return IoStatus::WOULD_BLOCK;
  }
  return IoStatus::ERROR;
}

IoStatus StreamInterface::send(const protocol::CommandPacket & packet)
{
  if (!impl_->open) {
    last_error_ = 0;
    return IoStatus::ERROR;
  }
  for (std::size_t i = 0; i < protocol::NUM_SEND_UNITS; ++i) {
    impl_->send_buffer[i] = static_cast<t_double>(packet[i]);
  }
  const t_int result = pstream_send(impl_->client, impl_->send_buffer);
  last_error_ = static_cast<int>(result);
  if (result >= 0) {
    return IoStatus::OK;
  }
  if (result == -QERR_WOULD_BLOCK) {
    return IoStatus::WOULD_BLOCK;
  }
  return IoStatus::ERROR;
}

LinkState StreamInterface::state() const
{
  if (!impl_->open) {
    return LinkState::NOT_CONNECTED;
  }
  t_pstream_state s;
  if (pstream_get_state(impl_->client, &s) != 0) {
    return LinkState::UNKNOWN;
  }
  switch (s) {
    case PSTREAM_STATE_NOT_CONNECTED: return LinkState::NOT_CONNECTED;
    case PSTREAM_STATE_CONNECTING: return LinkState::CONNECTING;
    case PSTREAM_STATE_CONNECTED: return LinkState::CONNECTED;
    case PSTREAM_STATE_CLOSING: return LinkState::CLOSING;
    default: return LinkState::UNKNOWN;
  }
}

void StreamInterface::close()
{
  if (impl_ && impl_->open) {
    last_error_ = static_cast<int>(pstream_close(impl_->client));
    impl_->client = nullptr;
    impl_->open = false;
  }
}

bool StreamInterface::is_open() const
{
  return impl_->open;
}

const char * to_string(LinkState state)
{
  switch (state) {
    case LinkState::NOT_CONNECTED: return "not connected";
    case LinkState::CONNECTING: return "connecting";
    case LinkState::CONNECTED: return "connected";
    case LinkState::CLOSING: return "closing";
    default: return "unknown";
  }
}

}  // namespace qarm_mini_hardware
