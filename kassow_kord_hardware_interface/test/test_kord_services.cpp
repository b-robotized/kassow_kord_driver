// Copyright (c) 2026 b»robotized

#include <gmock/gmock.h>

#include "kassow_kord_hardware_interface/kord_services.hpp"

using namespace kassow_kord_hardware_interface;  // NOLINT(build/namespaces)
using kr2::kord::protocol::EControlCommandStatus;

/// KordCore needs a network, so the test skips transmitRequest(). The request ID stays 0.
class TestedService : public KordDigitalOutputService
{
public:
  void set_dispatched() { transition(KordServiceState::REQUESTED, KordServiceState::DISPATCHED); }
};

class DigitalOutputService : public testing::Test
{
protected:
  void send(uint64_t mask, bool enable)
  {
    ASSERT_TRUE(service.request(mask, enable, 3));
    ASSERT_EQ(service.get_state(), KordServiceState::REQUESTED);
    service.set_dispatched();
    ASSERT_EQ(service.get_state(), KordServiceState::DISPATCHED);
  }

  kr2::kord::Request answer(int64_t rid, EControlCommandStatus status)
  {
    kr2::kord::Request request;
    request.request_rid_ = rid;
    request.request_status_ = status;
    return request;
  }

  TestedService service;
  const kr2::kord::Request no_answer = answer(1, EControlCommandStatus::eNone);
};

TEST_F(DigitalOutputService, enable_succeeds_when_all_outputs_are_on)
{
  send(0x30, true);
  service.poll(0x10, no_answer);
  EXPECT_EQ(service.get_state(), KordServiceState::DISPATCHED);
  EXPECT_EQ(service.get_unchanged_bits(0x10), 0x20u);
  service.poll(0x31, no_answer);
  EXPECT_EQ(service.get_state(), KordServiceState::SUCCESS);
}

TEST_F(DigitalOutputService, disable_succeeds_when_all_outputs_are_off)
{
  send(0x30, false);
  service.poll(0x20, no_answer);
  EXPECT_EQ(service.get_state(), KordServiceState::DISPATCHED);
  service.poll(0x01, no_answer);
  EXPECT_EQ(service.get_state(), KordServiceState::SUCCESS);
}

TEST_F(DigitalOutputService, success_answer_without_output_change_times_out)
{
  send(0x10, true);
  const auto success = answer(service.get_request_rid(), EControlCommandStatus::eSuccess);
  service.poll(0x00, success);
  service.poll(0x00, success);
  EXPECT_EQ(service.get_state(), KordServiceState::DISPATCHED);
  service.poll(0x00, success);
  EXPECT_EQ(service.get_state(), KordServiceState::TIMEOUT);
}

TEST_F(DigitalOutputService, only_the_own_request_id_fails_the_request)
{
  send(0x10, true);
  const auto rid = service.get_request_rid();
  service.poll(0x00, answer(rid + 1, EControlCommandStatus::eFailure));
  EXPECT_EQ(service.get_state(), KordServiceState::DISPATCHED);
  service.poll(0x00, answer(rid, EControlCommandStatus::eFailure));
  EXPECT_EQ(service.get_state(), KordServiceState::FAILURE);
}

TEST_F(DigitalOutputService, takes_a_new_request_only_after_reset)
{
  send(0x10, true);
  EXPECT_FALSE(service.request(0x20, true, 3));
  service.reset();
  EXPECT_EQ(service.get_state(), KordServiceState::DISPATCHED);
  service.abort();
  EXPECT_EQ(service.get_state(), KordServiceState::ABORTED);
  EXPECT_FALSE(service.request(0x20, true, 3));
  service.reset();
  EXPECT_TRUE(service.request(0x20, true, 3));
}
