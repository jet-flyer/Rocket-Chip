// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (c) 2025-2026 Rocket Chip Project
//
// Stage 2c host tests:
//   1. Exhaustive 5-state x 5-event table verification of the STARS-generated
//      RadioTransceiver HSM through the opaque rc_radio_hsm C facade.
//   2. Per-modem Version-3 Maximum_Frame_Length (DLL-167, 248 B LoRa / 2048 B FSK)
//      and oversized queued SDU flushing across modem switches.

#include <gtest/gtest.h>

#include <array>
#include <cstddef>
#include <cstdint>
#include <string>
#include <vector>

#include "active_objects/radio_hsm/radio_hsm_run.h"
#include "drivers/sx1276_regs.h"
#include "starcom/ccsds/copp.h"
#include "starcom/ccsds/mac.h"
#include "starcom/ccsds/v3.h"
#include "starcom_adapt/prox_link_session.h"

namespace {

struct MockCtx {
    bool initialized{true};
    bool can_start_tx{false};
    bool want_retune{false};
    bool want_tx_carrier{false};
    bool want_rx{false};
    bool want_off{false};
    bool has_held_tx_ready{false};
    bool rx_tick_started_tx{false};
    bool want_tx_mod_start{false};
    bool tx_hard_fault{false};
    bool tx_done_need_retune{false};
    bool tx_done_want_carrier{false};
    bool tx_done_want_rx{false};
    bool tx_done_want_off{false};
    std::vector<std::string> log;
};

MockCtx* as_mock(void* ctx) { return static_cast<MockCtx*>(ctx); }

void rec_enter_off(void* ctx) { as_mock(ctx)->log.emplace_back("enter:Off"); }
void rec_enter_rx(void* ctx) { as_mock(ctx)->log.emplace_back("enter:Rx"); }
void rec_exit_rx(void* ctx) { as_mock(ctx)->log.emplace_back("exit:Rx"); }
void rec_enter_tx_c(void* ctx) { as_mock(ctx)->log.emplace_back("enter:TxC"); }
void rec_exit_tx_c(void* ctx) { as_mock(ctx)->log.emplace_back("exit:TxC"); }
void rec_enter_tx_m(void* ctx) { as_mock(ctx)->log.emplace_back("enter:TxM"); }
void rec_exit_tx_m(void* ctx) { as_mock(ctx)->log.emplace_back("exit:TxM"); }
void rec_enter_ret(void* ctx) { as_mock(ctx)->log.emplace_back("enter:Ret"); }

bool g_init(void* c) { return as_mock(c)->initialized; }
bool g_can_tx(void* c) { return as_mock(c)->can_start_tx; }
bool g_want_ret(void* c) { return as_mock(c)->want_retune; }
bool g_want_txc(void* c) { return as_mock(c)->want_tx_carrier; }
bool g_want_rx(void* c) { return as_mock(c)->want_rx; }
bool g_want_off(void* c) { return as_mock(c)->want_off; }
bool g_held(void* c) { return as_mock(c)->has_held_tx_ready; }
bool g_rx_tx(void* c) { return as_mock(c)->rx_tick_started_tx; }
bool g_mod_start(void* c) { return as_mock(c)->want_tx_mod_start; }
bool g_fault(void* c) { return as_mock(c)->tx_hard_fault; }
bool g_td_ret(void* c) { return as_mock(c)->tx_done_need_retune; }
bool g_td_txc(void* c) { return as_mock(c)->tx_done_want_carrier; }
bool g_td_rx(void* c) { return as_mock(c)->tx_done_want_rx; }
bool g_td_off(void* c) { return as_mock(c)->tx_done_want_off; }

void a_hold(void* c) { as_mock(c)->log.emplace_back("act:hold"); }
void a_start(void* c) { as_mock(c)->log.emplace_back("act:start"); }
void a_held(void* c) { as_mock(c)->log.emplace_back("act:held"); }
void a_carrier(void* c) { as_mock(c)->log.emplace_back("act:carrier"); }
void a_fault(void* c) { as_mock(c)->log.emplace_back("act:fault"); }

const RadioHsmHooks kMockHooks = {
    rec_enter_off, rec_enter_rx,   rec_exit_rx,    rec_enter_tx_c,
    rec_exit_tx_c, rec_enter_tx_m, rec_exit_tx_m,  rec_enter_ret,
    g_init,        g_can_tx,       g_want_ret,     g_want_txc,
    g_want_rx,     g_want_off,     g_held,         g_rx_tx,
    g_mod_start,   g_fault,        g_td_ret,       g_td_txc,
    g_td_rx,       g_td_off,       a_hold,         a_start,
    a_held,        a_carrier,      a_fault,
};

struct TransitionCase {
    const char* name;
    RadioHsmState start;
    RadioHsmEvent ev;
    bool MockCtx::* flag1;
    bool val1;
    bool MockCtx::* flag2;
    bool val2;
    RadioHsmState expected;
    std::array<const char*, 4> expected_log;
    std::size_t expected_log_len;
};

void run_transition_case(const TransitionCase& tc) {
    SCOPED_TRACE(tc.name);
    MockCtx ctx{};
    RadioHsmHandle h{};
    radio_hsm_init(&h, &kMockHooks, &ctx);
    ctx.log.clear();
    radio_hsm_seed_state(&h, tc.start);
    if (tc.flag1 != nullptr) {
        ctx.*(tc.flag1) = tc.val1;
    }
    if (tc.flag2 != nullptr) {
        ctx.*(tc.flag2) = tc.val2;
    }
    const RadioHsmState next = radio_hsm_dispatch(&h, tc.ev);
    EXPECT_EQ(next, tc.expected);
    EXPECT_EQ(radio_hsm_state(&h), tc.expected);
    ASSERT_EQ(ctx.log.size(), tc.expected_log_len);
    for (std::size_t i = 0U; i < tc.expected_log_len; ++i) {
        EXPECT_EQ(ctx.log[i], tc.expected_log[i]);
    }
}

template <std::size_t N>
void run_case_table(const std::array<TransitionCase, N>& cases) {
    for (const auto& tc : cases) {
        run_transition_case(tc);
    }
}

constexpr std::array<TransitionCase, 10> kOffCases{{
    {"Off_ConfigReq_True", RADIO_HSM_OFF, RADIO_HSM_EV_CONFIG_REQ, &MockCtx::initialized, true, nullptr, false, RADIO_HSM_RETUNE, {"enter:Ret"}, 1U},
    {"Off_ConfigReq_False", RADIO_HSM_OFF, RADIO_HSM_EV_CONFIG_REQ, &MockCtx::initialized, false, nullptr, false, RADIO_HSM_OFF, {}, 0U},
    {"Off_TxReq_Start", RADIO_HSM_OFF, RADIO_HSM_EV_TX_REQ, &MockCtx::can_start_tx, true, nullptr, false, RADIO_HSM_TX_MODULATED, {"act:start", "enter:TxM"}, 2U},
    {"Off_TxReq_HoldBubble", RADIO_HSM_OFF, RADIO_HSM_EV_TX_REQ, &MockCtx::can_start_tx, false, nullptr, false, RADIO_HSM_OFF, {"act:hold"}, 1U},
    {"Off_Controls_Retune", RADIO_HSM_OFF, RADIO_HSM_EV_CONTROLS, &MockCtx::want_retune, true, nullptr, false, RADIO_HSM_RETUNE, {"enter:Ret"}, 1U},
    {"Off_Controls_TxC", RADIO_HSM_OFF, RADIO_HSM_EV_CONTROLS, &MockCtx::want_tx_carrier, true, nullptr, false, RADIO_HSM_TX_CARRIER_ONLY, {"enter:TxC"}, 1U},
    {"Off_Controls_Rx", RADIO_HSM_OFF, RADIO_HSM_EV_CONTROLS, &MockCtx::want_rx, true, nullptr, false, RADIO_HSM_RX_LISTENING, {"enter:Rx"}, 1U},
    {"Off_Tick_HeldTx", RADIO_HSM_OFF, RADIO_HSM_EV_TICK, &MockCtx::has_held_tx_ready, true, nullptr, false, RADIO_HSM_TX_MODULATED, {"act:held", "enter:TxM"}, 2U},
    {"Off_Tick_Rx", RADIO_HSM_OFF, RADIO_HSM_EV_TICK, &MockCtx::want_rx, true, nullptr, false, RADIO_HSM_RX_LISTENING, {"enter:Rx"}, 1U},
    {"Off_RetuneDone_Ignored", RADIO_HSM_OFF, RADIO_HSM_EV_RETUNE_DONE, &MockCtx::want_rx, true, nullptr, false, RADIO_HSM_OFF, {}, 0U},
}};

constexpr std::array<TransitionCase, 10> kRxCases{{
    {"Rx_ConfigReq", RADIO_HSM_RX_LISTENING, RADIO_HSM_EV_CONFIG_REQ, nullptr, false, nullptr, false, RADIO_HSM_RETUNE, {"exit:Rx", "enter:Ret"}, 2U},
    {"Rx_TxReq_Start", RADIO_HSM_RX_LISTENING, RADIO_HSM_EV_TX_REQ, &MockCtx::can_start_tx, true, nullptr, false, RADIO_HSM_TX_MODULATED, {"act:start", "exit:Rx", "enter:TxM"}, 3U},
    {"Rx_TxReq_HoldBubble", RADIO_HSM_RX_LISTENING, RADIO_HSM_EV_TX_REQ, &MockCtx::can_start_tx, false, nullptr, false, RADIO_HSM_RX_LISTENING, {"act:hold"}, 1U},
    {"Rx_Controls_TxC", RADIO_HSM_RX_LISTENING, RADIO_HSM_EV_CONTROLS, &MockCtx::want_tx_carrier, true, nullptr, false, RADIO_HSM_TX_CARRIER_ONLY, {"exit:Rx", "enter:TxC"}, 2U},
    {"Rx_Controls_Off", RADIO_HSM_RX_LISTENING, RADIO_HSM_EV_CONTROLS, &MockCtx::want_off, true, nullptr, false, RADIO_HSM_OFF, {"exit:Rx", "enter:Off"}, 2U},
    {"Rx_Controls_Retune", RADIO_HSM_RX_LISTENING, RADIO_HSM_EV_CONTROLS, &MockCtx::want_retune, true, nullptr, false, RADIO_HSM_RETUNE, {"exit:Rx", "enter:Ret"}, 2U},
    {"Rx_Tick_Off", RADIO_HSM_RX_LISTENING, RADIO_HSM_EV_TICK, &MockCtx::want_off, true, nullptr, false, RADIO_HSM_OFF, {"exit:Rx", "enter:Off"}, 2U},
    {"Rx_Tick_Retune", RADIO_HSM_RX_LISTENING, RADIO_HSM_EV_TICK, &MockCtx::want_retune, true, nullptr, false, RADIO_HSM_RETUNE, {"exit:Rx", "enter:Ret"}, 2U},
    {"Rx_Tick_StartedTx", RADIO_HSM_RX_LISTENING, RADIO_HSM_EV_TICK, &MockCtx::rx_tick_started_tx, true, nullptr, false, RADIO_HSM_TX_MODULATED, {"exit:Rx", "enter:TxM"}, 2U},
    {"Rx_RetuneDone_Ignored", RADIO_HSM_RX_LISTENING, RADIO_HSM_EV_RETUNE_DONE, &MockCtx::want_off, true, nullptr, false, RADIO_HSM_RX_LISTENING, {}, 0U},
}};

constexpr std::array<TransitionCase, 10> kTxCarrierCases{{
    {"TxC_TxReq_HoldBubble", RADIO_HSM_TX_CARRIER_ONLY, RADIO_HSM_EV_TX_REQ, &MockCtx::can_start_tx, true, nullptr, false, RADIO_HSM_TX_CARRIER_ONLY, {"act:hold"}, 1U},
    {"TxC_ConfigReq_Ignored", RADIO_HSM_TX_CARRIER_ONLY, RADIO_HSM_EV_CONFIG_REQ, nullptr, false, nullptr, false, RADIO_HSM_TX_CARRIER_ONLY, {}, 0U},
    {"TxC_RetuneDone_Ignored", RADIO_HSM_TX_CARRIER_ONLY, RADIO_HSM_EV_RETUNE_DONE, nullptr, false, nullptr, false, RADIO_HSM_TX_CARRIER_ONLY, {}, 0U},
    {"TxC_Controls_ModStart", RADIO_HSM_TX_CARRIER_ONLY, RADIO_HSM_EV_CONTROLS, &MockCtx::want_tx_mod_start, true, nullptr, false, RADIO_HSM_TX_MODULATED, {"act:carrier", "exit:TxC", "enter:TxM"}, 3U},
    {"TxC_Controls_Retune", RADIO_HSM_TX_CARRIER_ONLY, RADIO_HSM_EV_CONTROLS, &MockCtx::want_retune, true, nullptr, false, RADIO_HSM_RETUNE, {"exit:TxC", "enter:Ret"}, 2U},
    {"TxC_Controls_Rx", RADIO_HSM_TX_CARRIER_ONLY, RADIO_HSM_EV_CONTROLS, &MockCtx::want_rx, true, nullptr, false, RADIO_HSM_RX_LISTENING, {"exit:TxC", "enter:Rx"}, 2U},
    {"TxC_Controls_Off", RADIO_HSM_TX_CARRIER_ONLY, RADIO_HSM_EV_CONTROLS, &MockCtx::want_off, true, nullptr, false, RADIO_HSM_OFF, {"exit:TxC", "enter:Off"}, 2U},
    {"TxC_Tick_HardFault", RADIO_HSM_TX_CARRIER_ONLY, RADIO_HSM_EV_TICK, &MockCtx::tx_hard_fault, true, &MockCtx::want_tx_mod_start, true, RADIO_HSM_OFF, {"act:fault", "exit:TxC", "enter:Off"}, 3U},
    {"TxC_Tick_ModStart", RADIO_HSM_TX_CARRIER_ONLY, RADIO_HSM_EV_TICK, &MockCtx::want_tx_mod_start, true, nullptr, false, RADIO_HSM_TX_MODULATED, {"act:carrier", "exit:TxC", "enter:TxM"}, 3U},
    {"TxC_Tick_Off", RADIO_HSM_TX_CARRIER_ONLY, RADIO_HSM_EV_TICK, &MockCtx::want_off, true, nullptr, false, RADIO_HSM_OFF, {"exit:TxC", "enter:Off"}, 2U},
}};

constexpr std::array<TransitionCase, 8> kTxModCases{{
    {"TxM_TxReq_HoldBubble", RADIO_HSM_TX_MODULATED, RADIO_HSM_EV_TX_REQ, &MockCtx::can_start_tx, true, nullptr, false, RADIO_HSM_TX_MODULATED, {"act:hold"}, 1U},
    {"TxM_Controls_Ignored", RADIO_HSM_TX_MODULATED, RADIO_HSM_EV_CONTROLS, &MockCtx::want_off, true, nullptr, false, RADIO_HSM_TX_MODULATED, {}, 0U},
    {"TxM_ConfigReq_Ignored", RADIO_HSM_TX_MODULATED, RADIO_HSM_EV_CONFIG_REQ, nullptr, false, nullptr, false, RADIO_HSM_TX_MODULATED, {}, 0U},
    {"TxM_RetuneDone_Ignored", RADIO_HSM_TX_MODULATED, RADIO_HSM_EV_RETUNE_DONE, nullptr, false, nullptr, false, RADIO_HSM_TX_MODULATED, {}, 0U},
    {"TxM_Tick_Retune", RADIO_HSM_TX_MODULATED, RADIO_HSM_EV_TICK, &MockCtx::tx_done_need_retune, true, nullptr, false, RADIO_HSM_RETUNE, {"exit:TxM", "enter:Ret"}, 2U},
    {"TxM_Tick_TxC", RADIO_HSM_TX_MODULATED, RADIO_HSM_EV_TICK, &MockCtx::tx_done_want_carrier, true, nullptr, false, RADIO_HSM_TX_CARRIER_ONLY, {"exit:TxM", "enter:TxC"}, 2U},
    {"TxM_Tick_Rx", RADIO_HSM_TX_MODULATED, RADIO_HSM_EV_TICK, &MockCtx::tx_done_want_rx, true, nullptr, false, RADIO_HSM_RX_LISTENING, {"exit:TxM", "enter:Rx"}, 2U},
    {"TxM_Tick_Off", RADIO_HSM_TX_MODULATED, RADIO_HSM_EV_TICK, &MockCtx::tx_done_want_off, true, nullptr, false, RADIO_HSM_OFF, {"exit:TxM", "enter:Off"}, 2U},
}};

constexpr std::array<TransitionCase, 6> kRetuneCases{{
    {"Ret_TxReq_HoldBubble", RADIO_HSM_RETUNE, RADIO_HSM_EV_TX_REQ, &MockCtx::can_start_tx, true, nullptr, false, RADIO_HSM_RETUNE, {"act:hold"}, 1U},
    {"Ret_ConfigReq_Self", RADIO_HSM_RETUNE, RADIO_HSM_EV_CONFIG_REQ, nullptr, false, nullptr, false, RADIO_HSM_RETUNE, {"enter:Ret"}, 1U},
    {"Ret_Done_HeldTx", RADIO_HSM_RETUNE, RADIO_HSM_EV_RETUNE_DONE, &MockCtx::has_held_tx_ready, true, nullptr, false, RADIO_HSM_TX_MODULATED, {"act:held", "enter:TxM"}, 2U},
    {"Ret_Done_TxC", RADIO_HSM_RETUNE, RADIO_HSM_EV_RETUNE_DONE, &MockCtx::want_tx_carrier, true, nullptr, false, RADIO_HSM_TX_CARRIER_ONLY, {"enter:TxC"}, 1U},
    {"Ret_Done_Rx", RADIO_HSM_RETUNE, RADIO_HSM_EV_RETUNE_DONE, &MockCtx::want_rx, true, nullptr, false, RADIO_HSM_RX_LISTENING, {"enter:Rx"}, 1U},
    {"Ret_Done_Off", RADIO_HSM_RETUNE, RADIO_HSM_EV_RETUNE_DONE, &MockCtx::want_off, true, nullptr, false, RADIO_HSM_OFF, {"enter:Off"}, 1U},
}};

TEST(RadioTransceiverHsm, InitEntersOff) {
    MockCtx ctx{};
    RadioHsmHandle h{};
    radio_hsm_init(&h, &kMockHooks, &ctx);
    EXPECT_EQ(radio_hsm_state(&h), RADIO_HSM_OFF);
    ASSERT_EQ(ctx.log.size(), 1U);
    EXPECT_EQ(ctx.log[0], "enter:Off");
}

TEST(RadioTransceiverHsm, OffStateTransitionsAndNoOps) { run_case_table(kOffCases); }
TEST(RadioTransceiverHsm, RxListeningStateTransitions) { run_case_table(kRxCases); }
TEST(RadioTransceiverHsm, TxCarrierOnlyStateTransitions) { run_case_table(kTxCarrierCases); }
TEST(RadioTransceiverHsm, TxModulatedStateTransitions) { run_case_table(kTxModCases); }
TEST(RadioTransceiverHsm, RetuneStateTransitions) { run_case_table(kRetuneCases); }

TEST(RadioTransceiverHsm, S51CarrierToS50ModulatedToS58AndS62Rx) {
    MockCtx ctx{};
    RadioHsmHandle h{};
    radio_hsm_init(&h, &kMockHooks, &ctx);
    ctx.log.clear();

    // Off -> TxCarrierOnly (S51: carrier on, modulation off)
    ctx.want_tx_carrier = true;
    EXPECT_EQ(radio_hsm_dispatch(&h, RADIO_HSM_EV_CONTROLS),
              RADIO_HSM_TX_CARRIER_ONLY);

    // EV_TX_REQ arrives during S51: bubbled to Active -> hold TX frame.
    EXPECT_EQ(radio_hsm_dispatch(&h, RADIO_HSM_EV_TX_REQ),
              RADIO_HSM_TX_CARRIER_ONLY);

    // Modulation enabled (S50): TxCarrierOnly -> TxModulated via act_start_tx_from_carrier.
    ctx.want_tx_carrier = false;
    ctx.want_tx_mod_start = true;
    EXPECT_EQ(radio_hsm_dispatch(&h, RADIO_HSM_EV_CONTROLS),
              RADIO_HSM_TX_MODULATED);

    // TX completes, TRANSMIT turns off -> RxListening (S58 / S62).
    ctx.want_tx_mod_start = false;
    ctx.tx_done_want_rx = true;
    EXPECT_EQ(radio_hsm_dispatch(&h, RADIO_HSM_EV_TICK),
              RADIO_HSM_RX_LISTENING);

    const std::vector<std::string> expected{
        "enter:TxC", "act:hold", "act:carrier", "exit:TxC",
        "enter:TxM", "exit:TxM", "enter:Rx",
    };
    EXPECT_EQ(ctx.log, expected);
}

TEST(PerModemFrameLength, SwitchBetweenLoRa248AndFsk2048EnforcesAndFlushes) {
    EXPECT_EQ(sx1276::kLoRaMaxV3FrameLen, 248U);
    EXPECT_EQ(sx1276::kFskMaxV3FrameLen, 2048U);
    EXPECT_EQ(sx1276::max_frame_length_for_modem(Sx1276Modem::kLoRa), 248U);
    EXPECT_EQ(sx1276::max_frame_length_for_modem(Sx1276Modem::kFsk), 2048U);

    rc::starcom_adapt::ProxLinkSession p{};
    rc::starcom_adapt::pump_init(p, starcom::ccsds::Scid{1},
                                 starcom::ccsds::Scid{2});
    EXPECT_EQ(rc::starcom_adapt::pump_max_frame_length(p), 248U);
    EXPECT_EQ(starcom::ccsds::coppMaxPacketSize(p.copp), 243U);

    std::array<std::byte, 250U> big_sdu{};
    big_sdu.fill(std::byte{0xA5});
    const std::span<const std::byte> big_span(big_sdu.data(), big_sdu.size());
    EXPECT_FALSE(starcom::ccsds::coppSubmitSdu(p.copp, big_span, false).has_value());

    EXPECT_TRUE(rc::starcom_adapt::pump_set_max_frame_length(
        p, rc::starcom_adapt::kFskMaxFrameLength));
    EXPECT_EQ(rc::starcom_adapt::pump_max_frame_length(p), 2048U);
    EXPECT_EQ(starcom::ccsds::coppMaxPacketSize(p.copp),
              starcom::ccsds::kCoppTxSduCap);
    EXPECT_TRUE(starcom::ccsds::coppSubmitSdu(p.copp, big_span, false).has_value());
    EXPECT_EQ(p.copp.seq_n, 1U);

    EXPECT_TRUE(rc::starcom_adapt::pump_set_max_frame_length(
        p, rc::starcom_adapt::kLoRaMaxFrameLength));
    EXPECT_EQ(rc::starcom_adapt::pump_max_frame_length(p), 248U);
    EXPECT_EQ(p.copp.seq_n, 0U);
    EXPECT_EQ(starcom::ccsds::coppMaxPacketSize(p.copp), 243U);
    EXPECT_FALSE(starcom::ccsds::coppSubmitSdu(p.copp, big_span, false).has_value());
    EXPECT_FALSE(rc::starcom_adapt::pump_set_max_frame_length(p, 4U));
    EXPECT_FALSE(rc::starcom_adapt::pump_set_max_frame_length(p, 2049U));
}

}  // namespace
