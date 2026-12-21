#!/usr/bin/env python3
"""Compile actual driver functions and check Nooelec wire traces (Python + g++ only).

Run: python3 tests/scripts/test_nooelec_runtime_trace.py
USB, scheduling and time are mocked. The public retune and streaming control APIs run on the host.
"""
import os
from pathlib import Path
import re
import subprocess
import tempfile

ROOT = Path(__file__).resolve().parents[2]
FUNCTIONS = """ctrl_submit esp_rtl_sdr_get_tuner_gains esp_rtl_sdr_set_offset_tuning esp_rtl_sdr_get_offset_tuning_state apply_freq_correction_hz encode_r820_pll tuner_i2c_value_for_handle
map_tuner_record_for_profile run_record run_records run_profile_demod_if_restore
run_v3_direct_tune run_v3_enter_direct run_v3_tuner_reinit run_nooelec_gain_restore run_v3_leave_direct
trace_e4000_start_state run_e4000_masked_write run_e4000_gain run_e4000_initialize_tuner run_init_table e4000_sample_rate_record_allowed rtl_tuner_driver_for_profile run_e4000_set_zero_if run_e4000_tune run_tune run_profile_tune frontend_rf_hz apply_r820t2_gain_records apply_gain_records
apply_tuner_agc_auto_records apply_rtl_agc_records run_bandwidth_program
control_rf_hz sideband_pending notify_delivery_locked run_acquisition_fifo_reset
run_retune finish_retune apply_pending_retune request_retune esp_rtl_sdr_retune_hz
esp_rtl_sdr_retune_with_gain_hz apply_pending_sideband_ep0 apply_profile_gain_mode
esp_rtl_sdr_set_tuner_gain esp_rtl_sdr_set_tuner_gain_mode esp_rtl_sdr_set_bias_tee
esp_rtl_sdr_set_rtl_agc esp_rtl_sdr_set_tuner_bandwidth""".split()


def extract(source, name):
    # A definition has no ';' in its signature; bodies end at a column-zero brace.
    prefix = (r"esp_err_t " if name.startswith("esp_rtl_sdr_") else
              r"const RtlTunerDriver \*" if name == "rtl_tuner_driver_for_profile" else "static ")
    pattern = rf"^{prefix}[^;{{}}]*?\b{re.escape(name)}\([^;{{}}]*\)\s*\{{"
    matches = list(re.finditer(pattern, source, re.MULTILINE))
    if len(matches) != 1:
        raise RuntimeError(f"Expected one definition of {name}, found {len(matches)}")
    start = matches[0]
    end = re.search(r"^}\s*$", source[start.end():], re.MULTILINE)
    if end is None:
        raise RuntimeError(f"Missing column-zero closing brace for {name}")
    signature = source[start.start():start.end() - 1].strip()
    declaration = re.sub(r"\s*=\s*(?:0|nullptr)(?=\s*[,)]\s*)", "", signature) + ";"
    return declaration, source[start.start():start.end() + end.end()]


HARNESS = r'''
#include "esp_rtl_sdr_acquisition.h"
#include <cmath>
#include <utility>
#include <cstdio>
#include <cstdlib>
#include <cstring>
#include <iterator>
#include <vector>
#include "rtl_profile.hpp"
#include "rtl_tuner.hpp"
#include "e4000.hpp"
#include "r820t2_band.hpp"
#include "transfers_blog_v3.hpp"
#include "transfers_blog_v4.hpp"
#include "measured_gain_bias_v4.hpp"
#include "measured_v4l_frontend.hpp"
#include "measured_tuner_bandwidth.hpp"
#include "gain_r820t2.hpp"
#define ESP_FAIL (-1)
#define ESP_LOGI(...) ((void)0)
#define ESP_LOGW(...) ((void)0)
#define ESP_LOGE(...) ((void)0)
#define RTL_LOGW(...) ((void)0)
#define RTL_LOGI(...) ((void)0)
#define RTL_LOGE(...) ((void)0)
#define RTL_LOGD(...) ((void)0)
#define pdMS_TO_TICKS(x) (x)
static unsigned checks = 0;
#define CHECK(x) do { ++checks; if (!(x)) { std::fprintf(stderr, "line %d: %s\n", __LINE__, #x); std::exit(1); } } while (0)
static int64_t esp_timer_get_time() { return 0; }
static void vTaskDelay(int) {}
struct TestGate {
    bool busy = false;
    bool exchange(bool value) { return std::exchange(busy, value); }
    void operator=(bool value) { busy = value; }
    operator bool() const { return busy; }
};
struct TestAcquisition { bool configuration_certain = true; };
struct esp_rtl_sdr_handle {
    esp_rtl_sdr_config_t cfg{};
    esp_rtl_sdr_metrics_t metrics{};
    TestAcquisition *acquisition = nullptr;
    TestGate ep0_sideband_busy;
    bool paired_retune = false, destroying = false, tasks_run = true, iface_claimed = true;
    void *delivery_task = reinterpret_cast<void *>(3), *filled_q = nullptr;
    uint32_t live_urbs = 6;
    bool ep_stall_recover = false;
    uint32_t pending_retune_hz = 0, sample_rate_sps = 960000, bandwidth_requested_hz = 0;
    bool pending_gain = false, pending_gain_mode = false, pending_bandwidth = false;
    bool pending_bias = false, pending_bias_enable = false, pending_rtl_agc = false, pending_rtl_agc_enable = false;
    bool bandwidth_applied_valid = false, frontend_applied_valid = false;
    int pending_gain_tenth = 0;
    esp_rtl_sdr_gain_mode_t pending_gain_mode_val = ESP_RTL_SDR_GAIN_MODE_MANUAL;
    void *dev = reinterpret_cast<void *>(1);
    void *ctrl_xfer = reinterpret_cast<void *>(1), *ctrl_mutex = reinterpret_cast<void *>(1);
    bool device_gone = false;
    RtlProfileId profile = RtlProfileId::NooelecSmartV5;
    esp_rtl_sdr_state_t state = ESP_RTL_SDR_STATE_IDLE;
    uint32_t device_caps = 0;
    bool streaming = false, pause_resubmit = false;
    esp_err_t last_error = ESP_OK;
    uint32_t frequency_hz = 99100000, preferred_frequency_hz = 99100000;
    int32_t freq_correction_ppm = 0;
    uint32_t last_pll_if_hz = 0, last_lo_hz = 0;
    bool e4000_offset_requested = false;
    uint32_t e4000_rate_sps = 2400000, e4000_offset_applied_hz = 0;
    bool ctrl_stall = false, bias_tee_want = false, tuner_auto_applied = false;
    bool rtl_agc_want = false;
    uint32_t tuner_reg_known = 0;
    uint8_t tuner_reg_val[32] = {}, tuner_reg05_low_bits = 3, tuner_reg07 = 0x75;
    esp_rtl_sdr_gain_mode_t gain_mode = ESP_RTL_SDR_GAIN_MODE_AUTO;
    int gain_tenth_db = 0;
};
static void set_error_unlocked(esp_rtl_sdr_handle *h, esp_err_t err) { h->last_error = err; }
static bool api_lock_ok = true;
static esp_err_t api_reentrant = ESP_OK;
constexpr int kQueryLockTicks = 1;
struct HandleLock {
    inline static bool held = false;
    bool owned = api_lock_ok;
    HandleLock(esp_rtl_sdr_handle *, int = 0) { CHECK(!held); held = owned; }
    bool ok() const { return owned; }
    void release() { if (owned) held = owned = false; }
    ~HandleLock() { release(); }
};
static bool handle_ok(esp_rtl_sdr_handle *h) { return h != nullptr; }
static esp_err_t check_not_reentrant(esp_rtl_sdr_handle *) { return api_reentrant; }
constexpr size_t kDemodBringupRecordCount = 86;
static std::vector<RtlControlRecord> wire;
static size_t fail_transfer = 0;
static bool fail_all_transfers = false;
static uint8_t e4000_registers[256] = {};
static uint8_t e4000_pointer = 0;
static int ignored_e4000_write = -1;
static int fail_gain_reg = -1;
static unsigned pauses, resumes, epochs, notifications, retuned;
static bool drain_ok = true, resume_ok = true;
static uint32_t epoch_flags, event_hz;
static void (*during_drain)(esp_rtl_sdr_handle *);
static bool bulk_pause_and_drain(esp_rtl_sdr_handle *h) {
    CHECK(!HandleLock::held && h->ep0_sideband_busy);
    ++pauses;
    h->pause_resubmit = true;
    if (drain_ok) h->live_urbs = 0;
    if (during_drain) during_drain(h);
    return drain_ok;
}
static void bulk_resume(esp_rtl_sdr_handle *h) {
    CHECK(!HandleLock::held && h->ep0_sideband_busy);
    ++resumes;
    h->pause_resubmit = false;
    if (resume_ok) h->live_urbs = 6;
}
static bool acquisition_epoch(esp_rtl_sdr_handle *h, uint32_t flags, bool certain) {
    if (h->acquisition) {
        ++epochs;
        epoch_flags = flags;
        h->acquisition->configuration_certain = certain;
    }
    return true;
}
static void xTaskNotifyGive(void *task) {
    CHECK(HandleLock::held && task == reinterpret_cast<void *>(3));
    ++notifications;
}
constexpr bool pdTRUE = true;
static unsigned waits;
static void ulTaskNotifyTake(bool clear, unsigned timeout) {
    CHECK(clear && timeout == 50 && !HandleLock::held);
    ++waits;
}
static void bulk_recover_stall(esp_rtl_sdr_handle *) { std::abort(); }
static void emit_after_unlock(esp_rtl_sdr_handle *h, esp_rtl_sdr_event_t event, const void *payload,
                              esp_rtl_sdr_event_cb_t cb, void *ctx) {
    CHECK(!HandleLock::held && !h->ep0_sideband_busy && !h->paired_retune);
    cb(event, payload, ctx);
}
static esp_err_t apply_bandwidth_transaction(esp_rtl_sdr_handle *,uint32_t,uint32_t) { std::abort(); }
static esp_err_t apply_bias_records(esp_rtl_sdr_handle *,bool) { std::abort(); }
static esp_err_t run_bias_gpio_records(esp_rtl_sdr_handle *,bool) { std::abort(); }

static esp_err_t wire_submit(esp_rtl_sdr_handle *, uint8_t type, uint8_t,
    uint16_t value, uint16_t index, const uint8_t *data, uint8_t length, bool, uint8_t *response=nullptr, uint16_t response_length=0) {
    CHECK(!HandleLock::held && length <= 8);
    if (index == 0x0610 && length == 2 && data[0] == fail_gain_reg) return ESP_FAIL;
    RtlControlRecord r{value, index, type, length, {}};
    if (fail_all_transfers) { wire.push_back(r); return ESP_FAIL; }
    if (response) {
        CHECK(response_length==1 && length==1 && index==0x0600);
        wire.push_back(r);
        if(fail_transfer==wire.size()) return ESP_FAIL;
        *response=e4000_registers[e4000_pointer];return ESP_OK;
    }
    if (length) std::memcpy(r.data, data, length);
    wire.push_back(r);
    if (value==0x00c8 && index==0x0610 && length) {
        e4000_pointer=data[0];
        if (length==2 && data[0]!=ignored_e4000_write) e4000_registers[data[0]]=data[1];
    }
    return fail_transfer == wire.size() ? ESP_FAIL : ESP_OK;
}
static bool hf_direct_route(const esp_rtl_sdr_handle *h, uint32_t) {
    CHECK(h->profile == RtlProfileId::NooelecSmartV5); return false;
}
template <typename... Args>
static esp_err_t run_band_frontend(esp_rtl_sdr_handle *h, uint32_t, Args...) {
    CHECK(h->profile == RtlProfileId::NooelecSmartV5); return ESP_OK;
}
static esp_err_t ctrl_submit_device(esp_rtl_sdr_handle *, void *, uint8_t, uint8_t,
    uint16_t value, uint16_t index, const uint8_t *, uint16_t length, bool,
    uint8_t *response, size_t capacity) {
    CHECK(value == 0x00c8 && index == 0x0600 && length == 1 && capacity == 1);
    RtlControlRecord r{value,index,0xc0,1,{}};wire.push_back(r);
    if (fail_transfer==wire.size()) return ESP_FAIL;
    *response=e4000_registers[e4000_pointer]; return ESP_OK;
}
using usb_device_handle_t = void *;
constexpr int portMAX_DELAY=1;
static esp_rtl_sdr_handle *disconnect_on_lock=nullptr;
static int control_lock_depth=0;
static void xSemaphoreTake(void *,int) {
    CHECK(control_lock_depth==0);++control_lock_depth;
    if(disconnect_on_lock){disconnect_on_lock->device_gone=true;disconnect_on_lock->dev=nullptr;disconnect_on_lock=nullptr;}
}
static void xSemaphoreGive(void *) { CHECK(control_lock_depth==1);--control_lock_depth; }
static esp_err_t ctrl_transfer_locked(esp_rtl_sdr_handle *h,void *dev,uint8_t bm,uint8_t req,
 uint16_t value,uint16_t index,const uint8_t *data,uint16_t len,bool stall,uint8_t *response,uint16_t response_len) {
 CHECK(control_lock_depth==1 && dev!=nullptr);
 return wire_submit(h,bm,req,value,index,data,static_cast<uint8_t>(len),stall,response,response_len);
}
// ACTUAL_DRIVER_FUNCTIONS
// ACTUAL_START_RESTORE
// ACTUAL_READ_DELIVERY
static int last_tuner(uint8_t reg) {
    for (auto i = wire.rbegin(); i != wire.rend(); ++i) {
        if (i->request_type != 0x40 || i->index != 0x0610 || i->value != 0x0034 || i->length < 2) continue;
        const int offset = int(reg) - i->data[0] + 1;
        if (offset >= 1 && offset < i->length) return i->data[offset];
    }
    return -1;
}
static void gain(int r05, int r07, int r0c) {
    CHECK(last_tuner(5) == r05); CHECK(last_tuner(7) == r07); CHECK(last_tuner(12) == r0c);
}
static bool same(const RtlControlRecord &a, const RtlControlRecord &b) {
    return a.value == b.value && a.index == b.index && a.request_type == b.request_type &&
           a.length == b.length && std::memcmp(a.data, b.data, b.length) == 0;
}
static void records_seen(const RtlControlRecord *expected, size_t count) {
    for (size_t i = 0; i + count <= wire.size(); ++i) {
        size_t j = 0; while (j < count && same(wire[i + j], expected[j])) ++j;
        if (j == count) { CHECK(true); return; }
    }
    CHECK(false);
}
static void if_bytes(int hi, int mid, int lo) {
    const int expected[] = {hi, mid, lo};
    for (unsigned j = 0; j < 3; ++j) {
        size_t found = wire.size();
        for (size_t i = 0; i < wire.size(); ++i)
            if (wire[i].value == ((0x19 + j) << 8 | 0x20) && wire[i].index == 0x0011 && wire[i].request_type == 0x40) found = i;
        CHECK(found + 1 < wire.size()); CHECK(wire[found].length == 1); CHECK(wire[found].data[0] == expected[j]);
        const auto &settle = wire[found + 1];
        CHECK(settle.value == 0x0120 && settle.index == 0x000a && settle.request_type == 0xc0 && settle.length == 1);
    }
}
static void q_route() {
    CHECK(wire.size() >= 16);
    const size_t base = wire.size() - 16;
    for (size_t i = 0; i < 8; ++i) CHECK(same(wire[base + i], kBlogV3DirectEnable[i]));
    CHECK(wire[base + 8].value == 0x0120 && wire[base + 8].data[0] == 0x10);
    if_bytes(0x3c, 0x71, 0xc8); // Expected exact-Hz Q NCO at 1.6 MHz, zero ppm.
    for (const auto &r : wire) {
        CHECK(r.value != 0x3001 && r.value != 0x3003 && r.value != 0x3004);
        if (r.index == 0x0610 || r.index == 0x0600) CHECK((r.value & 0xff) == 0x34);
    }
}
static void test_live_controls() {
    esp_rtl_sdr_handle h;
    TestAcquisition metadata;
    h.acquisition = &metadata;
    h.cfg.delivery_mode = ESP_RTL_SDR_DELIVERY_READ;
    h.cfg.event_cb = [](esp_rtl_sdr_event_t event, const void *payload, void *) {
        CHECK(event == ESP_RTL_SDR_EVT_RETUNED);
        ++retuned;
        event_hz = *static_cast<const uint32_t *>(payload);
    };
    h.device_caps = rtl_profile_device_capabilities(h.profile);
    constexpr uint32_t vhf = 108160000, uhf = 334760000;
    auto pair = [&](uint32_t rf, int gain) { return esp_rtl_sdr_retune_with_gain_hz(&h, rf, gain); };
    CHECK(pair(vhf, 364) == ESP_RTL_SDR_ERR_NOT_STREAMING);
    h.streaming = true; h.state = ESP_RTL_SDR_STATE_STREAMING;
    CHECK(pair(0, 364) == ESP_RTL_SDR_ERR_BAD_FREQ);
    CHECK(pair(1600000, 364) == ESP_RTL_SDR_ERR_UNSUPPORTED);
    api_reentrant = ESP_RTL_SDR_ERR_REENTRANT;
    CHECK(pair(vhf, 364) == ESP_RTL_SDR_ERR_REENTRANT);
    CHECK(esp_rtl_sdr_retune_hz(&h, vhf) == ESP_OK && notifications == 1);
    api_reentrant = ESP_OK;
    CHECK(pair(uhf, 364) == ESP_RTL_SDR_ERR_BUSY && h.pending_retune_hz == vhf);
    CHECK(!pauses && wire.empty());
    read_delivery_pass(&h);
    CHECK(waits == 1 && epoch_flags == ESP_RTL_SDR_ACQ_RETUNE);
    CHECK(esp_rtl_sdr_set_tuner_gain(&h, 364) == ESP_OK && notifications == 2);
    CHECK(pair(uhf, 372) == ESP_RTL_SDR_ERR_BUSY && h.pending_gain);
    read_delivery_pass(&h);
    CHECK(waits == 2 && epoch_flags == ESP_RTL_SDR_ACQ_CONTROL);
    for (const auto &step : kR820T2GainSteps) {
        const uint32_t target = h.frequency_hz == vhf ? uhf : vhf;
        wire.clear(); pauses = resumes = epochs = retuned = 0;
        CHECK(pair(target, step.tenth_db) == ESP_OK);
        CHECK(pauses == 1 && resumes == 1 && epochs == 1 && retuned == 1 && event_hz == target);
        CHECK(epoch_flags == (ESP_RTL_SDR_ACQ_RETUNE | ESP_RTL_SDR_ACQ_CONTROL));
        CHECK(h.frequency_hz == target && h.metrics.frequency_hz == target && h.gain_tenth_db == step.tenth_db);
        CHECK(h.gain_mode == ESP_RTL_SDR_GAIN_MODE_MANUAL && !sideband_pending(&h));
        const size_t n = wire.size();
        CHECK(n >= 5 && wire[n-5].data[0] == 5 && wire[n-4].data[0] == 7 && wire[n-3].data[0] == 12);
        CHECK(wire[n-2].value == 0x2148 && wire[n-2].data[0] == 0x10);
        CHECK(wire[n-1].value == 0x2148 && wire[n-1].data[0] == 0);
        gain(step.reg05, step.reg07, 0x68);
    }
    during_drain = [](esp_rtl_sdr_handle *p) {
        CHECK(esp_rtl_sdr_retune_with_gain_hz(p, uhf, 0) == ESP_RTL_SDR_ERR_BUSY);
        CHECK(esp_rtl_sdr_set_tuner_gain(p, 0) == ESP_RTL_SDR_ERR_BUSY);
        CHECK(esp_rtl_sdr_retune_hz(p, uhf) == ESP_OK);
    };
    CHECK(pair(vhf, 365) == ESP_OK && h.gain_tenth_db == 364);
    CHECK(h.frequency_hz == vhf && h.pending_retune_hz == uhf && notifications == 3);
    during_drain = nullptr;
    CHECK(apply_pending_retune(&h) == ESP_OK && h.frequency_hz == uhf);
    CHECK(esp_rtl_sdr_set_tuner_gain_mode(&h, ESP_RTL_SDR_GAIN_MODE_AUTO) == ESP_OK);
    CHECK(esp_rtl_sdr_set_rtl_agc(&h, true) == ESP_OK && notifications == 5);
    h.sample_rate_sps = 2400000;
    CHECK(esp_rtl_sdr_set_tuner_bandwidth(&h, 300000) == ESP_OK && notifications == 6);
    h.pending_bandwidth = false;
    h.sample_rate_sps = 960000;
    drain_ok = false;
    during_drain = [](esp_rtl_sdr_handle *p) { CHECK(esp_rtl_sdr_set_tuner_gain(p, 402) == ESP_OK); };
    CHECK(apply_pending_sideband_ep0(&h) == ESP_RTL_SDR_ERR_TIMEOUT);
    CHECK(h.pending_gain && !h.pending_gain_mode && h.pending_rtl_agc && !h.ep0_sideband_busy);
    drain_ok = true; during_drain = nullptr;
    CHECK(apply_pending_sideband_ep0(&h) == ESP_OK && h.gain_tenth_db == 402);
    CHECK(!sideband_pending(&h) && notifications == 7);
    auto other = h;
    other.profile = RtlProfileId::BlogV3;
    other.device_caps = rtl_profile_device_capabilities(other.profile);
    CHECK(esp_rtl_sdr_set_bias_tee(&other, false) == ESP_OK && notifications == 8);
    other.cfg.delivery_mode = ESP_RTL_SDR_DELIVERY_BOTH;
    CHECK(esp_rtl_sdr_set_tuner_gain(&other, 364) == ESP_OK && notifications == 8);
    other.cfg.delivery_mode = ESP_RTL_SDR_DELIVERY_READ;
    other.delivery_task = nullptr;
    CHECK(esp_rtl_sdr_set_tuner_gain(&other, 372) == ESP_OK && notifications == 8);

    // No success event or resume on a partial gain write, FIFO failure or failed drain.
    for (int failure = 0; failure < 3; ++failure) {
        auto failed = h;
        wire.clear(); epochs = resumes = retuned = 0;
        drain_ok = failure != 0;
        fail_gain_reg = failure == 1 ? 7 : -1;
        if (failure == 2) {
            auto reference = h;
            CHECK(esp_rtl_sdr_retune_with_gain_hz(&reference, vhf, 297) == ESP_OK);
            fail_transfer = wire.size();
            wire.clear(); epochs = resumes = retuned = 0;
        }
        CHECK(esp_rtl_sdr_retune_with_gain_hz(&failed, vhf, 297) != ESP_OK);
        CHECK(!failed.streaming && failed.state == ESP_RTL_SDR_STATE_FAULT);
        CHECK(!failed.ep0_sideband_busy && !failed.paired_retune && !retuned && !resumes);
        CHECK(failed.frequency_hz == uhf && failed.gain_tenth_db == 402);
        if (failure) CHECK(epochs == 1 && epoch_flags == ESP_RTL_SDR_ACQ_CONTROL_FAILED && !metadata.configuration_certain);
        else CHECK(!epochs && wire.empty());
    }
    fail_transfer = 0; wire.clear();
    resume_ok = false;
    CHECK(pair(vhf, 297) == ESP_RTL_SDR_ERR_USB);
    CHECK(!retuned && !h.streaming && h.state == ESP_RTL_SDR_STATE_FAULT);
    resume_ok = true; wire.clear();
}
int main() {
    test_live_controls();
    esp_rtl_sdr_handle h;
    for (auto profile : {RtlProfileId::BlogV4, RtlProfileId::BlogV3,
                         RtlProfileId::BlogV4L, RtlProfileId::NooelecSmartV5,
                         RtlProfileId::E4000}) {
        h = {}; h.profile = profile;
        h.device_caps = rtl_profile_device_capabilities(profile);
        wire.clear();
        CHECK(actual_start_restore(&h) == ESP_OK);
        CHECK(wire.empty()); // default OFF requires no extra startup writes
        h.rtl_agc_want = true;
        CHECK(actual_start_restore(&h) == ESP_OK);
        const bool settle = profile == RtlProfileId::E4000 || profile == RtlProfileId::NooelecSmartV5;
        CHECK(wire.size() == (settle ? 2u : 1u));
        CHECK(same(wire[0], measured_v4_demod_reg_write(0x19, 0x25)));
        if (settle) CHECK(same(wire[1], kBlogV3TunerRepeaterOn[1]));
        CHECK(h.rtl_agc_want);
        wire.clear(); fail_all_transfers = true;
        CHECK(actual_start_restore(&h) == ESP_FAIL);
        CHECK(h.rtl_agc_want); // failed restore must not silently rewrite the request
        fail_all_transfers = false;
    }
    h = {};
    CHECK(run_v3_tuner_reinit(&h) == ESP_OK);
    gain(0x83, 0x75, 0xf0); CHECK(last_tuner(10) == 0xd3 && last_tuner(11) == 0x6b);
    CHECK(h.tuner_reg05_low_bits == 3 && h.tuner_reg07 == 0x75);
    CHECK(run_profile_demod_if_restore(&h) == ESP_OK); if_bytes(0x38, 0x11, 0x12);
    CHECK(run_profile_tune(&h, 99100000, 0) == ESP_OK); gain(0x83, 0x75, 0xf0);
    CHECK(run_profile_tune(&h, 100100000, 99100000) == ESP_OK); CHECK(last_tuner(12) == 0xf0);
    // Each captured gain survives a native retune and a Q -> native reinit.
    for (const auto &step : kR820T2GainSteps) {
        h = {}; wire.clear(); h.gain_mode = ESP_RTL_SDR_GAIN_MODE_MANUAL; h.gain_tenth_db = step.tenth_db;
        CHECK(apply_gain_records(&h, step.tenth_db, &h.gain_tenth_db, h.frequency_hz) == ESP_OK);
        CHECK(wire.size() == 3); gain(step.reg05, step.reg07, 0x68);
        CHECK(wire[0].data[0] == 5 && wire[1].data[0] == 7 && wire[2].data[0] == 12);
        CHECK(run_profile_tune(&h, 99100000, 0) == ESP_OK); gain(step.reg05, step.reg07, 0x68);
        wire.clear(); CHECK(run_profile_tune(&h, 1600000, 99100000) == ESP_OK); q_route();
        wire.clear(); CHECK(run_profile_tune(&h, 100100000, 1600000) == ESP_OK);
        gain(step.reg05, step.reg07, 0x68); if_bytes(0x38, 0x11, 0x12); CHECK(h.gain_tenth_db == step.tenth_db);
        records_seen(kBlogV3DirectDisable, std::size(kBlogV3DirectDisable));
    }
    // AUTO retains the prior stage nibbles, including after hot PLL/BW writes.
    h.gain_mode = ESP_RTL_SDR_GAIN_MODE_AUTO;
    wire.clear(); CHECK(apply_tuner_agc_auto_records(&h) == ESP_OK);
    h.tuner_auto_applied = true; CHECK(wire.size() == 3); gain(0x8f, 0x7e, 0x6b);
    CHECK(run_profile_tune(&h, 99100000, 100100000) == ESP_OK); gain(0x8f, 0x7e, 0x6b);
    for (uint32_t width : kMeasuredNativeBandwidths) {
        MeasuredTunerBandwidthPlan plan{}; CHECK(measured_tuner_bandwidth_plan(h.profile, 99100000, width, &plan));
        CHECK(run_bandwidth_program(&h, 99100000, 99100000, plan) == ESP_OK);
        CHECK(last_tuner(12) == 0x6b && last_tuner(10) == 0xc3 && last_tuner(11) == plan.reg0b);
        if_bytes(plan.if19, plan.if1a, plan.if1b);
        if (width == 0) if_bytes(0x3b, 0xf7, 0x78);
    }
    wire.clear(); CHECK(run_profile_tune(&h, 1600000, 99100000) == ESP_OK); q_route();
    wire.clear(); CHECK(run_profile_tune(&h, 99100000, 1600000) == ESP_OK);
    gain(0x83, 0x75, 0x6b); CHECK(h.tuner_reg05_low_bits == 3 && h.tuner_reg07 == 0x75);
    for (bool enabled : {false, true}) {
        wire.clear(); CHECK(apply_rtl_agc_records(&h, enabled) == ESP_OK); CHECK(wire.size() == 2);
        CHECK(wire[0].value == 0x1920 && wire[0].index == 0x0010 && wire[0].request_type == 0x40);
        CHECK(wire[0].length == 1 && wire[0].data[0] == (enabled ? 0x25 : 0x05));
        CHECK(wire[1].value == 0x0120 && wire[1].index == 0x000a && wire[1].request_type == 0xc0 && wire[1].length == 1);
    }
    // The tuner reinit must not write gain itself: the I2C repeater is only switched back on after
    // it, and a gain write inside it is STALLed on hardware, so every start after a manual gain failed.
    // The restore runs separately, once the repeater is on.
    h = {}; wire.clear(); h.gain_mode = ESP_RTL_SDR_GAIN_MODE_MANUAL; h.gain_tenth_db = 496;
    CHECK(run_v3_tuner_reinit(&h) == ESP_OK); gain(0x83, 0x75, 0xf0);
    wire.clear(); CHECK(run_nooelec_gain_restore(&h) == ESP_OK); gain(0x9f, 0x6e, 0x68);
    // A Q retune can cancel queued MANUAL while the old AUTO-applied flag remains.
    h.gain_mode = ESP_RTL_SDR_GAIN_MODE_MANUAL; h.gain_tenth_db = 496;
    h.tuner_auto_applied = true;
    wire.clear(); CHECK(run_profile_tune(&h, 1600000, 99100000) == ESP_OK); q_route();
    wire.clear(); CHECK(run_profile_tune(&h, 99100000, 1600000) == ESP_OK);
    gain(0x9f, 0x6e, 0x68); CHECK(!h.tuner_auto_applied);
    // R820T2 band select: the final 17/1a/1b of a native tune follow the LO (RF + 3.57 MHz), matching the registers
    // our own PC captures show the vendor DLL leaving behind (2026-10-01 band sweep, Nooelec SMArt v5).
    struct BandCase { uint32_t rf; int r17, r1a, r1b; };
    static const BandCase kBandCases[] = {
        {46130000, 0x28, 0x2a, 0xdf},   {46730000, 0x28, 0x2a, 0xbe},   {71730000, 0x20, 0x2a, 0x44},
        {96130000, 0x20, 0x2a, 0x34},   {306730000, 0x20, 0x69, 0x00},  {433920000, 0x20, 0x69, 0x00},
        {584730000, 0x20, 0x68, 0x00},  {915000000, 0x20, 0x68, 0x00},  {1090000000, 0x20, 0x68, 0x00},
    };
    for (const auto &c : kBandCases) {
        h = {}; wire.clear();
        CHECK(run_profile_tune(&h, c.rf, 0) == ESP_OK);
        CHECK(last_tuner(0x17) == c.r17); CHECK(last_tuner(0x1a) == c.r1a); CHECK(last_tuner(0x1b) == c.r1b);
    }
    // The mid-tune PLL write to 1a (0x22) keeps its autotune bit and only takes the mux bits: 0x22 at 433.92 MHz becomes 0x61.
    h = {}; wire.clear();
    CHECK(run_profile_tune(&h, 433920000, 0) == ESP_OK);
    bool pll_1a_seen = false;
    for (const auto &r : wire)
        if (r.request_type == 0x40 && r.index == 0x0610 && r.length == 2 && r.data[0] == 0x1a && r.data[1] == 0x61)
            pll_1a_seen = true;
    CHECK(pll_1a_seen);
    h = {}; h.profile=RtlProfileId::E4000; wire.clear();
    // First-party XTR capture: frames 2185/2187, 2191/2193, 2195/2199.
    for (bool enabled : {false, true, false}) {
        wire.clear();
        CHECK(apply_rtl_agc_records(&h, enabled) == ESP_OK);
        CHECK(wire.size() == 2);
        CHECK(same(wire[0], measured_v4_demod_reg_write(0x19, enabled ? 0x25 : 0x05)));
        CHECK(same(wire[1], kBlogV3TunerRepeaterOn[1]));
    }
    wire.clear();
    uint8_t read_value=0;disconnect_on_lock=&h;
    CHECK(ctrl_submit(&h,0xc0,0,0xc8,0x0600,nullptr,1,false,&read_value,1)==ESP_RTL_SDR_ERR_USB);
    CHECK(wire.empty() && control_lock_depth==0);
    h.device_gone=false;h.dev=reinterpret_cast<void *>(1);
    e4000_registers[0x1a]=0x49; e4000_registers[0x20]=0xa1;
    e4000_registers[0x16]=0xff; e4000_registers[0x17]=0xff;
    e4000_registers[0x14]=0xb0; e4000_registers[0x15]=0xc0;
    int actual=-999;
    CHECK(run_e4000_gain(&h, 420, false, &actual)==ESP_OK);
    CHECK(actual==420);
    CHECK(e4000_registers[0x1a]==0x50 && e4000_registers[0x20]==0xa0);
    CHECK(e4000_registers[0x14]==0xbe && e4000_registers[0x15]==0xc1);
    CHECK(e4000_registers[0x16]==0x81 && e4000_registers[0x17]==0xd2);
    const size_t gain_transfers=wire.size();
    size_t gain_count=0; int gains[14]{};
    h.device_caps=ESP_RTL_SDR_CAP_GAIN;
    CHECK(esp_rtl_sdr_get_tuner_gains(&h,nullptr,0,&gain_count)==ESP_OK);
    CHECK(gain_count==14);
    CHECK(esp_rtl_sdr_get_tuner_gains(&h,gains,14,&gain_count)==ESP_OK);
    CHECK(gain_count==14 && gains[0]==-10 && gains[13]==420);
    const uint8_t expected_lna[]={0,1,4,5,6,7,8,9,10,11,12,13,14,14};
    for (size_t i=0;i<14;++i) {
        wire.clear();e4000_registers[0x14]=0xb0;e4000_registers[0x15]=0xc0;
        e4000_registers[0x16]=static_cast<uint8_t>(i*17);
        e4000_registers[0x17]=static_cast<uint8_t>(255-i*11);
        const uint8_t reserved16=e4000_registers[0x16]&0x80;
        const uint8_t reserved17=e4000_registers[0x17]&0xc0;
        CHECK(run_e4000_gain(&h,gains[i],false,&actual)==ESP_OK);
        CHECK(actual==gains[i]);
        CHECK(e4000_registers[0x16]==(reserved16|0x01));
        CHECK(e4000_registers[0x17]==(reserved17|0x12));
        CHECK(e4000_registers[0x14]==(0xb0|expected_lna[i]));
        CHECK(e4000_registers[0x15]==(0xc0|(i==13?1:0)));
    }

    for (size_t i=1;i<=gain_transfers;++i) {
        wire.clear();fail_transfer=i;actual=-999;h.streaming=true;h.pause_resubmit=false;
        h.state=ESP_RTL_SDR_STATE_STREAMING;
        CHECK(run_e4000_gain(&h,190,false,&actual)==ESP_FAIL);
        CHECK(actual==-999 && wire.size()==i);
        CHECK(!h.streaming && h.pause_resubmit && h.state==ESP_RTL_SDR_STATE_FAULT);
    }
    fail_transfer=0;
    for (int reg : {0x1a,0x20,0x16,0x17,0x14,0x15}) {
        wire.clear();ignored_e4000_write=reg;
        e4000_registers[reg]=0xff;actual=-999;h.streaming=true;h.pause_resubmit=false;
        h.state=ESP_RTL_SDR_STATE_STREAMING;
        CHECK(run_e4000_gain(&h,190,false,&actual)==ESP_FAIL);
        CHECK(actual==-999 && !h.streaming && h.pause_resubmit);
        CHECK(h.state==ESP_RTL_SDR_STATE_FAULT);
    }
    ignored_e4000_write=-1;
    e4000_registers[0x1a]=0x50;e4000_registers[0x20]=0xa0;
    h.streaming=false;wire.clear();
    e4000_registers[0x16]=0xfe;e4000_registers[0x17]=0xff;
    CHECK(run_e4000_gain(&h,0,true,nullptr)==ESP_OK);
    CHECK(e4000_registers[0x16]==0x81 && e4000_registers[0x17]==0xd2);
    CHECK(e4000_registers[0x1a]==0x59 && e4000_registers[0x20]==0xa1);
    // E4000 alone enables both ADCs and zero-IF before clearing the NCO.
    h = {}; h.profile = RtlProfileId::E4000; wire.clear();
    CHECK(run_e4000_set_zero_if(&h) == ESP_OK);
    const uint16_t zero_if_regs[] = {0xb120, 0x0820, 0x1920, 0x1a20, 0x1b20};
    const uint16_t zero_if_pages[] = {0x0011, 0x0010, 0x0011, 0x0011, 0x0011};
    const uint8_t zero_if_values[] = {0x1b, 0xcd, 0, 0, 0};
    CHECK(wire.size() == 10);
    for (size_t i = 0; i < 5; ++i) {
        CHECK(wire[2*i].value == zero_if_regs[i]);
        CHECK(wire[2*i].index == zero_if_pages[i]);
        CHECK(wire[2*i].data[0] == zero_if_values[i]);
        CHECK(wire[2*i+1].value == 0x0120 && wire[2*i+1].request_type == 0xc0);
    }
    for (size_t i = 1; i <= 10; ++i) {
        wire.clear(); fail_transfer = i;
        CHECK(run_e4000_set_zero_if(&h) == ESP_FAIL);
        CHECK(wire.size() == i);
    }
    fail_transfer = 0;
    // Captured E4000 bridge address is the shifted address 00c8, not 0064.
    wire.clear();
    h.gain_mode=ESP_RTL_SDR_GAIN_MODE_MANUAL;h.gain_tenth_db=140;
    e4000_registers[0x14]=14;e4000_registers[0x15]=1;
    CHECK(run_e4000_initialize_tuner(&h) == ESP_OK);
    CHECK((e4000_registers[0x14]&0x0f)==0 && (e4000_registers[0x15]&1)==0);
    CHECK(h.gain_tenth_db==140 && h.gain_mode==ESP_RTL_SDR_GAIN_MODE_MANUAL);
    size_t tuner_writes = 0;
    for (const auto &r : wire) {
        if (r.index == 0x0610 || r.index == 0x0600) {
            CHECK(r.value == 0x00c8);
            ++tuner_writes;
        }
    }
    CHECK(tuner_writes >= 10);
    wire.clear();
    CHECK(run_e4000_tune(&h, 100000000) == ESP_OK);
    tuner_writes = 0;
    for (const auto &r : wire) {
        if (r.index == 0x0610 || r.index == 0x0600) {
            CHECK(r.value == 0x00c8);
            ++tuner_writes;
        }
    }
    CHECK(tuner_writes == 39);
    CHECK((e4000_registers[0x14]&0x0f)==8);
    CHECK(h.gain_tenth_db==140);
    const RtlControlRecord captured_vhf_bias = {0x00c8, 0x0610, 0x40, 2, {0x78, 0x03}};
    records_seen(&captured_vhf_bias, 1);
    // Enabled offset uses hardware IF once, preserving the requested IQ center.
    h.e4000_offset_requested = true; wire.clear();
    CHECK(run_e4000_tune(&h, 96100000) == ESP_OK);
    CHECK(h.last_lo_hz == 94060000);
    CHECK(h.last_pll_if_hz == 2040000);
    CHECK(h.e4000_offset_applied_hz == 2040000);
    const RtlControlRecord offset_controls[] = {
        {0x1920, 0x0011, 0x40, 1, {0x3b}},
        {0x1a20, 0x0011, 0x40, 1, {0x77}},
        {0x1b20, 0x0011, 0x40, 1, {0x78}},
        {0x00c8, 0x0610, 0x40, 2, {0x11, 0x9a}},
        {0x00c8, 0x0610, 0x40, 2, {0x12, 0x07}},
    };
    if_bytes(0x3b, 0x77, 0x78);
    records_seen(offset_controls+3, 2);
    const size_t offset_count = wire.size();
    h.freq_correction_ppm = 10; wire.clear();
    CHECK(run_e4000_tune(&h, 96100000) == ESP_OK);
    CHECK(h.last_lo_hz + h.last_pll_if_hz == 96100961);
    h.freq_correction_ppm = 0;

    for (size_t i = 1; i <= offset_count; ++i) {
        h.last_lo_hz = 123; h.last_pll_if_hz = 456;
        h.e4000_offset_applied_hz = 789;
        h.state = ESP_RTL_SDR_STATE_STREAMING; h.streaming = true; h.pause_resubmit = false;
        wire.clear(); fail_transfer = i;
        CHECK(run_e4000_tune(&h, 96100000) == ESP_FAIL);
        CHECK(wire.size() == i);
        CHECK(h.last_lo_hz == 123 && h.last_pll_if_hz == 456);
        CHECK(h.e4000_offset_applied_hz == 789);
        CHECK(h.state == ESP_RTL_SDR_STATE_FAULT);
        CHECK(!h.streaming && h.pause_resubmit);
        CHECK(h.last_error == ESP_RTL_SDR_ERR_FAULT);
    }
    fail_transfer = 0;
    h.e4000_offset_requested = false; wire.clear();
    CHECK(run_e4000_tune(&h, 96100000) == ESP_OK);
    CHECK(h.last_lo_hz == 96100000 && h.last_pll_if_hz == 0);
    const RtlControlRecord restore_filters[] = {
        {0x00c8, 0x0610, 0x40, 2, {0x11, 0xec}},
        {0x00c8, 0x0610, 0x40, 2, {0x12, 0x1f}},
    };
    records_seen(restore_filters, std::size(restore_filters));
    h.state = ESP_RTL_SDR_STATE_IDLE;
    // Public offset API contract with mocked locking; no hardware/concurrency claim.
    esp_rtl_sdr_offset_tuning_state_t state{};
    CHECK(esp_rtl_sdr_set_offset_tuning(nullptr, true) == ESP_RTL_SDR_ERR_STALE_HANDLE);
    CHECK(esp_rtl_sdr_get_offset_tuning_state(&h, nullptr) == ESP_ERR_INVALID_ARG);
    CHECK(esp_rtl_sdr_set_offset_tuning(&h, true) == ESP_RTL_SDR_ERR_UNSUPPORTED);
    h.device_caps = ESP_RTL_SDR_CAP_OFFSET_TUNING;
    CHECK(esp_rtl_sdr_set_offset_tuning(&h, true) == ESP_OK);
    CHECK(esp_rtl_sdr_get_offset_tuning_state(&h, &state) == ESP_OK);
    CHECK(state.requested && state.applied_offset_hz == 0 && state.tuner_lo_hz == 0);
    h.state = ESP_RTL_SDR_STATE_STREAMING;
    CHECK(esp_rtl_sdr_set_offset_tuning(&h, false) == ESP_RTL_SDR_ERR_BUSY);
    CHECK(h.e4000_offset_requested);
    CHECK(esp_rtl_sdr_get_offset_tuning_state(&h, &state) == ESP_OK);
    CHECK(state.tuner_lo_hz == h.last_lo_hz && state.iq_center_hz == h.frequency_hz);
    for (const auto busy : {ESP_RTL_SDR_STATE_STARTING, ESP_RTL_SDR_STATE_STOPPING,
                            ESP_RTL_SDR_STATE_FAULT}) {
        h.state = busy;
        CHECK(esp_rtl_sdr_set_offset_tuning(&h, false) == ESP_RTL_SDR_ERR_BUSY);
        CHECK(h.e4000_offset_requested);
    }
    h.state = ESP_RTL_SDR_STATE_IDLE;
    api_lock_ok = false;
    CHECK(esp_rtl_sdr_set_offset_tuning(&h, false) == ESP_RTL_SDR_ERR_TIMEOUT);
    CHECK(esp_rtl_sdr_get_offset_tuning_state(&h, &state) == ESP_RTL_SDR_ERR_TIMEOUT);
    api_lock_ok = true;
    api_reentrant = ESP_RTL_SDR_ERR_BUSY;
    CHECK(esp_rtl_sdr_set_offset_tuning(&h, false) == ESP_RTL_SDR_ERR_BUSY);
    CHECK(h.e4000_offset_requested);
    api_reentrant = ESP_OK;
    CHECK(esp_rtl_sdr_set_offset_tuning(&h, false) == ESP_OK);
    // E4000 init must release the shared USB FIFO even without acquisition metadata.
    wire.clear();
    CHECK(run_init_table(&h) == ESP_OK);
    CHECK(wire.size() >= 2);
    CHECK(wire[wire.size()-2].value == 0x2148);
    CHECK(wire[wire.size()-2].data[0] == 0x10);
    CHECK(wire.back().value == 0x2148 && wire.back().index == 0x0110);
    CHECK(wire.back().length == 2 && wire.back().data[0] == 0 && wire.back().data[1] == 0);
    const size_t init_count = wire.size();
    for (size_t i = init_count-1; i <= init_count; ++i) {
        wire.clear(); fail_transfer = i;
        CHECK(run_init_table(&h) == ESP_FAIL);
        CHECK(wire.size() == i);
    }
    fail_transfer = 0;
    std::printf("RESULT nooelec_runtime_trace passed=%u failed=0\n", checks);
}
'''


def build_harness(source):
    functions = [extract(source, name) for name in FUNCTIONS]
    code = HARNESS.replace("// ACTUAL_DRIVER_FUNCTIONS", "\n".join(
        declaration for declaration, _ in functions) + "\n" + "\n".join(
        definition for _, definition in functions))
    # Execute the actual start() fragment after frontend setup, before the first
    # bulk allocation/submission. This tests startup wiring as well as the setter.
    start = extract(source, "esp_rtl_sdr_start")[1]
    marker = 'trace_e4000_start_state(handle,"after_tune");'
    if start.count(marker) != 1:
        raise RuntimeError("Startup restore anchor changed")
    tail = start.split(marker, 1)[1]
    if "ret = alloc_bulk_pool" not in tail:
        raise RuntimeError("Startup bulk allocation anchor changed")
    fragment = tail.split("ret = alloc_bulk_pool", 1)[0]
    wrapper = ('static esp_err_t actual_start_restore(esp_rtl_sdr_handle *handle) {\n'
               'esp_err_t ret = ESP_OK; do {\n' + fragment + '\n} while (false); return ret;\n}\n')
    # Run one real READ iteration, including the wait. Omit the IQ queue path.
    delivery = extract(source, "delivery_task_fn")[1]
    loop = delivery[delivery.index("while (h->tasks_run)"):delivery.index("IqSlot *slot")]
    read_pass = ("static void read_delivery_pass(esp_rtl_sdr_handle *h) {\n"
                 + loop.replace("while (h->tasks_run)", "do") + "} while (false);\n}\n")
    return code.replace("// ACTUAL_START_RESTORE", wrapper).replace("// ACTUAL_READ_DELIVERY", read_pass)


def main():
    source = (ROOT / "src/esp_rtl_sdr.cpp").read_text(encoding="utf-8")
    code = build_harness(source)
    with tempfile.TemporaryDirectory(prefix="nooelec-runtime-") as folder:
        cpp, binary = Path(folder) / "trace.cpp", Path(folder) / "trace"
        cpp.write_text(code, encoding="utf-8")
        subprocess.run([os.environ.get("CXX", "g++"), "-std=c++17", "-O0",
                        "-I", str(ROOT / "tests/host/stubs"), "-I", str(ROOT / "include"),
                        "-I", str(ROOT / "private"), str(cpp),
                        str(ROOT / "src/esp_rtl_sdr_policy.cpp"), "-o", str(binary)], check=True)
        subprocess.run([str(binary)], check=True)


if __name__ == "__main__":
    main()
