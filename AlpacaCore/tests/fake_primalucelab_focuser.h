// AlpacaCore
// Copyright (c) 2025-2026 Joey Troy and contributors
//
// This file is part of AlpacaCore.
//
// AlpacaCore is licensed under the GNU Affero General Public License,
// version 3 or (at your option) any later version (AGPL-3.0-or-later),
// with an additional permission allowing combination with proprietary
// device-vendor SDKs. See the LICENSE file in this repository for the full
// license text and the vendor-SDK linking exception, or the license online at:
// https://www.gnu.org/licenses/agpl-3.0.html

#pragma once

// A pty-backed PrimaLuceLab focuser (SESTO SENSO 3 by default): JSON requests in, one JSON line out
// ("...\r\n"), per INDI drivers/focuser/primalucacommandset.cpp. A request is the text from '{' to its
// matching '}' (the driver sends no terminator). GOTO (SESTO SENSO 3) or MOVE_ABS (ESATTO, SESTO SENSO 2)
// starts a move that runs at speed() steps per second; STATUS reports BUSY=1 and MST "CstSpeed" meanwhile.

#include <poll.h>
#include <unistd.h>

#include <algorithm>
#include <atomic>
#include <chrono>
#include <cstdlib>
#include <mutex>
#include <optional>
#include <string>
#include <thread>
#include <vector>

#include "connect_hold_gate.h"
#include "fake_pty_write.h"

namespace alpacacore::test {

class FakePrimaLuceLabFocuser {
public:
    explicit FakePrimaLuceLabFocuser(std::string modname = "SESTOSENSO3") : pty_("FakePrimaLuceLabFocuser") {
        modname_ = std::move(modname);
        reader_ = std::thread([this] { run(); });
    }

    ~FakePrimaLuceLabFocuser() {
        stop_.store(true);
        if (reader_.joinable()) reader_.join();
    }

    FakePrimaLuceLabFocuser(const FakePrimaLuceLabFocuser&) = delete;
    FakePrimaLuceLabFocuser& operator=(const FakePrimaLuceLabFocuser&) = delete;

    std::string slave_path() const { return pty_.slave_path(); }

    /// Every request as received, in order.
    std::vector<std::string> requests() const {
        std::lock_guard<std::mutex> lock(mutex_);
        return requests_;
    }
    /// How many requests contained @p text.
    int count(const std::string& text) const {
        std::lock_guard<std::mutex> lock(mutex_);
        int n = 0;
        for (const auto& r : requests_) n += r.find(text) != std::string::npos ? 1 : 0;
        return n;
    }
    void clear_requests() {
        std::lock_guard<std::mutex> lock(mutex_);
        requests_.clear();
    }

    void set_modname(const std::string& modname) {
        std::lock_guard<std::mutex> lock(mutex_);
        modname_ = modname;
    }
    void set_submodel(const std::string& submodel) {
        std::lock_guard<std::mutex> lock(mutex_);
        submodel_ = submodel;
    }
    void set_max_position(int max) { max_.store(max); }
    void set_position(int position) {
        std::lock_guard<std::mutex> lock(mutex_);
        position_ = position;
        target_ = position;
    }
    /// External probe reading; nullopt answers -127 (no probe plugged in).
    void set_external_temperature(std::optional<double> t) {
        std::lock_guard<std::mutex> lock(mutex_);
        ext_t_ = t;
    }
    void set_motor_temperature(double t) {
        std::lock_guard<std::mutex> lock(mutex_);
        ntc_t_ = t;
    }
    /// Steps per second of a move.
    void set_speed(int steps_per_s) { speed_.store(steps_per_s); }
    /// Manual moves: a move runs until finish_move(), whatever the time (deterministic tests).
    void set_manual_moves(bool manual) { manual_.store(manual); }
    void finish_move() {
        std::lock_guard<std::mutex> lock(mutex_);
        position_ = target_;
        moving_ = false;
    }
    /// The motor stops at this position whatever the target (a stall), when set.
    void set_stall_at(std::optional<int> at) {
        std::lock_guard<std::mutex> lock(mutex_);
        stall_at_ = at;
    }
    /// STATUS reports BUSY=0 with MST "dec" for this long after a move ends (the ESATTO braking quirk).
    void set_brake_time(std::chrono::milliseconds t) {
        std::lock_guard<std::mutex> lock(mutex_);
        brake_time_ = t;
    }
    /// A hung MCU: requests are read but nothing is answered.
    void set_muted(bool muted) { muted_.store(muted); }
    /// Every reply waits this long first (a slow handshake).
    void set_reply_delay(std::chrono::milliseconds d) {
        std::lock_guard<std::mutex> lock(mutex_);
        reply_delay_ = d;
    }
    /// The MODNAME handshake reply waits this long, through connect_hold() (connect_hold_gate.h), so a
    /// contract-sweep gate can hold a connect open until it releases it.
    void set_handshake_delay(std::chrono::milliseconds d) { handshake_delay_ms_.store(static_cast<int>(d.count())); }
    /// Answer a request naming @p key with {"ERROR": ...} instead of its value.
    void set_refuse(const std::string& key) {
        std::lock_guard<std::mutex> lock(mutex_);
        refuse_ = key;
    }
    /// Send an "ERR:" line before each reply (INDI skips them).
    void set_err_lines(bool on) { err_lines_.store(on); }
    /// Garbage instead of each reply's JSON.
    void set_garbage_replies(bool on) { garbage_.store(on); }
    /// On a request containing @p text, both pty ends close before any reply: a port pulled mid-exchange.
    void set_unplug_on(const std::string& text) {
        std::lock_guard<std::mutex> lock(mutex_);
        unplug_on_ = text;
    }
    /// A USB unplug: both pty ends close, so the driver's reads and writes fail. Not reversible.
    void unplug() {
        stop_.store(true);
        if (reader_.joinable()) reader_.join();
        pty_.sever();
    }

    int position() const {
        std::lock_guard<std::mutex> lock(mutex_);
        return position_;
    }
    int target() const {
        std::lock_guard<std::mutex> lock(mutex_);
        return target_;
    }
    bool moving() const {
        std::lock_guard<std::mutex> lock(mutex_);
        return moving_;
    }

private:
    void run() {
        std::string pending;
        int depth = 0;
        char buf[128];
        auto last = std::chrono::steady_clock::now();
        while (!stop_.load()) {
            const auto now = std::chrono::steady_clock::now();
            advance(now - last);
            last = now;
            struct pollfd pfd {};
            pfd.fd = pty_.master_fd();
            pfd.events = POLLIN;
            if (poll(&pfd, 1, 5) <= 0) continue;
            const ssize_t n = read(pty_.master_fd(), buf, sizeof(buf));
            if (n <= 0) continue;
            for (ssize_t i = 0; i < n; ++i) {
                const char c = buf[i];
                if (depth == 0 && c != '{') continue;  // bytes between requests
                pending += c;
                if (c == '{') ++depth;
                if (c == '}' && --depth == 0) {
                    handle(pending);
                    pending.clear();
                }
            }
        }
    }

    void advance(std::chrono::steady_clock::duration dt) {
        std::lock_guard<std::mutex> lock(mutex_);
        if (!moving_ || manual_.load()) return;
        const auto ms = std::chrono::duration_cast<std::chrono::microseconds>(dt).count();
        carry_us_ += ms * speed_.load();
        const int steps = static_cast<int>(carry_us_ / 1000000);
        carry_us_ %= 1000000;
        int goal = target_;
        if (stall_at_) goal = *stall_at_;
        if (position_ < goal) {
            position_ = std::min(goal, position_ + steps);
        } else if (position_ > goal) {
            position_ = std::max(goal, position_ - steps);
        }
        if (position_ == goal) {
            moving_ = false;
            brake_until_ = std::chrono::steady_clock::now() + brake_time_;
        }
    }

    static bool has(const std::string& req, const std::string& key) {
        return req.find("\"" + key + "\"") != std::string::npos;
    }

    // The number after "<key>": in the request; -1 when absent.
    static long number_after(const std::string& req, const std::string& key) {
        const auto at = req.find("\"" + key + "\"");
        if (at == std::string::npos) return -1;
        auto p = req.find(':', at);
        if (p == std::string::npos) return -1;
        ++p;
        while (p < req.size() && (req[p] == ' ' || req[p] == '{' || req[p] == '"')) ++p;
        return std::strtol(req.c_str() + p, nullptr, 10);
    }

    static std::string wrap(const std::string& type, const std::string& node, const std::string& member) {
        if (node.empty()) return "{\"res\":{\"" + type + "\":{" + member + "}}}";
        return "{\"res\":{\"" + type + "\":{\"" + node + "\":{" + member + "}}}}";
    }

    std::string reply_for(const std::string& req) {
        std::lock_guard<std::mutex> lock(mutex_);
        const bool mot1 = has(req, "MOT1");
        const std::string node = mot1 ? "MOT1" : "";
        if (!refuse_.empty() && has(req, refuse_)) {
            const std::string type = has(req, "cmd") ? "cmd" : "get";
            return wrap(type, node, "\"ERROR\":\"refused " + refuse_ + "\"");
        }
        if (has(req, "srv")) {
            return wrap("srv", "",
                        "\"GET_MODEL_SUBMODEL\":\"Model = " + modname_ + ", SubModel = " + submodel_ + ", HW = 1\"");
        }
        if (has(req, "cmd")) {
            if (has(req, "GOTO") || has(req, "MOVE_ABS")) {
                const std::string key = has(req, "GOTO") ? "GOTO" : "MOVE_ABS";
                const long step = number_after(req, key == "GOTO" ? "GOTO" : "STEP");
                if (step < 0 || step > max_.load()) return wrap("cmd", "MOT1", "\"ERROR\":\"out of range\"");
                target_ = static_cast<int>(step);
                moving_ = target_ != position_;
                return wrap("cmd", "MOT1", "\"" + key + "\":\"done\"");
            }
            if (has(req, "MOT_STOP")) {
                moving_ = false;
                target_ = position_;
                return wrap("cmd", "MOT1", "\"MOT_STOP\":\"done\"");
            }
            return wrap("cmd", node, "\"ERROR\":\"unknown command\"");
        }
        // get
        if (has(req, "MODNAME")) return wrap("get", "", "\"MODNAME\":\"" + modname_ + "\"");
        if (has(req, "SN")) return wrap("get", "", "\"SN\":\"SS3-00042\"");
        if (has(req, "SWVERS")) return wrap("get", "", "\"SWVERS\":{\"SWAPP\":\"3.10.2\",\"SWWEB\":\"1.4\"}");
        if (has(req, "STATUS")) {
            const bool braking = !moving_ && std::chrono::steady_clock::now() < brake_until_;
            const std::string mst = moving_ ? "CstSpeed" : (braking ? "dec" : "stop");
            return wrap("get", "MOT1",
                        "\"STATUS\":{\"MST\":\"" + mst + "\",\"BUSY\":" + (moving_ ? "1" : "0") + ",\"OVERHEAT\":0}");
        }
        if (has(req, "ABS_POS_STEP")) {
            if (modname_.find("ESATTO") != std::string::npos && legacy_esatto_) {
                return wrap("get", "MOT1", "\"ERROR\":\"unknown\"");
            }
            return wrap("get", "MOT1", "\"ABS_POS_STEP\":" + std::to_string(position_));
        }
        if (has(req, "ABS_POS")) return wrap("get", "MOT1", "\"ABS_POS\":" + std::to_string(position_));
        if (has(req, "CAL_MAXPOS")) return wrap("get", "MOT1", "\"CAL_MAXPOS\":" + std::to_string(max_.load()));
        if (has(req, "NTC_T")) return wrap("get", "MOT1", "\"NTC_T\":\"" + std::to_string(ntc_t_) + "\"");
        if (has(req, "EXT_T")) {
            return wrap("get", "", "\"EXT_T\":\"" + std::to_string(ext_t_ ? *ext_t_ : -127.0) + "\"");
        }
        return wrap("get", node, "\"ERROR\":\"unknown key\"");
    }

    void handle(const std::string& req) {
        std::chrono::milliseconds delay{0};
        {
            std::lock_guard<std::mutex> lock(mutex_);
            requests_.push_back(req);
            delay = reply_delay_;
            if (!unplug_on_.empty() && req.find(unplug_on_) != std::string::npos) {
                stop_.store(true);  // the reader loop ends; the destructor joins it
                pty_.sever();
                return;
            }
        }
        if (muted_.load()) return;
        if (delay.count() > 0) std::this_thread::sleep_for(delay);
        if (const int hold = handshake_delay_ms_.load(); hold > 0 && has(req, "MODNAME")) {
            alpacacore::test::connect_hold(std::chrono::milliseconds(hold));  // connect_hold_gate.h
        }
        std::string out;
        if (err_lines_.load()) out += "ERR: something the driver skips\r\n";
        out += garbage_.load() ? std::string("#garbage#") : reply_for(req);
        out += "\r\n";
        pty_write_bounded(pty_.master_fd(), out, stop_);
    }

    PtyPair pty_;
    std::thread reader_;
    std::atomic<bool> stop_{false};
    std::atomic<bool> muted_{false};
    std::atomic<bool> manual_{false};
    std::atomic<bool> err_lines_{false};
    std::atomic<bool> garbage_{false};
    std::atomic<int> handshake_delay_ms_{0};
    std::atomic<int> speed_{20000};
    std::atomic<int> max_{60000};

    mutable std::mutex mutex_;
    std::vector<std::string> requests_;
    std::string modname_;
    std::string submodel_ = "SESTOSENSO3";
    std::string refuse_;
    std::string unplug_on_;
    std::chrono::milliseconds reply_delay_{0};
    std::chrono::milliseconds brake_time_{0};
    std::chrono::steady_clock::time_point brake_until_{};
    std::optional<double> ext_t_;
    double ntc_t_ = 21.5;
    std::optional<int> stall_at_;
    bool legacy_esatto_ = false;
    int position_ = 30000;
    int target_ = 30000;
    bool moving_ = false;
    long long carry_us_ = 0;
};

}  // namespace alpacacore::test
