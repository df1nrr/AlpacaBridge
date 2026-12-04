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

#include <alpacacore/util/error_handling.h>
#include <alpacacore/util/logging.h>
#include <alpacacore/util/serial_by_id_scan.h>
#include <alpacacore/util/serial_io.h>
#include <alpacacore/vendor/primalucelab/primalucelab_focuser_protocol_wrapper.h>

#include <algorithm>
#include <atomic>
#include <cctype>
#include <chrono>
#include <cmath>
#include <cstdio>
#include <cstdlib>
#include <filesystem>
#include <mutex>
#include <set>
#include <string>
#include <thread>
#include <utility>
#include <vector>

#ifndef _WIN32
#include <alpacacore/util/serial_link.h>
#include <alpacacore/util/serial_port_registry.h>
#include <alpacacore/util/serial_read.h>
#include <termios.h>
#endif

namespace alpacacore::vendor::primalucelab {

namespace {

constexpr std::size_t kMaxReplyLen = 1024;  // the longest reply, GET_MODEL_SUBMODEL, is about 100 bytes
constexpr int kHandshakeRetries = 3;
constexpr int kHandshakeReadTimeoutMs = 1500;
constexpr int kMaxJsonDepth = 16;
constexpr const char* kSerialOwner = "PrimaLuceLab focuser";

#ifndef _WIN32
void configure_line(struct termios& tty) { util::make_raw_8n1(tty, B115200); }
#endif

// --- A minimal JSON reader for the focuser's replies --------------------------------------------
// The replies are small objects of strings, numbers and nested objects. Decision 0013 rule 4 keeps
// JSON types out of AlpacaCore's interfaces; this reader stays inside the wrapper, as the WeeWX
// driver's parse of its own payload does.

struct JsonNode {
    enum class Kind : std::uint8_t { Null, Bool, Number, String, Object, Array };
    Kind kind = Kind::Null;
    std::string text;  // a string's contents, or a number or boolean as written
    std::vector<std::pair<std::string, JsonNode>> members;
    std::vector<JsonNode> items;
    std::size_t begin = 0;  // the node's span in the parsed text
    std::size_t end = 0;

    const JsonNode* find(const std::string& key) const {
        for (const auto& m : members) {
            if (m.first == key) return &m.second;
        }
        return nullptr;
    }
};

class JsonReader {
public:
    explicit JsonReader(const std::string& text) : s_(text) {}

    bool parse(JsonNode& out) {
        skip_ws();
        if (!value(out, 0)) return false;
        skip_ws();
        return pos_ == s_.size();
    }

private:
    void skip_ws() {
        while (pos_ < s_.size() && std::isspace(static_cast<unsigned char>(s_[pos_]))) ++pos_;
    }

    bool literal(const char* word, JsonNode& out, JsonNode::Kind kind) {
        const std::string w(word);
        if (s_.compare(pos_, w.size(), w) != 0) return false;
        out.kind = kind;
        out.text = w;
        pos_ += w.size();
        return true;
    }

    bool string_value(std::string& out) {
        if (pos_ >= s_.size() || s_[pos_] != '"') return false;
        ++pos_;
        out.clear();
        while (pos_ < s_.size()) {
            const char c = s_[pos_++];
            if (c == '"') return true;
            if (c != '\\') {
                out += c;
                continue;
            }
            if (pos_ >= s_.size()) return false;
            const char e = s_[pos_++];
            switch (e) {
                case 'n': out += '\n'; break;
                case 't': out += '\t'; break;
                case 'r': out += '\r'; break;
                case 'b': out += '\b'; break;
                case 'f': out += '\f'; break;
                case 'u':
                    // No reply carries one; keep the escape as written rather than decode it.
                    if (pos_ + 4 > s_.size()) return false;
                    out += "\\u" + s_.substr(pos_, 4);
                    pos_ += 4;
                    break;
                default: out += e; break;  // \" \\ \/
            }
        }
        return false;
    }

    bool number(JsonNode& out) {
        const std::size_t start = pos_;
        if (pos_ < s_.size() && (s_[pos_] == '-' || s_[pos_] == '+')) ++pos_;
        while (pos_ < s_.size() &&
               (std::isdigit(static_cast<unsigned char>(s_[pos_])) || s_[pos_] == '.' || s_[pos_] == 'e' ||
                s_[pos_] == 'E' || s_[pos_] == '-' || s_[pos_] == '+')) {
            ++pos_;
        }
        if (pos_ == start) return false;
        out.kind = JsonNode::Kind::Number;
        out.text = s_.substr(start, pos_ - start);
        return true;
    }

    bool value(JsonNode& out, int depth) {
        if (depth > kMaxJsonDepth || pos_ >= s_.size()) return false;
        out.begin = pos_;
        bool ok = false;
        const char c = s_[pos_];
        if (c == '{') {
            ok = object(out, depth);
        } else if (c == '[') {
            ok = array(out, depth);
        } else if (c == '"') {
            out.kind = JsonNode::Kind::String;
            ok = string_value(out.text);
        } else if (c == 't') {
            ok = literal("true", out, JsonNode::Kind::Bool);
        } else if (c == 'f') {
            ok = literal("false", out, JsonNode::Kind::Bool);
        } else if (c == 'n') {
            ok = literal("null", out, JsonNode::Kind::Null);
        } else {
            ok = number(out);
        }
        out.end = pos_;
        return ok;
    }

    bool object(JsonNode& out, int depth) {
        out.kind = JsonNode::Kind::Object;
        ++pos_;  // '{'
        skip_ws();
        if (pos_ < s_.size() && s_[pos_] == '}') {
            ++pos_;
            return true;
        }
        while (pos_ < s_.size()) {
            skip_ws();
            std::string key;
            if (!string_value(key)) return false;
            skip_ws();
            if (pos_ >= s_.size() || s_[pos_] != ':') return false;
            ++pos_;
            skip_ws();
            JsonNode child;
            if (!value(child, depth + 1)) return false;
            out.members.emplace_back(std::move(key), std::move(child));
            skip_ws();
            if (pos_ < s_.size() && s_[pos_] == ',') {
                ++pos_;
                continue;
            }
            if (pos_ < s_.size() && s_[pos_] == '}') {
                ++pos_;
                return true;
            }
            return false;
        }
        return false;
    }

    bool array(JsonNode& out, int depth) {
        out.kind = JsonNode::Kind::Array;
        ++pos_;  // '['
        skip_ws();
        if (pos_ < s_.size() && s_[pos_] == ']') {
            ++pos_;
            return true;
        }
        while (pos_ < s_.size()) {
            skip_ws();
            JsonNode child;
            if (!value(child, depth + 1)) return false;
            out.items.push_back(std::move(child));
            skip_ws();
            if (pos_ < s_.size() && s_[pos_] == ',') {
                ++pos_;
                continue;
            }
            if (pos_ < s_.size() && s_[pos_] == ']') {
                ++pos_;
                return true;
            }
            return false;
        }
        return false;
    }

    const std::string& s_;
    std::size_t pos_ = 0;
};

// Escapes a request string for the JSON text; the values sent are keys, digits and preset words.
std::string quoted(const std::string& text) {
    std::string out = "\"";
    for (const char c : text) {
        if (c == '"' || c == '\\') out += '\\';
        out += c;
    }
    return out + "\"";
}

// {"req":{"<type>":{"<node>":{<body>}}}}, or with no node {"req":{"<type>":{<body>}}}.
std::string request(const std::string& type, const std::string& node, const std::string& body) {
    const std::string inner = node.empty() ? "{" + body + "}" : "{" + quoted(node) + ":{" + body + "}}";
    return "{\"req\":{" + quoted(type) + ":" + inner + "}}";
}

std::string upper_alnum(const std::string& text) {
    std::string out;
    for (const char c : text) {
        if (std::isalnum(static_cast<unsigned char>(c))) out += static_cast<char>(std::toupper(static_cast<unsigned char>(c)));
    }
    return out;
}

bool parse_double(const std::string& text, double& out) {
    char* end = nullptr;
    const double v = std::strtod(text.c_str(), &end);
    if (end == text.c_str()) return false;
    while (*end != '\0' && std::isspace(static_cast<unsigned char>(*end))) ++end;
    if (*end != '\0' || !std::isfinite(v)) return false;
    out = v;
    return true;
}

bool parse_int(const std::string& text, std::int32_t& out) {
    double v = 0.0;
    if (!parse_double(text, v) || v != std::floor(v) || v < -2147483648.0 || v > 2147483647.0) return false;
    out = static_cast<std::int32_t>(v);
    return true;
}

}  // namespace

std::string primalucelab_reply_value(const std::string& line, const std::string& type, const std::string& node,
                                     const std::string& key) {
    JsonNode root;
    if (!JsonReader(line).parse(root) || root.kind != JsonNode::Kind::Object) {
        throw AlpacaException("PrimaLuceLab focuser sent a reply that is not JSON: " + line,
                              AlpacaError::DriverException);
    }
    const JsonNode* res = root.find("res");
    const JsonNode* scope = res ? res->find(type) : nullptr;
    if (scope && !node.empty()) scope = scope->find(node);
    if (scope == nullptr || scope->kind != JsonNode::Kind::Object) {
        throw AlpacaException("PrimaLuceLab focuser sent an unexpected reply: " + line, AlpacaError::DriverException);
    }
    if (const JsonNode* value = scope->find(key)) {
        if (value->kind == JsonNode::Kind::Object || value->kind == JsonNode::Kind::Array) {
            return line.substr(value->begin, value->end - value->begin);
        }
        return value->text;
    }
    // INDI genericRequest(): the focuser names a refused request in an ERROR member.
    if (const JsonNode* error = scope->find("ERROR")) {
        throw AlpacaException("PrimaLuceLab focuser refused " + key + ": " + error->text, AlpacaError::DriverException);
    }
    throw AlpacaException("PrimaLuceLab focuser did not answer " + key + ": " + line, AlpacaError::DriverException);
}

bool primalucelab_status_moving(const std::string& status_object) {
    JsonNode status;
    if (!JsonReader(status_object).parse(status) || status.kind != JsonNode::Kind::Object) {
        throw AlpacaException("PrimaLuceLab focuser sent an unreadable STATUS: " + status_object,
                              AlpacaError::DriverException);
    }
    // INDI isMotorBusy(): the firmware can report BUSY=0 while MST is still "dec" (braking) or
    // "CstSpeed", so the motor is moving while BUSY is 1 or MST is anything but "stop".
    const JsonNode* busy = status.find("BUSY");
    const JsonNode* mst = status.find("MST");
    if (busy == nullptr && mst == nullptr) {
        throw AlpacaException("PrimaLuceLab focuser STATUS has neither BUSY nor MST: " + status_object,
                              AlpacaError::DriverException);
    }
    const bool busy_set = busy != nullptr && (busy->text == "1" || busy->text == "true");
    const bool mst_moving = mst != nullptr && mst->kind == JsonNode::Kind::String && !mst->text.empty() &&
                            mst->text != "stop";
    return busy_set || mst_moving;
}

std::optional<FocuserFamily> family_for_model(const std::string& modname) {
    const std::string m = upper_alnum(modname);
    if (m.find("SESTOSENSO3") != std::string::npos) return FocuserFamily::SestoSenso3;
    if (m.find("SESTOSENSO2") != std::string::npos) return FocuserFamily::SestoSenso2;
    if (m.find("ESATTO") != std::string::npos) return FocuserFamily::Esatto;
    // The first SESTO SENSO speaks an older, non-JSON protocol (INDI sestosenso.cpp): not this driver.
    return std::nullopt;
}

std::string display_model(const FocuserIdentity& identity) {
    switch (identity.family) {
        case FocuserFamily::SestoSenso3: {
            const std::string sub = upper_alnum(identity.submodel);
            if (sub.find("SESTOSENSO3SC") != std::string::npos) return "SESTO SENSO 3 SC";
            if (sub.find("SESTOSENSO3LS") != std::string::npos) return "SESTO SENSO 3 LS";
            return "SESTO SENSO 3";
        }
        case FocuserFamily::SestoSenso2:
            return "SESTO SENSO 2";
        case FocuserFamily::Esatto: {
            // MODNAME "ESATTO2LP" reads ESATTO 2" LP; "ESATTO3" reads ESATTO 3".
            const std::string m = upper_alnum(identity.model);
            const auto at = m.find("ESATTO");
            std::string rest = at == std::string::npos ? std::string() : m.substr(at + 6);
            std::string size;
            while (!rest.empty() && std::isdigit(static_cast<unsigned char>(rest.front()))) {
                size += rest.front();
                rest.erase(rest.begin());
            }
            std::string out = "ESATTO";
            if (!size.empty()) out += " " + size + "\"";
            if (!rest.empty()) out += " " + rest;
            return out;
        }
    }
    return "Focuser";
}

const std::vector<std::string>& primalucelab_focuser_usb_tokens() {
    // TODO(primalucelab): the focusers' USB descriptor strings and VID:PID are unconfirmed. Match the
    // brand and product names a by-id link or sysfs descriptor would carry; the MODNAME handshake is
    // what proves the device.
    static const std::vector<std::string> tokens{"PrimaLuceLab", "PrimaLuce_Lab", "Primaluce", "PRIMALUCE",
                                                 "SESTO",        "Sesto",         "ESATTO",    "Esatto"};
    return tokens;
}

#ifndef _WIN32
namespace {

// One reply line: skips blank lines and the "ERR:" lines INDI's sendRequest() also skips.
util::ReadResult read_reply_line(int fd, std::chrono::steady_clock::time_point deadline) {
    util::ReadSpec spec;
    spec.stop = util::ReadSpec::Stop::Terminator;
    spec.terminators = "\r\n";
    spec.skip = "";
    spec.max_len = kMaxReplyLen;
    while (true) {
        auto r = util::read_until(fd, spec, deadline);
        if (r.outcome != util::ReadOutcome::Terminator) return r;
        r.bytes.pop_back();  // the terminator
        if (r.bytes.empty()) continue;
        if (r.bytes.rfind("ERR:", 0) == 0) {
            ALPACA_LOG_DEBUG("PrimaLuceLab", "Focuser said: " + r.bytes);
            continue;
        }
        return r;
    }
}

// MODNAME on an open probe link.
bool probe_link(util::SerialLink& link, std::string& model) {
    for (int attempt = 0; attempt < 2; ++attempt) {
        // A native-USB MCU can still be enumerating its CDC interface right after the open.
        std::this_thread::sleep_for(std::chrono::milliseconds(attempt == 0 ? 100 : 800));
        tcflush(link.fd(), TCIOFLUSH);
        if (!util::tty_write_all(link.fd(), request("get", "", quoted("MODNAME") + ":\"\""))) return false;
        const auto r = read_reply_line(link.fd(), std::chrono::steady_clock::now() +
                                                      std::chrono::milliseconds(kHandshakeReadTimeoutMs));
        if (r.outcome == util::ReadOutcome::LinkDead) return false;
        if (r.outcome != util::ReadOutcome::Terminator) continue;
        try {
            const std::string name = primalucelab_reply_value(r.bytes, "get", "", "MODNAME");
            if (family_for_model(name)) {
                model = name;
                return true;
            }
        } catch (const std::exception&) {  // NOLINT(bugprone-empty-catch): not this focuser; try again
        }
    }
    return false;
}

bool raw_port_is_candidate(const std::string& port_path) {
    // A raw node has no by-id name to filter on: read its sysfs USB descriptor, so the
    // scan never opens (and DTR-resets) an unrelated CDC device.
    const auto descriptor = util::read_raw_tty_usb_descriptor(port_path);
    if (!descriptor) return false;
    for (const auto& token : primalucelab_focuser_usb_tokens()) {
        if (util::usb_tty_descriptor_matches(*descriptor, {token})) return true;
    }
    return false;
}

}  // namespace
#endif

bool probe_primalucelab_focuser_port(const std::string& port_path, std::string& model) {
#ifndef _WIN32
    std::string error;
    util::SerialLink link =
        util::SerialLink::open(port_path, util::SerialClaimKind::Probe, kSerialOwner, configure_line, &error);
    if (!link) {
        ALPACA_LOG_DEBUG("PrimaLuceLab", "Focuser probe skipped " + port_path + ": " + error);
        return false;
    }
    return probe_link(link, model);
#else
    (void)port_path;
    (void)model;
    return false;
#endif
}

std::vector<FocuserPortInfo> enumerate_primalucelab_focuser_ports() {
    std::vector<FocuserPortInfo> results;
#ifndef _WIN32
    const std::filesystem::path by_id("/dev/serial/by-id");
    struct Candidate {
        std::string path;
        bool sibling = false;
    };
    std::vector<Candidate> candidates;
    std::set<std::string> seen;
    auto add_candidate = [&](const std::string& path) {
        if (!seen.insert(path).second) return;
        switch (util::serial_candidate_use(path, kSerialOwner)) {
            case util::SerialCandidateUse::HeldByOther:
                return;
            case util::SerialCandidateUse::HeldBySibling:
                candidates.push_back({path, true});
                return;
            case util::SerialCandidateUse::Free:
                candidates.push_back({path, false});
                return;
        }
    };

    if (util::path_exists(by_id)) {
        for (const auto& sym : util::list_serial_by_id(by_id)) {
            bool match = false;
            for (const auto& token : primalucelab_focuser_usb_tokens()) {
                if (sym.name.find(token) != std::string::npos) match = true;
            }
            if (!match) continue;
            std::error_code ec;
            const std::string resolved = std::filesystem::canonical(sym.path, ec).string();
            if (!ec) add_candidate(resolved);
        }
    }
    // Raw fallback, filtered by descriptor and deduped against the by-id pass.
    for (const char* prefix : {"ttyACM", "ttyUSB"}) {
        for (int i = 0; i < 10; ++i) {
            const std::string port = std::string("/dev/") + prefix + std::to_string(i);
            if (!util::path_exists(port)) continue;
            std::error_code ec;
            const std::string resolved = std::filesystem::canonical(port, ec).string();
            if (ec || seen.count(resolved) != 0) continue;
            if (!raw_port_is_candidate(resolved)) continue;
            add_candidate(resolved);
        }
    }

    // Probe concurrently (issue #218), emit in candidate order.
    std::vector<std::string> models(candidates.size());
    std::vector<char> found(candidates.size(), 0);
    std::vector<std::thread> workers;
    workers.reserve(candidates.size());
    for (std::size_t i = 0; i < candidates.size(); ++i) {
        if (candidates[i].sibling) continue;
        workers.emplace_back(
            [&, i] { found[i] = probe_primalucelab_focuser_port(candidates[i].path, models[i]) ? 1 : 0; });
    }
    for (auto& w : workers) w.join();
    for (std::size_t i = 0; i < candidates.size(); ++i) {
        if (candidates[i].sibling) {
            results.push_back({candidates[i].path, std::string()});
        } else if (found[i]) {
            ALPACA_LOG_INFO("PrimaLuceLab", "Found " + models[i] + " on " + candidates[i].path);
            results.push_back({candidates[i].path, models[i]});
        }
    }
#endif
    return results;
}

class PrimaLuceLabFocuserProtocolWrapper::Impl {
public:
    ~Impl() { disconnect(); }

    FocuserIdentity connect(const FocuserConnectionConfig& config) {
        std::lock_guard<std::mutex> lock(mutex_);
        disconnect_locked();
        config_ = config;
#ifndef _WIN32
        std::string error;
        link_ = util::SerialLink::open(config_.serial_port, util::SerialClaimKind::Link, kSerialOwner, configure_line,
                                       &error);
        if (!link_) {
            throw AlpacaException(error, AlpacaError::NotConnected);
        }
        clear_loss();  // a fresh port: the previous session's loss verdict does not apply
        FocuserIdentity identity;
        bool ok = false;
        std::string refused;
        for (int attempt = 0; attempt < kHandshakeRetries && !ok; ++attempt) {
            std::this_thread::sleep_for(std::chrono::milliseconds(attempt == 0 ? 100 : 800));
            try {
                identity.model = get_locked("", "MODNAME", kHandshakeReadTimeoutMs);
                const auto family = family_for_model(identity.model);
                if (!family) {
                    refused = identity.model;
                    break;  // a PrimaLuceLab answer for a model this driver does not drive: no retry
                }
                identity.family = *family;
                ok = true;
            } catch (const std::exception& e) {
                if (lost_.load()) break;
                ALPACA_LOG_WARN("PrimaLuceLab",
                                "Focuser handshake attempt " + std::to_string(attempt + 1) + " failed: " + e.what());
            }
        }
        if (!ok) {
            const bool lost = lost_.load();
            disconnect_locked();
            if (!refused.empty()) {
                throw AlpacaException("The device on " + config_.serial_port + " is a " + refused +
                                          ", which this driver does not support (SESTO SENSO 3, ESATTO, SESTO SENSO 2)",
                                      AlpacaError::NotConnected);
            }
            throw AlpacaException(lost ? "PrimaLuceLab focuser link lost during connect"
                                       : "No PrimaLuceLab focuser answered on " + config_.serial_port +
                                             "; check the port and that the focuser is powered",
                                  AlpacaError::NotConnected);
        }
        try {
            // Identity details are for the log and the web UI: a focuser that answers MODNAME but
            // not these is still driven.
            identity.serial_number = optional_get_locked("", "SN");
            const std::string versions = optional_get_locked("", "SWVERS");
            if (!versions.empty()) {
                try {
                    identity.firmware = primalucelab_reply_value("{\"res\":{\"v\":" + versions + "}}", "v", "", "SWAPP");
                } catch (const std::exception&) {  // NOLINT(bugprone-empty-catch): no SWAPP member; left empty
                }
            }
            if (identity.family == FocuserFamily::SestoSenso3) identity.submodel = read_submodel_locked();
        } catch (...) {
            disconnect_locked();
            throw;
        }
        // A hangup the retries absorbed is not a loss (#2262).
        clear_loss();
        family_ = identity.family;
        connected_ = true;
        ALPACA_LOG_INFO("PrimaLuceLab", "Focuser " + display_model(identity) + " connected on " + config_.serial_port +
                                            " (SN " + identity.serial_number + ", firmware " + identity.firmware + ")");
        return identity;
#else
        throw AlpacaException("PrimaLuceLab focuser driver is Linux-only", AlpacaError::DriverException);
#endif
    }

    void disconnect() {
        std::lock_guard<std::mutex> lock(mutex_);
        disconnect_locked();
#ifndef _WIN32
        clear_loss();
#endif
    }

    bool link_alive() const noexcept {
#ifndef _WIN32
        return !lost_.load();
#else
        return true;
#endif
    }

    std::string link_fault() const {
#ifndef _WIN32
        return lost_.load() ? fault_text() : std::string();
#else
        return {};
#endif
    }

    std::int32_t get_max_position() {
        std::lock_guard<std::mutex> lock(mutex_);
        ensure_connected_locked();
        return get_int_locked("MOT1", "CAL_MAXPOS");
    }

    FocuserStatus get_status() {
        std::lock_guard<std::mutex> lock(mutex_);
        ensure_connected_locked();
        FocuserStatus s;
        // Motion before position (#2580): a frame that says stopped carries a position read after the arrival.
        s.moving = primalucelab_status_moving(get_locked("MOT1", "STATUS", config_.reply_timeout_ms));
        s.position = read_position_locked();
        return s;
    }

    double get_motor_temperature() {
        std::lock_guard<std::mutex> lock(mutex_);
        ensure_connected_locked();
        double t = 0.0;
        if (!parse_double(get_locked("MOT1", "NTC_T", config_.reply_timeout_ms), t)) {
            throw AlpacaException("PrimaLuceLab focuser sent a non-numeric motor temperature",
                                  AlpacaError::DriverException);
        }
        return t;
    }

    std::optional<double> get_external_temperature() {
        std::lock_guard<std::mutex> lock(mutex_);
        ensure_connected_locked();
        double t = 0.0;
        // INDI esatto.cpp: a reading outside (-127, 90) means no probe is plugged in.
        if (!parse_double(get_locked("", "EXT_T", config_.reply_timeout_ms), t) || t <= -127.0 || t >= 90.0) {
            return std::nullopt;
        }
        return t;
    }

    void move_to(std::int32_t position) {
        std::lock_guard<std::mutex> lock(mutex_);
        ensure_connected_locked();
        const std::string step = std::to_string(position);
        if (family_ == FocuserFamily::SestoSenso3) {
            command_locked(quoted("GOTO") + ":" + step, "GOTO");
        } else {
            command_locked(quoted("MOVE_ABS") + ":{" + quoted("STEP") + ":" + step + "}", "MOVE_ABS");
        }
    }

    void stop() {
        std::lock_guard<std::mutex> lock(mutex_);
        ensure_connected_locked();
        command_locked(quoted("MOT_STOP") + ":\"\"", "MOT_STOP");
    }

private:
    void ensure_connected_locked() const {
        if (!connected_) {
            throw AlpacaException("PrimaLuceLab focuser not connected", AlpacaError::NotConnected);
        }
#ifndef _WIN32
        if (lost_.load()) {
            throw AlpacaException(fault_text(), AlpacaError::NotConnected);
        }
#endif
    }

    void disconnect_locked() {
        connected_ = false;
#ifndef _WIN32
        link_.close();
#endif
    }

#ifndef _WIN32
    // The port is gone: release it so a replugged focuser can be reopened, and fail NotConnected.
    [[noreturn]] void fail_link_locked() {
        const std::string reason = fault_text();
        if (connected_) {
            ALPACA_LOG_ERROR("PrimaLuceLab",
                             "Focuser link lost on " + config_.serial_port + ": " + reason + " (port released)");
            connected_ = false;
            link_.close();  // keeps the loss verdict for link_alive()/link_fault()
        }
        throw AlpacaException(reason.empty() ? std::string("Focuser link lost") : reason, AlpacaError::NotConnected);
    }
#endif

    // One request and its reply line. INDI's sendRequest() flushes both directions before every write.
    std::string exchange_locked(const std::string& req, int timeout_ms) {
#ifndef _WIN32
        ALPACA_LOG_TRACE("PrimaLuceLab", "Focuser request: " + req);
        tcflush(link_.fd(), TCIOFLUSH);
        if (!util::tty_write_all(link_.fd(), req)) {
            if (!link_.node_present()) {
                mark_lost("Focuser unplugged (" + config_.serial_port + " is gone)");
                fail_link_locked();
            }
            throw AlpacaException("Focuser write failed", AlpacaError::DriverException);
        }
        const auto r = read_reply_line(link_.fd(), std::chrono::steady_clock::now() + std::chrono::milliseconds(timeout_ms));
        switch (r.outcome) {
            case util::ReadOutcome::Terminator:
                break;
            case util::ReadOutcome::LinkDead:
                mark_lost("Focuser link lost on " + config_.serial_port + " (the port hung up)");
                fail_link_locked();
            case util::ReadOutcome::Overflow:
                throw AlpacaException("Focuser reply too long", AlpacaError::DriverException);
            default:
                throw AlpacaException("Focuser did not answer " + req, AlpacaError::DriverException);
        }
        ALPACA_LOG_TRACE("PrimaLuceLab", "Focuser reply: " + r.bytes);
        return r.bytes;
#else
        (void)req;
        (void)timeout_ms;
        throw AlpacaException("PrimaLuceLab focuser driver is Linux-only", AlpacaError::DriverException);
#endif
    }

    std::string get_locked(const std::string& node, const std::string& key, int timeout_ms) {
        const std::string line = exchange_locked(request("get", node, quoted(key) + ":\"\""), timeout_ms);
        return primalucelab_reply_value(line, "get", node, key);
    }

    // A get whose failure is not fatal; a lost link still is.
    std::string optional_get_locked(const std::string& node, const std::string& key) {
        try {
            return get_locked(node, key, config_.reply_timeout_ms);
        } catch (const AlpacaException& e) {
            if (e.error_code() == AlpacaError::NotConnected) throw;
            ALPACA_LOG_DEBUG("PrimaLuceLab", "Focuser " + key + " not read: " + e.what());
            return {};
        }
    }

    std::int32_t get_int_locked(const std::string& node, const std::string& key) {
        const std::string text = get_locked(node, key, config_.reply_timeout_ms);
        std::int32_t v = 0;
        if (!parse_int(text, v)) {
            throw AlpacaException("PrimaLuceLab focuser sent a non-numeric " + key + ": " + text,
                                  AlpacaError::DriverException);
        }
        return v;
    }

    std::int32_t read_position_locked() {
        // ABS_POS_STEP is the documented mechanical position (protocol v4.0). Older ESATTO and SESTO SENSO 2
        // firmware reports only ABS_POS (INDI Focuser::getAbsolutePosition); fall back to it there.
        std::int32_t steps = 0;
        try {
            steps = get_int_locked("MOT1", "ABS_POS_STEP");
        } catch (const AlpacaException& e) {
            if (e.error_code() == AlpacaError::NotConnected || family_ == FocuserFamily::SestoSenso3) throw;
            steps = get_int_locked("MOT1", "ABS_POS");
        }
        if (steps < 0) {
            throw AlpacaException("PrimaLuceLab focuser reported a negative position " + std::to_string(steps),
                                  AlpacaError::DriverException);
        }
        return steps;
    }

    // {"req":{"cmd":{"MOT1":{<body>}}}}: the reply names the command with "done" when it was taken.
    void command_locked(const std::string& body, const std::string& key) {
        const std::string line = exchange_locked(request("cmd", "MOT1", body), config_.reply_timeout_ms);
        const std::string answer = primalucelab_reply_value(line, "cmd", "MOT1", key);
        if (answer != "done") {
            throw AlpacaException("PrimaLuceLab focuser refused " + key + ": " + answer, AlpacaError::DriverException);
        }
    }

    // {"req":{"srv":{"GET_MODEL_SUBMODEL":""}}} answers "... SubModel = SESTOSENSO3SC, ..." (INDI getSubModel()).
    std::string read_submodel_locked() {
        try {
            const std::string line = exchange_locked(request("srv", "", quoted("GET_MODEL_SUBMODEL") + ":\"\""),
                                                     config_.reply_timeout_ms);
            const std::string text = primalucelab_reply_value(line, "srv", "", "GET_MODEL_SUBMODEL");
            const auto at = text.find("SubModel = ");
            if (at == std::string::npos) return {};
            const auto start = at + 11;
            const auto comma = text.find(',', start);
            return text.substr(start, comma == std::string::npos ? std::string::npos : comma - start);
        } catch (const AlpacaException& e) {
            if (e.error_code() == AlpacaError::NotConnected) throw;
            ALPACA_LOG_DEBUG("PrimaLuceLab", std::string("Focuser submodel not read: ") + e.what());
            return {};
        }
    }

    // The loss verdict, readable without the I/O lock: set when the port hangs up or
    // disappears, cleared by a connect and a disconnect (6.0's SerialLink keeps none).
    void mark_lost(const std::string& why) {
        {
            std::lock_guard<std::mutex> lock(fault_mutex_);
            if (!lost_.load()) fault_ = why;
        }
        lost_.store(true);
    }
    void clear_loss() {
        std::lock_guard<std::mutex> lock(fault_mutex_);
        lost_.store(false);
        fault_.clear();
    }
    std::string fault_text() const {
        std::lock_guard<std::mutex> lock(fault_mutex_);
        return fault_;
    }

    mutable std::mutex mutex_;  // the per-link I/O lock: one exchange at a time
    std::atomic<bool> lost_{false};
    mutable std::mutex fault_mutex_;  // leaf: guards fault_ only
    std::string fault_;
    FocuserConnectionConfig config_;
    bool connected_ = false;
    FocuserFamily family_ = FocuserFamily::SestoSenso3;
#ifndef _WIN32
    util::SerialLink link_;
#endif
};

PrimaLuceLabFocuserProtocolWrapper::PrimaLuceLabFocuserProtocolWrapper() : impl_(std::make_unique<Impl>()) {}
PrimaLuceLabFocuserProtocolWrapper::~PrimaLuceLabFocuserProtocolWrapper() = default;

FocuserIdentity PrimaLuceLabFocuserProtocolWrapper::connect(const FocuserConnectionConfig& config) {
    return impl_->connect(config);
}
void PrimaLuceLabFocuserProtocolWrapper::disconnect() { impl_->disconnect(); }
bool PrimaLuceLabFocuserProtocolWrapper::link_alive() const noexcept { return impl_->link_alive(); }
std::string PrimaLuceLabFocuserProtocolWrapper::link_fault() const { return impl_->link_fault(); }
std::int32_t PrimaLuceLabFocuserProtocolWrapper::get_max_position() { return impl_->get_max_position(); }
FocuserStatus PrimaLuceLabFocuserProtocolWrapper::get_status() { return impl_->get_status(); }
double PrimaLuceLabFocuserProtocolWrapper::get_motor_temperature() { return impl_->get_motor_temperature(); }
std::optional<double> PrimaLuceLabFocuserProtocolWrapper::get_external_temperature() {
    return impl_->get_external_temperature();
}
void PrimaLuceLabFocuserProtocolWrapper::move_to(std::int32_t position) { impl_->move_to(position); }
void PrimaLuceLabFocuserProtocolWrapper::stop() { impl_->stop(); }

}  // namespace alpacacore::vendor::primalucelab
