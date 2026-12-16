// Gnimu - GNSS+IMU streaming telemetry
// Copyright (C) 2026 Chris Halstead
// SPDX-License-Identifier: GPL-3.0-or-later

#include "BleConsole.h"

#include <string.h>

namespace gnimu {

namespace {

// A whole reply: the echo line naming the command it answers, `text` (n
// bytes), then `tail` and the line's end.
template <size_t Cap>
void setReply(ConsoleReply<Cap>& r, const char* echo, const char* text, size_t n, const char* tail = "") {
  r.begin();
  r.append(echo, strlen(echo));
  r.append(text, n);
  r.append(tail, strlen(tail));
  r.append("\n", 1);
  r.finish();
}

template <size_t Cap>
void setReply(ConsoleReply<Cap>& r, const char* echo, const char* text, const char* tail = "") {
  setReply(r, echo, text, strlen(text), tail);
}

// Sends the reply's next chunk on characteristic `index`.
template <size_t Cap>
void sendChunk(ConsoleReply<Cap>& r, BleTransport& ble, uint8_t index) {
  const char* data = nullptr;
  const size_t n = r.chunk(ble.mtu(), data);
  switch (ble.sendText(index, data, n)) {
    case BleSend::Sent:
      r.sent(n);
      break;
    case BleSend::Busy:
      break;  // the same chunk next run
    case BleSend::NotListening:
      r.cancel();
      break;
  }
}

}  // namespace

ConsoleCommand BleConsole::update(uint32_t nowMs) {
  if (!kHasConsole && !kHasControl) return ConsoleCommand();
  char echo[kConsoleEchoBytes + 1];
  if (!ble_.connected()) {
    reply_.cancel();
    gate_.cancel();
    controlReply_.cancel();
    controlGate_.cancel();
    confirm_.cancel();
    diagnostics_.armBleStatus(0);
    // Whatever the last client wrote and the console job hadn't read yet.
    uint8_t discard[32];
    while (ble_.read(Protocol::kConsoleChar, discard, sizeof(discard)) > 0) {
    }
    while (ble_.read(Protocol::kControlChar, discard, sizeof(discard)) > 0) {
    }
    consoleIn_.len = controlIn_.len = 0;
  } else if (controlReply_.sending()) {
    sendChunk(controlReply_, ble_, Protocol::kControlChar);
  } else if (reply_.sending()) {
    sendChunk(reply_, ble_, Protocol::kConsoleChar);
  } else if (controlGate_.takeBusy(echo)) {
    // The last command refused while a reply went out.
    controlReply(echo, "busy");
  } else if (gate_.takeBusy(echo)) {
    setReply(reply_, echo, "busy");
  }
  // An action answered ok still happens if its client has left: it was told so.
  ConsoleCommand due;
  if (deferred_ != CommandKind::None && !actTimed_ && !controlReply_.sending()) {
    actTimed_ = true;
    actAtMs_ = nowMs + config::kControlActDelayMs;
  }
  if (actTimed_ && static_cast<int32_t>(nowMs - actAtMs_) >= 0) {
    due.kind = deferred_;
    deferred_ = CommandKind::None;
    actTimed_ = false;
  }
  return due;
}

ConsoleCommand BleConsole::poll(uint32_t nowMs) {
  uint8_t b;
  while (kHasConsole && ble_.read(Protocol::kConsoleChar, &b, 1) > 0) {
    if (consoleIn_.feed(b)) command(consoleIn_.text, nowMs);
  }
  // Control commands come at least kBleCommandGapMs apart, and one App still
  // has to answer makes the next busy, so at most one is returned.
  ConsoleCommand run;
  while (kHasControl && ble_.read(Protocol::kControlChar, &b, 1) > 0) {
    if (controlIn_.feed(b)) {
      const ConsoleCommand c = control(controlIn_.text, nowMs);
      if (c.kind != CommandKind::None) run = c;
    }
  }
  return run;
}

EntryResult BleConsole::parse(const char* written) {
  entry_.reset();
  EntryResult r;
  for (size_t i = 0; written[i] != '\0' && r.kind == EntryKind::None; i++) r = entry_.feed(written[i]);
  if (r.kind == EntryKind::None) r = entry_.feed('\n');
  return r;
}

void BleConsole::command(const char* written, uint32_t nowMs) {
  // Every reply starts by naming the command it answers.
  char echo[kConsoleEchoBytes + 1];
  switch (gate_.command(written, nowMs, reply_.sending(), echo)) {
    case ConsoleGate::Action::Ignore:     // only CR or LF
    case ConsoleGate::Action::BusyLater:  // answered once the reply going out has finished
      return;
    case ConsoleGate::Action::BusyNow:
      setReply(reply_, echo, "busy");
      return;
    case ConsoleGate::Action::Run:
      break;
  }
  const EntryResult r = parse(written);
  switch (r.kind) {
    case EntryKind::None:
      break;
    case EntryKind::Count:
      diagnostics_.armBleStatus(r.count);
      setReply(reply_, echo, r.count ? "status line once a second" : "status line off");
      break;
    case EntryKind::TooLarge:
      setReply(reply_, echo, "number out of range");
      break;
    case EntryKind::Unrecognised:
      setReply(reply_, echo, "unrecognised command");
      break;
    case EntryKind::Command:
      switch (bleRoute(r.cmd, board::kHasBattery)) {
        case BleRoute::Control:
          setReply(reply_, echo, "not available over BLE without bonding");
          break;
        case BleRoute::UsbOnly:  // over BLE a number asks for status lines, not L
          setReply(reply_, echo, "unrecognised command");
          break;
        case BleRoute::Report:
          if (r.cmd == CommandKind::BondStatus) {
            // Only a protocol with Control has bonds to report.
            if (!kHasControl) {
              setReply(reply_, echo, "unrecognised command");
              break;
            }
            const char* bonded = ble_.clientBonded() ? "bonded - " : "not bonded - ";
            char line[96];
            const size_t p = strlen(bonded);
            memcpy(line, bonded, p);
            const size_t n = bondWindow_.formatStatus(line + p, sizeof(line) - p, ble_.bondCount(), nowMs);
            setReply(reply_, echo, line, p + n);
            break;
          }
          ConsoleCommand cmd;
          cmd.kind = r.cmd;
          cmd.hasArg = r.hasArg;
          cmd.arg = r.arg;
          // Formatted straight into the reply.
          reply_.begin();
          reply_.append(echo, strlen(echo));
          reply_.commit(diagnostics_.formatReply(cmd, reply_.space(), reply_.room()));
          reply_.finish();
          break;
      }
      break;
  }
}

ConsoleCommand BleConsole::control(const char* written, uint32_t nowMs) {
  char echo[kConsoleEchoBytes + 1];
  const bool waiting = controlReply_.sending() || answering_ || deferred_ != CommandKind::None;
  switch (controlGate_.command(written, nowMs, waiting, echo)) {
    case ConsoleGate::Action::Ignore:
    case ConsoleGate::Action::BusyLater:
      return ConsoleCommand();
    case ConsoleGate::Action::BusyNow:
      controlReply(echo, "busy");
      return ConsoleCommand();
    case ConsoleGate::Action::Run:
      break;
  }
  // Writing here needs an encrypted link, which needs a bond on Gnimu: both
  // stacks refuse pairing outside the bonding window, so no "not bonded".
  const EntryResult r = parse(written);
  if (r.kind != EntryKind::Command || bleRoute(r.cmd, board::kHasBattery) != BleRoute::Control) {
    // Any command in between cancels a confirm.
    confirm_.cancel();
    const bool known =
        r.kind == EntryKind::Command || r.kind == EntryKind::Count || r.kind == EntryKind::TooLarge;
    controlReply(echo, "error ", known ? "not available" : "unrecognised command");
    return ConsoleCommand();
  }
  if (!needsConfirm(r.cmd)) {
    confirm_.cancel();
  } else if (!confirm_.press(static_cast<uint8_t>(r.cmd), nowMs)) {
    controlReply(echo, "confirm");
    return ConsoleCommand();
  }
  if (endsConnection(r.cmd)) {
    controlReply(echo, "ok");
    deferred_ = r.cmd;
    return ConsoleCommand();
  }
  memcpy(controlEcho_, echo, sizeof(controlEcho_));
  answering_ = true;
  ConsoleCommand cmd;
  cmd.kind = r.cmd;
  return cmd;
}

void BleConsole::controlResult(const char* error) {
  answering_ = false;
  if (error) {
    controlReply(controlEcho_, "error ", error);
  } else {
    controlReply(controlEcho_, "ok");
  }
}

void BleConsole::controlReply(const char* echo, const char* result, const char* reason) {
  setReply(controlReply_, echo, result, reason);
  // "> X\n" names the command; the log takes it without the marker and end.
  const size_t n = strlen(echo);
  console_.log("Control: %.*s - %s%s", static_cast<int>(n > 3 ? n - 3 : 0), echo + 2, result, reason);
}

void BleConsole::statusLine(const char* line, size_t n) {
  if (!kHasConsole || n == 0 || reply_.sending()) return;
  // The line's own end; setReply adds one.
  if (line[n - 1] == '\n') n--;
  setReply(reply_, kStatusLineEcho, line, n);
}

}  // namespace gnimu
