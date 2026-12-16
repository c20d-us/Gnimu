// Gnimu - GNSS+IMU streaming telemetry
// Copyright (C) 2026 Chris Halstead
// SPDX-License-Identifier: GPL-3.0-or-later

#pragma once

#include "../core/BatteryMonitor.h"
#include "../core/BondWindow.h"
#include "../core/ConfirmWindow.h"
#include "../core/GnssFeed.h"
#include "../core/ResetReason.h"
#include "../core/RunStateMachine.h"
#include "../core/Scheduler.h"
#include "../core/StatusLed.h"
#include "../platform/Clock.h"
#include "../peripherals/ble/BleTransport.h"
#include "../peripherals/gnss/Gnss.h"
#include "../peripherals/imu/ImuDevice.h"
#include "SystemConfig.h"
#include "BleConsole.h"
#include "Console.h"
#include "Diagnostics.h"
#include "protocol/Protocol.h"

namespace gnimu {

class App {
 public:
  App();
  void begin();
  void tick();

 private:
  // Job ids: indices into kJobSpecs and the scheduler, in priority order.
  enum : size_t { kGnssJob, kImuJob, kBatteryJob, kPowerJob, kBleJob, kLedJob, kConsoleJob, kJobs };

  void gnssJob();
  void imuJob();
  void batteryJob();
  void powerJob();
  void bleJob();
  void ledJob();
  void consoleJob();
  // One line per job, each naming its id; the constructor checks the table at
  // compile time (id order, names, positive periods).
  static constexpr JobSpec<App> kJobSpecs[kJobs] = {
      {kGnssJob, "gnss", config::kGnssDrainPeriodUs, config::kGnssDrainBudgetUs, &App::gnssJob},
      {kImuJob, "imu", config::kImuSamplePeriodUs, config::kImuSampleBudgetUs, &App::imuJob},
      {kBatteryJob, "battery", config::kBatteryPeriodUs, config::kBatteryBudgetUs, &App::batteryJob},
      {kPowerJob, "power", config::kPowerPeriodUs, config::kPowerBudgetUs, &App::powerJob},
      {kBleJob, "ble", config::kBlePeriodUs, config::kBleBudgetUs, &App::bleJob},
      {kLedJob, "led", config::kLedPeriodUs, config::kLedBudgetUs, &App::ledJob},
      {kConsoleJob, "console", config::kConsolePeriodUs, config::kConsoleBudgetUs, &App::consoleJob},
  };
  // One blocking sampling run (~100 ms) at boot, before the GNSS starts.
  void primeBattery();
  // nullptr on boards without a battery.
  const BatteryStatus* batteryStatus() const;
  // Carries out a state-machine Transition: entering a state sets its jobs and
  // runs its entry effects, following Starting's bring-up result on into Running
  // or Fault. Restart and SystemOff don't return.
  void apply(Transition t);
  // One state's fixed entry effects - the only place peripherals start or
  // stop. Returns the follow-up transition (Starting reports the
  // bring-up result); Stay for the others.
  Transition enter(RunState s);
  // The protocol's BLE profile, completed with the device's identity, its DIS
  // strings and the text characteristics' values, then advertised. Part of
  // Starting's bring-up; false if BLE failed to start.
  bool startBle();
  void setJobs(const JobSet& j);
  // GNSS, IMU and BLE off in hardware-safe order. Idempotent: safe when
  // nothing was started (a boot straight into waiting).
  void stopPeripherals();
  // Back to RUNNING always goes through a fresh boot: it reruns
  // the verified bring-up instead of restarting peripherals in place. The
  // reason is kept across the reset for the next boot's "Reset:" line.
  [[noreturn]] void restart(RestartReason why);
  [[noreturn]] void enterSystemOff(bool requested);
  // A command that changes the device, from USB or BLE Control, once any
  // confirm is done: carried out and logged as USB shows it. Returns nullptr
  // for done, else the reason it wasn't. Over Control, U keeps the sender's
  // bond. R, O and G end the connection (endConnection()).
  const char* change(CommandKind k, bool fromControl);
  // R, O or G, already checked: from USB it acts at once and doesn't return;
  // from Control it waits for its "ok" to go out (actAfterReply_).
  const char* endConnection(CommandKind k, bool fromControl);
  // Why `k` can't run now, logged; nullptr when it can.
  const char* refusal(CommandKind k);
  // USB's second press for G and U, with the prompt for the first.
  bool confirmedOnUsb(CommandKind k);
  // Bonding (Gnimu protocol, Bonding), for a protocol with Control.
  static constexpr bool kBonding = Protocol::kControlChar != kBleNoChar;
  // Opens the bonding window unless every slot is taken, and says which.
  // False when there's no room.
  bool openBondWindow();
  // Each BLE pass: the stack's bond events and the window's time.
  void updateBonding();
  // Console C: the counters App owns. Diagnostics re-baselines its own rate
  // trackers when it sees the same command.
  void clearStats();

  MemberJobs<App, kJobs> jobs_;
  Scheduler<kJobs, PlatformClock> scheduler_;
  Gnss gnss_;
  ImuDevice imu_;
  BleTransport ble_;
  Console console_;
  char deviceId_[11] = {};  // 10 digits; also the BLE name suffix and DIS serial
  GnssFeed feed_;
  Protocol protocol_;
  ConfirmWindow confirm_{config::kConfirmWindowMs};
  BondWindow bondWindow_{config::kBondWindowMs, config::kBleMaxBonds};
  bool bondWindowOpenedAtBoot_ = false;
  CommandKind actAfterReply_ = CommandKind::None;  // from Control: R, O or G once its reply is out
  StatusLed statusLed_;
  BatteryMonitor battery_;
  RunStateMachine machine_;
  uint32_t loops_ = 0;
  ResetRecord reset_ = {};  // set first thing in begin()
  // Near the end: it references most of the members above.
  Diagnostics diagnostics_;
  BleConsole bleConsole_;
};

}  // namespace gnimu
