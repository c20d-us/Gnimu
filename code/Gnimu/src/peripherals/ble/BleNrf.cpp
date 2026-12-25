// Gnimu - GNSS+IMU streaming telemetry
// Copyright (C) 2026 Chris Halstead
// SPDX-License-Identifier: GPL-3.0-or-later

// Chip-generic guard, like Clock.cpp: Bluefruit ships with the core for every
// nRF52840 board, and nothing here depends on the XIAO's pinout.
#if defined(NRF52840_XXAA)

#include "BleNrf.h"

#include <Arduino.h>
#include <InternalFileSystem.h>
#include <bluefruit.h>

#include <atomic>

#include "../../app/SystemConfig.h"
#include "../../core/ByteRing.h"
#include "../../platform/Clock.h"

namespace gnimu {

namespace {

// The TX power levels the nRF52840 radio supports.
constexpr bool isNrfTxPower(int dbm) {
  return dbm == -40 || dbm == -20 || dbm == -16 || dbm == -12 || dbm == -8 || dbm == -4 ||
         dbm == 0 || (dbm >= 2 && dbm <= 8);
}
static_assert(isNrfTxPower(config::kBleTxPowerDbm),
              "nRF52840 BLE TX power must be -40, -20, -16, -12, -8, -4, 0 or 2..8 dBm");

// Advertising cadence, in 0.625 ms units: fast (20 ms) for the first
// 30 s so a client finds it quickly, then slow (152.5 ms) to save power.
constexpr uint16_t kAdvFastInterval = 32;
constexpr uint16_t kAdvSlowInterval = 244;
constexpr uint16_t kAdvFastTimeoutS = 30;

// The SoftDevice's notification queue per connection, as BANDWIDTH_MAX sets
// it. Bluefruit's notify() waits for a free place, up to 100 ms, so a reply
// keeps one free for the next frame.
constexpr int kHvnQueue = 3;

uint8_t charCount = 0;
BLECharacteristic* chars[kBleMaxCharacteristics] = {};
// Each writable characteristic's inbound queue, by its position in the list;
// nullptr for the others.
ByteRing<256> rxRings[kBleMaxWritable];
ByteRing<256>* ringOf[kBleMaxCharacteristics] = {};
bool commandsOf[kBleMaxCharacteristics] = {};  // each write is one command
BLEDis deviceInfo;
BLEBas batteryService;
std::atomic<bool> linkUp{false};
std::atomic<uint16_t> connHandle{BLE_CONN_HANDLE_INVALID};
std::atomic<bool> pairingAllowed{false};
std::atomic<bool> bondAdded{false};
std::atomic<bool> pairingRefused{false};
// Notifications handed to the SoftDevice and not yet sent.
std::atomic<int> inFlight{0};

void onConnect(uint16_t handle) {
  connHandle.store(handle, std::memory_order_relaxed);
  inFlight.store(0, std::memory_order_relaxed);
  linkUp.store(true, std::memory_order_release);
}

void onDisconnect(uint16_t, uint8_t) { linkUp.store(false, std::memory_order_release); }

// Every stack event, after Bluefruit's own handling. Bluefruit answers a
// pairing request itself, always offering to bond: it has no hook to refuse
// first. Outside the window the link is dropped here instead, in the same
// event, before pairing's next round trip, so pairing never completes and
// neither side keeps a key. Sent notifications leave inFlight here.
void onBleEvent(ble_evt_t* evt) {
  switch (evt->header.evt_id) {
    case BLE_GAP_EVT_SEC_PARAMS_REQUEST:
      if (!pairingAllowed.load(std::memory_order_acquire)) {
        sd_ble_gap_disconnect(evt->evt.common_evt.conn_handle, BLE_HCI_REMOTE_USER_TERMINATED_CONNECTION);
        pairingRefused.store(true, std::memory_order_release);
      }
      break;
    case BLE_GAP_EVT_AUTH_STATUS: {
      const ble_gap_evt_auth_status_t& a = evt->evt.gap_evt.params.auth_status;
      if (a.auth_status == BLE_GAP_SEC_STATUS_SUCCESS && a.bonded)
        bondAdded.store(true, std::memory_order_release);
      break;
    }
    case BLE_GATTS_EVT_HVN_TX_COMPLETE: {
      const int sent = evt->evt.gatts_evt.params.hvn_tx_complete.count;
      int v = inFlight.load(std::memory_order_relaxed);
      while (!inFlight.compare_exchange_weak(v, v > sent ? v - sent : 0, std::memory_order_relaxed)) {
      }
      break;
    }
    default:
      break;
  }
}

// Copy only: parsing and acting on commands happen on the loop. Registered
// only on writable characteristics, so the one written always has a queue.
void onRxWrite(uint16_t, BLECharacteristic* chr, uint8_t* data, uint16_t len) {
  for (uint8_t i = 0; i < charCount; i++) {
    if (chars[i] == chr) {
      ringOf[i]->push(data, len);
      if (commandsOf[i]) ringOf[i]->push(reinterpret_cast<const uint8_t*>("\n"), 1);
      return;
    }
  }
}

// On Bluefruit's callback task, like bond_clear_all: removes every bond file
// but `keep`'s. Bond files are named for the client's identity address.
void forgetAllBut(ble_gap_addr_t* keep) {
  using Adafruit_LittleFS_Namespace::File;
  char keepName[16];
  const uint8_t* a = keep->addr;
  snprintf(keepName, sizeof(keepName), "%02X%02X%02X%02X%02X%02X", a[0], a[1], a[2], a[3], a[4], a[5]);
  // One at a time, so nothing is removed from the folder while reading it.
  for (;;) {
    char victim[64] = "";
    File dir(BOND_DIR_PRPH, Adafruit_LittleFS_Namespace::FILE_O_READ, InternalFS);
    File file(InternalFS);
    while (!victim[0] && (file = dir.openNextFile())) {
      if (!file.isDirectory() && strcmp(file.name(), keepName) != 0)
        snprintf(victim, sizeof(victim), "%s/%s", BOND_DIR_PRPH, file.name());
      file.close();
    }
    dir.close();
    if (!victim[0]) return;
    InternalFS.remove(victim);
  }
}

}  // namespace

bool BleNrf::begin(const BleProfile& p, const char* name, const char* serial, Console& log) {
  link_.setLog(log);
  if (started_) return true;
  if (!built_) {
    // Must precede Bluefruit.begin(): raises the ATT MTU ceiling to 247, so a
    // client that asks for room gets a whole frame in one notification.
    Bluefruit.configPrphBandwidth(BANDWIDTH_MAX);
    if (!Bluefruit.begin()) {
      log.log("BLE: stack failed to start \xE2\x9D\x8C");
      return false;
    }
    Bluefruit.setName(name);
    if (Bluefruit.setTxPower(config::kBleTxPowerDbm)) {
      log.log("BLE: TX power %d dBm \xE2\x9C\x85", config::kBleTxPowerDbm);
    } else {
      log.log("BLE: TX power %d dBm rejected \xE2\x9D\x8C", config::kBleTxPowerDbm);
    }
    // StatusLedPort owns the RGB LED; stop Bluefruit lighting blue on its own.
    Bluefruit.autoConnLed(false);
    Bluefruit.Periph.setConnectCallback(onConnect);
    Bluefruit.Periph.setDisconnectCallback(onDisconnect);
    // Pairing itself is Bluefruit's default: Just Works, LE Secure
    // Connections, bonding. Bluefruit never starts it on connect.
    Bluefruit.setEventCallback(onBleEvent);

    deviceInfo.setManufacturer(p.manufacturer);
    deviceInfo.setModel(p.model);
    deviceInfo.setSerialNum(serial);
    deviceInfo.setFirmwareRev(p.firmwareRevision);
    deviceInfo.setHardwareRev(p.hardwareRevision);
    deviceInfo.begin();
    batteryService.begin();

    // Built from the profile rather than Bluefruit's BLEUart, whose UUIDs are
    // fixed to the Nordic UART service - which only happens to be RaceBox's.
    // Properties, permissions and lengths match BLEUart::begin()'s own setup.
    // A text longer than the MTU is read in pieces by the stack.
    const uint16_t maxMtu = Bluefruit.getMaxMtu(BLE_GAP_ROLE_PERIPH);
    size_t rings = 0;
    charCount = p.charCount;
    for (uint8_t i = 0; i < p.charCount; i++) {
      const BleCharacteristic& d = p.chars[i];
      // The profile lists a service's characteristics together, and Bluefruit
      // adds each characteristic to the service begun most recently.
      if (i == 0 || strcmp(d.serviceUuid, p.chars[i - 1].serviceUuid) != 0) {
        (new BLEService(BLEUuid(d.serviceUuid)))->begin();
      }
      BLECharacteristic* c = new BLECharacteristic(BLEUuid(d.uuid));
      uint8_t props = 0;
      if (d.props & kBleNotify) props |= CHR_PROPS_NOTIFY;
      if (d.props & kBleRead) props |= CHR_PROPS_READ;
      if (d.props & kBleWrite) props |= CHR_PROPS_WRITE | CHR_PROPS_WRITE_WO_RESP;
      c->setProperties(props);
      // Bluefruit gives the CCCD the read permission for writing, so an
      // encrypted read permission also guards turning notifications on.
      const SecureMode_t allowed = (d.props & kBleEncrypted) ? SECMODE_ENC_NO_MITM : SECMODE_OPEN;
      c->setPermission((d.props & (kBleNotify | kBleRead)) ? allowed : SECMODE_NO_ACCESS,
                       (d.props & kBleWrite) ? allowed : SECMODE_NO_ACCESS);
      c->setMaxLen(d.text == BleText::None ? maxMtu : kBleTextMaxBytes);
      if (d.props & kBleWrite) {
        ringOf[i] = &rxRings[rings++];
        commandsOf[i] = (d.props & kBleCommands) != 0;
        c->setWriteCallback(onRxWrite, true);
      }
      c->begin();
      if (d.value) c->write(d.value, static_cast<uint16_t>(strlen(d.value)));
      chars[i] = c;
    }

    Bluefruit.Advertising.addFlags(BLE_GAP_ADV_FLAGS_LE_ONLY_GENERAL_DISC_MODE);
    Bluefruit.Advertising.addTxPower();
    // Begun first: a BLEUuid made from text has no bytes until then, and
    // addUuid() leaves such a one out yet returns true. So check the packet grew.
    BLEUuid service(p.advertisedServiceUuid);
    service.begin();
    const uint8_t before = Bluefruit.Advertising.count();
    Bluefruit.Advertising.addUuid(service);
    if (Bluefruit.Advertising.count() == before) {
      log.log("BLE: service UUID not advertised \xE2\x9D\x8C");
    }
    // A 128-bit service UUID nearly fills the 31-byte advertising packet, so
    // the full name goes in the scan response.
    Bluefruit.ScanResponse.addName();
    Bluefruit.Advertising.setInterval(kAdvFastInterval, kAdvSlowInterval);
    Bluefruit.Advertising.setFastTimeout(kAdvFastTimeoutS);
    built_ = true;
  }
  started_ = true;
  Bluefruit.Advertising.restartOnDisconnect(true);
  const bool advertising = Bluefruit.Advertising.start(0);  // 0 = no timeout
  log.log("BLE: advertising as \"%s\" %s", name, advertising ? "\xE2\x9C\x85" : "\xE2\x9D\x8C");
  return advertising;
}

void BleNrf::end() {
  if (!started_) return;
  started_ = false;
  // Restart-on-disconnect goes off first, or the disconnect below makes
  // Bluefruit restart advertising, racing the stop().
  Bluefruit.Advertising.restartOnDisconnect(false);
  for (uint16_t h = 0; h < BLE_MAX_CONNECTION; h++) {
    BLEConnection* c = Bluefruit.Connection(h);
    if (c && c->connected()) c->disconnect();
  }
  Bluefruit.Advertising.stop();
}

void BleNrf::update() {
  if (!built_) return;
  link_.edges(linkUp.load(std::memory_order_acquire));
}

bool BleNrf::connected() const { return started_ && linkUp.load(std::memory_order_acquire); }

bool BleNrf::send(uint8_t index, const uint8_t* data, size_t len) {
  if (!connected()) return false;
  const uint16_t handle = connHandle.load(std::memory_order_relaxed);
  BLEConnection* c = Bluefruit.Connection(handle);
  if (!c) return false;
  // Refused rather than split: Bluefruit's notify() would otherwise break a
  // frame across several notifications.
  if (!link_.admit(len, c->getMtu())) return false;
  // False when the peer hasn't enabled notifications, or after waiting up to
  // 100 ms (BLE_GENERIC_TIMEOUT) for a free slot in the send queue.
  const uint64_t start = PlatformClock::nowUs();
  const bool ok = chars[index]->notify(handle, data, static_cast<uint16_t>(len));
  if (ok) inFlight.fetch_add(1, std::memory_order_relaxed);
  return link_.sent(ok, start);
}

BleSend BleNrf::sendText(uint8_t index, const char* data, size_t len) {
  if (!connected()) return BleSend::NotListening;
  const uint16_t handle = connHandle.load(std::memory_order_relaxed);
  if (!Bluefruit.Connection(handle) || !chars[index]->notifyEnabled(handle)) return BleSend::NotListening;
  if (inFlight.load(std::memory_order_relaxed) >= kHvnQueue - 1) return BleSend::Busy;
  if (!chars[index]->notify(handle, data, static_cast<uint16_t>(len))) return BleSend::Busy;
  inFlight.fetch_add(1, std::memory_order_relaxed);
  return BleSend::Sent;
}

uint16_t BleNrf::mtu() const {
  BLEConnection* c = connected() ? Bluefruit.Connection(connHandle.load(std::memory_order_relaxed)) : nullptr;
  return c ? c->getMtu() : 23;
}

void BleNrf::setBatteryPercent(uint8_t percent) {
  if (!built_ || percent == batteryPercent_) return;
  // notify(), not write(): it notifies a subscribed client and also updates
  // the stored value, and falls back to write() when nobody is subscribed.
  if (batteryService.notify(percent)) inFlight.fetch_add(1, std::memory_order_relaxed);
  batteryPercent_ = percent;
}

size_t BleNrf::read(uint8_t index, uint8_t* out, size_t max) {
  return index < charCount && ringOf[index] ? ringOf[index]->pop(out, max) : 0;
}

BleStats BleNrf::stats() const {
  BleStats s = link_.stats();
  for (const ByteRing<256>& r : rxRings) {
    s.rxBytes += r.pushed();
    s.rxDropped += r.dropped();
  }
  s.rxBytes -= rxBytesBase_;
  s.rxDropped -= rxDroppedBase_;
  s.mtu = connected() ? mtu() : 0;
  return s;
}

void BleNrf::clearStats() {
  link_.clear();
  rxBytesBase_ = rxDroppedBase_ = 0;
  for (const ByteRing<256>& r : rxRings) {
    rxBytesBase_ += r.pushed();
    rxDroppedBase_ += r.dropped();
  }
}

void BleNrf::setPairingAllowed(bool allowed) { pairingAllowed.store(allowed, std::memory_order_release); }

bool BleNrf::takeBondAdded() { return bondAdded.exchange(false, std::memory_order_acq_rel); }

bool BleNrf::takePairingRefused() { return pairingRefused.exchange(false, std::memory_order_acq_rel); }

uint8_t BleNrf::bondCount() const {
  if (!built_) return 0;
  using Adafruit_LittleFS_Namespace::File;
  // One file per bond, named for the client's identity address.
  File dir(BOND_DIR_PRPH, Adafruit_LittleFS_Namespace::FILE_O_READ, InternalFS);
  File file(InternalFS);
  uint8_t n = 0;
  while ((file = dir.openNextFile())) {
    if (!file.isDirectory()) n++;
    file.close();
  }
  dir.close();
  return n;
}

bool BleNrf::clientBonded() const {
  if (!connected()) return false;
  BLEConnection* c = Bluefruit.Connection(connHandle.load(std::memory_order_relaxed));
  if (!c) return false;
  if (c->bonded() || c->secured()) return true;
  ble_gap_addr_t addr = c->getPeerAddr();
  bond_keys_t keys;
  return bond_load_keys(BLE_GAP_ROLE_PERIPH, &addr, &keys);
}

bool BleNrf::forgetOtherBonds() {
  if (!connected()) return false;
  BLEConnection* c = Bluefruit.Connection(connHandle.load(std::memory_order_relaxed));
  if (!c) return false;
  ble_gap_addr_t addr = c->getPeerAddr();
  bond_keys_t keys;
  if (!bond_load_keys(BLE_GAP_ROLE_PERIPH, &addr, &keys)) return false;
  ble_gap_addr_t id = keys.peer_id.id_addr_info;
  // On Bluefruit's callback task, as clearBonds() does, so the loop never
  // waits on flash.
  ada_callback(&id, sizeof(id), forgetAllBut, &id);
  return true;
}

void BleNrf::clearBonds() {
  if (!built_) return;
  for (uint16_t h = 0; h < BLE_MAX_CONNECTION; h++) {
    BLEConnection* c = Bluefruit.Connection(h);
    if (c && c->connected()) c->disconnect();
  }
  // Both of Bluefruit's bond folders; Gnimu is never a central, so the second
  // is only cleared in case. On Bluefruit's callback task, where it saves new
  // bonds too: flash waits on the SoftDevice for seconds while a link is up,
  // and the loop has to keep draining the GNSS.
  ada_callback(NULL, 0, bond_clear_all);
}

}  // namespace gnimu

#endif  // NRF52840_XXAA
