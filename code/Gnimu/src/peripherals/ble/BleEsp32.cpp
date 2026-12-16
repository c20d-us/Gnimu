// Gnimu - GNSS+IMU streaming telemetry
// Copyright (C) 2026 Chris Halstead
// SPDX-License-Identifier: GPL-3.0-or-later

#if defined(ARDUINO_ARCH_ESP32)

#include "BleEsp32.h"

#include <Arduino.h>
#include <BLE2902.h>
#include <BLEDevice.h>
#include <BLESecurity.h>
#include <BLEServer.h>
#include <esp_gap_ble_api.h>

#include <atomic>

#include "../../app/SystemConfig.h"
#include "../../core/ByteRing.h"
#include "../../platform/Clock.h"

namespace gnimu {

namespace {

// ESP_PWR_LVL_N12 (0) through ESP_PWR_LVL_P9 (7) in 3 dB steps.
static_assert(config::kBleTxPowerDbm >= -12 && config::kBleTxPowerDbm <= 9 &&
                  (config::kBleTxPowerDbm + 12) % 3 == 0,
              "ESP32 BLE TX power must be -12..+9 dBm in 3 dB steps");
constexpr esp_power_level_t kTxPower =
    static_cast<esp_power_level_t>((config::kBleTxPowerDbm + 12) / 3);

// Room for the 115-byte Gnimu protocol frame and more; iOS asks for 185.
constexpr uint16_t kLocalMtu = 247;

static_assert(config::kBleMaxBonds <= CONFIG_BT_SMP_MAX_BONDS, "more bonds than Bluedroid keeps");

constexpr char kDeviceInfoUuid[] = "0000180a-0000-1000-8000-00805f9b34fb";

// Room for every characteristic of a profile in one service: the declaration
// and value handles, plus a CCCD for a notify one. Bluedroid's default of 15
// is too few for six.
constexpr uint32_t kServiceHandles = 1 + 3 * kBleMaxCharacteristics;

BLEServer* server = nullptr;
uint8_t charCount = 0;
BLECharacteristic* chars[kBleMaxCharacteristics] = {};
// Each writable characteristic's inbound queue, by its position in the list;
// nullptr for the others.
ByteRing<256> rxRings[kBleMaxWritable];
ByteRing<256>* ringOf[kBleMaxCharacteristics] = {};
std::atomic<bool> linkUp{false};
std::atomic<uint16_t> peerMtu{23};  // ATT default until the exchange raises it
std::atomic<bool> pairingAllowed{false};
std::atomic<bool> pairing{false};  // this connection's pairing request was accepted
std::atomic<bool> bondAdded{false};
std::atomic<bool> pairingRefused{false};
std::atomic<bool> encrypted{false};  // this connection's link is encrypted
// The client's address as it connected, written before linkUp is published.
esp_bd_addr_t peerAddr = {};
// The client's address as the stack gave it when the link encrypted, written
// before `encrypted` is published.
esp_bd_addr_t authAddr = {};
// The stack's bond list as read on the loop: CONFIG_BT_SMP_MAX_BONDS entries
// of keys is too much for the loop's stack.
esp_ble_bond_dev_t bonds[CONFIG_BT_SMP_MAX_BONDS];

class ServerCallbacks : public BLEServerCallbacks {
  void onConnect(BLEServer*, esp_ble_gatts_cb_param_t* param) override {
    // Reset the MTU before publishing the link, so send() never pairs a new
    // connection with the previous peer's MTU.
    peerMtu.store(23, std::memory_order_release);
    memcpy(peerAddr, param->connect.remote_bda, sizeof(peerAddr));
    linkUp.store(true, std::memory_order_release);
  }
  void onDisconnect(BLEServer*) override {
    pairing.store(false, std::memory_order_relaxed);
    encrypted.store(false, std::memory_order_relaxed);
    linkUp.store(false, std::memory_order_release);
  }
  void onMtuChanged(BLEServer*, esp_ble_gatts_cb_param_t* param) override {
    peerMtu.store(param->mtu.mtu, std::memory_order_release);
  }
};

// Pairing is Just Works with bonding, and only while App's window is open.
// Bluedroid asks here before it answers a client's pairing request.
class SecurityCallbacks : public BLESecurityCallbacks {
  bool onSecurityRequest() override {
    const bool allowed = pairingAllowed.load(std::memory_order_acquire);
    (allowed ? pairing : pairingRefused).store(true, std::memory_order_release);
    return allowed;
  }
  // Just Works has no PIN to compare; the window is the only check.
  bool onConfirmPIN(uint32_t) override { return pairingAllowed.load(std::memory_order_acquire); }
  // A bonded client's reconnect also completes here, but without a pairing
  // request first, so only a fresh pairing counts as a new bond.
  void onAuthenticationComplete(esp_ble_auth_cmpl_t desc) override {
    if (desc.success) {
      memcpy(authAddr, desc.bd_addr, sizeof(authAddr));
      encrypted.store(true, std::memory_order_release);
    }
    if (pairing.exchange(false, std::memory_order_acq_rel) && desc.success)
      bondAdded.store(true, std::memory_order_release);
  }
};

// notify() returns nothing; it reports what it did through onStatus(), called
// synchronously from inside notify() on the caller's (loop) task.
using NotifyStatus = BLECharacteristicCallbacks::Status;
NotifyStatus lastNotifyStatus = NotifyStatus::ERROR_NO_CLIENT;

// One object per characteristic, for both directions: the library keeps a
// single callbacks pointer, so a characteristic that notifies and is written
// to needs both handled by the same object.
class CharCallbacks : public BLECharacteristicCallbacks {
 public:
  // `ring` receives the client's writes; nullptr for one that isn't writable.
  // `commands`: each write is one command, ended with '\n' in the ring.
  CharCallbacks(ByteRing<256>* ring, bool commands) : ring_(ring), commands_(commands) {}

 private:
  void onStatus(BLECharacteristic*, Status s, uint32_t) override { lastNotifyStatus = s; }
  // Copy only: parsing and acting on commands happen on the loop.
  void onWrite(BLECharacteristic* c) override {
    if (!ring_) return;
    ring_->push(c->getData(), c->getLength());
    if (commands_) ring_->push(reinterpret_cast<const uint8_t*>("\n"), 1);
  }
  ByteRing<256>* ring_;
  bool commands_;
};

}  // namespace

bool BleEsp32::begin(const BleProfile& p, const char* name, const char* serial, Console& log) {
  link_.setLog(log);
  if (started_) return true;
  if (!built_) {
    // Nothing below works on a stack that didn't start.
    if (!BLEDevice::init(name)) {
      log.log("BLE: stack failed to start \xE2\x9D\x8C");
      return false;
    }
    // Set both: ESP_BLE_PWR_TYPE_DEFAULT reaches connections but not
    // advertising, which would otherwise stay at the controller's +9 dBm.
    BLEDevice::setPower(kTxPower, ESP_BLE_PWR_TYPE_ADV);
    BLEDevice::setPower(kTxPower, ESP_BLE_PWR_TYPE_DEFAULT);
    const int advDbm = BLEDevice::getPower(ESP_BLE_PWR_TYPE_ADV);
    const int connDbm = BLEDevice::getPower(ESP_BLE_PWR_TYPE_DEFAULT);
    if (advDbm == config::kBleTxPowerDbm && connDbm == config::kBleTxPowerDbm) {
      log.log("BLE: TX power %d dBm (advertising and connected) \xE2\x9C\x85", config::kBleTxPowerDbm);
    } else {
      log.log("BLE: TX power requested %d dBm, got advertising %d / connected %d \xE2\x9D\x8C",
              config::kBleTxPowerDbm, advDbm, connDbm);
    }

    // Lets a client that asks for it carry a whole frame in one notification;
    // without it the ESP32 keeps the 23-byte default.
    if (BLEDevice::setMTU(kLocalMtu) != ESP_OK) {
      log.log("BLE: MTU %u not accepted \xE2\x9D\x8C", static_cast<unsigned>(kLocalMtu));
    }

    if (bleHasEncrypted(p)) {
      // Pairing only when a client touches an encrypted characteristic, never
      // on connect: a client that only reads telemetry never sees a prompt.
      BLESecurity::setForceAuthentication(false);
      BLESecurity::setCapability(ESP_IO_CAP_NONE);
      // Identity keys both ways, so a bonded phone is recognised later behind
      // its private address.
      BLESecurity::setInitEncryptionKey(ESP_BLE_ENC_KEY_MASK | ESP_BLE_ID_KEY_MASK);
      BLESecurity::setRespEncryptionKey(ESP_BLE_ENC_KEY_MASK | ESP_BLE_ID_KEY_MASK);
      BLESecurity::setAuthenticationMode(true, false, true);  // bond, no MITM, LE Secure Connections
      BLEDevice::setSecurityCallbacks(new SecurityCallbacks());
    }

    server = BLEDevice::createServer();
    server->setCallbacks(new ServerCallbacks());

    // The profile lists a service's characteristics together, so each service
    // is started once its last one has been added.
    BLEService* service = nullptr;
    size_t rings = 0;
    charCount = p.charCount;
    for (uint8_t i = 0; i < p.charCount; i++) {
      const BleCharacteristic& d = p.chars[i];
      if (i == 0 || strcmp(d.serviceUuid, p.chars[i - 1].serviceUuid) != 0) {
        if (service) service->start();
        service = server->createService(BLEUUID(d.serviceUuid), kServiceHandles);
      }
      uint32_t props = 0;
      if (d.props & kBleNotify) props |= BLECharacteristic::PROPERTY_NOTIFY;
      if (d.props & kBleRead) props |= BLECharacteristic::PROPERTY_READ;
      if (d.props & kBleWrite) {
        props |= BLECharacteristic::PROPERTY_WRITE | BLECharacteristic::PROPERTY_WRITE_NR;
      }
      BLECharacteristic* c = service->createCharacteristic(d.uuid, props);
      // Bluedroid ignores the PROPERTY_*_ENC flags: encryption is a permission.
      const bool encrypted = d.props & kBleEncrypted;
      if (encrypted) {
        c->setAccessPermissions((d.props & kBleRead ? ESP_GATT_PERM_READ_ENCRYPTED : 0) |
                                (d.props & kBleWrite ? ESP_GATT_PERM_WRITE_ENCRYPTED : 0));
      }
      if (d.props & kBleNotify) {
        BLE2902* cccd = new BLE2902();
        // Turning notifications on needs the same encryption as writing.
        if (encrypted) cccd->setAccessPermissions(ESP_GATT_PERM_READ | ESP_GATT_PERM_WRITE_ENCRYPTED);
        c->addDescriptor(cccd);
      }
      if (d.props & kBleWrite) ringOf[i] = &rxRings[rings++];
      if (d.props & (kBleNotify | kBleWrite)) {
        c->setCallbacks(new CharCallbacks(ringOf[i], (d.props & kBleCommands) != 0));
      }
      if (d.value) c->setValue(reinterpret_cast<uint8_t*>(const_cast<char*>(d.value)), strlen(d.value));
      chars[i] = c;
    }
    service->start();

    struct Field {
      const char* uuid;
      const char* value;
    };
    const Field fields[] = {
        {"00002a24-0000-1000-8000-00805f9b34fb", p.model},
        {"00002a25-0000-1000-8000-00805f9b34fb", serial},
        {"00002a29-0000-1000-8000-00805f9b34fb", p.manufacturer},
        {"00002a26-0000-1000-8000-00805f9b34fb", p.firmwareRevision},
        {"00002a27-0000-1000-8000-00805f9b34fb", p.hardwareRevision},
    };
    BLEService* info = server->createService(kDeviceInfoUuid);
    for (const Field& f : fields)
      info->createCharacteristic(f.uuid, BLECharacteristic::PROPERTY_READ)->setValue(f.value);
    info->start();

    BLEAdvertising* adv = BLEDevice::getAdvertising();
    adv->addServiceUUID(p.advertisedServiceUuid);
    adv->addServiceUUID(kDeviceInfoUuid);
    adv->setScanResponse(true);
    built_ = true;
  }
  started_ = true;
  // The library restarts advertising from its own disconnect event, so a
  // connect and disconnect between two update() passes can't strand it.
  server->advertiseOnDisconnect(true);
  const bool advertising = BLEDevice::getAdvertising()->start();
  log.log("BLE: advertising as \"%s\" %s", name, advertising ? "\xE2\x9C\x85" : "\xE2\x9D\x8C");
  return advertising;
}

void BleEsp32::end() {
  if (!started_) return;
  started_ = false;
  // Off before the disconnect below, or its event would restart advertising.
  server->advertiseOnDisconnect(false);
  BLEDevice::getAdvertising()->stop();
  if (server->getConnectedCount() > 0) server->disconnect(server->getConnId());
}

void BleEsp32::update() {
  if (!built_) return;
  link_.edges(linkUp.load(std::memory_order_acquire));
}

bool BleEsp32::connected() const { return started_ && linkUp.load(std::memory_order_acquire); }

bool BleEsp32::send(uint8_t index, const uint8_t* data, size_t len) {
  if (!connected()) return false;
  // A notification carries MTU - 3 bytes; anything longer would arrive cut short.
  if (!link_.admit(len, peerMtu.load(std::memory_order_acquire))) return false;
  // Anything but SUCCESS_NOTIFY - notifications off, no peer, the stack
  // refusing the frame - counts as failed. Congestion isn't visible here: it
  // arrives later as a separate stack event.
  const uint64_t start = PlatformClock::nowUs();
  lastNotifyStatus = NotifyStatus::ERROR_NO_CLIENT;
  chars[index]->setValue(data, len);
  chars[index]->notify();
  return link_.sent(lastNotifyStatus == NotifyStatus::SUCCESS_NOTIFY, start);
}

size_t BleEsp32::read(uint8_t index, uint8_t* out, size_t max) {
  return index < charCount && ringOf[index] ? ringOf[index]->pop(out, max) : 0;
}

BleSend BleEsp32::sendText(uint8_t index, const char* data, size_t len) {
  if (!connected()) return BleSend::NotListening;
  lastNotifyStatus = NotifyStatus::ERROR_NO_CLIENT;
  chars[index]->setValue(reinterpret_cast<const uint8_t*>(data), len);
  chars[index]->notify();
  switch (lastNotifyStatus) {
    case NotifyStatus::SUCCESS_NOTIFY:
      return BleSend::Sent;
    case NotifyStatus::ERROR_GATT:
      // Bluedroid refuses a notification while its buffers are full, and
      // takes them again once they've drained.
      return BleSend::Busy;
    default:
      return BleSend::NotListening;
  }
}

uint16_t BleEsp32::mtu() const { return peerMtu.load(std::memory_order_acquire); }

BleStats BleEsp32::stats() const {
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

void BleEsp32::clearStats() {
  link_.clear();
  rxBytesBase_ = rxDroppedBase_ = 0;
  for (const ByteRing<256>& r : rxRings) {
    rxBytesBase_ += r.pushed();
    rxDroppedBase_ += r.dropped();
  }
}

void BleEsp32::setPairingAllowed(bool allowed) { pairingAllowed.store(allowed, std::memory_order_release); }

bool BleEsp32::takeBondAdded() { return bondAdded.exchange(false, std::memory_order_acq_rel); }

bool BleEsp32::takePairingRefused() { return pairingRefused.exchange(false, std::memory_order_acq_rel); }

uint8_t BleEsp32::bondCount() const {
  if (!built_) return 0;
  const int n = esp_ble_get_bond_device_num();
  return n > 0 ? static_cast<uint8_t>(n) : 0;
}

bool BleEsp32::clientBonded() const {
  if (!connected()) return false;
  if (encrypted.load(std::memory_order_acquire)) return true;
  // Bluedroid keeps its bond list in RAM. A client behind a private address
  // matches here only if the controller resolved it; once it encrypts, the
  // check above answers instead.
  int n = CONFIG_BT_SMP_MAX_BONDS;
  if (esp_ble_get_bond_device_list(&n, bonds) != ESP_OK) return false;
  for (int i = 0; i < n; i++) {
    if (memcmp(bonds[i].bd_addr, peerAddr, sizeof(peerAddr)) == 0 ||
        memcmp(bonds[i].bond_key.pid_key.static_addr, peerAddr, sizeof(peerAddr)) == 0) {
      return true;
    }
  }
  return false;
}

bool BleEsp32::forgetOtherBonds() {
  if (!connected() || !encrypted.load(std::memory_order_acquire)) return false;
  int n = CONFIG_BT_SMP_MAX_BONDS;
  if (esp_ble_get_bond_device_list(&n, bonds) != ESP_OK) return false;
  int keep = -1;
  for (int i = 0; i < n && keep < 0; i++) {
    if (memcmp(bonds[i].bd_addr, authAddr, sizeof(authAddr)) == 0 ||
        memcmp(bonds[i].bond_key.pid_key.static_addr, authAddr, sizeof(authAddr)) == 0) {
      keep = i;
    }
  }
  if (keep < 0) return false;
  // Bluedroid removes them on its own task.
  for (int i = 0; i < n; i++)
    if (i != keep) esp_ble_remove_bond_device(bonds[i].bd_addr);
  return true;
}

void BleEsp32::clearBonds() {
  if (!built_) return;
  int n = CONFIG_BT_SMP_MAX_BONDS;
  if (esp_ble_get_bond_device_list(&n, bonds) == ESP_OK) {
    for (int i = 0; i < n; i++) esp_ble_remove_bond_device(bonds[i].bd_addr);
  }
  if (server->getConnectedCount() > 0) server->disconnect(server->getConnId());
}

}  // namespace gnimu

#endif  // ARDUINO_ARCH_ESP32
