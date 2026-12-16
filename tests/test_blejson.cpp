// Gnimu - GNSS+IMU streaming telemetry
// Copyright (C) 2026 Chris Halstead
// SPDX-License-Identifier: GPL-3.0-or-later

// The Schema and Device info characteristics' JSON (Gnimu protocol,
// docs/frame.md).

#include <assert.h>
#include <stdio.h>
#include <string.h>

#include "../code/Gnimu/src/core/BleJson.h"

using namespace gnimu;

static void testSchemaJson() {
  const FillMask fills[] = {{"vehicle", 3}, {"power", 1}};
  char buf[kBleJsonMaxBytes];
  formatSchemaJson(buf, sizeof(buf), 1, "Gnimu-OBD", 20, fills, 2);
  assert(strcmp(buf, "{\"v\":1,\"d\":\"Gnimu-OBD\",\"r\":20,\"fill\":{\"vehicle\":3,\"power\":1}}") == 0);
}

static void testDeviceInfoJson() {
  const BuildInfo b = {"v0.1.0", "7f7efe5f4d6a", "2026-11-04T17:27:43Z", "esp32c6"};
  const CfgItem cfg[] = {{"hw", "12v", true}, {"emit_hz", "20", false}};
  char buf[kBleJsonMaxBytes];
  formatDeviceInfoJson(buf, sizeof(buf), b, cfg, 2);
  assert(strcmp(buf, "{\"v\":1,\"build\":{\"rev\":\"7f7efe5f4d6a\",\"utc\":\"2026-11-04T17:27:43Z\","
                     "\"target\":\"esp32c6\"},\"cfg\":{\"hw\":\"12v\",\"emit_hz\":20}}") == 0);
  // With the Console's commands.
  formatDeviceInfoJson(buf, sizeof(buf), b, cfg, 2, "[\"D\",\"E\"]");
  assert(strcmp(buf, "{\"v\":1,\"build\":{\"rev\":\"7f7efe5f4d6a\",\"utc\":\"2026-11-04T17:27:43Z\","
                     "\"target\":\"esp32c6\"},\"cfg\":{\"hw\":\"12v\",\"emit_hz\":20},"
                     "\"console\":[\"D\",\"E\"]}") == 0);
  // And Control's.
  formatDeviceInfoJson(buf, sizeof(buf), b, cfg, 2, "[\"D\"]", "[\"R\",\"U\"]");
  assert(strcmp(buf, "{\"v\":1,\"build\":{\"rev\":\"7f7efe5f4d6a\",\"utc\":\"2026-11-04T17:27:43Z\","
                     "\"target\":\"esp32c6\"},\"cfg\":{\"hw\":\"12v\",\"emit_hz\":20},"
                     "\"console\":[\"D\"],\"control\":[\"R\",\"U\"]}") == 0);
}

int main() {
  testSchemaJson();
  testDeviceInfoJson();
  printf("test_blejson: ok\n");
  return 0;
}
