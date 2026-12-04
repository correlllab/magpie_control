// C interface to gripper_table.h for tests/test_board_calibration.py, which builds this file into a
// shared library and drives the table with the bytes the Dynamixel SDK writes. The flash row of
// the sketch is an array here; setup() of the sketch is gt_restart.
//
//   g++ -std=c++17 -shared -fPIC -I firmware/openrb_gripper_bridge
//       firmware/test/gripper_table_capi.cpp -o libgripper_table.so
#include <string.h>

#include "gripper_table.h"

namespace {

gripper_table::Device device;
uint8_t to_host[4096];
int to_host_length = 0;
uint8_t flash[gripper_table::kTableSize] = {};
bool save_succeeds = true;
int restarts = 0;

void send(const uint8_t *data, uint16_t length) {
  if (to_host_length + length > static_cast<int>(sizeof(to_host))) return;
  memcpy(to_host + to_host_length, data, length);
  to_host_length += length;
}

bool save(const uint8_t *table, uint16_t length) {
  if (!save_succeeds) return false;
  memcpy(flash, table, length);
  return true;
}

// The board restarts after its status packet has gone, so the packet stays in the queue.
void restart() {
  restarts++;
  device.begin(flash, gripper_table::Io{send, save, restart});
}

}  // namespace

extern "C" {

// Start the board from its flash row, as setup() does after a reset.
void gt_restart() {
  to_host_length = 0;
  device.begin(flash, gripper_table::Io{send, save, restart});
}

// Upload the sketch: the upload erases the row (all 0xFF); then start.
void gt_upload() {
  memset(flash, 0xFF, sizeof(flash));
  save_succeeds = true;
  restarts = 0;
  gt_restart();
}

void gt_write_flash(const uint8_t *row) { memcpy(flash, row, sizeof(flash)); }
void gt_read_flash(uint8_t *row) { memcpy(row, flash, sizeof(flash)); }
void gt_set_save_succeeds(int succeeds) { save_succeeds = succeeds != 0; }
int gt_restarts() { return restarts; }

// Bytes from the host, as the bridge sketch passes them to Device::feed.
void gt_feed(const uint8_t *data, int length) {
  for (int i = 0; i < length; i++) device.feed(data[i]);
}

// Move up to capacity bytes of the table's status packets to data; returns the count.
int gt_take(uint8_t *data, int capacity) {
  const int n = to_host_length < capacity ? to_host_length : capacity;
  memcpy(data, to_host, n);
  memmove(to_host, to_host + n, to_host_length - n);
  to_host_length -= n;
  return n;
}

// The table in RAM.
void gt_read_table(uint8_t *table) { memcpy(table, device.table(), gripper_table::kTableSize); }

}  // extern "C"
