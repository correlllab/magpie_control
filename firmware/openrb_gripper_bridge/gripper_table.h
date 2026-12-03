// The gripper's calibration table on the OpenRB-150: a Dynamixel Protocol 1.0 device at one ID.
//
// The bridge sketch passes bytes between USB and the servo bus as the stock usb_to_dynamixel sketch does. While the
// host has set the USB serial port to the table's rate (38,400 baud in the sketch), the bytes from USB go to
// Device::feed in place of the servo bus, and a complete instruction packet for kBoardId is answered on USB from a
// 64-byte table: PING, READ and WRITE, as an AX-12 answers them. Packets for other IDs and broadcast packets
// (ID 254) get no reply.
//
// Table (little-endian, like the AX-12 control table):
//   0  model number (2 bytes, kModelNumber)         read only
//   2  firmware version                             read only
//   3  ID (kBoardId)                                read only
//   6  table format (kFormatVersion)                read only, set when saved
//   7  1 when a calibration is stored, else 0      read only, set when saved
//   8  six angles, int16 in 0.01 degree:            read and write
//      finger1theta_min, finger1theta_90, finger1theta_max, finger2theta_min, finger2theta_90, finger2theta_max
//   20 servo IDs of finger 1 and finger 2           read and write
//   22 label, 16 bytes of ASCII, zero-padded        read and write
//   62 write kSaveKey to save the table to flash, kEraseKey to clear it, kRestartKey to restart the board
//
// Writes change the table in RAM. Writing kSaveKey to address 62 sets the format and the valid flag, then calls
// Io::save; the status packet is sent after the save and has kErrInstruction set if the save failed. Writing
// kRestartKey sends the status packet and then calls Io::restart, after which the board reads the table from flash.
#pragma once

#include <stdint.h>
#include <string.h>

namespace gripper_table {

constexpr uint8_t kBoardId = 200;
constexpr uint16_t kModelNumber = 0x4D47;  // "GM", MAGPIE gripper calibration table
constexpr uint8_t kFirmwareVersion = 2;
constexpr uint8_t kFormatVersion = 1;
constexpr uint8_t kTableSize = 64;

constexpr uint8_t kAddrModel = 0;
constexpr uint8_t kAddrFirmware = 2;
constexpr uint8_t kAddrId = 3;
constexpr uint8_t kAddrFormat = 6;
constexpr uint8_t kAddrValid = 7;
constexpr uint8_t kAddrAngles = 8;
constexpr uint8_t kAddrFingerIds = 20;
constexpr uint8_t kAddrLabel = 22;
constexpr uint8_t kWritableEnd = 38;  // addresses kAddrAngles to kWritableEnd - 1 can be written
constexpr uint8_t kAddrSave = 62;
constexpr uint8_t kSaveKey = 0x5A;
constexpr uint8_t kEraseKey = 0xE5;
constexpr uint8_t kRestartKey = 0xA5;

constexpr uint8_t kBroadcastId = 254;
constexpr uint8_t kInstPing = 0x01;
constexpr uint8_t kInstRead = 0x02;
constexpr uint8_t kInstWrite = 0x03;
constexpr uint8_t kErrRange = 0x08;
constexpr uint8_t kErrChecksum = 0x10;
constexpr uint8_t kErrInstruction = 0x40;

struct Io {
  void (*send)(const uint8_t *data, uint16_t length);  // a status packet to the host
  bool (*save)(const uint8_t *table, uint16_t length);  // store the table; true when it reads back equal
  void (*restart)();                                    // restart the board, after the status packet has gone
};

class Device {
 public:
  // stored: the table as last saved (kTableSize bytes), or nullptr for an empty table.
  void begin(const uint8_t *stored, const Io &io) {
    io_ = io;
    if (stored != nullptr) {
      memcpy(table_, stored, kTableSize);
    } else {
      memset(table_, 0, kTableSize);
    }
    if (table_[kAddrValid] != 1 || table_[kAddrFormat] != kFormatVersion) {
      memset(table_, 0, kTableSize);  // a blank or foreign flash row holds no calibration
    }
    setFixedFields();
    state_ = kWaitHeader1;
  }

  // One byte from the host.
  void feed(uint8_t byte) {
    switch (state_) {
      case kWaitHeader1:
        if (byte == 0xFF) state_ = kWaitHeader2;
        break;
      case kWaitHeader2:
        state_ = (byte == 0xFF) ? kWaitId : kWaitHeader1;
        break;
      case kWaitId:
        if (byte != 0xFF) {  // a third 0xFF is still part of the header
          id_ = byte;
          state_ = kWaitLength;
        }
        break;
      case kWaitLength:
        if (byte < 2) {  // an instruction and a checksum at least
          state_ = kWaitHeader1;
        } else {
          length_ = byte;
          received_ = 0;
          state_ = kBody;
        }
        break;
      case kBody:
        body_[received_++] = byte;
        if (received_ == length_) {
          state_ = kWaitHeader1;
          complete();
        }
        break;
    }
  }

  const uint8_t *table() const { return table_; }

 private:
  enum State : uint8_t { kWaitHeader1, kWaitHeader2, kWaitId, kWaitLength, kBody };

  void setFixedFields() {
    table_[kAddrModel] = kModelNumber & 0xFF;
    table_[kAddrModel + 1] = kModelNumber >> 8;
    table_[kAddrFirmware] = kFirmwareVersion;
    table_[kAddrId] = kBoardId;
  }

  void complete() {
    if (id_ != kBoardId) return;  // another ID, or a broadcast: no reply from this table
    uint8_t sum = id_ + length_;
    for (uint8_t i = 0; i + 1 < length_; i++) sum += body_[i];
    if (static_cast<uint8_t>(~sum) != body_[length_ - 1]) {
      reply(kErrChecksum, nullptr, 0);
      return;
    }
    const uint8_t instruction = body_[0];
    const uint8_t *params = body_ + 1;
    const uint8_t count = length_ - 2;
    if (instruction == kInstPing) {
      reply(0, nullptr, 0);
    } else if (instruction == kInstRead) {
      if (count != 2) {
        reply(kErrInstruction, nullptr, 0);
      } else if (params[1] == 0 || params[0] + params[1] > kTableSize) {
        reply(kErrRange, nullptr, 0);
      } else {
        reply(0, table_ + params[0], params[1]);
      }
    } else if (instruction == kInstWrite) {
      write(params, count);
    } else {
      reply(kErrInstruction, nullptr, 0);
    }
  }

  void write(const uint8_t *params, uint8_t count) {
    if (count < 2) {
      reply(kErrInstruction, nullptr, 0);
      return;
    }
    const uint8_t address = params[0];
    const uint8_t n = count - 1;
    if (address == kAddrSave && n == 1) {
      if (params[1] == kRestartKey) {
        reply(0, nullptr, 0);
        if (io_.restart != nullptr) io_.restart();
        return;
      }
      if (params[1] == kSaveKey) {
        table_[kAddrFormat] = kFormatVersion;
        table_[kAddrValid] = 1;
      } else if (params[1] == kEraseKey) {
        memset(table_, 0, kTableSize);
        setFixedFields();
      } else {
        reply(kErrRange, nullptr, 0);
        return;
      }
      const bool saved = io_.save != nullptr && io_.save(table_, kTableSize);
      reply(saved ? 0 : kErrInstruction, nullptr, 0);
      return;
    }
    if (address < kAddrAngles || address + n > kWritableEnd) {
      reply(kErrRange, nullptr, 0);
      return;
    }
    memcpy(table_ + address, params + 1, n);
    reply(0, nullptr, 0);
  }

  void reply(uint8_t error, const uint8_t *params, uint8_t count) {
    uint8_t packet[6 + kTableSize];
    packet[0] = 0xFF;
    packet[1] = 0xFF;
    packet[2] = kBoardId;
    packet[3] = count + 2;
    packet[4] = error;
    uint8_t sum = packet[2] + packet[3] + packet[4];
    for (uint8_t i = 0; i < count; i++) {
      packet[5 + i] = params[i];
      sum += params[i];
    }
    packet[5 + count] = ~sum;
    if (io_.send != nullptr) io_.send(packet, 6 + count);
  }

  uint8_t table_[kTableSize] = {};
  uint8_t body_[256] = {};
  uint8_t state_ = kWaitHeader1;
  uint8_t id_ = 0;
  uint8_t length_ = 0;
  uint16_t received_ = 0;
  Io io_ = {nullptr, nullptr, nullptr};
};

}  // namespace gripper_table
