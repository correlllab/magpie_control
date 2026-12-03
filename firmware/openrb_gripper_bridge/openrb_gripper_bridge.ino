// Copyright 2022 ROBOTIS CO., LTD.
//
// Licensed under the Apache License, Version 2.0 (the "License");
// you may not use this file except in compliance with the License.
// You may obtain a copy of the License at
//
//     http://www.apache.org/licenses/LICENSE-2.0
//
// Unless required by applicable law or agreed to in writing, software
// distributed under the License is distributed on an "AS IS" BASIS,
// WITHOUT WARRANTIES OR CONDITIONS OF ANY KIND, either express or implied.
// See the License for the specific language governing permissions and
// limitations under the License.
//
// Modified 2026 for the MAGPIE gripper: the usb_to_dynamixel example of the OpenRB-150 board package (0.2.1), with
// the gripper's calibration table of gripper_table.h answered at ID 200 and kept in one row of flash. The bytes
// between USB and the servo bus pass as in the example. Uploading this sketch clears the stored table; write it
// again with `python3 -m magpie_control.dxl_setup calibration --set ...`.

#include <Dynamixel2Arduino.h>

#include "gripper_table.h"

#define DXL_BUS Serial1
#define USB Serial
#define DXL_PACKET_BUFFER_LENGTH  1024

uint8_t packet_buffer[DXL_PACKET_BUFFER_LENGTH];
unsigned long led_update_time = 0;

Dynamixel2Arduino dxl(DXL_BUS);
gripper_table::Device board;

// One flash row (256 bytes, 4 pages of 64) of the SAMD21G18A for the table. It is part of the sketch's image, so an
// upload writes it to zero, which holds no calibration.
__attribute__((__aligned__(256))) static const uint8_t kStoredRow[256] = {0};

static void waitFlashReady() {
  while (!NVMCTRL->INTFLAG.bit.READY) {
  }
}

static bool saveTable(const uint8_t *table, uint16_t length) {
  NVMCTRL->CTRLB.bit.MANW = 1;
  NVMCTRL->ADDR.reg = reinterpret_cast<uint32_t>(kStoredRow) / 2;
  NVMCTRL->CTRLA.reg = NVMCTRL_CTRLA_CMDEX_KEY | NVMCTRL_CTRLA_CMD_ER;  // erase the row
  waitFlashReady();
  volatile uint32_t *destination = reinterpret_cast<volatile uint32_t *>(const_cast<uint8_t *>(kStoredRow));
  for (uint16_t page = 0; page * 64 < length; page++) {
    NVMCTRL->CTRLA.reg = NVMCTRL_CTRLA_CMDEX_KEY | NVMCTRL_CTRLA_CMD_PBC;  // clear the page buffer
    waitFlashReady();
    for (uint16_t i = page * 64; i < page * 64 + 64 && i < length; i += 4) {
      uint32_t word = 0xFFFFFFFF;
      memcpy(&word, table + i, (length - i) < 4 ? (length - i) : 4);
      destination[i / 4] = word;
    }
    NVMCTRL->CTRLA.reg = NVMCTRL_CTRLA_CMDEX_KEY | NVMCTRL_CTRLA_CMD_WP;  // write the page
    waitFlashReady();
  }
  const volatile uint8_t *stored = kStoredRow;
  for (uint16_t i = 0; i < length; i++) {
    if (stored[i] != table[i]) return false;
  }
  return true;
}

static void sendToHost(const uint8_t *data, uint16_t length) {
  USB.write(data, length);
}

void setup() {
  // put your setup code here, to run once:
  pinMode(LED_BUILTIN, OUTPUT);
  // Use UART port of DYNAMIXEL Shield to debug.
  USB.begin(57600);

  // Set Port baudrate to 57600bps. This has to match with DYNAMIXEL baudrate.
  dxl.begin(USB.baud());
  // Set Port Protocol Version. This has to match with DYNAMIXEL protocol version.

  uint8_t stored[gripper_table::kTableSize];
  const volatile uint8_t *row = kStoredRow;  // volatile: the compiler must not assume the zeros of the image
  for (uint8_t i = 0; i < gripper_table::kTableSize; i++) stored[i] = row[i];
  board.begin(stored, gripper_table::Io{sendToHost, saveTable});
}

void loop() {
  // put your main code here, to run repeatedly:
  dataTransceiver();

  if(USB.baud() != dxl.getPortBaud()) {
    dxl.begin(USB.baud());
  }
}

void dataTransceiver()
{
  int length = 0;
  int i = 0;

  // USB -> DXL, and every byte to the calibration table's parser
  length = USB.available();
  if( length > 0 )
  {
    for(i = 0; i < length; i++)
    {
      uint8_t byte = USB.read();
      DXL_BUS.write(byte);
      board.feed(byte);
    }
    ledStatus();
  }

  // DXL -> USB
  length = DXL_BUS.available();
  if( length > 0 )
  {
    if( length > DXL_PACKET_BUFFER_LENGTH )
    {
      length = DXL_PACKET_BUFFER_LENGTH;
    }
    for(i = 0; i < length; i++)
    {
      packet_buffer[i] = DXL_BUS.read();
    }
    USB.write(packet_buffer, length);
    ledStatus();
  }
}

void ledStatus()
{
  if((millis() - led_update_time) > 200 )
  {
    digitalWrite(LED_BUILTIN, 1);
    led_update_time = millis();
  } else {
    digitalWrite(LED_BUILTIN, 0);
  }
}
