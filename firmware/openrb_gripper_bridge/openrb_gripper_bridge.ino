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
// Modified 2026 for the MAGPIE gripper from the usb_to_dynamixel example of the OpenRB-150 board package (0.2.1).
// The bytes pass between USB and the servo bus as in the example; dataTransceiver() and ledStatus() are unchanged.
// While the host keeps the USB serial port at kTableBaud, the bytes from USB go to the gripper's calibration table
// (gripper_table.h), which is stored in the last row of flash, and the servo bus keeps its rate and receives nothing.
// loop() compares the USB rate with kTableBaud only after the example's own test finds that the USB rate differs from
// the bus rate, so the bridge does the example's work per pass. Uploading a sketch erases the stored table; write it
// again with `python3 -m magpie_control.dxl_setup calibration --set ...`.

#include <Dynamixel2Arduino.h>

#include "gripper_table.h"

#define DXL_BUS Serial1
#define USB Serial
#define DXL_PACKET_BUFFER_LENGTH  1024

// A USB serial rate that the gripper's servo bus does not use selects the calibration table.
constexpr uint32_t kTableBaud = 38400;

// The last row (256 bytes, four pages of 64) of the SAMD21G18A's 256 KB of flash, outside the sketch's image.
constexpr uint32_t kRowAddress = 0x3FF00;

uint8_t packet_buffer[DXL_PACKET_BUFFER_LENGTH];
unsigned long led_update_time = 0;

Dynamixel2Arduino dxl(DXL_BUS);
gripper_table::Device board;

static void waitFlashReady() {
  while (!NVMCTRL->INTFLAG.bit.READY) {
  }
}

// Erase the row and write the table to its first pages; true when the flash reads back equal.
static bool saveTable(const uint8_t *table, uint16_t length) {
  NVMCTRL->CTRLB.bit.MANW = 1;
  NVMCTRL->ADDR.reg = kRowAddress / 2;  // a 16-bit word address
  NVMCTRL->CTRLA.reg = NVMCTRL_CTRLA_CMDEX_KEY | NVMCTRL_CTRLA_CMD_ER;
  waitFlashReady();
  volatile uint32_t *destination = reinterpret_cast<volatile uint32_t *>(kRowAddress);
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
  const volatile uint8_t *stored = reinterpret_cast<const volatile uint8_t *>(kRowAddress);
  for (uint16_t i = 0; i < length; i++) {
    if (stored[i] != table[i]) return false;
  }
  return true;
}

static void sendToHost(const uint8_t *data, uint16_t length) {
  USB.write(data, length);
}

// A reset without the 1200 bps touch: the bootloader starts the sketch again after about half a second, and setup()
// reads the stored table.
static void restartBoard() {
  USB.flush();
  delay(50);  // the host collects the status packet
  NVIC_SystemReset();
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
  const volatile uint8_t *row = reinterpret_cast<const volatile uint8_t *>(kRowAddress);
  for (uint8_t i = 0; i < gripper_table::kTableSize; i++) stored[i] = row[i];
  board.begin(stored, gripper_table::Io{sendToHost, saveTable, restartBoard});
}

void loop() {
  // put your main code here, to run repeatedly:
  dataTransceiver();

  if(USB.baud() != dxl.getPortBaud())
  {
    if(USB.baud() == kTableBaud)
    {
      serveTable();
    }
    else
    {
      dxl.begin(USB.baud());
    }
  }
}

// Until the host sets another rate, the bytes from USB go to the calibration table, and its status packets go back
// to USB.
void serveTable()
{
  while(USB.baud() == kTableBaud)
  {
    while(USB.available() > 0)
    {
      board.feed(USB.read());
    }
  }
}

void dataTransceiver()
{
  int length = 0;
  int i = 0;

  // USB -> DXL
  length = USB.available();
  if( length > 0 )
  {
    for(i = 0; i < length; i++)
    {
      DXL_BUS.write(USB.read());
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
