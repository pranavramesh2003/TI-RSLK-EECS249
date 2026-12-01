// SSD1306_I2C.c
// Runs on MSP432
// Use eUSCI_B0 to send 8-bit codes to the SSD1306 128x64
// pixel OLED to display text, images, or other information.
// I2C version of SSD1306.c, for modules like the Elegoo 128x64 OLED
// Derived from:  SSD1306.c, Jonathan and Daniel Valvano, July 11, 2019,
// which was derived from Adafruit_SSD1306.cpp

/* This example accompanies the book
   "Embedded Systems: Introduction to Robotics,
   Jonathan W. Valvano, ISBN: 9781074544300, copyright (c) 2019
 For more information about my classes, my research, and my books, see
 http://users.ece.utexas.edu/~valvano/

Simplified BSD License (FreeBSD License)
Copyright (c) 2019, Jonathan Valvano, All rights reserved.

Redistribution and use in source and binary forms, with or without modification,
are permitted provided that the following conditions are met:

1. Redistributions of source code must retain the above copyright notice,
   this list of conditions and the following disclaimer.
2. Redistributions in binary form must reproduce the above copyright notice,
   this list of conditions and the following disclaimer in the documentation
   and/or other materials provided with the distribution.

THIS SOFTWARE IS PROVIDED BY THE COPYRIGHT HOLDERS AND CONTRIBUTORS "AS IS"
AND ANY EXPRESS OR IMPLIED WARRANTIES, INCLUDING, BUT NOT LIMITED TO, THE
IMPLIED WARRANTIES OF MERCHANTABILITY AND FITNESS FOR A PARTICULAR PURPOSE
ARE DISCLAIMED. IN NO EVENT SHALL THE COPYRIGHT OWNER OR CONTRIBUTORS BE
LIABLE FOR ANY DIRECT, INDIRECT, INCIDENTAL, SPECIAL, EXEMPLARY, OR CONSEQUENTIAL
DAMAGES (INCLUDING, BUT NOT LIMITED TO, PROCUREMENT OF SUBSTITUTE GOODS OR SERVICES;
LOSS OF USE, DATA, OR PROFITS; OR BUSINESS INTERRUPTION) HOWEVER CAUSED
AND ON ANY THEORY OF LIABILITY, WHETHER IN CONTRACT, STRICT LIABILITY,
OR TORT (INCLUDING NEGLIGENCE OR OTHERWISE) ARISING IN ANY WAY OUT OF THE
USE OF THIS SOFTWARE, EVEN IF ADVISED OF THE POSSIBILITY OF SUCH DAMAGE.

The views and conclusions contained in the software and documentation are
those of the authors and should not be interpreted as representing official
policies, either expressed or implied, of the FreeBSD Project.
*/

#include <stdint.h>
#include "msp.h"
#include "Clock.h"
#include "SSD1306_I2C.h"

// Elegoo 0.96 inch 128x64 OLED (powered with 3.3V)
// Signal        (Elegoo OLED) LaunchPad pin
// UCB0SDA       (Sda)          P1.6, outer right header pin below RST (J2.15)
// UCB0SCL       (Scl)          P1.7, the next one down (J2.14)
// Gnd           (Gnd)          ground
// 3.3V          (Vcc)          3V3 (J1.1), even if the module pin says "5V"
// Power the module from 3.3V, not from 5V.  Its pull-up resistors pull
// SDA and SCL up to Vcc, and the MSP432 pins tolerate at most 3.3V + 0.3V.

// *************************** Screen dimensions ***************************
#define WIDTH     128
#define HEIGHT     64
#define PAGES     (HEIGHT/8)      // a page is 8 pixel rows, one bit per row

#define SSD1306_MEMORYMODE          0x20 ///< See datasheet
#define SSD1306_SETCONTRAST         0x81 ///< See datasheet
#define SSD1306_CHARGEPUMP          0x8D ///< See datasheet
#define SSD1306_SEGREMAP            0xA0 ///< See datasheet
#define SSD1306_DISPLAYALLON_RESUME 0xA4 ///< See datasheet
#define SSD1306_NORMALDISPLAY       0xA6 ///< See datasheet
#define SSD1306_INVERTDISPLAY       0xA7 ///< See datasheet
#define SSD1306_SETMULTIPLEX        0xA8 ///< See datasheet
#define SSD1306_DISPLAYOFF          0xAE ///< See datasheet
#define SSD1306_DISPLAYON           0xAF ///< See datasheet

#define SSD1306_SETLOWCOLUMN        0x00 ///< Page addressing mode, lower nibble of the column
#define SSD1306_SETHIGHCOLUMN       0x10 ///< Page addressing mode, upper nibble of the column
#define SSD1306_SETPAGESTART        0xB0 ///< Page addressing mode, page 0 to 7
#define SSD1306_SETSTARTLINE        0x40 ///< See datasheet
#define SSD1306_NOP                 0xE3 ///< Command with no effect

#define SSD1306_RIGHT_HORIZONTAL_SCROLL              0x26 ///< Init rt scroll
#define SSD1306_LEFT_HORIZONTAL_SCROLL               0x27 ///< Init left scroll
#define SSD1306_VERTICAL_AND_RIGHT_HORIZONTAL_SCROLL 0x29 ///< Init diag scroll
#define SSD1306_VERTICAL_AND_LEFT_HORIZONTAL_SCROLL  0x2A ///< Init diag scroll
#define SSD1306_DEACTIVATE_SCROLL                    0x2E ///< Stop scroll
#define SSD1306_ACTIVATE_SCROLL                      0x2F ///< Start scroll
#define SSD1306_SET_VERTICAL_SCROLL_AREA             0xA3 ///< Set scroll range

#define SSD1306_COMSCANDEC          0xC8 ///< See datasheet
#define SSD1306_SETDISPLAYOFFSET    0xD3 ///< See datasheet
#define SSD1306_SETDISPLAYCLOCKDIV  0xD5 ///< See datasheet
#define SSD1306_SETPRECHARGE        0xD9 ///< See datasheet
#define SSD1306_SETCOMPINS          0xDA ///< See datasheet
#define SSD1306_SETVCOMDETECT       0xDB ///< See datasheet

// The first byte after the slave address in every transaction is a control
// byte: Co, D/C#, and six zeros.  With Co = 0 it applies to all bytes that
// follow, and D/C# says whether those bytes are commands or display data
// (SSD1306 datasheet, section 8.1.5.2).
#define SSD1306_I2C_COMMAND 0x00 ///< Co = 0, D/C# = 0: all following bytes are commands
#define SSD1306_I2C_DATA    0x40 ///< Co = 0, D/C# = 1: all following bytes are display data

static const uint8_t ASCII[][5] = {
   {0x00, 0x00, 0x00, 0x00, 0x00} // 20
  ,{0x00, 0x00, 0x5f, 0x00, 0x00} // 21 !
  ,{0x00, 0x07, 0x00, 0x07, 0x00} // 22 "
  ,{0x14, 0x7f, 0x14, 0x7f, 0x14} // 23 #
  ,{0x24, 0x2a, 0x7f, 0x2a, 0x12} // 24 $
  ,{0x23, 0x13, 0x08, 0x64, 0x62} // 25 %
  ,{0x36, 0x49, 0x55, 0x22, 0x50} // 26 &
  ,{0x00, 0x05, 0x03, 0x00, 0x00} // 27 '
  ,{0x00, 0x1c, 0x22, 0x41, 0x00} // 28 (
  ,{0x00, 0x41, 0x22, 0x1c, 0x00} // 29 )
  ,{0x14, 0x08, 0x3e, 0x08, 0x14} // 2a *
  ,{0x08, 0x08, 0x3e, 0x08, 0x08} // 2b +
  ,{0x00, 0x50, 0x30, 0x00, 0x00} // 2c ,
  ,{0x08, 0x08, 0x08, 0x08, 0x08} // 2d -
  ,{0x00, 0x60, 0x60, 0x00, 0x00} // 2e .
  ,{0x20, 0x10, 0x08, 0x04, 0x02} // 2f /
  ,{0x3e, 0x51, 0x49, 0x45, 0x3e} // 30 0
  ,{0x00, 0x42, 0x7f, 0x40, 0x00} // 31 1
  ,{0x42, 0x61, 0x51, 0x49, 0x46} // 32 2
  ,{0x21, 0x41, 0x45, 0x4b, 0x31} // 33 3
  ,{0x18, 0x14, 0x12, 0x7f, 0x10} // 34 4
  ,{0x27, 0x45, 0x45, 0x45, 0x39} // 35 5
  ,{0x3c, 0x4a, 0x49, 0x49, 0x30} // 36 6
  ,{0x01, 0x71, 0x09, 0x05, 0x03} // 37 7
  ,{0x36, 0x49, 0x49, 0x49, 0x36} // 38 8
  ,{0x06, 0x49, 0x49, 0x29, 0x1e} // 39 9
  ,{0x00, 0x36, 0x36, 0x00, 0x00} // 3a :
  ,{0x00, 0x56, 0x36, 0x00, 0x00} // 3b ;
  ,{0x08, 0x14, 0x22, 0x41, 0x00} // 3c <
  ,{0x14, 0x14, 0x14, 0x14, 0x14} // 3d =
  ,{0x00, 0x41, 0x22, 0x14, 0x08} // 3e >
  ,{0x02, 0x01, 0x51, 0x09, 0x06} // 3f ?
  ,{0x32, 0x49, 0x79, 0x41, 0x3e} // 40 @
  ,{0x7e, 0x11, 0x11, 0x11, 0x7e} // 41 A
  ,{0x7f, 0x49, 0x49, 0x49, 0x36} // 42 B
  ,{0x3e, 0x41, 0x41, 0x41, 0x22} // 43 C
  ,{0x7f, 0x41, 0x41, 0x22, 0x1c} // 44 D
  ,{0x7f, 0x49, 0x49, 0x49, 0x41} // 45 E
  ,{0x7f, 0x09, 0x09, 0x09, 0x01} // 46 F
  ,{0x3e, 0x41, 0x49, 0x49, 0x7a} // 47 G
  ,{0x7f, 0x08, 0x08, 0x08, 0x7f} // 48 H
  ,{0x00, 0x41, 0x7f, 0x41, 0x00} // 49 I
  ,{0x20, 0x40, 0x41, 0x3f, 0x01} // 4a J
  ,{0x7f, 0x08, 0x14, 0x22, 0x41} // 4b K
  ,{0x7f, 0x40, 0x40, 0x40, 0x40} // 4c L
  ,{0x7f, 0x02, 0x0c, 0x02, 0x7f} // 4d M
  ,{0x7f, 0x04, 0x08, 0x10, 0x7f} // 4e N
  ,{0x3e, 0x41, 0x41, 0x41, 0x3e} // 4f O
  ,{0x7f, 0x09, 0x09, 0x09, 0x06} // 50 P
  ,{0x3e, 0x41, 0x51, 0x21, 0x5e} // 51 Q
  ,{0x7f, 0x09, 0x19, 0x29, 0x46} // 52 R
  ,{0x46, 0x49, 0x49, 0x49, 0x31} // 53 S
  ,{0x01, 0x01, 0x7f, 0x01, 0x01} // 54 T
  ,{0x3f, 0x40, 0x40, 0x40, 0x3f} // 55 U
  ,{0x1f, 0x20, 0x40, 0x20, 0x1f} // 56 V
  ,{0x3f, 0x40, 0x38, 0x40, 0x3f} // 57 W
  ,{0x63, 0x14, 0x08, 0x14, 0x63} // 58 X
  ,{0x07, 0x08, 0x70, 0x08, 0x07} // 59 Y
  ,{0x61, 0x51, 0x49, 0x45, 0x43} // 5a Z
  ,{0x00, 0x7f, 0x41, 0x41, 0x00} // 5b [
  ,{0x02, 0x04, 0x08, 0x10, 0x20} // 5c '\'
  ,{0x00, 0x41, 0x41, 0x7f, 0x00} // 5d ]
  ,{0x04, 0x02, 0x01, 0x02, 0x04} // 5e ^
  ,{0x40, 0x40, 0x40, 0x40, 0x40} // 5f _
  ,{0x00, 0x01, 0x02, 0x04, 0x00} // 60 `
  ,{0x20, 0x54, 0x54, 0x54, 0x78} // 61 a
  ,{0x7f, 0x48, 0x44, 0x44, 0x38} // 62 b
  ,{0x38, 0x44, 0x44, 0x44, 0x20} // 63 c
  ,{0x38, 0x44, 0x44, 0x48, 0x7f} // 64 d
  ,{0x38, 0x54, 0x54, 0x54, 0x18} // 65 e
  ,{0x08, 0x7e, 0x09, 0x01, 0x02} // 66 f
  ,{0x0c, 0x52, 0x52, 0x52, 0x3e} // 67 g
  ,{0x7f, 0x08, 0x04, 0x04, 0x78} // 68 h
  ,{0x00, 0x44, 0x7d, 0x40, 0x00} // 69 i
  ,{0x20, 0x40, 0x44, 0x3d, 0x00} // 6a j
  ,{0x7f, 0x10, 0x28, 0x44, 0x00} // 6b k
  ,{0x00, 0x41, 0x7f, 0x40, 0x00} // 6c l
  ,{0x7c, 0x04, 0x18, 0x04, 0x78} // 6d m
  ,{0x7c, 0x08, 0x04, 0x04, 0x78} // 6e n
  ,{0x38, 0x44, 0x44, 0x44, 0x38} // 6f o
  ,{0x7c, 0x14, 0x14, 0x14, 0x08} // 70 p
  ,{0x08, 0x14, 0x14, 0x18, 0x7c} // 71 q
  ,{0x7c, 0x08, 0x04, 0x04, 0x08} // 72 r
  ,{0x48, 0x54, 0x54, 0x54, 0x20} // 73 s
  ,{0x04, 0x3f, 0x44, 0x40, 0x20} // 74 t
  ,{0x3c, 0x40, 0x40, 0x20, 0x7c} // 75 u
  ,{0x1c, 0x20, 0x40, 0x20, 0x1c} // 76 v
  ,{0x3c, 0x40, 0x30, 0x40, 0x3c} // 77 w
  ,{0x44, 0x28, 0x10, 0x28, 0x44} // 78 x
  ,{0x0c, 0x50, 0x50, 0x50, 0x3c} // 79 y
  ,{0x44, 0x64, 0x54, 0x4c, 0x44} // 7a z
  ,{0x00, 0x08, 0x36, 0x41, 0x00} // 7b {
  ,{0x00, 0x00, 0x7f, 0x00, 0x00} // 7c |
  ,{0x00, 0x41, 0x36, 0x08, 0x00} // 7d }
  ,{0x10, 0x08, 0x08, 0x10, 0x08} // 7e ~
//  ,{0x78, 0x46, 0x41, 0x46, 0x78} // 7f DEL
  ,{0x1f, 0x24, 0x7c, 0x24, 0x1f} // 7f UT sign
};

static uint8_t buffer[WIDTH*HEIGHT/8]; // 8192 bits or 1024 bytes
static int vccstate;
// vccstate = SSD1306_SWITCHCAPVCC for normal internal 3.3V power
//            SSD1306_EXTERNALVCC for separate external power
static uint16_t CurrentX = 0;          // column of the next character, 0 to 126
static uint16_t CurrentY = 0;          // page of the next character, 0 to 7
static uint8_t I2C_Stuck = 0;          // nonzero if SCL or SDA were never released

// *************************** I2C layer ***********************************
// The eUSCI has no hardware FIFOs, so every byte is checked as it goes out.
// All waits are bounded: a display that is missing or disconnected stops
// the output, never the program.

// ------------I2C_Config------------
// Configure eUSCI_B0 as an I2C master that talks to the OLED, and leave
// the module held in reset.
// Inputs: address  7-bit I2C address of the OLED
// Outputs: none
// Assumes: Clock_Init48MHz() has been called, so SMCLK = 12 MHz
static void I2C_Config(uint8_t address){
  EUSCI_B0->CTLW0 = EUSCI_B_CTLW0_SWRST; // hold the eUSCI module in reset mode
      // configure UCB0CTLW0 for:
      // bit15      UCA10 = 0; own address is 7 bits
      // bit14      UCSLA10 = 0; slave address is 7 bits
      // bit13      UCMM = 0; single master
      // bit12      UC7BIT = 0; slave address is 7 bits
      // bit11      UCMST = 1; master mode
      // bits10-9   UCMODEx = 3; I2C mode
      // bit8       UCSYNC = 1; synchronous mode
      // bits7-6    UCSSELx = 2; eUSCI clock SMCLK
      // bit5       UCTXACK = 0
      // bit4       UCTR = 1; transmitter
      // bit3       UCTXNACK = 0
      // bit2       UCTXSTP = 0
      // bit1       UCTXSTT = 0
      // bit0       UCSWRST = 1; reset enabled
  EUSCI_B0->CTLW0 = EUSCI_B_CTLW0_SWRST | EUSCI_B_CTLW0_TR | EUSCI_B_CTLW0_SSEL__SMCLK |
                    EUSCI_B_CTLW0_SYNC | EUSCI_B_CTLW0_MODE_3 | EUSCI_B_CTLW0_MST; // 0x0F91
      // set the bit rate for the eUSCI which gets its clock from SMCLK
      // Clock_Init48MHz() sets SMCLK = HFXTCLK/4 = 12 MHz
  EUSCI_B0->BRW = SSD1306_I2C_BRW;       // SCL runs at SMCLK divided by this value
  EUSCI_B0->I2CSA = address;             // slave address of the OLED
  P1->SEL0 |= 0xC0;
  P1->SEL1 &= ~0xC0;                    // configure P1.6 and P1.7 as primary module function (UCB0SDA, UCB0SCL)
  P1->DIR &= ~0xC0;                     // the eUSCI drives these open-drain pins
  EUSCI_B0->IE = 0;                     // this driver polls the flags; interrupts are not used
  EUSCI_B0->IFG = 0;                    // clear all flags
}

// ------------I2C_Ready------------
// Wait until UCB0TXBUF is empty and the eUSCI is ready for the next byte.
// Inputs: none
// Outputs: 1 if UCTXIFG0 is set, 0 if the OLED did not acknowledge
//          (UCNACKIFG set) or SSD1306_I2C_TIMEOUT_US microseconds passed
// Assumes: I2C_Config has configured eUSCI_B0
static int I2C_Ready(void){uint32_t time;
  for(time = 0; time < SSD1306_I2C_TIMEOUT_US; time = time + 1){
    if(EUSCI_B0->IFG & EUSCI_B_IFG_NACKIFG){
      return 0;
    }
    if(EUSCI_B0->IFG & EUSCI_B_IFG_TXIFG0){
      return 1;
    }
    Clock_Delay1us(1);
  }
  return 0;
}

// ------------I2C_Abort------------
// End a transaction that the OLED did not acknowledge by generating a STOP,
// so that the next transaction starts on an idle bus.  If the bus never
// becomes idle, hold eUSCI_B0 in reset, which releases SCL and SDA, and
// leave it there until SSD1306_Init() is called again.
// Inputs: none
// Outputs: none
// Assumes: I2C_Config has configured eUSCI_B0
static void I2C_Abort(void){uint32_t time;
  EUSCI_B0->IFG &= ~EUSCI_B_IFG_NACKIFG;               // clear the not-acknowledge flag
  EUSCI_B0->CTLW0 |= EUSCI_B_CTLW0_TXSTP;              // generate a STOP condition
  for(time = 0; time < SSD1306_I2C_TIMEOUT_US; time = time + 1){
    if((EUSCI_B0->CTLW0 & EUSCI_B_CTLW0_TXSTP) == 0){  // hardware clears UCTXSTP when the STOP is sent
      Clock_Delay1us(5);
      return;
    }
    Clock_Delay1us(1);
  }
  EUSCI_B0->CTLW0 = EUSCI_B_CTLW0_SWRST;               // SCL or SDA is still held low
  I2C_Stuck = 1;
}

// ------------I2C_Transfer------------
// Write to the OLED in one I2C transaction: START, slave address, one
// control byte, count bytes of information, STOP.
// Inputs: control  SSD1306 control byte, SSD1306_I2C_COMMAND or SSD1306_I2C_DATA
//         pt       points to the information to send
//         count    number of bytes to send, 1 to 65535
// Outputs: 0 if the OLED acknowledged every byte and the STOP was sent,
//          nonzero otherwise, in which case the bus needs I2C_Abort
// Assumes: I2C_Config has configured eUSCI_B0, which has been taken out of reset
static int I2C_Transfer(uint8_t control, const uint8_t *pt, uint16_t count){uint32_t time;
  EUSCI_B0->IFG &= ~(EUSCI_B_IFG_TXIFG0 | EUSCI_B_IFG_NACKIFG); // discard flags left by the previous transaction
  EUSCI_B0->CTLW0 |= EUSCI_B_CTLW0_TXSTT;             // START condition, then the slave address
  if(!I2C_Ready()){                     // the OLED did not acknowledge its address
    return 1;
  }
  EUSCI_B0->TXBUF = control;
  while(count != 0){
    if(!I2C_Ready()){                   // the OLED did not acknowledge the last byte
      return 1;
    }
    EUSCI_B0->TXBUF = *pt;
    pt = pt + 1;
    count = count - 1;
  }
  if(!I2C_Ready()){                     // the OLED did not acknowledge the last byte
    return 1;
  }
  EUSCI_B0->CTLW0 |= EUSCI_B_CTLW0_TXSTP;             // STOP condition after the last byte
  for(time = 0; time < SSD1306_I2C_TIMEOUT_US; time = time + 1){
    if((EUSCI_B0->CTLW0 & EUSCI_B_CTLW0_TXSTP) == 0){ // the STOP has been sent
      if(EUSCI_B0->IFG & EUSCI_B_IFG_NACKIFG){        // the last byte was not acknowledged
        return 1;
      }
      Clock_Delay1us(5);                // the SSD1306 needs 1.3 us of idle time before the next START
      return 0;
    }
    Clock_Delay1us(1);
  }
  return 1;                             // the STOP was never sent
}

// ------------I2C_Write------------
// Write to the OLED in one I2C transaction, as I2C_Transfer does, and
// leave the bus idle even when the OLED stops answering.  The bus is
// idle when this returns.
// Inputs: control  SSD1306 control byte, SSD1306_I2C_COMMAND or SSD1306_I2C_DATA
//         pt       points to the information to send
//         count    number of bytes to send, 1 to 65535
// Outputs: 0 if the OLED acknowledged every byte and the STOP was sent,
//          nonzero otherwise
// Assumes: I2C_Config has configured eUSCI_B0, which has been taken out of reset
static int I2C_Write(uint8_t control, const uint8_t *pt, uint16_t count){
  if(I2C_Stuck){                        // nothing is sent until SSD1306_Init() is called again
    return 1;
  }
  if(I2C_Transfer(control, pt, count) != 0){
    I2C_Abort();
    return 1;
  }
  return 0;
}

// ------------I2C_Present------------
// Check whether an OLED acknowledges its I2C address.
// The module has no reset pin, so after power is applied its SSD1306 runs
// its own reset and stays silent until that is finished.  Keep asking for
// about 0.3 s before concluding that no display is attached.
// Inputs: none
// Outputs: 1 if the OLED acknowledged, 0 if it did not
// Assumes: I2C_Config has configured eUSCI_B0 for its address
static int I2C_Present(void){const uint8_t nop = SSD1306_NOP; int tries;
  for(tries = 0; tries < 30; tries++){
    if(I2C_Write(SSD1306_I2C_COMMAND, &nop, 1) == 0){
      return 1;
    }
    if(I2C_Stuck){                      // SCL or SDA are not pulled high: no display is attached
      return 0;
    }
    Clock_Delay1ms(10);
  }
  return 0;
}

// *************************** SSD1306 layer ******************************

// ------------ssd1306CommandList------------
// Send commands to the SSD1306
// Inputs: pt     points to the commands
//         count  number of commands, 1 to 255
// Outputs: 0 if successful, nonzero otherwise
static int ssd1306CommandList(const uint8_t *pt, uint8_t count){
  return I2C_Write(SSD1306_I2C_COMMAND, pt, count);
}

// ------------ssd1306Command------------
// Send one command to the SSD1306
// Inputs: c  8-bit command
// Outputs: 0 if successful, nonzero otherwise
static int ssd1306Command(uint8_t c){
  return I2C_Write(SSD1306_I2C_COMMAND, &c, 1);
}

// ------------ssd1306SetAddress------------
// Set where the next display data byte goes: one of the 8 pages and one of
// the 128 columns of the SSD1306 display RAM.
// Inputs: page    0 to 7 (0 is the top 8 pixel rows)
//         column  0 to 127 (0 is the left edge)
// Outputs: 0 if successful, nonzero otherwise
// Assumes: the SSD1306 is in page addressing mode
static int ssd1306SetAddress(uint8_t page, uint8_t column){
  uint8_t commands[3];
  commands[0] = SSD1306_SETPAGESTART | page;             // B0h to B7h
  commands[1] = SSD1306_SETLOWCOLUMN | (column & 0x0F);  // 00h to 0Fh
  commands[2] = SSD1306_SETHIGHCOLUMN | (column >> 4);   // 10h to 17h
  return ssd1306CommandList(commands, 3);
}

// ------------ssd1306WritePage------------
// Send one page of display data, starting at the left edge of the page.
// Inputs: page  0 to 7
//         pt    points to 128 bytes, one for each column
// Outputs: 0 if successful, nonzero otherwise
// Assumes: the SSD1306 is in page addressing mode
static int ssd1306WritePage(uint8_t page, const uint8_t *pt){
  if(ssd1306SetAddress(page, 0) != 0){
    return 1;
  }
  return I2C_Write(SSD1306_I2C_DATA, pt, WIDTH);
}

// ------------ssd1306Show------------
// Send a 128x64 image to the SSD1306.
// Inputs: pt  points to 1024 bytes, page 0 first, column 0 first in each page
// Outputs: 0 if successful, nonzero otherwise
static int ssd1306Show(const uint8_t *pt){uint8_t page;
  for(page = 0; page < PAGES; page++){
    if(ssd1306WritePage(page, pt) != 0){
      return 1;
    }
    pt = pt + WIDTH;
  }
  return 0;
}

// ALLOCATE & INIT DISPLAY -------------------------------------------------

/*!
    @brief  Allocate RAM for image buffer, initialize peripherals and pins.
    @param  vccst
            VCC selection. Pass SSD1306_SWITCHCAPVCC to generate the display
            voltage (step up) from the 3.3V source, or SSD1306_EXTERNALVCC
            otherwise.
    @return true if the OLED answered and was configured, false otherwise.
    @note   MUST call this function before any drawing or updates!
*/
int SSD1306_Init(int vccst){
  uint8_t commands[] = {
    SSD1306_DISPLAYOFF,                   // 0xAE turn display off
    SSD1306_SETDISPLAYCLOCKDIV, 0x80,     // 0xD5, 0x80 the suggested ratio
    SSD1306_SETMULTIPLEX, HEIGHT - 1,     // 0xA8, 0x3F 1/64 duty for a 128x64 display
    SSD1306_SETDISPLAYOFFSET, 0x0,        // 0xD3, 0x00 no offset
    SSD1306_SETSTARTLINE | 0x0,           // 0x40 line #0
    SSD1306_CHARGEPUMP,                   // 0x8D
    (vccst == SSD1306_EXTERNALVCC) ? 0x10 : 0x14, // disable / enable charge pump
    SSD1306_MEMORYMODE, 0x02,             // 0x20, 0x02 page addressing mode
    SSD1306_SEGREMAP | 0x1,               // 0xA1 column address 127 is mapped to SEG0
    SSD1306_COMSCANDEC,                   // 0xC8 remapped mode, scan from COM63 to COM0
    SSD1306_SETCOMPINS, 0x12,             // 0xDA, 0x12 alternative COM pin configuration
    SSD1306_SETCONTRAST,                  // 0x81
    (vccst == SSD1306_EXTERNALVCC) ? 0x9F : 0xCF, // contrast
    SSD1306_SETPRECHARGE,                 // 0xD9
    (vccst == SSD1306_EXTERNALVCC) ? 0x22 : 0xF1, // precharge period
    SSD1306_SETVCOMDETECT, 0x40,          // 0xDB, 0x40
    SSD1306_DISPLAYALLON_RESUME,          // 0xA4 display follows RAM content
    SSD1306_NORMALDISPLAY,                // 0xA6 normal, not inverted
    SSD1306_DEACTIVATE_SCROLL };          // 0x2E
  int i;
  vccstate = vccst;
  I2C_Stuck = 0;
  // Most modules answer at 0x3C.  The address is 0x3D when the SA0 input
  // of the SSD1306 is high, so try that one if the first stays silent.
  for(i = 0; i < 2; i++){
    I2C_Config(SSD1306_I2C_ADDRESS ^ i);
    EUSCI_B0->CTLW0 &= ~EUSCI_B_CTLW0_SWRST;           // enable eUSCI module
    if(I2C_Present()){
      break;
    }
    if(I2C_Stuck){
      return false;                      // SCL or SDA never became idle
    }
  }
  if(i == 2){
    return false;                        // no display answered at either address
  }
  if(ssd1306CommandList(commands, sizeof(commands)) != 0){
    return false;
  }
  SSD1306_ClearBuffer();
  // the content of the display RAM is random after reset, so blank it
  // before the display is turned on
  if(ssd1306Show(buffer) != 0){
    return false;
  }
  return ssd1306Command(SSD1306_DISPLAYON) == 0;       // 0xAF main screen turn on
}

// DRAWING FUNCTIONS -------------------------------------------------------

/*!
    @brief  Set/clear/invert a single pixel.
    @param  x
            Column of display -- 0 at left to (screen width - 1) at right.
    @param  y
            Row of display -- 0 at top to (screen height - 1) at bottom.
    @param  color
            Pixel color, one of: BLACK, WHITE or INVERSE.
    @return None (void).
    @note   Changes buffer contents only, no immediate effect on display.
*/
void SSD1306_DrawPixel(int16_t x, int16_t y, uint16_t color) {
  if((x >= 0) && (x < WIDTH) && (y >= 0) && (y < HEIGHT)) {
    switch(color) {
     case WHITE:   buffer[x + (y/8)*WIDTH] |=  (1 << (y&7)); break;
     case BLACK:   buffer[x + (y/8)*WIDTH] &= ~(1 << (y&7)); break;
     case INVERSE: buffer[x + (y/8)*WIDTH] ^=  (1 << (y&7)); break;
    }
  }
}

// color is white or black, not invert
void SSD1306_DrawChar(int16_t x, int16_t y, char letter, uint16_t color){int mask;
uint16_t dot;
  if((letter < 0x20) || (letter > 0x7F)){ // not a printable character
    return;
  }
  for(int i=0;i<5;i++){
    mask=0x01;
    for(int j=0; j<7; j++){
      if(ASCII[letter-0x20][i]&mask){
        dot = color;
      }else{
        dot = color^1;
      }
      SSD1306_DrawPixel(x+i,y+j,dot);
      mask=mask<<1;
    }
  }
}
// color is white or black, not invert
void SSD1306_DrawString(int16_t x, int16_t y, char *pt, uint16_t color){
  while(*pt){
    SSD1306_DrawChar(x,y,*pt,color);
    x = x+6; // skip a line
    pt++;
  }
}

/*!
    @brief  Clear contents of display buffer (set all pixels to off).
*/
void SSD1306_ClearBuffer(void){int i;
  for(i=0; i<WIDTH*HEIGHT/8; i++){
    buffer[i] = 0;
  }
  SSD1306_SetCursor(0, 0);
}

/*!
    @brief  Draw a raw bitmap to the RAM buffer.
    @param  xpos      Horizontal position of bottom left corner of image, columns from the left edge.<br>
                        0 is on the left; 126 is near the right
    @param  ypos      Vertical position of bottom left corner of image, rows from the top edge.<br>
                        2 is near the top; 63 is at the bottom
    @param  ptr       Pointer to a 16-color BMP image, such as those made by BmpConvert.exe
    @param  threshold Grayscale colors above this number make corresponding pixel 'on'.<br>
                        0 to 14
*/
void SSD1306_PrintBMP(uint8_t xpos, uint8_t ypos, const uint8_t *ptr, uint8_t threshold){
  int32_t width = ptr[18], height = ptr[22], i, j;
  uint16_t screenx, screeny;
  uint8_t mask;
  // check for clipping
  if((height <= 0) ||              // bitmap is unexpectedly encoded in top-to-bottom pixel order
     ((width%2) != 0) ||           // must be even number of columns
     ((xpos + width) > WIDTH) ||   // right side cut off
     (ypos < (height - 1)) ||      // top cut off
     (ypos > HEIGHT)){             // bottom cut off
    return;
  }
  if(threshold > 14){
    threshold = 14;             // only full 'on' turns pixel on
  }
  // bitmaps are encoded backwards, so start at the bottom left corner of the image
  screeny = ypos/8;
  screenx = xpos + WIDTH*screeny;
  mask = ypos%8;                // row 0 to 7
  mask = 0x01<<mask;            // now stores a mask 0x01 to 0x80
  j = ptr[10];                  // byte 10 contains the offset where image data can be found
  for(i=1; i<=(width*height/2); i=i+1){
    // the left pixel is in the upper 4 bits
    if(((ptr[j]>>4)&0xF) > threshold){
      buffer[screenx] |= mask;
    } else{
      buffer[screenx] &= ~mask;
    }
    screenx = screenx + 1;
    // the right pixel is in the lower 4 bits
    if((ptr[j]&0xF) > threshold){
      buffer[screenx] |= mask;
    } else{
      buffer[screenx] &= ~mask;
    }
    screenx = screenx + 1;
    j = j + 1;
    if((i%(width/2)) == 0){     // at the end of a row
      if(mask > 0x01){
        mask = mask>>1;
      } else{
        mask = 0x80;
        screeny = screeny - 1;
      }
      screenx = xpos + WIDTH*screeny;
      // bitmaps are 32-bit word aligned
      switch((width/2)%4){      // skip any padding
        case 0: j = j + 0; break;
        case 1: j = j + 3; break;
        case 2: j = j + 2; break;
        case 3: j = j + 1; break;
      }
    }
  }
}

/*!
    @brief  Draw a horizontal line.
    @param  x      Leftmost column -- 0 at left to (screen width - 1) at right.
    @param  y      Row of display -- 0 at top to (screen height -1) at bottom.
    @param  w      Width of line, in pixels.
    @param  color  Line color, one of: BLACK, WHITE or INVERSE.
*/
void SSD1306_DrawFastHLine(int16_t x, int16_t y, int16_t w, uint16_t color) {
  while(w > 0){
    SSD1306_DrawPixel(x, y, color);
    x = x + 1;
    w = w - 1;
  }
}

/*!
    @brief  Draw a vertical line.
    @param  x      Column of display -- 0 at left to (screen width -1) at right.
    @param  y      Topmost row -- 0 at top to (screen height - 1) at bottom.
    @param  h      Height of line, in pixels.
    @param  color  Line color, one of: BLACK, WHITE or INVERSE.
*/
void SSD1306_DrawFastVLine(int16_t x, int16_t y, int16_t h, uint16_t color) {
  while(h > 0){
    SSD1306_DrawPixel(x, y, color);
    y = y + 1;
    h = h - 1;
  }
}

/*!
    @brief  Return color of a single pixel in display buffer.
    @param  x
            Column of display -- 0 at left to (screen width - 1) at right.
    @param  y
            Row of display -- 0 at top to (screen height -1) at bottom.
    @return true if pixel is set (usually WHITE, unless display invert mode
            is enabled), false if clear (BLACK).
*/
int SSD1306_GetPixel(int16_t x, int16_t y) {
  if((x >= 0) && (x < WIDTH) && (y >= 0) && (y < HEIGHT)) {
    return (buffer[x + (y / 8) * WIDTH] & (1 << (y & 7)));
  }
  return false; // Pixel out of bounds
}

/*!
    @brief  Get base address of display buffer for direct reading or writing.
*/
uint8_t *SSD1306_GetBuffer(void) {
  return buffer;
}

// REFRESH DISPLAY ---------------------------------------------------------

/*!
    @brief  Push data currently in RAM to SSD1306 display.
    @note   Drawing operations are not visible until this function is
            called.
*/
void SSD1306_DisplayBuffer(void) {
  ssd1306Show(buffer);
}

/*!
    @brief  Clear the OLED by writing zeros to the entire screen and
            reset the cursor to (0,0) (top left corner of screen).
*/
void SSD1306_Clear(void){
  static const uint8_t zeros[WIDTH] = {0};
  uint8_t page;
  for(page = 0; page < PAGES; page++){
    ssd1306WritePage(page, zeros);
  }
  SSD1306_SetCursor(0, 0);
}

/*!
    @brief  Fill the whole screen by drawing a 128x64 bitmap image.
    @param  ptr  Pointer to 1024-byte image with no header or format
                 data.
    @note   Image is sent to screen directly, RAM buffer is unchanged.
*/
void SSD1306_DrawFullImage(const uint8_t *ptr){
  ssd1306Show(ptr);
  SSD1306_SetCursor(0, 0);
}

// SCROLLING FUNCTIONS -----------------------------------------------------

/*!
    @brief  Activate a right-handed scroll for all or part of the display.
    @param  start  First page.
    @param  stop   Last page.
    @note   To scroll the whole display, run: SSD1306_startscrollright(0x00, 0x07)
*/
void SSD1306_startscrollright(uint8_t start, uint8_t stop) {
  uint8_t commands[8];
  commands[0] = SSD1306_RIGHT_HORIZONTAL_SCROLL;
  commands[1] = 0x00;                    // dummy byte
  commands[2] = start;                   // start page
  commands[3] = 0x00;                    // 6 frames
  commands[4] = stop;                    // end page
  commands[5] = 0x00;                    // dummy byte
  commands[6] = 0xFF;                    // 0xFF = vertical scroll disabled
  commands[7] = SSD1306_ACTIVATE_SCROLL;
  ssd1306CommandList(commands, 8);
}

/*!
    @brief  Activate a left-handed scroll for all or part of the display.
    @param  start  First page.
    @param  stop   Last page.
    @note   To scroll the whole display, run: SSD1306_startscrollleft(0x00, 0x07)
*/
void SSD1306_startscrollleft(uint8_t start, uint8_t stop) {
  uint8_t commands[8];
  commands[0] = SSD1306_LEFT_HORIZONTAL_SCROLL;
  commands[1] = 0x00;                    // dummy byte
  commands[2] = start;                   // start page
  commands[3] = 0x00;                    // 6 frames
  commands[4] = stop;                    // end page
  commands[5] = 0x00;                    // dummy byte
  commands[6] = 0xFF;                    // 0xFF = vertical scroll disabled
  commands[7] = SSD1306_ACTIVATE_SCROLL;
  ssd1306CommandList(commands, 8);
}

/*!
    @brief  Activate a diagonal scroll down and to the right for all or
            part of the display.
    @param  start  First page.
    @param  stop   Last page.
    @note   To scroll the whole display, run: SSD1306_startscrolldiagright(0x00, 0x07)
*/
void SSD1306_startscrolldiagright(uint8_t start, uint8_t stop) {
  uint8_t commands[10];
  commands[0] = SSD1306_SET_VERTICAL_SCROLL_AREA;
  commands[1] = 0x00;                    // no rows fixed at the top
  commands[2] = HEIGHT;                  // all 64 rows scroll
  commands[3] = SSD1306_VERTICAL_AND_RIGHT_HORIZONTAL_SCROLL;
  commands[4] = 0x00;                    // dummy byte
  commands[5] = start;                   // start page
  commands[6] = 0x00;                    // 6 frames
  commands[7] = stop;                    // end page
  commands[8] = 0x01;                    // scroll 1 row each time
  commands[9] = SSD1306_ACTIVATE_SCROLL;
  ssd1306CommandList(commands, 10);
}

/*!
    @brief  Activate a diagonal scroll down and to the left for all or
            part of the display.
    @param  start  First page.
    @param  stop   Last page.
    @note   To scroll the whole display, run: SSD1306_startscrolldiagleft(0x00, 0x07)
*/
void SSD1306_startscrolldiagleft(uint8_t start, uint8_t stop) {
  uint8_t commands[10];
  commands[0] = SSD1306_SET_VERTICAL_SCROLL_AREA;
  commands[1] = 0x00;                    // no rows fixed at the top
  commands[2] = HEIGHT;                  // all 64 rows scroll
  commands[3] = SSD1306_VERTICAL_AND_LEFT_HORIZONTAL_SCROLL;
  commands[4] = 0x00;                    // dummy byte
  commands[5] = start;                   // start page
  commands[6] = 0x00;                    // 6 frames
  commands[7] = stop;                    // end page
  commands[8] = 0x01;                    // scroll 1 row each time
  commands[9] = SSD1306_ACTIVATE_SCROLL;
  ssd1306CommandList(commands, 10);
}

/*!
    @brief  Cease a previously-begun scrolling action.
*/
void SSD1306_stopscroll(void) {
  ssd1306Command(SSD1306_DEACTIVATE_SCROLL);
}

// OTHER HARDWARE SETTINGS -------------------------------------------------

/*!
    @brief  Enable or disable display invert mode (white-on-black vs
            black-on-white).
    @param  i
            If true, switch to invert mode (black-on-white), else normal
            mode (white-on-black).
*/
void SSD1306_InvertDisplay(int i) {
  ssd1306Command(i ? SSD1306_INVERTDISPLAY : SSD1306_NORMALDISPLAY);
}

/*!
    @brief  Dim the display.
    @param  dim
            true to enable lower brightness mode, false for full brightness.
*/
void SSD1306_Dim(int dim) {
  uint8_t commands[2];
  commands[0] = SSD1306_SETCONTRAST;
  commands[1] = dim ? 0 : ((vccstate == SSD1306_EXTERNALVCC) ? 0x9F : 0xCF);
  // the range of contrast is too small to be really useful
  // it is useful to dim the display
  ssd1306CommandList(commands, 2);
}

// TEXT OUTPUT -------------------------------------------------------------
// These functions write straight to the display RAM, they do not use the
// buffer.  The SSD1306 stays in page addressing mode: each character is
// preceded by the page and column it goes to.

//********SSD1306_SetCursor*****************
// Move the cursor to the desired X- and Y-position.  The
// next character will be printed here.  X=0 is the leftmost
// column.  Y=0 is the top row.
// Inputs: newX  new X-position of the cursor (0<=newX<=20)
//         newY  new Y-position of the cursor (0<=newY<=7)
// Outputs: none
void SSD1306_SetCursor(uint16_t newX, uint16_t newY){
  if((newX > ((WIDTH/6) - 1)) || (newY > (PAGES - 1))){
    return;                             // bad input; do nothing
  }
  // multiply newX by 6 because each character is 6 columns wide
  CurrentX = newX*6;
  CurrentY = newY;
}

//********SSD1306_OutChar*****************
// Print a character to the SSD1306 128by64 OLED.  The
// character will be printed at the current cursor position,
// the cursor will automatically be updated, and it will
// wrap to the next row or back to the top if necessary.
// One blank column of pixels will be printed to the right
// of the character for readability.  Since characters are 8
// pixels tall and 6 pixels wide, 21 characters fit per row,
// and there are 8 rows.
// Inputs: data  character to print
// Outputs: none
// Assumes: OLED is in page addressing mode (command 0x20, 0x02)
void SSD1306_OutChar(char data){uint8_t packet[6]; int i;
  if((data == 0x0A) || (data == 0x0D)){ // line feed or carriage return
    CurrentX = 0;                       // go to the first column
    CurrentY = CurrentY + 1;            // go to the next row or wrap back to the first row
    if(CurrentY >= PAGES){
      CurrentY = 0;
    }
  }else if((data >= 0x20) && (data <= 0x7F)){ // printable character
    if(CurrentX > (WIDTH - 6)){         // no room for another character in this row
      CurrentX = 0;                     // go to the first column
      CurrentY = CurrentY + 1;          // go to the next row or wrap back to the first row
      if(CurrentY >= PAGES){
        CurrentY = 0;
      }
    }
    for(i=0; i<5; i=i+1){
      packet[i] = ASCII[data - 0x20][i];
    }
    packet[5] = 0x00;                   // blank vertical line padding
    if(ssd1306SetAddress(CurrentY, CurrentX) == 0){
      I2C_Write(SSD1306_I2C_DATA, packet, 6);
    }
    CurrentX = CurrentX + 6;
  }
}

//********SSD1306_OutString*****************
// Print a string of characters to the SSD1306 128by64 OLED.
// The string will automatically wrap, so padding spaces may
// be needed to make the output look optimal.
// Inputs: ptr  pointer to NULL-terminated ASCII string
// Outputs: none
// Assumes: OLED is in page addressing mode (command 0x20, 0x02)
void SSD1306_OutString(char *ptr){
  while(*ptr){
    SSD1306_OutChar(*ptr);
    ptr = ptr + 1;
  }
}

//********SSD1306_OutUDec*****************
// Output a 16-bit number in unsigned decimal format with a
// fixed size of five right-justified digits of output.
// numbers 0 to 65535 printed as "    0" to "65535"
// Inputs: n  16-bit unsigned number
// Outputs: none
void SSD1306_OutUDec(uint16_t n){char message[6]; int i;
  message[5] = 0;                       // null termination
  for(i = 4; i >= 0; i = i - 1){        // least significant digit first
    message[i] = (n%10) + '0';
    n = n/10;
  }
  for(i = 0; i < 4; i = i + 1){         // blank out the leading zeros
    if(message[i] != '0'){
      break;
    }
    message[i] = ' ';
  }
  SSD1306_OutString(message);
}

//********SSD1306_OutSDec*****************
// Output a 16-bit number in signed decimal format with a
// fixed size of six right-justified digits of output.
// numbers -32768 to 32767 printed as "-32768" to " 32767"
// Inputs: n  16-bit signed number
// Outputs: none
void SSD1306_OutSDec(int16_t n){char message[7]; int i; uint32_t m;
  message[6] = 0;                       // null termination
  m = (n < 0) ? -(uint32_t)n : (uint32_t)n;  // magnitude; negating as 32 bits is defined for -32768 too
  for(i = 5; i >= 1; i = i - 1){        // least significant digit first
    message[i] = (m%10) + '0';
    m = m/10;
  }
  for(i = 1; i < 5; i = i + 1){         // blank out the leading zeros
    if(message[i] != '0'){
      break;
    }
    message[i] = ' ';
  }
  message[0] = ' ';                     // positive numbers have a blank for a sign
  if(n < 0){                            // put the minus sign directly to the left of the number
    for(i = 0; i < 5; i = i + 1){
      if(message[i+1] != ' '){
        message[i] = '-';
        break;
      }
    }
  }
  SSD1306_OutString(message);
}

//********SSD1306_OutUFix1*****************
// Output a 16-bit number in unsigned 3-digit fixed point, 0.1 resolution
// numbers 0 to 999 printed as " 0.0" to "99.9"
// Inputs: n  16-bit unsigned number
// Outputs: none
void SSD1306_OutUFix1(uint16_t n){
  char message[5];
  if(n>999)n=999;
  if(n>=100){  // 100 to 999
    message[0] = (n/100+'0'); /* tens digit */
    n = n%100; //the rest
  }else { // 0 to 99
    message[0] = ' '; /* n is between 0.0 and 9.9 */
  }
  message[1] = (n/10+'0'); /* ones digit */
  n = n%10; //the rest
  message[2] = '.';
  message[3] = (n+'0'); /* tenths digit */
  message[4] = 0;
  SSD1306_OutString(message);
}
//********SSD1306_OutSFix1*****************
// Output a 32-bit number in signed 4-digit fixed point, 0.1 resolution
// numbers -9999 to 9999 printed as "-999.0" to "999.9"
// Inputs: n  32-bit signed number
// Outputs: none
void SSD1306_OutSFix1(int32_t n){
  char message[8];
  if(n<-9999) n=-9999;
  if(n>9999)  n=9999;
  if(n<0){
    message[0] = '-';
    n = -n; // now positive
  }else{
    message[0] = ' ';
  }
  if(n>=1000){  // 1000 to 9999
    message[1] = (n/1000+'0'); /* hundreds digit */
    n = n%1000; // the rest
    message[2] = (n/100+'0'); /* tens digit */
    n = n%100;  // the rest
  }else{
    if(n>=100){  // 100 to 999
      message[1] = ' '; /* n is between 0.0 and 9.9 */
      message[2] = (n/100+'0'); /* tens digit */
      n = n%100; //the rest
    }else { // 0 to 99
      message[1] = ' '; /* n is between 0.0 and 9.9 */
      message[2] = ' ';
    }
  }
  message[3] = (n/10+'0'); /* ones digit */
  n = n%10; //the rest
  message[4] = '.';
  message[5] = (n+'0'); /* tenths digit */
  message[6] = 0;
  SSD1306_OutString(message);
}


void SSD1306_OutHex7(uint8_t n){
  n = n&0x0F;
  if(n>9){
    SSD1306_OutChar('A'+n-10);
  }else{
    SSD1306_OutChar(n+'0');        /* ones digit */
  }
}
void SSD1306_OutUHex7(uint8_t n){
  SSD1306_OutString(" 0x");
  SSD1306_OutHex7(n/16); /* 16s digit */
  SSD1306_OutHex7(n);    /* ones digit */
}

void SSD1306_OutUDec16(uint32_t n){
  SSD1306_OutChar(' ');
  if(n>=100){
    SSD1306_OutChar(n/100+'0'); /* 100 digit */
    n = n%100;
    SSD1306_OutChar(n/10+'0'); /* 10 digit */
    SSD1306_OutChar(n%10+'0'); /* ones digit */
  }else{
    SSD1306_OutChar(' ');
    if(n>=10){
      SSD1306_OutChar(n/10+'0'); /* 10 digit */
      SSD1306_OutChar(n%10+'0'); /* ones digit */
    }else{
      SSD1306_OutChar(' ');
      SSD1306_OutChar(n+'0'); /* ones digit */
    }
  }
}
void SSD1306_OutUDec2(uint32_t n){
  if(n>=100){
    SSD1306_OutChar(' ');  /* 100 digit */
    SSD1306_OutChar('*'); /* illegal */
  }else{
    if(n>=10){
      SSD1306_OutChar(n/10+'0'); /* 10 digit */
      SSD1306_OutChar(n%10+'0'); /* ones digit */
    }else{
      SSD1306_OutChar(' ');
      SSD1306_OutChar(n+'0'); /* ones digit */
    }
  }
}
