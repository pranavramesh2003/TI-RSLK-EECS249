// Lab16_Tach_UARTmain.c
// Runs on MSP432
// UART-controlled robot with 10 Hz real-time encoder odometry output.
// Listens non-blockingly to single-character control commands over UART0
// (115,200 baud, 8N1) and transmits current (X, Y, Theta) + encoder steps
// at 10 Hz in the format:
//   X=0.0 cm, Y=12.3 cm, Th=90.0 deg, L=201, R=201
//
// UART Commands:
//   F / f : Drive forward
//   B / b : Drive backward
//   L / l : Turn left in place (CCW)
//   R / r : Turn right in place (CW)
//   S / s : Stop motors
//   Z / z : Zero/reset odometry to (0.0 cm, 0.0 cm, 90.0 deg [NORTH])
//
// Connections (TI-RSLK MAX v1.1):
//   UART0 (USB VCP):      P1.2 UCA0RXD, P1.3 UCA0TXD
//   I2C OLED (SSD1306):   P1.6 UCB0SDA, P1.7 UCB0SCL, 3V3, GND
//   Romi Encoders:        P10.5 Left A (TA3CCP1), P5.2 Left B
//                         P10.4 Right A (TA3CCP0), P5.0 Right B
//   Motors (Timer A0):    P2.7 Left PWM, P5.4 Left Dir, P3.7 Left nSLP
//                         P2.6 Right PWM, P5.5 Right Dir, P3.6 Right nSLP
//   Bump switches:        Port 4 (safety stop during motion)

#include <stdint.h>
#include "msp.h"
#include "../inc/Bump.h"
#include "../inc/Clock.h"
#include "../inc/CortexM.h"
#include "../inc/Motor.h"
#include "../inc/SSD1306_I2C.h"
#include "../inc/Tachometer.h"
#include "../inc/TimerA1.h"
#include "../inc/UART0.h"
#include "../inc/fixed.h"

// Robot geometry calibration constants (same units as inc/odometry.h)
#define ODOM_N           360     // encoder counts per wheel revolution
#define ODOM_W           140000  // wheelbase in 0.0001 cm (14.0 cm)
#define ODOM_C           219910  // wheel circumference in 0.0001 cm (~21.991 cm)

// Binary angle representation: 16384 units = 2*pi rad (360 deg)
#define ODOM_PI          8192    //  180 deg
#define ODOM_TWOPI       16384   //  360 deg
#define ODOM_NORTH       4096    //  +90 deg

// Motor PWM duty cycles (0 to 14998)
#define DRIVE_DUTY       3800    // forward/backward speed (~25%)
#define TURN_DUTY        2400    // in-place turn speed (~16%)
#define CMD_TIMEOUT_MS   1500    // safety watchdog if host stops sending

// Shared odometry state updated every 20 ms (50 Hz) by Timer A1 ISR
static volatile int32_t RobotX = 0;                 // 0.0001 cm
static volatile int32_t RobotY = 0;                 // 0.0001 cm
static volatile int32_t RobotTheta = ODOM_NORTH;    // [-8192, +8191]
static volatile int32_t OdomLeftSteps = 0;
static volatile int32_t OdomRightSteps = 0;

static int32_t ZeroLeftSteps = 0;
static int32_t ZeroRightSteps = 0;
static int64_t LastTotalLr = 0;
static int64_t LastTotalRr = 0;
static int OledOk = 0;

static int32_t WrapAngle(int32_t theta){
  while(theta >= ODOM_PI){
    theta -= ODOM_TWOPI;
  }
  while(theta < -ODOM_PI){
    theta += ODOM_TWOPI;
  }
  return theta;
}

static int16_t ClampInt16(int32_t val){
  if(val > 32767) return 32767;
  if(val < -32768) return -32768;
  return (int16_t)val;
}

static void ResetOdometry(void){
  uint16_t lt, rt;
  enum TachDirection ld, rd;
  int32_t totalL, totalR;

  long sr = StartCritical();
  Tachometer_Get(&lt, &ld, &totalL, &rt, &rd, &totalR);
  ZeroLeftSteps = totalL;
  ZeroRightSteps = totalR;
  LastTotalLr = 0;
  LastTotalRr = 0;
  OdomLeftSteps = 0;
  OdomRightSteps = 0;
  RobotX = 0;
  RobotY = 0;
  RobotTheta = ODOM_NORTH;
  EndCritical(sr);
}

// Print signed fixed-point value in tenths (e.g., -123 -> "-12.3")
static void UART0_OutSFix1(int32_t tenths){
  uint32_t mag;
  if(tenths < 0){
    UART0_OutChar('-');
    mag = 0U - (uint32_t)tenths;
  }else{
    mag = (uint32_t)tenths;
  }
  UART0_OutUDec(mag / 10U);
  UART0_OutChar('.');
  UART0_OutUDec(mag % 10U);
}

// Timer A1 periodic ISR (50 Hz / every 20 ms);
// transmits X, Y, Theta, L, R over UART0 every 5th tick (10 Hz).
static void UpdateOdometryISR(void){
  static uint8_t uartDiv = 0;
  uint16_t lt, rt;
  enum TachDirection ld, rd;
  int32_t totalL, totalR;

  Tachometer_Get(&lt, &ld, &totalL, &rt, &rd, &totalR);
  int32_t relL = totalL - ZeroLeftSteps;
  int32_t relR = totalR - ZeroRightSteps;
  OdomLeftSteps = relL;
  OdomRightSteps = relR;

  // Cumulative wheel arc lengths in 0.0001 cm
  int64_t totalLr = ((int64_t)relL * ODOM_C) / ODOM_N;
  int64_t totalRr = ((int64_t)relR * ODOM_C) / ODOM_N;
  int32_t dLr = (int32_t)(totalLr - LastTotalLr);
  int32_t dRr = (int32_t)(totalRr - LastTotalRr);
  LastTotalLr = totalLr;
  LastTotalRr = totalRr;

  // Heading from cumulative wheel difference
  int32_t newTheta = WrapAngle(
      ODOM_NORTH +
      (int32_t)(((totalRr - totalLr) * 2607595LL) / ((int64_t)ODOM_W * 1000LL)));

  // Midpoint integration for (x, y)
  int32_t dTheta = WrapAngle(newTheta - RobotTheta);
  int32_t midTheta = WrapAngle(RobotTheta + dTheta / 2);
  int32_t ds = (dLr + dRr) / 2;

  RobotX += (int32_t)(((int64_t)ds * fixed_cos2(midTheta)) / 65536LL);
  RobotY += (int32_t)(((int64_t)ds * fixed_sin2(midTheta)) / 65536LL);
  RobotTheta = newTheta;

  uartDiv++;
  if(uartDiv >= 5){
    uartDiv = 0;
    UART0_OutString("X=");
    UART0_OutSFix1(RobotX / 1000);
    UART0_OutString(" cm, Y=");
    UART0_OutSFix1(RobotY / 1000);
    UART0_OutString(" cm, Th=");
    UART0_OutSFix1((RobotTheta * 1800) / ODOM_PI);
    UART0_OutString(" deg, L=");
    UART0_OutSDec(relL);
    UART0_OutString(", R=");
    UART0_OutSDec(relR);
    UART0_OutString("\r\n");
  }
}

static void DisplayOLED(char *statusLine){
  int32_t x, y, theta, stepsL, stepsR;
  if(!OledOk){
    return;
  }
  long sr = StartCritical();
  x = RobotX;
  y = RobotY;
  theta = RobotTheta;
  stepsL = OdomLeftSteps;
  stepsR = OdomRightSteps;
  EndCritical(sr);

  SSD1306_SetCursor(0, 0);
  SSD1306_OutString("RSLK HITL Odom 10Hz  ");
  SSD1306_SetCursor(0, 1);
  SSD1306_OutString(statusLine);
  SSD1306_SetCursor(0, 2);
  SSD1306_OutString("X(cm): ");
  SSD1306_OutSFix1(x / 1000);
  SSD1306_OutString("        ");
  SSD1306_SetCursor(0, 3);
  SSD1306_OutString("Y(cm): ");
  SSD1306_OutSFix1(y / 1000);
  SSD1306_OutString("        ");
  SSD1306_SetCursor(0, 4);
  SSD1306_OutString("Th(d): ");
  SSD1306_OutSFix1((theta * 1800) / ODOM_PI);
  SSD1306_OutString("        ");
  SSD1306_SetCursor(0, 5);
  SSD1306_OutString("L stp: ");
  SSD1306_OutSDec(ClampInt16(stepsL));
  SSD1306_OutString("        ");
  SSD1306_SetCursor(0, 6);
  SSD1306_OutString("R stp: ");
  SSD1306_OutSDec(ClampInt16(stepsR));
  SSD1306_OutString("        ");
  SSD1306_SetCursor(0, 7);
  SSD1306_OutString("Cmd: F B L R S Z     ");
}

int main(void){
  uint32_t activeMs = 0;
  uint32_t oledMs = 0;
  uint8_t moving = 0;
  char *statusText = "Status: Ready        ";

  DisableInterrupts();
  Clock_Init48MHz();                       // 48 MHz bus clock, 12 MHz SMCLK
  UART0_Init();                            // 115,200 baud, 8N1
  OledOk = SSD1306_Init(SSD1306_SWITCHCAPVCC); // I2C OLED on P1.6/P1.7
  if(OledOk){
    SSD1306_Clear();
  }
  Bump_Init();                             // Port 4 bump switches
  Motor_Init();                            // Timer A0 PWM + motor GPIO
  Motor_Stop();
  Tachometer_Init();                       // Timer A3 encoder capture
  ResetOdometry();
  TimerA1_Init(&UpdateOdometryISR, 10000); // 50 Hz (20 ms); UART TX at 10 Hz
  // Lower Timer A1 priority (3) below Timer A3 encoder capture (2)
  NVIC->IP[2] = (NVIC->IP[2] & 0xFF00FFFF) | 0x00600000;
  EnableInterrupts();

  DisplayOLED(statusText);

  while(1){
    // Non-blocking check for incoming UART control command
    if(EUSCI_A0->IFG & 0x01){
      char cmd = (char)(EUSCI_A0->RXBUF);
      if((cmd == 'F') || (cmd == 'f')){
        Motor_Forward(DRIVE_DUTY, DRIVE_DUTY);
        moving = 1;
        activeMs = 0;
        statusText = "Status: Forward      ";
      }else if((cmd == 'B') || (cmd == 'b')){
        Motor_Backward(DRIVE_DUTY, DRIVE_DUTY);
        moving = 1;
        activeMs = 0;
        statusText = "Status: Backward     ";
      }else if((cmd == 'L') || (cmd == 'l')){
        Motor_Left(TURN_DUTY, TURN_DUTY);
        moving = 1;
        activeMs = 0;
        statusText = "Status: Turn Left    ";
      }else if((cmd == 'R') || (cmd == 'r')){
        Motor_Right(TURN_DUTY, TURN_DUTY);
        moving = 1;
        activeMs = 0;
        statusText = "Status: Turn Right   ";
      }else if((cmd == 'S') || (cmd == 's')){
        Motor_Stop();
        moving = 0;
        activeMs = 0;
        statusText = "Status: Stopped      ";
      }else if((cmd == 'Z') || (cmd == 'z')){
        Motor_Stop();
        moving = 0;
        activeMs = 0;
        ResetOdometry();
        statusText = "Status: Reset (0,0)  ";
      }
    }

    // Safety bump switch check
    if(moving && Bump_Read()){
      Motor_Stop();
      moving = 0;
      activeMs = 0;
      statusText = "Status: Bump Stop!   ";
    }

    // Watchdog timeout if host stops refreshing motion commands
    if(moving){
      activeMs += 10;
      if(activeMs >= CMD_TIMEOUT_MS){
        Motor_Stop();
        moving = 0;
        activeMs = 0;
        statusText = "Status: Timeout Stop ";
      }
    }

    // Refresh I2C OLED at ~5 Hz (every 200 ms)
    oledMs += 10;
    if(oledMs >= 200){
      oledMs = 0;
      DisplayOLED(statusText);
    }

    Clock_Delay1ms(10);
  }
}
