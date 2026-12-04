// Lab16_Tach_UARTmain.c
// Runs on MSP432
// Unified UART-controlled drive + 3-servo robot arm controller with 10 Hz
// real-time encoder odometry output.
// Listens non-blockingly to single-character control commands over UART0
// (115,200 baud, 8N1) and transmits current (X, Y, Theta) + encoder steps
// at 10 Hz in the format:
//   X=0.0 cm, Y=12.3 cm, Th=90.0 deg, L=201, R=201
//
// Drive UART Commands:
//   F / f : Drive forward
//   B / b : Drive backward
//   L / l : Turn left in place (CCW)
//   R / r : Turn right in place (CW)
//   S / s : Stop motors
//   Z / z : Zero/reset odometry to (0.0 cm, 0.0 cm, 90.0 deg [NORTH])
//
// Robot Arm UART Commands (from RobotArmmain.c):
//   P / p : AutoPickup  (HOME -> APPROACH -> GRASP -> CARRY; emits PICK START / PICK DONE)
//   D / d : AutoPlace   (CARRY -> GRASP -> APPROACH -> HOME; emits PLACE START / PLACE DONE)
//   C / c : AutoCycle   (AutoPickup -> 2s wait -> AutoPlace; emits CYCLE DONE)
//   Q / q : Query state (emits STATE: IDLE | HOLDING | FAULT)
//   M / m : Manual fault recovery (if FAULT and bump switches released -> IDLE)
//   H / h : Return arm smoothly to HOME_POSE and reset arm state to IDLE
//
// Timer Allocation (conflict-free):
//   Timer A0 : Wheel drive PWM (P2.6 Right, P2.7 Left)
//   Timer A1 : Arm Height (P2.4) & Tilt (P3.5) servo PWM
//   Timer A2 : Arm Gripper (P5.7) servo PWM
//   Timer A3 : Left/Right wheel tachometer input capture (P10.5, P10.4)
//   SysTick  : 50 Hz (20 ms) odometry update + 10 Hz UART TX trigger
//
// Connections (TI-RSLK MAX v1.1):
//   UART0 (USB VCP):      P1.2 UCA0RXD, P1.3 UCA0TXD
//   I2C OLED (SSD1306):   P1.6 UCB0SDA, P1.7 UCB0SCL, 3V3, GND
//   Romi Encoders:        P10.5 Left A (TA3CCP1), P5.2 Left B
//                         P10.4 Right A (TA3CCP0), P5.0 Right B
//   Motors (Timer A0):    P2.7 Left PWM, P5.4 Left Dir, P3.7 Left nSLP
//                         P2.6 Right PWM, P5.5 Right Dir, P3.6 Right nSLP
//   Robot Arm Servos:     P2.4 Height (TA1.1), P3.5 Tilt (TA1.2), P5.7 Grip (TA2.2)
//   Bump switches:        Port 4 (safety stop during motion & arm sequences)

#include <stdint.h>
#include "msp.h"
#include "../inc/Bump.h"
#include "../inc/Clock.h"
#include "../inc/CortexM.h"
#include "../inc/Motor.h"
#include "../inc/PWM.h"
#include "../inc/SSD1306_I2C.h"
#include "../inc/Tachometer.h"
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

// Servo duty cycle lookup tables (0.333 us units, 60000 = 20 ms period at 50 Hz)
#define HEIGHTARRAYLEN 30
static const uint16_t HEIGHTDUTY[HEIGHTARRAYLEN] = {
 3000, 3093, 3186, 3279, 3372, 3466, 3559, 3652, 3745, 3838,
 3931, 4024, 4117, 4210, 4303, 4397, 4490, 4583, 4676, 4769,
 4862, 4955, 5048, 5141, 5234, 5328, 5421, 5514, 5607, 5700};
static int HeightIndex = 0;

#define TILTARRAYLEN 30
static const uint16_t TILTDUTY[TILTARRAYLEN] = {
 3600, 3672, 3745, 3817, 3890, 3962, 4034, 4107, 4179, 4252,
 4324, 4397, 4469, 4541, 4614, 4686, 4759, 4831, 4903, 4976,
 5048, 5121, 5193, 5266, 5338, 5410, 5483, 5555, 5628, 5700};
static int TiltIndex = 29;

#define GRIPARRAYLEN 30
static const uint16_t GRIPDUTY[GRIPARRAYLEN] = {
 1500, 1697, 1893, 2090, 2286, 2483, 2679, 2876, 3072, 3269,
 3466, 3662, 3859, 4055, 4252, 4448, 4645, 4841, 5038, 5234,
 5431, 5628, 5824, 6021, 6217, 6414, 6610, 6807, 7003, 7200};
static int GripIndex = 0;

// Calibrated arm poses (HeightIndex, TiltIndex, GripIndex)
#define HOME_POSE       0, 29, 0
#define APPROACH_POSE  15, 14, 0
#define GRASP_POSE     15, 14, 4
#define CARRY_POSE     20, 26, 4

typedef enum {
  ARM_IDLE,
  ARM_HOLDING,
  ARM_FAULT
} ArmState;

static volatile ArmState armState = ARM_IDLE;

// Shared odometry state updated every 20 ms (50 Hz) by SysTick ISR
static volatile int32_t RobotX = 0;                 // 0.0001 cm
static volatile int32_t RobotY = 0;                 // 0.0001 cm
static volatile int32_t RobotTheta = ODOM_NORTH;    // [-8192, +8191]
static volatile int32_t OdomLeftSteps = 0;
static volatile int32_t OdomRightSteps = 0;
static volatile uint8_t OdomTxPending = 0;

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
  OdomTxPending = 0;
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

// Configure SysTick for 50 Hz (20 ms) periodic interrupts at priority 3
static void OdometrySysTick_Init50Hz(void){
  SysTick->CTRL = 0;
  SysTick->LOAD = 960000 - 1;          // 48 MHz / 50 Hz = 960,000 cycles (20 ms)
  SysTick->VAL = 0;
  SCB->SHP[11] = (uint8_t)(3U << 5);   // priority 3 (lower than Timer A3 priority 2)
  SysTick->CTRL = 0x00000007;          // enable with core clock and interrupts
}

// SysTick periodic ISR (50 Hz / every 20 ms);
// flags 10 Hz UART TX for the main loop so UART0 bytes never interleave.
void SysTick_Handler(void){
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
    OdomTxPending = 1;
  }
}

static void FlushOdomTx(void){
  if(!OdomTxPending){
    return;
  }
  OdomTxPending = 0;

  long sr = StartCritical();
  int32_t x = RobotX;
  int32_t y = RobotY;
  int32_t th = RobotTheta;
  int32_t relL = OdomLeftSteps;
  int32_t relR = OdomRightSteps;
  EndCritical(sr);

  UART0_OutString("X=");
  UART0_OutSFix1(x / 1000);
  UART0_OutString(" cm, Y=");
  UART0_OutSFix1(y / 1000);
  UART0_OutString(" cm, Th=");
  UART0_OutSFix1((th * 1800) / ODOM_PI);
  UART0_OutString(" deg, L=");
  UART0_OutSDec(relL);
  UART0_OutString(", R=");
  UART0_OutSDec(relR);
  UART0_OutString("\r\n");
}

static void DelayMsAndServiceOdom(uint32_t ms){
  while(ms > 0){
    uint32_t step = (ms > 10U) ? 10U : ms;
    Clock_Delay1ms(step);
    ms -= step;
    FlushOdomTx();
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
  SSD1306_OutString("RSLK Drive+Arm 10Hz  ");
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
  SSD1306_OutString("Cmd: FBLRSZ PDCQMH   ");
}

static int MoveArmTo(int targetH, int targetT, int targetG){
  while((HeightIndex != targetH) ||
        (TiltIndex != targetT) ||
        (GripIndex != targetG)){
    if(Bump_Read() != 0){
      return 0;
    }

    if(HeightIndex < targetH){
      HeightIndex++;
    }else if(HeightIndex > targetH){
      HeightIndex--;
    }

    if(TiltIndex < targetT){
      TiltIndex++;
    }else if(TiltIndex > targetT){
      TiltIndex--;
    }

    if(GripIndex < targetG){
      GripIndex++;
    }else if(GripIndex > targetG){
      GripIndex--;
    }

    PWM_RobotArmDuty0(HEIGHTDUTY[HeightIndex]);
    PWM_RobotArmDuty1(TILTDUTY[TiltIndex]);
    PWM_RobotArmDuty2(GRIPDUTY[GripIndex]);

    DelayMsAndServiceOdom(80);
  }
  return Bump_Read() == 0;
}

static int ArmWait(uint32_t ms){
  while(ms > 0){
    if(Bump_Read() != 0){
      return 0;
    }
    uint32_t step = (ms > 50U) ? 50U : ms;
    DelayMsAndServiceOdom(step);
    ms -= step;
  }
  return Bump_Read() == 0;
}

static int AutoPickup(void){
  if(armState != ARM_IDLE ||
     HeightIndex != 0 ||
     TiltIndex != 29 ||
     GripIndex != 0){
    UART0_OutString("ERR: NOT READY TO PICK\r\n");
    return 0;
  }

  UART0_OutString("PICK START\r\n");
  DisplayOLED("Status: Picking...   ");

  if(!MoveArmTo(APPROACH_POSE))
    goto aborted;
  if(!MoveArmTo(GRASP_POSE))
    goto aborted;
  if(!ArmWait(300))
    goto aborted;
  if(!MoveArmTo(CARRY_POSE))
    goto aborted;

  armState = ARM_HOLDING;
  UART0_OutString("PICK DONE\r\n");
  return 1;

aborted:
  armState = ARM_FAULT;
  UART0_OutString("PICK ABORTED\r\n");
  return 0;
}

static int AutoPlace(void){
  if(armState != ARM_HOLDING ||
     HeightIndex != 20 ||
     TiltIndex != 26 ||
     GripIndex != 4){
    UART0_OutString("ERR: NOT READY TO PLACE\r\n");
    return 0;
  }

  UART0_OutString("PLACE START\r\n");
  DisplayOLED("Status: Dropping...  ");

  if(!MoveArmTo(GRASP_POSE))
    goto aborted;
  if(!ArmWait(500))
    goto aborted;
  if(!MoveArmTo(APPROACH_POSE))
    goto aborted;
  if(!ArmWait(500))
    goto aborted;
  if(!MoveArmTo(HOME_POSE))
    goto aborted;

  armState = ARM_IDLE;
  UART0_OutString("PLACE DONE\r\n");
  return 1;

aborted:
  armState = ARM_FAULT;
  UART0_OutString("PLACE ABORTED\r\n");
  return 0;
}

static void AutoCycle(void){
  if(!AutoPickup()){
    return;
  }
  if(!ArmWait(2000)){
    armState = ARM_FAULT;
    UART0_OutString("CYCLE ABORTED\r\n");
    return;
  }
  if(!AutoPlace()){
    return;
  }
  UART0_OutString("CYCLE DONE\r\n");
}

static void HomeArm(void){
  DisplayOLED("Status: Homing Arm   ");
  if(!MoveArmTo(HOME_POSE)){
    armState = ARM_FAULT;
    UART0_OutString("HOME ABORTED\r\n");
    return;
  }
  armState = ARM_IDLE;
  UART0_OutString("ARM HOME\r\n");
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
  PWM_RobotArmInit(60000, HEIGHTDUTY[HeightIndex], TILTDUTY[TiltIndex], GRIPDUTY[GripIndex]); // Timer A1/A2 50 Hz servos
  Tachometer_Init();                       // Timer A3 encoder capture
  ResetOdometry();
  OdometrySysTick_Init50Hz();              // SysTick 50 Hz (20 ms); UART TX at 10 Hz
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
      }else if((cmd == 'P') || (cmd == 'p')){
        Motor_Stop();
        moving = 0;
        activeMs = 0;
        if(AutoPickup()){
          statusText = "Status: Holding      ";
        }else if(armState == ARM_FAULT){
          statusText = "Status: Arm Fault    ";
        }
      }else if((cmd == 'D') || (cmd == 'd')){
        Motor_Stop();
        moving = 0;
        activeMs = 0;
        if(AutoPlace()){
          statusText = "Status: Place Done   ";
        }else if(armState == ARM_FAULT){
          statusText = "Status: Arm Fault    ";
        }
      }else if((cmd == 'C') || (cmd == 'c')){
        Motor_Stop();
        moving = 0;
        activeMs = 0;
        AutoCycle();
        statusText = (armState == ARM_FAULT) ? "Status: Arm Fault    " : "Status: Cycle Done   ";
      }else if((cmd == 'Q') || (cmd == 'q')){
        if(armState == ARM_IDLE){
          UART0_OutString("STATE: IDLE\r\n");
        }else if(armState == ARM_HOLDING){
          UART0_OutString("STATE: HOLDING\r\n");
        }else{
          UART0_OutString("STATE: FAULT\r\n");
        }
      }else if((cmd == 'M') || (cmd == 'm')){
        if(armState == ARM_FAULT && Bump_Read() == 0){
          armState = ARM_IDLE;
          UART0_OutString("MANUAL RECOVERY ENABLED\r\n");
          statusText = "Status: Arm Idle     ";
        }
      }else if((cmd == 'H') || (cmd == 'h')){
        Motor_Stop();
        moving = 0;
        activeMs = 0;
        HomeArm();
        statusText = (armState == ARM_FAULT) ? "Status: Arm Fault    " : "Status: Arm Home     ";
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

    // Flush 10 Hz odometry UART line
    FlushOdomTx();

    // Refresh I2C OLED at ~5 Hz (every 200 ms)
    oledMs += 10;
    if(oledMs >= 200){
      oledMs = 0;
      DisplayOLED(statusText);
    }

    Clock_Delay1ms(10);
  }
}
