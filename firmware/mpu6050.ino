/*
 * "Bal_Code_v8_with_bluetooth_working_SVPWM" (Optimized for read_com_live3.py)
 * Board: ATmega328P + 2x L6234 + MPU6050 + HC-05 (115200 baud)
 */

#pragma GCC optimize ("3")
#include <math.h>
#include <Wire.h>

// Main loop--------------------------------------------------------
#define LEDPIN   A1

bool power = true;            // run when power is true

volatile uint16_t freqCounter = 0;
uint16_t oldfreqCounter = 0;
uint16_t loop_time = 0;         // how fast is the main loop running

// Telemetry packet delimiters (compatible with read_com_live3.py)
#define STX       0x02
#define ETX       0x03
#define FREQ_MASK 0x3FF         // 30.63 Hz (matches read_com_live3.py)

char rx_buf[16];
uint8_t rx_idx = 0;

// Battery stuff---------------------------------------------------
uint16_t Bat_Voltage = 0;
bool Bat_Discharged = false;

#define dischargeVoltage  (2 * 3.0 * 50.76)
#define resetVoltage      (2 * 3.7 * 50.76)

// Angle calculations from MPU-6050--------------------------------
float kc = 0.0001;
float kv = 0.025;
float kp = 0.20;
float kd = 0.018/ (2 * 0.003);

#define MPU6050      0x68
#define ACCEL_CONFIG 0x1C
#define GYRO_CONFIG  0x1B
#define PWR_MGMT_1   0x6B
#define PWR_MGMT_2   0x6C

// Sensor output scaling
#define accSens    1            // 0 = 2g, 1 = 4g, 2 = 8g, 3 = 16g
#define gyroSens   0            // 0 = 250deg/s, 1 = 500deg/s, 2 = 1000deg/s, 3 = 2000deg/s
#define RESOLUTION 255

int16_t AcX, AcY, GyZ;

// IMU offset values
int16_t AcX_offset = 0;
int16_t AcY_offset = 0;
int16_t GyZ_offset = 0;

int32_t GyZ_filter[16];
uint8_t filter_count = 0;
int32_t GyZ_F;
float robot_angle;
float Acc_angle;

bool vertical = false;
bool GyZ_filter_on = true;

//#define Gyro_amount 0.990
float Gyro_amount = 0.990;
// Motor control---------------------------------------------------
#define PWM_A_MOTOR1 OCR2A
#define PWM_B_MOTOR1 OCR1B
#define PWM_C_MOTOR1 OCR1A

#define PWM_A_MOTOR0 OCR0A
#define PWM_B_MOTOR0 OCR0B
#define PWM_C_MOTOR0 OCR2B

// Space Vector PWM lookup table
const int8_t pwmSinMotor[] = {
  0,  5,  10, 16, 21, 27, 32, 37, 43, 48, 53, 59, 64, 69, 74, 79, 84, 89, 94, 99, 104, 109,
  111, 112, 114, 115, 116, 118, 119, 120, 121, 122, 123, 123, 124, 125, 125, 126, 126, 126, 127,
  127, 127, 127, 127, 127, 126, 126, 126, 125, 125, 124, 123, 123, 122, 121, 120, 119, 118, 116,
  115, 114, 112, 111, 110, 112, 113, 114, 116, 117, 118, 119, 120, 121, 122, 123, 124, 124, 125,
  125, 126, 126, 126, 127, 127, 127, 127, 127, 126, 126, 126, 125, 125, 124, 124, 123, 122, 121,
  120, 119, 118, 117, 116, 114, 113, 112, 110, 106, 101, 97, 92, 87, 82, 77, 72, 66, 61, 56, 51, 45, 40,
  35, 29, 24, 18, 13, 8, 2, -2, -8, -13, -18, -24, -29, -35, -40, -45, -51, -56, -61, -66, -72, -77,
  -82, -87, -92, -97, -101, -106, -110, -112, -113, -114, -116, -117, -118, -119, -120, -121, -122, -123, -124,
  -124, -125, -125, -126, -126, -126, -127, -127, -127, -127, -127, -126, -126, -126, -125, -125, -124, -124, -123,
  -122, -121, -120, -119, -118, -117, -116, -114, -113, -112, -110, -111, -112, -114, -115, -116, -118, -119, -120,
  -121, -122, -123, -123, -124, -125, -125, -126, -126, -126, -127, -127, -127, -127, -127, -127, -126, -126, -126,
  -125, -125, -124, -123, -123, -122, -121, -120, -119, -118, -116, -115, -114, -112, -111, -109, -104, -99, -94,
  -89, -84, -79, -74, -69, -64, -59, -53, -48, -43, -37, -32, -27, -21, -16, -10, -5, 0
};

uint16_t MotorPower = 200;
uint8_t idl_motor_power = 100;

#define L_Motor 0
#define R_Motor 1

uint16_t R_MotorStep = 0;
uint16_t L_MotorStep = 0;

float robot_speed = 0;
int16_t R_Speed = 0;
int16_t L_Speed = 0;

// PID stuff-------------------------------------------------------
int32_t robot_position = 0;
float angle_offset = 0;
float drive_cmd = 0.0;
int16_t turn_cmd = 0;
uint8_t cmd_timeout = 0;

#define PID_out_max  20
#define PID_out_min -25

float PID_in, last_PID_in, Last_last_PID_in, PID_out;

// ================================================================
// SETUP
// ================================================================
void setup()
{
  pinMode(LEDPIN, OUTPUT);
  Serial.begin(115200);

  Wire.begin();
  Wire.setClock(400000);

  Serial.println(F("Bal_Code_v8_SVPWM (115200 baud)"));
  Serial.println(F("Place robot on front or back side within 5s for gyro calibration..."));

  for (int i = 0; i < 10; i++)
  {
    digitalWrite(LEDPIN, !digitalRead(LEDPIN));
    delay(100);
  }

  Serial.println(F("Calibrating gyroscope..."));
  angle_setup();

  battery_test();
  Serial.print(F("Battery voltage = "));
  Serial.println(Bat_Voltage * 0.019698);

  Bl_Setup();
  Serial.println(F("Place robot vertical to run"));

  while (Serial.available()) Serial.read();
}

// ================================================================
// MAIN LOOP
// ================================================================
void loop()
{
  if ((freqCounter & 0x07f) == 0)
  {
    oldfreqCounter = freqCounter;

    // Отправка телеметрии (~30.6 Гц для синхронизации с read_com_live3.py)
    if ((freqCounter & FREQ_MASK) == 0)
    {
      sendBlueToothData();
    }

    // Расчёт угла наклона
    angle_calc();

    // Неблокирующий приём команд движения и PID left to right
    while (Serial.available() > 0)
    {
      char c = Serial.read();

      // 1. Мгновенные однобуквенные команды
      if (c == 'w' || c == 'W')      { rx_idx = 0; drive_cmd = 55.0;  cmd_timeout = 60; continue; }
      else if (c == 's' || c == 'S') { rx_idx = 0; drive_cmd = -55.0; cmd_timeout = 60; continue; }
      else if (c == 'a' || c == 'A') { rx_idx = 0; turn_cmd = -10;    cmd_timeout = 60; continue; }
      else if (c == 'd' || c == 'D') { rx_idx = 0; turn_cmd = 10;     cmd_timeout = 60; continue; }
      else if (c == 'x' || c == 'X') { rx_idx = 0; drive_cmd = 0.0;   turn_cmd = 0; cmd_timeout = 0; continue; }
      else if (c == '0' && rx_idx == 0)
      {
        motorPowerOff();
        vertical = false;
        Last_last_PID_in = 0;
        last_PID_in = 0;
        MotorPower = 0;
        robot_speed = 0;
        robot_position = 0;
        drive_cmd = 0.0;
        turn_cmd = 0;

        Serial.println(F("STOP (0) -> Re-initializing gyro..."));
        angle_setup();
        Serial.println(F("Gyro ready. Place vertical."));
        while (Serial.available()) Serial.read();
        continue;
      }

      // 2. Конец строки: разбор PID-коэффициента (например, p0.25\n)
      if (c == '\n' || c == '\r')
      {
        rx_buf[rx_idx] = '\0';
        if (rx_idx > 1)
        {
          char key = *rx_buf;
          float val = atof(rx_buf + 1);
          if (key == 'o' || key == 'O')      angle_offset = val;
          else if (key == 'p' || key == 'P') kp = val;
          else if (key == 'i' || key == 'I') kc = val;
          else if (key == 'k' || key == 'K') kd = val;
          else if (key == 'v' || key == 'V') kv = val;
          else if (key == 'g' || key == 'G')
          {
            if (val >= 0.0f && val <= 1.0f) Gyro_amount = val;
          }
        }
        rx_idx = 0;
      }
      // 3. Накопление символов числа
      else if (c != ' ')
      {
        if (rx_idx < sizeof(rx_buf) - 1) rx_buf[rx_idx++] = c;
        else rx_idx = 0;
      }
    }

    // Автоматическая остановка при отпускании клавиши (~245 мс)
    if (cmd_timeout > 0) {
      cmd_timeout--;
    } else {
      drive_cmd = 0.0;
      turn_cmd = 0;
    }

    if (power == true) PID_and_motor_comd();
    else
    {
      motorPowerOff();
      Last_last_PID_in = 0;
      last_PID_in = 0;
      MotorPower = 0;
      robot_speed = 0;
      robot_position = 0;
    }

    if (freqCounter > oldfreqCounter)
    {
      if (loop_time < (freqCounter - oldfreqCounter)) loop_time = freqCounter - oldfreqCounter;
    }
  }
}

// ================================================================
// OPTIMIZED TELEMETRY PACKET (STX ... ETX)
// ================================================================
struct __attribute__((packed)) TelemetryPacket {
  uint8_t header1;   // 0xAA
  uint8_t header2;   // 0x55
  int16_t angle;     // robot_angle * 100
  int16_t acc;       // Acc_angle * 100
  uint8_t power;     // MotorPower (0..255)
  int16_t gyro;      // GyZ raw
  uint8_t crc;       // XOR байтов [2..8]
  uint8_t footer;    // 0x03
};

static_assert(sizeof(TelemetryPacket) == 11, "TelemetryPacket must be 11 bytes");

void sendBlueToothData()
{
  TelemetryPacket pkt;
  pkt.header1 = 0xAA;
  pkt.header2 = 0x55;
  pkt.angle   = (int16_t)(robot_angle * 100.0f);
  pkt.acc     = (int16_t)(Acc_angle * 100.0f);
  pkt.power   = (uint8_t)MotorPower;
  pkt.gyro    = (int16_t)(-GyZ);

  // Быстрый расчёт XOR по 7 байтам данных (индексы 2..8)
 
  const uint8_t *raw = (const uint8_t *)&pkt;
  pkt.crc = raw[2] ^ raw[3] ^ raw[4] ^ raw[5] ^ raw[6] ^ raw[7] ^ raw[8];
  pkt.footer = 0x03;
  Serial.write(raw, sizeof(pkt));
  loop_time = 0;
}

// ================================================================
// PID & MOTOR CONTROL
// ================================================================
void PID_and_motor_comd()
{
  if (vertical == true)
  {
    PID_in = robot_angle + angle_offset;

    float dInput = (3 * PID_in - 4 * last_PID_in + Last_last_PID_in);
    Last_last_PID_in = last_PID_in;
    last_PID_in = PID_in;

    PID_out = kp * PID_in + kd * dInput + kc * robot_position + kv * robot_speed;

    if (PID_out > PID_out_max) PID_out = PID_out_max;
    else if (PID_out < PID_out_min) PID_out = PID_out_min;

    robot_speed += PID_out;

    if (robot_speed > 2000 || robot_speed < -2000) vertical = false;

    robot_position += (int32_t)robot_speed - (int32_t)drive_cmd;
    if (robot_position > 30000L)  robot_position = 30000L;
    if (robot_position < -30000L) robot_position = -30000L;

    R_Speed = map(robot_speed, -768, 767, -200, 200) - turn_cmd;
    L_Speed = map(robot_speed, -768, 767, -200, 200) + turn_cmd;

    if (PID_out >= 0) MotorPower = (idl_motor_power + PID_out * 100) * (0.000035 * robot_speed * robot_speed + 1);
    else              MotorPower = (idl_motor_power - PID_out * 100) * (0.000035 * robot_speed * robot_speed + 1);

    if (MotorPower > 235) MotorPower = 235;

    MoveMotors(R_Motor, (uint8_t)(R_MotorStep >> 8), MotorPower);
    MoveMotors(L_Motor, (uint8_t)(L_MotorStep >> 8), MotorPower);
  }
  else
  {
    motorPowerOff();
    Last_last_PID_in = 0;
    last_PID_in = 0;
    MotorPower = 0;
    robot_speed = 0;
    robot_position = 0;
  }
}

void Bl_Setup()
{
  pinMode(3, OUTPUT);
  pinMode(5, OUTPUT);
  pinMode(6, OUTPUT);
  pinMode(9, OUTPUT);
  pinMode(10, OUTPUT);
  pinMode(11, OUTPUT);

  digitalWrite(LEDPIN, HIGH);

  cli();

  TCCR0A = _BV(COM0A1) | _BV(COM0B1) | _BV(WGM00);
  TCCR0B = _BV(CS00);
  TCCR1A = _BV(COM1A1) | _BV(COM1B1) | _BV(WGM10);
  TCCR1B = _BV(CS10);
  TCCR2A = _BV(COM2A1) | _BV(COM2B1) | _BV(WGM20);
  TCCR2B = _BV(CS20);

  TIMSK1 = _BV(TOIE1);
  TIMSK0 &= ~_BV(TOIE0); // Отключение прерывания millis()/delay() на Timer0

  sei();

  OCR2A = 0;
  OCR2B = 0;
  OCR1A = 0;
  OCR1B = 0;
  OCR0A = 0;
  OCR0B = 0;

  motorPowerOff();
}

void motorPowerOff()
{
  MoveMotors(L_Motor, 0, 0);
  MoveMotors(R_Motor, 0, 0);
  R_Speed = 0;
  L_Speed = 0;
}

void MoveMotors(uint8_t motorNumber, uint8_t posStep, uint16_t power)
{
  uint16_t pwm_a = (int16_t)128 + pwmSinMotor[(uint8_t)posStep];
  uint16_t pwm_b = (int16_t)128 + pwmSinMotor[(uint8_t)(posStep + 85)];
  uint16_t pwm_c = (int16_t)128 + pwmSinMotor[(uint8_t)(posStep + 170)];

  pwm_a = (power * pwm_a) >> 8;
  pwm_b = (power * pwm_b) >> 8;
  pwm_c = (power * pwm_c) >> 8;

  if (motorNumber == 0)
  {
    PWM_A_MOTOR0 = (uint8_t)pwm_a;
    PWM_B_MOTOR0 = (uint8_t)pwm_b;
    PWM_C_MOTOR0 = (uint8_t)pwm_c;
  }
  else if (motorNumber == 1)
  {
    PWM_A_MOTOR1 = (uint8_t)pwm_a;
    PWM_B_MOTOR1 = (uint8_t)pwm_b;
    PWM_C_MOTOR1 = (uint8_t)pwm_c;
  }
}

void battery_test()
{
  Bat_Voltage = analogRead(A2);

  if (Bat_Voltage < dischargeVoltage)
  {
    Bat_Discharged = true;
    digitalWrite(LEDPIN, HIGH);
  }
  else
  {
    if (Bat_Voltage > resetVoltage) Bat_Discharged = false;
    if (Bat_Discharged == false) digitalWrite(LEDPIN, !digitalRead(LEDPIN));
  }
}

// ================================================================
// MPU6050 SETUP & ANGLE CALCULATION
// ================================================================
void writeTo(byte device, byte address, byte value)
{
  Wire.beginTransmission(device);
  Wire.write(address);
  Wire.write(value);
  Wire.endTransmission(true);
}

void angle_setup()
{
  writeTo(MPU6050, PWR_MGMT_1, 0x00);
  writeTo(MPU6050, ACCEL_CONFIG, accSens << 3);
  writeTo(MPU6050, GYRO_CONFIG, gyroSens << 3);
  delay(50);

  int32_t AcX_sum = 0, AcY_sum = 0, GyZ_sum = 0;
  uint16_t valid_samples = 0;
  const uint16_t target_samples = 512;

  for (uint16_t i = 0; i < target_samples; i++)
  {
    Wire.beginTransmission(MPU6050);
    Wire.write(0x3B);
    if (Wire.endTransmission(false) == 0 && Wire.requestFrom(MPU6050, 4, true) == 4)
    {
      int16_t rawAcX = (Wire.read() << 8) | Wire.read();
      int16_t rawAcY = (Wire.read() << 8) | Wire.read();

      Wire.beginTransmission(MPU6050);
      Wire.write(0x47);
      if (Wire.endTransmission(false) == 0 && Wire.requestFrom(MPU6050, 2, true) == 2)
      {
        int16_t rawGyZ = (Wire.read() << 8) | Wire.read();

        AcX_sum += rawAcX;
        AcY_sum += rawAcY;
        GyZ_sum += rawGyZ;
        valid_samples++;
      }
    }
    delay(2);
  }

  if (valid_samples == 0)
  {
    vertical = false;
    Serial.println(F("ERR: MPU6050 not responding!"));
    return;
  }

  int16_t AcX_avg = AcX_sum / valid_samples;
  int16_t AcY_avg = AcY_sum / valid_samples;
  int16_t GyZ_avg = GyZ_sum / valid_samples;

  GyZ_offset = -GyZ_avg;
  AcX_offset = 0;
  AcY_offset = 0;

  robot_angle = atan2(-(float)(AcY_avg + AcY_offset), -(float)(AcX_avg + AcX_offset)) * 57.2958f;

  for (uint8_t i = 0; i < 16; i++)
  {
    GyZ_filter[i] = 0;
  }
  filter_count = 0;
}

void angle_calc()
{
  Wire.beginTransmission(MPU6050);
  Wire.write(0x3B);
  Wire.endTransmission(false);
  Wire.requestFrom(MPU6050, 4, true);
  AcX = Wire.read() << 8 | Wire.read();
  AcY = Wire.read() << 8 | Wire.read();

  Wire.beginTransmission(MPU6050);
  Wire.write(0x47);
  Wire.endTransmission(false);
  Wire.requestFrom(MPU6050, 2, true);
  GyZ = Wire.read() << 8 | Wire.read();

  if (GyZ_filter_on == true)
  {
    GyZ_filter[filter_count] = GyZ;
    filter_count++;
    if (filter_count > 15) filter_count = 0;

    GyZ_F = 0;
    for (int i = 0; i < 16; i++)
    {
      GyZ_F += GyZ_filter[i];
    }
    GyZ = GyZ_F >> 4;
  }

  AcX += AcX_offset;
  AcY += AcY_offset;
  GyZ += GyZ_offset;
// В angle_calc():

robot_angle -= GyZ *2 * 3.114E-5f;

  // 2. Единая формула с angle_setup()
Acc_angle = atan2((float)-AcY, (float)-AcX) * 57.2958f;
//Acc_angle = atan2((float)AcX, (float)AcY) * 57.2958f;
robot_angle = robot_angle * Gyro_amount + Acc_angle * (1.0f - Gyro_amount);


  if (robot_angle > 65 || robot_angle < -65) vertical = false;
  if (fabs(robot_angle + angle_offset) < 1.0f) vertical = true;
}

// ================================================================
// TIMER1 INTERRUPT (~31.37 kHz)
// ================================================================
ISR(TIMER1_OVF_vect)
{
  freqCounter++;

  if ((freqCounter & 0x01) == 0)
  {
    R_MotorStep += R_Speed;
    L_MotorStep += L_Speed;
  }
}
