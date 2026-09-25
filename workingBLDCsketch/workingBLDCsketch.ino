#include <SimpleFOC.h>
#include <MPU6050_light.h>

// #define RESET_PIN 19
#define NFT_PIN_LEFT 21
#define NFT_PIN_RIGHT 15
bool latchedFault = false;
BLDCMotor motorLeft = BLDCMotor(7);
BLDCMotor motorRight = BLDCMotor(7);

// init driver
BLDCDriver3PWM driverLeft = BLDCDriver3PWM(32, 33, 25, 22);
BLDCDriver3PWM driverRight = BLDCDriver3PWM(14, 13, 4, 18);
// init as5600
MagneticSensorI2C sensorLeft = MagneticSensorI2C(AS5600_I2C);
MagneticSensorI2C sensorRight = MagneticSensorI2C(AS5600_I2C);

Commander command = Commander(Serial);
MPU6050 mpu(Wire);
struct state
{
  float x = 0.0;
  float x_dot = 0.0;
  float x_ddot = 0.0;
  float theta = 0.0;
  float theta_dot = 0.0;
  float theta_ddot = 0.0;
  float yaw_dot = 0.0;
  float yaw_ddot = 0.0;
};
struct pidMemory
{
  float x_dot_integral = 0.0;
  float theta_integral = 0.0;
  float yaw_integral = 0.0;
  float last_timestamp = 0.0;
  float last_yaw_timestamp = 0.0;
};

struct stateMemory
{
  float last_theta = 0.0;
  float last_theta_dot = 0.0;
  float last_x_dot = 0.0;
  float last_x_ddot = 0.0;
  float lastVelCheck = 0.0;
  float last_angleL = 0.0;
  float last_angleR = 0.0;
  float last_yaw_dot = 0.0;
  float last_yaw_ddot = 0.0;
};

state robotState;
pidMemory pidMem;
stateMemory stateMem;

float Kpp = 7.5;
float Kip = 0.0;
float Kdp = 1.1;
float Kpa = 0.3;
float Kia = 0.00;
float Kda = 0.11;
float Kpy = 0.0;
float Kiy = 0.0;
float Kdy = 0.0;
// Last working gains
// float Kpp = 7.5;
// float Kip = 0.0;
// float Kdp = 1.1;
// float Kpa = 0.3;
// float Kia = 0.00;
// float Kda = 0.11;

// motor commander
void doTargetR(char *cmd) { command.scalar(&motorRight.target, cmd); }
void doLimitR(char *cmd) { command.scalar(&motorRight.voltage_limit, cmd); }
void doTargetL(char *cmd) { command.scalar(&motorLeft.target, cmd); }
void doLimitL(char *cmd) { command.scalar(&motorLeft.voltage_limit, cmd); }
void doMotorLeft(char *cmd) { command.motor(&motorLeft, cmd); }
void doMotorRight(char *cmd) { command.motor(&motorRight, cmd); }
void onPIDR(char *cmd) { command.pid(&motorRight.PID_velocity, cmd); }
void onLPFR(char *cmd) { command.lpf(&motorRight.LPF_velocity, cmd); }
void onPIDL(char *cmd) { command.pid(&motorLeft.PID_velocity, cmd); }
void onLPFL(char *cmd) { command.lpf(&motorLeft.LPF_velocity, cmd); }
void onMotion(char *cmd) { command.motion(&motorRight, cmd); }

// PID commander
void onKpp(char *cmd) { command.scalar(&Kpp, cmd); }
void onKip(char *cmd) { command.scalar(&Kip, cmd); }
void onKdp(char *cmd) { command.scalar(&Kdp, cmd); }
void onKpa(char *cmd) { command.scalar(&Kpa, cmd); }
void onKia(char *cmd) { command.scalar(&Kia, cmd); }
void onKda(char *cmd) { command.scalar(&Kda, cmd); }

const float Kt = (60 / (2 * PI)) / 100.0;
const float wheelRadius = 0.0665 / 2.0;
const float MAX_LEAN_ANGLE = 0.15; // rad
const float MAX_CURRENT = 0.5;     // Amps
const float alpha_x_dot = 0.35;
const float alpha_x_ddot = 0.95;
const float alpha_theta = 0.5;
const float alpha_theta_dot = 0.4;
const float alpha_yaw_dot = 0.3;
float offsetL;
float offsetR;

float target_lean_angle_global = 0.0;

float lpf(float alpha, float val, float last_val)
{
  return (alpha * val + (1.0 - alpha) * last_val);
}

float controller(MagneticSensorI2C &sensorL, MagneticSensorI2C &sensorR, MPU6050 &mpu, float target_x)
{

  // float Kpp = -.14;
  // float Kip = 0.0;
  // float Kdp = -0.055;

  float dt = (micros() - pidMem.last_timestamp) / 1e6;
  if (pidMem.last_timestamp == 0)
  {
    pidMem.last_timestamp = micros();
    return 0.0;
  }
  float error_vel = target_x - robotState.x_dot;
  // P, velocity term
  float Pp = Kpp * error_vel;
  // Integral term, (integral of velocity is delta position)
  pidMem.x_dot_integral = pidMem.x_dot_integral + (error_vel * dt);

  float Ip = Kip * pidMem.x_dot_integral;
  // D, based on windowed differentiation of x_dot(acceleration)
  float Dp = -Kdp * robotState.x_ddot;
  // LPF filtering occurs in the window block
  float target_lean_angle = Pp + Ip + Dp;

  // Target Angle clamping
  target_lean_angle = max((float)-MAX_LEAN_ANGLE, min((float)MAX_LEAN_ANGLE, target_lean_angle));
  target_lean_angle_global = target_lean_angle;

  // Inner loop for angle
  float error_angle = target_lean_angle - robotState.theta;
  // P, angle term, based on fused sensor data
  float Pa = Kpa * error_angle;
  // Integral(I) term
  pidMem.theta_integral = pidMem.theta_integral + error_angle * dt;
  float Ia = Kia * pidMem.theta_integral;
  // D, based on gyro data
  float Da = -Kda * robotState.theta_dot;
  float torque = Pa + Ia + Da;
  // torque clamping for safety and real motor limits
  torque = max((float)-0.06, min((float)0.06, torque));
  pidMem.last_timestamp = micros();
  return torque;
}

float calculateIw(BLDCMotor &motor, MagneticSensorI2C &sensor)
{
  unsigned long start = micros();
  sensor.update();
  float test_ms = 15.0;
  float test_current = 0.14;
  motor.target = test_current;
  float Vi = sensor.getVelocity();
  while (micros() - start < test_ms * 1e3)
  {
    motor.loopFOC();
    motor.move();
    sensor.update();
  }
  float Ve = sensor.getVelocity();
  Serial.print("ve ");
  Serial.print(Ve);
  Serial.print("  vi  ");
  Serial.println(Vi);
  float accel = (Ve - Vi) / (test_ms / 1e3);
  Serial.print("accel: ");
  Serial.println(accel);
  float I_w = (Kt * (test_current)) / fabs(accel);
  Serial.print("I_w: ");
  Serial.println(I_w, 6);
  return I_w;
}

float torqueDifferential(float target_yaw_rate)
{
  float dt = (micros() - pidMem.last_yaw_timestamp) / 1e6;
  if (pidMem.last_yaw_timestamp == 0)
  {
    pidMem.last_yaw_timestamp = micros();
    return 0.0;
  }
  float yaw_rate_error = target_yaw_rate - robotState.yaw_dot;
  float Py = Kpy * yaw_rate_error;
  float Dy = Kdy * robotState.yaw_ddot;

  pidMem.yaw_integral += pidMem.yaw_integral + dt * yaw_rate_error;
  float Iy = Kiy * pidMem.yaw_integral;
  return Py + Iy + Dy;
}

void updateState(float angleL_, float angleR_, MPU6050 &mpu_, float interval_ms)
{
  robotState.x = ((angleL_ + angleR_) / 2.0) * wheelRadius;
  if ((millis() - stateMem.lastVelCheck) > interval_ms)
  {
    float velL = (angleL_ - stateMem.last_angleL) / (interval_ms / 1000.0) * wheelRadius;
    float velR = (angleR_ - stateMem.last_angleR) / (interval_ms / 1000.0) * wheelRadius;
    robotState.x_dot = lpf(alpha_x_dot, (velL + velR) / 2.0, stateMem.last_x_dot);
    robotState.x_ddot = lpf(alpha_x_ddot, (robotState.x_dot - stateMem.last_x_dot) / (interval_ms / 1000.0), stateMem.last_x_ddot);
    stateMem.last_x_dot = robotState.x_dot;
    stateMem.last_x_ddot = robotState.x_ddot;
    stateMem.lastVelCheck = millis();
    stateMem.last_angleL = angleL_;
    stateMem.last_angleR = angleR_;
  }
  robotState.theta = mpu.getAngleY() * (PI / 180.0);
  robotState.theta = lpf(alpha_theta, robotState.theta, stateMem.last_theta);
  stateMem.last_theta = robotState.theta;

  robotState.theta_dot = mpu.getGyroY() * (PI / 180.0);
  robotState.theta_dot = lpf(alpha_theta_dot, robotState.theta_dot, stateMem.last_theta_dot);
  stateMem.last_theta_dot = robotState.theta_dot;

  robotState.yaw_dot = mpu.getGyroZ() * (PI / 180.0);
  robotState.yaw_dot = lpf(alpha_yaw_dot, robotState.yaw_dot, stateMem.last_yaw_dot);
      robotState.yaw_ddot = mpu.getAccZ() * (PI / 180.0);
  robotState.yaw_dot = lpf(alpha_yaw_dot, robotState.yaw_dot, stateMem.last_yaw_dot);
  stateMem.last_yaw_dot = robotState.yaw_dot;
  stateMem.last_yaw_ddot = robotState.yaw_ddot;
}

void setup()
{
  pinMode(NFT_PIN_LEFT, INPUT_PULLUP);
  pinMode(NFT_PIN_RIGHT, INPUT_PULLUP);
  Serial.begin(115200);
  SimpleFOCDebug::enable(&Serial);

  // pinMode(FAULT_PIN, INPUT_PULLUP);
  // pinMode(RESET_PIN, OUTPUT);
  // digitalWrite(RESET_PIN, HIGH);

  // I2C init -- add in multiplexer
  Wire.begin(26, 27); // SDA, SCL - adjust to your wiring
  Wire.setClock(400000);
  sensorLeft.init(&Wire);

  Wire1.begin(19, 23);
  Wire1.setClock(400000);
  sensorRight.init(&Wire1);

  // Link motor to sensor
  motorLeft.linkSensor(&sensorLeft);
  motorRight.linkSensor(&sensorRight);

  // driver
  driverLeft.voltage_power_supply = 12; // match your actual supply
  driverLeft.voltage_limit = 11.5;
  driverLeft.init();

  driverRight.voltage_power_supply = 12;
  driverRight.voltage_limit = 11.5;
  driverRight.init();
  // Linke motor to driver
  motorLeft.linkDriver(&driverLeft);
  motorRight.linkDriver(&driverRight);
  // FOC modulation + control type
  // motorLeft.foc_modulation = FOCModulationType::SpaceVectorPWM;
  // motorLeft.controller = MotionControlType::velocity; // closed-loop velocity, not angle yet
  // motorLeft.torque_controller = TorqueControlType::voltage;

  // motorRight.foc_modulation = FOCModulationType::SpaceVectorPWM;
  // motorRight.controller = MotionControlType::velocity; // closed-loop velocity, not angle yet
  // motorRight.torque_controller = TorqueControlType::voltage;

  // motorLeft phase_resistance = 23.45 / 2 = 11.73
  // motorRight phase_resistance = 22.7 / 2 = 11.35
  motorLeft.phase_resistance = 11.73;
  motorLeft.KV_rating = 100;

  motorLeft.controller = MotionControlType::torque;
  motorLeft.torque_controller = TorqueControlType::estimated_current;
  motorLeft.current_limit = 0.5;

  motorRight.phase_resistance = 11.35;
  motorRight.KV_rating = 100;

  motorRight.controller = MotionControlType::torque;
  motorRight.torque_controller = TorqueControlType::estimated_current;
  motorRight.current_limit = 0.5;

  // // conservative starting gains - will likely need tuning
  // motorLeft.PID_velocity.P = 0.6;
  // motorLeft.PID_velocity.I = 10;
  // motorLeft.PID_velocity.D = 0;
  // motorLeft.PID_velocity.limit = motorLeft.voltage_limit;
  // motorLeft.LPF_velocity.Tf = 0.008;

  // motorRight.PID_velocity.P = 0.6;
  // motorRight.PID_velocity.I = 10;
  // motorRight.PID_velocity.D = 0;
  // motorRight.PID_velocity.limit = motorRight.voltage_limit;
  // motorRight.LPF_velocity.Tf = 0.008;

  motorLeft.voltage_limit = 10;  // start low, same philosophy as open-loop testing
  motorLeft.velocity_limit = 20; // rad/s safety ceiling

  motorRight.voltage_limit = 10;
  motorRight.velocity_limit = 20;

  motorLeft.init();
  motorLeft.initFOC(); // this runs the sensor-to-motor alignment procedure

  motorRight.init();
  motorRight.initFOC();

  command.add('T', doTargetL, "target velocity L");
  command.add('L', doLimitL, "voltage limit L");
  command.add('V', onPIDL, "pid L");
  command.add('F', onLPFL, "lpf L");

  command.add('t', doTargetR, "target velocity R");
  command.add('l', doLimitR, "voltage limit R");
  command.add('v', onPIDR, "pid R");
  command.add('f', onLPFR, "lpf R");
  // command.add('L', doMotorLeft, "motorLeft");
  // command.add('R', doMotorRight, "motorRight")
  command.add('N', onMotion, "motion");
  command.decimal_places = 5; // for better visibility of the changes in the parameters
  Serial.println("Motor ready!");
  Serial.println(F("Current PID gains:"));
  Serial.print(F("P: "));
  Serial.println(motorRight.PID_velocity.P);
  Serial.print(F("I: "));
  Serial.println(motorRight.PID_velocity.I);
  Serial.print(F("D: "));
  Serial.println(motorRight.PID_velocity.D);
  Serial.print(F("Current LPF Tf: "));
  Serial.println(motorRight.LPF_velocity.Tf);

  command.add('1', onKpp, "Kpp");
  command.add('2', onKip, "Kip");
  command.add('3', onKdp, "Kdp");
  command.add('4', onKpa, "Kpa");
  command.add('5', onKia, "Kia");
  command.add('6', onKda, "Kda");
  delay(500);
  Serial.println(calculateIw(motorLeft, sensorLeft));
  delay(500);
  byte status = mpu.begin();
  Serial.print("MPU6050 status: ");
  Serial.println(status);
  while (status != 0)
  {
  }
  Serial.println("Calculating offsets, keep robot still and LEVEL...");
  delay(1000);
  mpu.calcOffsets();
  Serial.println("Done!");
  // _delay(1000);
  sensorLeft.update();
  sensorRight.update();
  offsetL = sensorLeft.getAngle();
  offsetR = sensorRight.getAngle();
  stateMem.last_angleL = offsetL;
  stateMem.last_angleR = offsetR;

  _delay(1000);
}

void loop()
{
  if (!latchedFault)
  {
    bool faultNow = (digitalRead(NFT_PIN_LEFT) == LOW) || (digitalRead(NFT_PIN_RIGHT) == LOW);
    if (faultNow)
    {
      latchedFault = true;
      driverLeft.disable();
      driverRight.disable();
      Serial.println("!! DRIVER FAULT LATCHED - power cycle or reset to clear !!");
    }
  }

  if (latchedFault)
  {
    static unsigned long lastFaultPrint = 0;
    if (millis() - lastFaultPrint > 1000)
    {
      Serial.println("FAULT LATCHED - all output disabled");
      lastFaultPrint = millis();
    }
    return; // skip everything else - no FOC loop, no controller, no motor commands
  }

  // FOC and sensor update at the start of each loop
  motorLeft.loopFOC();
  motorLeft.move();
  motorRight.loopFOC();
  motorRight.move();
  command.run();
  mpu.update();
  sensorRight.update();
  sensorLeft.update();

  // Correct for rotation direction, calculate angle based on offset
  float angleL = -(sensorLeft.getAngle() - offsetL);
  float angleR = (sensorRight.getAngle() - offsetR);

  updateState(angleL, angleR, mpu, 20.0);
  float torque = controller(sensorLeft, sensorRight, mpu, 0.0);
  float torqueDiff = torqueDifferential(0.0);
  float torqueL = torque + torqueDiff;
  float torqueR = torque - torqueDiff;
  static unsigned long lastPlot = 0;
  if (millis() - lastPlot > 20)
  {
    lastPlot = millis();
    Serial.print("theta:");
    Serial.print(robotState.theta, 4);
    Serial.print("\tx_c:");
    Serial.print(robotState.x, 4);
    Serial.print("\tx_dot:");
    Serial.print(robotState.x_dot, 4);
    Serial.print("\terror_angle:");
    Serial.print((target_lean_angle_global - robotState.theta), 4);

    Serial.print("\ttarget_lean:");
    Serial.print(target_lean_angle_global, 4);
    Serial.print("\ttorque:");
    Serial.print(torque, 4);
    Serial.print("\tleftPos:");
    Serial.print(angleL, 4);
    Serial.print("\trightPos:");
    Serial.println(angleR, 4); // note: println only on the LAST field
  }
  float currentCommandL = max((float)-MAX_CURRENT, min((float)MAX_CURRENT, torqueL / Kt));
  float currentCommandR = max((float)-MAX_CURRENT, min((float)MAX_CURRENT, torqueR / Kt));
  motorLeft.target = currentCommandL;
  motorRight.target = currentCommandR;
}