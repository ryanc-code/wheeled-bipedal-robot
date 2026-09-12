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
struct state{
  float x;
  float x_dot;
  float x_ddot;
  float theta;
  float theta_dot;
  float theta_ddot;
}
struct pidMemory{
  float prev_x_dot_error;
  float prev_x_dot;
  float prev_x_ddot;
  float x_dot_integral;
  float last_theta_error;
  float prev_theta_dot;
  float theta_integral;
  float last_timestamp;
}

struct lpfMemory{
  float last_theta;
}

struct posDiffMemory{

}
// float state[] = {0.0, 0.0, 0.0, 0.0, 0.0};
float pid_state[] = {0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0};

float Kpp = 7.5;
float Kip = 0.0;
float Kdp = 1.1;
float Kpa = 0.3;
float Kia = 0.00;
float Kda = 0.11;
// Last working gains
// float Kpp = 7.5;
// float Kip = 0.0;
// float Kdp = 1.1;
// float Kpa = 0.3;
// float Kia = 0.00;
// float Kda = 0.11;

//motor commander 
void doTargetR(char* cmd) { command.scalar(&motorRight.target, cmd); }
void doLimitR(char* cmd) { command.scalar(&motorRight.voltage_limit, cmd); }
void doTargetL(char* cmd) { command.scalar(&motorLeft.target, cmd); }
void doLimitL(char* cmd) { command.scalar(&motorLeft.voltage_limit, cmd); }
void doMotorLeft(char* cmd) { command.motor(&motorLeft, cmd); }
void doMotorRight(char* cmd) { command.motor(&motorRight, cmd); }
void onPIDR(char* cmd){ command.pid(&motorRight.PID_velocity, cmd); }
void onLPFR(char* cmd){ command.lpf(&motorRight.LPF_velocity, cmd); }
void onPIDL(char* cmd){ command.pid(&motorLeft.PID_velocity, cmd); }
void onLPFL(char* cmd){ command.lpf(&motorLeft.LPF_velocity, cmd); }
void onMotion(char* cmd){ command.motion(&motorRight, cmd); }

// PID commander
void onKpp(char* cmd) { command.scalar(&Kpp, cmd); }
void onKip(char* cmd) { command.scalar(&Kip, cmd); }
void onKdp(char* cmd) { command.scalar(&Kdp, cmd); }
void onKpa(char* cmd) { command.scalar(&Kpa, cmd); }
void onKia(char* cmd) { command.scalar(&Kia, cmd); }
void onKda(char* cmd) { command.scalar(&Kda, cmd); }

const float Kt = (60/(2*PI))/100.0;
const float wheelRadius = 0.0665 / 2.0;
const float MAX_LEAN_ANGLE = 0.15; // rad
const float MAX_CURRENT = 0.6; // Amps
float offsetL;
float offsetR;

float lastTheta = 0.0;
static float vel_last = 0.0;
static float x_ddot_last = 0.0;
static unsigned long lastVelCheck = 0;
static float lastAngleL = 0.0;
static float lastAngleR = 0.0;

float target_lean_angle_global = 0.0;

float lpf(float alpha, float val, float last_val){
  return (alpha * val + (1.0 - alpha) * last_val);
}

float controller(MagneticSensorI2C &sensorL, MagneticSensorI2C &sensorR, MPU6050 &mpu, float target_x) {
  float theta = state[0];
  float theta_dot = state[1];
  float x = state[2];
  float x_dot = state[3];
  float x_ddot = state[4];
  float prev_pos_error = pid_state[0];
  float pos_integral = pid_state[1];
  float prev_ang_error = pid_state[2];
  float ang_integral = pid_state[3];
  float last_timestamp = pid_state[4];

  // float Kpp = -.14;
  // float Kip = 0.0;
  // float Kdp = -0.055;

  
  float dt = (micros() - last_timestamp) / 1e6;
  if (last_timestamp == 0) {
    pid_state[4] = micros();
    return 0.0;
  }
  float error_vel = target_x - x_dot;
  // P, position term
  float Pp = Kpp * error_vel;
  // Integral term, position
  pidMemory.x_dot_integral = pidMemory.x_dot_integral + (error_vel * dt);
  // pid_state[1] = pos_integral + (error_pos * dt);
  float Ip = Kip * pidMemory.x_dot_integral;


  float Dp = -Kdp * x_ddot;
  float target_lean_angle = Pp + Ip + Dp;
  
  // Target Angle clamping
  target_lean_angle = max((float)-MAX_LEAN_ANGLE, min((float)MAX_LEAN_ANGLE, target_lean_angle));
  target_lean_angle_global = target_lean_angle;  

  float error_angle = target_lean_angle - theta;
  pidMemory.theta_integral = pidMemory.theta_integral + error_angle * dt;
  float Pa = Kpa * error_angle;
  float Ia = Kia * pidMemory.theta_integral;
  // float Da = -Kda * mpu.getGyroY();
  float raw_da = mpu.getGyroY() * (PI / 180.0);
  float alpha = 0.5;
  pidMemory.prev_theta_ddot = alpha * raw_da + (1.0 - alpha) * pidMemory.prev_theta_ddot;
  float Da = -Kda * pidMemory.prev_theta_ddot;
  pidMemory.last_theta_error = error_angle;
  float torque = Pa + Ia + Da;
  torque = max((float)-0.06, min((float)0.06, torque));
  pidMemory.last_timestamp = micros();
  return torque;
}

float calculateIw(BLDCMotor &motor, MagneticSensorI2C &sensor) {
  unsigned long start = micros();
  sensor.update();
  float test_ms = 15.0;
  float test_current = 0.14;
  motor.target = test_current;
  float Vi = sensor.getVelocity();
  while (micros() - start < test_ms * 1e3){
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

void setup() {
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
  

  Wire1.begin(19,23);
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

  motorLeft.voltage_limit = 10; // start low, same philosophy as open-loop testing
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
  Serial.print(F("P: ")); Serial.println(motorRight.PID_velocity.P);
  Serial.print(F("I: ")); Serial.println(motorRight.PID_velocity.I);
  Serial.print(F("D: ")); Serial.println(motorRight.PID_velocity.D);
  Serial.print(F("Current LPF Tf: ")); Serial.println(motorRight.LPF_velocity.Tf);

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
  while (status != 0) { }
  Serial.println("Calculating offsets, keep robot still and LEVEL...");
  delay(1000);
  mpu.calcOffsets();
  Serial.println("Done!");
  // _delay(1000);
  sensorLeft.update();
  sensorRight.update();
  offsetL = sensorLeft.getAngle();
  offsetR = sensorRight.getAngle();
  lastAngleL = offsetL;
  lastAngleR = offsetR;
  
  _delay(1000);

  
}


void loop() {
  if (!latchedFault) {
    bool faultNow = (digitalRead(NFT_PIN_LEFT) == LOW) || (digitalRead(NFT_PIN_RIGHT) == LOW);
    if (faultNow) {
      latchedFault = true;
      driverLeft.disable();
      driverRight.disable();
      Serial.println("!! DRIVER FAULT LATCHED - power cycle or reset to clear !!");
    }
  }

  if (latchedFault) {
    static unsigned long lastFaultPrint = 0;
    if (millis() - lastFaultPrint > 1000) {
      Serial.println("FAULT LATCHED - all output disabled");
      lastFaultPrint = millis();
    }
    return;  // skip everything else - no FOC loop, no controller, no motor commands
  }
  motorLeft.loopFOC();
  motorLeft.move();
  motorRight.loopFOC();
  motorRight.move();
  command.run();
  mpu.update();
  sensorRight.update();
  sensorLeft.update();
  
  
  float angleL = -(sensorLeft.getAngle() - offsetL);
  float angleR = (sensorRight.getAngle() - offsetR);
  float x_c = ((angleL + angleR) / 2.0) * (0.0667 / 2.0);
  state.x = x_c;

  if ((millis() - lastVelCheck) > 20.0) {
    float velL = (angleL - lastAngleL) / (20.0 / 1000.0) * 0.0335;
    float velR = (angleR - lastAngleR) / (20.0 / 1000.0) * 0.0335;
    const float alphaVel = 0.2;
    float x_dot = (alphaVel * ((velL + velR)/2.0) + ((1.0 - alphaVel) * vel_last));
    float x_ddot = (x_dot - vel_last) / (20.0 / 1000.0);
    const float alphaAcc = 0.5;
    x_ddot = (alphaAcc * x_ddot) + (1.0 - alphaAcc) * (x_ddot_last);
    vel_last = x_dot;
    x_ddot_last = x_ddot;
    state.x_dot = x_dot;
    state.x_ddot = x_ddot;
    lastVelCheck = millis();
  }
  lastAngleL = angleL;
  lastAngleR = angleR;

  
  state.theta = mpu.getAngleY() * (PI / 180.0); 
  state.theta = lpf(0.2, state.theta, lpfMemory.last_theta);
  lpfMemory.last_theta = state.theta;

  state.theta_dot= mpu.getGyroY() * (PI / 180.0);
  float torque = controller(sensorLeft, sensorRight, mpu, 0.0);
  static unsigned long lastPlot = 0;
  if (millis() - lastPlot > 20) {
    lastPlot = millis();
    Serial.print("theta:"); Serial.print(state[0], 4);
    Serial.print("\tx_c:"); Serial.print(state[2], 4);
    Serial.print("\tx_dot:"); Serial.print(state[3], 4);
    Serial.print("\terror_angle:"); Serial.print((target_lean_angle_global - state[0]), 4);

    Serial.print("\ttarget_lean:"); Serial.print(target_lean_angle_global, 4);
    Serial.print("\ttorque:"); Serial.print(torque, 4);
    Serial.print("\tleftPos:"); Serial.print(angleL, 4);
    Serial.print("\trightPos:"); Serial.println(angleR, 4);  // note: println only on the LAST field
  }
  float currentCommand = max((float)-0.5, min((float)0.5, torque / Kt));
  motorLeft.target = currentCommand;
  // motorLeft.target = 0.5;
  motorRight.target = currentCommand;
  // float controller(MagneticSensorI2C &sensorL, MagneticSensorI2C &sensorR, MPU6050 &mpu, float target_x) {
  // state[0] = 
  // static unsigned long lastCheck = 0;
  // if ((millis() - lastCheck) > 7000) {
  //   Serial.print("sensorRight Angle: "); 
  //   Serial.print(sensorRight.getAngle());
  //   Serial.print("/t sensorLeft Angle: ");
  //   Serial.print(sensorLeft.getAngle());
  //   // Serial.print("sensorRight Vel: "); 
  //   // Serial.print(sensorRight.getVelocity());
  //   // Serial.print("/t sensorLeft Vel: ");
  //   // Serial.print(sensorLeft.getVelocity());
  //   // Serial.print("angleR: "); 
  //   // Serial.print(angleR);
  //   // Serial.print("/t angleL: "); 
  //   // Serial.println(angleL);

  //   // //  Serial.print("/tPitch: ");
  //   // // Serial.print(mpu.getAngleX());
  //   // // Serial.print("\tRoll: ");
  //   // // Serial.println(mpu.getAngleY());
      
  //   lastCheck = millis();
  // }

  // }
  // sensorRight.update();
  // // Serial.print(sensor1.getAngle());
  // // Serial.print("\t");
  // Serial.println(sensorRight.getAngle());
  // static unsigned long lastCheck = 0;
  // if (millis() - lastCheck > 200) {
  //   lastCheck = millis();
  //   if (digitalRead(FAULT_PIN) == LOW) {
  //     Serial.println("!! DRV8313 FAULT !!");
  //   }
  // }
}