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

float state[] = {0.0, 0.0, 0.0, 0.0};
float pid_state[] = {0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0};
float Kpp = 0;
float Kip = 0.0;
float Kdp = 0.0;
float Kpa = 0.3;
float Kia = 0.001;
float Kda = 0.002;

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
float offsetL;
float offsetR;

float lastTheta = 0.0;
static float vel_last = 0.0;
static unsigned long lastVelCheck = 0;
static float lastAngleL = 0.0;
static float lastAngleR = 0.0;

float controller(MagneticSensorI2C &sensorL, MagneticSensorI2C &sensorR, MPU6050 &mpu, float target_x) {
  float theta = state[0];
  float theta_dot = state[1];
  float x = state[2];
  float x_dot = state[3];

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
  float error_pos = target_x - x_dot;
  // P, position term
  float Pp = Kpp * error_pos;
  // Integral term, position
  pid_state[1] = pos_integral + (error_pos * dt);
  float Ip = Kip * pid_state[1];

  // LPF for position
  float raw_dp = (error_pos - prev_pos_error) / dt;
  float alpha = 0.25;
  pid_state[5] = alpha * raw_dp + (1.0 - alpha) * pid_state[5];
  float Dp = Kdp * (pid_state[5]);
  pid_state[0] = error_pos;
  float target_lean_angle = Pp + Ip + Dp;
  // Target Angle clamping
  target_lean_angle = max((float)-0.15, min((float)0.15, target_lean_angle));


  float error_angle = target_lean_angle - theta;
  pid_state[3] = ang_integral + error_angle * dt;
  float Pa = Kpa * error_angle;
  float Ia = Kia * pid_state[3];
  // float Da = -Kda * mpu.getGyroY();
  float raw_da = mpu.getGyroY() * (PI / 180.0);
  pid_state[6] = alpha * raw_da + (1.0 - alpha) * pid_state[6];
  float Da = -Kda * pid_state[6];
  pid_state[2] = error_angle;
  float torque = Pa + Ia + Da;
  torque = max((float)-0.06, min((float)0.06, torque));
  pid_state[4] = micros();

  static unsigned long lastCheck = 0;
  if ((millis() - lastCheck) > 1000) {
    Serial.print("dt "); 
    Serial.println(dt,6);
    // Serial.print(sensorRight.getAngle());
    // Serial.print("/t sensorLeft Angle: ");
    // Serial.print(sensorLeft.getAngle());
    // Serial.print("sensorRight Vel: "); 
    // Serial.print(sensorRight.getVelocity());
    // Serial.print("/t sensorLeft Vel: ");
    // Serial.print(sensorLeft.getVelocity());
    // Serial.print("angleR: "); 
    // Serial.print(angleR);
    // Serial.print("/t angleL: "); 
    // Serial.println(angleL);

    //  Serial.print("/tPitch: ");
    // Serial.print(mpu.getAngleX());
    // Serial.print("\tRoll: ");
    // Serial.println(mpu.getAngleY());
      
    lastCheck = millis();
  }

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
  state[2] = x_c;

  if ((millis() - lastVelCheck) > 8.0) {
    float velL = (angleL - lastAngleL) / (8.0 / 1000.0);
    float velR = (angleR - lastAngleR) / (8.0 / 1000.0);
    const float alphaVel = 0.5;
    float x_dot = alphaVel * ((velL + velR)/2.0) + ((1.0 - alphaVel) * vel_last);
    vel_last = x_dot;
    state[3] = x_dot;
    lastVelCheck = millis();
  }
  lastAngleL = angleL;
  lastAngleR = angleR;

  
  state[0] = mpu.getAngleY() * (PI / 180.0); 

  float alpha = 0.2;
  state[0] = alpha * state[0] + (1.0 - alpha) * lastTheta;
  lastTheta = state[0];
  state[1] = mpu.getGyroY() * (PI / 180.0);
  float torque = controller(sensorLeft, sensorRight, mpu, 0.0);
  static unsigned long lastPlot = 0;
  if (millis() - lastPlot > 20) {  // ~50Hz, fast enough to see real dynamics
    lastPlot = millis();
    Serial.print("theta:"); Serial.print(state[0], 4);
    Serial.print("\tx_c:"); Serial.print(state[2], 4);
    Serial.print("\ttorque:"); Serial.println(torque, 4);
    Serial.print("\tleftPos:"); Serial.print(angleR, 4);
    Serial.print("\trightPos:"); Serial.print(angleL, 4);
    Serial.print("\tx_dot:"); Serial.println(state[3], 4);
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