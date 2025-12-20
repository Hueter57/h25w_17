#include <BNO055.hpp>

using Eigen::MatrixXd;
using namespace Eigen;

auto rotate3DX(double angle) -> MatrixXd {
  MatrixXd m(3, 3);
  double   rad = angle * M_PI / 180.0;
  m << 1, 0, 0, 0, cos(rad), -sin(rad), 0, sin(rad), cos(rad);
  return m;
}

auto rotate3DY(double angle) -> MatrixXd {
  MatrixXd m(3, 3);
  double   rad = angle * M_PI / 180.0;
  m << cos(rad), 0, sin(rad), 0, 1, 0, -sin(rad), 0, cos(rad);
  return m;
}

auto rotate3DZ(double angle) -> MatrixXd {
  MatrixXd m(3, 3);
  double   rad = angle * M_PI / 180.0;
  m << cos(rad), -sin(rad), 0, sin(rad), cos(rad), 0, 0, 0, 1;
  return m;
}

void displaySensorOffsets(const adafruit_bno055_offsets_t &calibData) {
  Serial.print("Accelerometer: ");
  Serial.print(calibData.accel_offset_x);
  Serial.print(" ");
  Serial.print(calibData.accel_offset_y);
  Serial.print(" ");
  Serial.print(calibData.accel_offset_z);
  Serial.print(" ");

  Serial.print("\nGyro: ");
  Serial.print(calibData.gyro_offset_x);
  Serial.print(" ");
  Serial.print(calibData.gyro_offset_y);
  Serial.print(" ");
  Serial.print(calibData.gyro_offset_z);
  Serial.print(" ");

  Serial.print("\nMag: ");
  Serial.print(calibData.mag_offset_x);
  Serial.print(" ");
  Serial.print(calibData.mag_offset_y);
  Serial.print(" ");
  Serial.print(calibData.mag_offset_z);
  Serial.print(" ");

  Serial.print("\nAccel Radius: ");
  Serial.print(calibData.accel_radius);

  Serial.print("\nMag Radius: ");
  Serial.print(calibData.mag_radius);
}

void displayCalStatus(Adafruit_BNO055 &bno) {
  uint8_t system, gyro, accel, mag;
  system = gyro = accel = mag = 0;
  bno.getCalibration(&system, &gyro, &accel, &mag);
  Serial.print("\t");
  if (!system) {
    Serial.print("! ");
  }

  Serial.print("Sys:");
  Serial.print(system, DEC);
  Serial.print(" G:");
  Serial.print(gyro, DEC);
  Serial.print(" A:");
  Serial.print(accel, DEC);
  Serial.print(" M:");
  Serial.print(mag, DEC);
}

BNO055::BNO055(int pin1, int pin2) {
  statePin = pin1;
  calibPin = pin2;
}

auto BNO055::setup(void) -> void {
  pinMode(statePin, OUTPUT);
  pinMode(calibPin, OUTPUT);
  digitalWrite(statePin, LOW);
  digitalWrite(calibPin, LOW);

  Serial.println("Orientation Sensor Raw Data Test");
  Serial.println("");

  BNO055::instance = this;

  if (!bno.begin(OPERATION_MODE_IMUPLUS))  // センサの初期化
  {
    Serial.print("Ooops, no BNO055 detected ... Check your wiring or I2C ADDR!");
    while (1) {
      digitalWrite(statePin, HIGH);
      delay(100);
      digitalWrite(statePin, LOW);
      delay(100);
    };
  }

  // int  eeAddress = 0;
  // long bnoID;
  // bool foundCalib = false;

  // EEPROM.get(eeAddress, bnoID);

  // adafruit_bno055_offsets_t calibrationData;
  // sensor_t                  sensor;

  // bno.getSensor(&sensor);
  // if (bnoID != sensor.sensor_id) {
  //   Serial.println("\nNo Calibration Data for this sensor exists in EEPROM");
  //   delay(500);
  // } else {
  //   Serial.println("\nFound Calibration for this sensor in EEPROM.");
  //   eeAddress += sizeof(long);
  //   EEPROM.get(eeAddress, calibrationData);

  //   displaySensorOffsets(calibrationData);

  //   Serial.println("\n\nRestoring Calibration data to the BNO055...");
  //   bno.setSensorOffsets(calibrationData);

  //   Serial.println("\n\nCalibration data loaded into BNO055");
  //   foundCalib = true;
  // }

  bno.setExtCrystalUse(true);
  // if (foundCalib) {
  //   Serial.println("Move sensor slightly to calibrate magnetometers");
  //   while (!bno.isFullyCalibrated()) {
  //     displayCalStatus(bno);
  //     Serial.println("");
  //     delay(100);
  //   }
  // } else {
  //   Serial.println("Please Calibrate Sensor: ");
  //   while (!bno.isFullyCalibrated()) {
  //     displayCalStatus(bno);
  //     Serial.println("");
  //     delay(100);
  //   }
  // }

  // Serial.println("\nFully calibrated!");
  // Serial.println("--------------------------------");
  // Serial.println("Calibration Results: ");
  // adafruit_bno055_offsets_t newCalib;
  // bno.getSensorOffsets(newCalib);
  // displaySensorOffsets(newCalib);

  // Serial.println("\n\nStoring calibration data to EEPROM...");

  // eeAddress = 0;
  // bno.getSensor(&sensor);
  // bnoID = sensor.sensor_id;

  // EEPROM.put(eeAddress, bnoID);

  // eeAddress += sizeof(long);
  // EEPROM.put(eeAddress, newCalib);
  // EEPROM.commit();
  // Serial.println("Data stored to EEPROM.");

  // Serial.println("\n--------------------------------\n");

  for (size_t i = 0; i < 4; i++) {
    digitalWrite(statePin, HIGH);
    delay(12);
    digitalWrite(statePin, LOW);
    delay(12);
  }

  /* Display the current temperature */
  int8_t temp = bno.getTemp();
  Serial.print("Current Temperature: ");
  Serial.print(temp);
  Serial.println(" C");
  Serial.println("");

  Serial.println("Calibration status values: 0=uncalibrated, 3=fully calibrated");
  bno055ticker.attach_ms(interval,
                         BNO055::static_get_bno055_data_wrapper);  //タイマー割り込みの設定
  digitalWrite(statePin, HIGH);
}

BNO055 *BNO055::instance = nullptr;

auto BNO055::static_get_bno055_data_wrapper(void) -> void {
  if (BNO055::instance == nullptr) {
    return;
  }

  auto self = BNO055::instance;

  // 加速度センサ値の取得
  imu::Vector<3> accelermetor = self->bno.getVector(Adafruit_BNO055::VECTOR_LINEARACCEL);
  self->acc_sum(0, 0) += accelermetor.x();
  self->acc_sum(1, 0) += accelermetor.y();
  self->acc_sum(2, 0) += accelermetor.z();

  // 重力センサ値の取得
  // imu::Vector<3> gravity = self->bno.getVector(Adafruit_BNO055::VECTOR_GRAVITY);
  // self->grv_sum(0, 0) += gravity.x();
  // self->grv_sum(1, 0) += gravity.y();
  // self->grv_sum(2, 0) += gravity.z();
  /*
  // 磁力センサ値の取得と表示
  imu::Vector<3> magnetmetor = bno.getVector(Adafruit_BNO055::VECTOR_MAGNETOMETER);
  Serial.print(" 　Mg_xyz:");
  Serial.print(magnetmetor .x());
  Serial.print(", ");
  Serial.print(magnetmetor .y());
  Serial.print(", ");
  Serial.print(magnetmetor .z());
  */

  // センサフュージョンによる方向推定値の取得と表示
  imu::Vector<3> euler = self->bno.getVector(Adafruit_BNO055::VECTOR_EULER);
  self->eulre_sum(0, 0) += euler.x();
  self->eulre_sum(1, 0) += euler.y();
  self->eulre_sum(2, 0) += euler.z();

  /*
  // センサフュージョンの方向推定値のクオータニオン
  imu::Quaternion quat = bno.getQuat();
  Serial.print("qW: ");
  Serial.print(quat.w(), 4);
  Serial.print(" qX: ");
  Serial.print(quat.x(), 4);
  Serial.print(" qY: ");
  Serial.print(quat.y(), 4);
  Serial.print(" qZ: ");
  Serial.print(quat.z(), 4);
  Serial.print("\t\t");
  */

  uint8_t system, gyro, accel, mag = 0;
  self->bno.getCalibration(&system, &gyro, &accel, &mag);
  analogWrite(self->statePin, map(system + gyro + accel + mag, 0, 12, 0, 255));

  self->count++;
  if (self->count < self->sumCount)
    return;
  self->send_bno055_data();
}

auto BNO055::send_bno055_data(void) -> void {
  MatrixXd acc(3, 1);
  acc(0, 0) = acc_sum(1, 0) / count;
  acc(1, 0) = -acc_sum(2, 0) / count;
  acc(2, 0) = acc_sum(0, 0) / count;
  // MatrixXd grv(3, 1);
  // grv(0, 0) = grv_sum(1, 0) / count;
  // grv(1, 0) = -grv_sum(2, 0) / count;
  // grv(2, 0) = grv_sum(0, 0) / count;

  double eulre_x = eulre_sum(0, 0) / count;  //y軸回転
  double eulre_y = eulre_sum(1, 0) / count;  //z軸回転
  double eulre_z = eulre_sum(2, 0) / count;  //x軸回転

  // 回転行列の作成
  MatrixXd R = rotate3DY(-eulre_x) * rotate3DX(eulre_y) * rotate3DZ(eulre_z);

  // MatrixXd grv_grobal = R * grv;
  MatrixXd new_acc_grobal = R * acc;
  new_acc_grobal(0, 0)    = std::floor(new_acc_grobal(0, 0) * 10) / 10.0;
  new_acc_grobal(1, 0)    = std::floor(new_acc_grobal(1, 0) * 10) / 10.0;
  new_acc_grobal(2, 0)    = std::floor(new_acc_grobal(2, 0) * 10) / 10.0;

  if (new_acc_grobal(0, 0) == acc_grobal(0, 0)) {
    zero_count(0, 0) += 1;
    if (zero_count(0, 0) > 10) {
      acc_offset(0, 0) = new_acc_grobal(0, 0);
      velocity(0, 0)   = 0;
    }
  } else {
    zero_count(0, 0) = 0;
  }
  if (new_acc_grobal(1, 0) == acc_grobal(1, 0)) {
    zero_count(1, 0) += 1;
    if (zero_count(1, 0) > 10) {
      acc_offset(1, 0) = new_acc_grobal(1, 0);
      velocity(1, 0)   = 0;
    }
  } else {
    zero_count(1, 0) = 0;
  }
  if (new_acc_grobal(2, 0) == acc_grobal(2, 0)) {
    zero_count(2, 0) += 1;
    if (zero_count(2, 0) > 10) {
      acc_offset(2, 0) = new_acc_grobal(2, 0);
      velocity(2, 0)   = 0;
    }
  } else {
    zero_count(2, 0) = 0;
  }

  MatrixXd acc_grobal_afteroffset = new_acc_grobal - acc_offset;
  velocity += acc_grobal_afteroffset * (interval * count) / 1000.0;
  position += velocity * (interval * count) / 1000.0;
  acc_grobal = new_acc_grobal;

  // MatrixXi acc_grobal_int = acc_grobal.cast<int>();

  uint8_t system, gyro, accel, mag = 0;
  bno.getCalibration(&system, &gyro, &accel, &mag);

  char data[128];
  std::snprintf(data, sizeof(data),
                "Acc: %1.2f %1.2f %1.2f\tDir: %3.2f %2.2f %3.2f\tAcg: %1.1f %1.1f %1.1f\tVel: %1.2f %1.2f %1.2f\tPos: "
                "%1.2f %1.2f %1.2f\tsys: %d %d %d %d",
                acc(0, 0), acc(1, 0), acc(2, 0), eulre_x, eulre_y, eulre_z, acc_grobal_afteroffset(0, 0),
                acc_grobal_afteroffset(1, 0), acc_grobal_afteroffset(2, 0), velocity(0, 0), velocity(1, 0),
                velocity(2, 0), position(0, 0), position(1, 0), position(2, 0), system, gyro, accel, mag);
  Serial.println(data);
  acc_sum   = MatrixXd::Zero(3, 1);
  grv_sum   = MatrixXd::Zero(3, 1);
  eulre_sum = MatrixXd::Zero(3, 1);
  count     = 0;
}

auto BNO055::reset_position(void) -> void {
  position = MatrixXd::Zero(3, 1);
  velocity = MatrixXd::Zero(3, 1);
}

auto BNO055::set_offset(void) -> void {
  acc_offset = acc_grobal;
}