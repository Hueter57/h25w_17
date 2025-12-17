#include <BNO055.hpp>

using Eigen::MatrixXd;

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

BNO055::BNO055(int pin1) {
  statePin = pin1;
}

auto BNO055::setup(void) -> void {
  pinMode(statePin, OUTPUT);
  digitalWrite(statePin, LOW);

  Serial.println("Orientation Sensor Raw Data Test");
  Serial.println("");

  BNO055::instance = this;

  if (!bno.begin())  // センサの初期化
  {
    Serial.print("Ooops, no BNO055 detected ... Check your wiring or I2C ADDR!");
    while (1) {
      digitalWrite(statePin, HIGH);
      delay(100);
      digitalWrite(statePin, LOW);
      delay(100);
    };
  }

  delay(1000);

  /* Display the current temperature */
  int8_t temp = bno.getTemp();
  Serial.print("Current Temperature: ");
  Serial.print(temp);
  Serial.println(" C");
  Serial.println("");

  bno.setExtCrystalUse(false);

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

  // Possible vector values can be:
  // - VECTOR_ACCELEROMETER - m/s^2
  // - VECTOR_MAGNETOMETER  - uT
  // - VECTOR_GYROSCOPE     - rad/s
  // - VECTOR_EULER         - degrees
  // - VECTOR_LINEARACCEL   - m/s^2
  // - VECTOR_GRAVITY       - m/s^2

  /*
  // キャリブレーションのステータスの取得と表示
  uint8_t system, gyro, accel, mag = 0;
  bno.getCalibration(&system, &gyro, &accel, &mag);
  Serial.print("CALIB Sys:");
  Serial.print(system, DEC);
  Serial.print(", Gy");
  Serial.print(gyro, DEC);
  Serial.print(", Ac");
  Serial.print(accel, DEC);
  Serial.print(", Mg");
  Serial.print(mag, DEC);
  */

  /*
  // ジャイロセンサ値の取得と表示
  imu::Vector<3> gyroscope = bno.getVector(Adafruit_BNO055::VECTOR_GYROSCOPE);
  Serial.print(" 　Gy_xyz:");
  Serial.print(gyroscope.x());
  Serial.print(", ");
  Serial.print(gyroscope.y());
  Serial.print(", ");
  Serial.print(gyroscope.z());
  */

  // 加速度センサ値の取得
  imu::Vector<3> accelermetor = self->bno.getVector(Adafruit_BNO055::VECTOR_ACCELEROMETER);
  self->acc_x_sum += accelermetor.x();
  self->acc_y_sum += accelermetor.y();
  self->acc_z_sum += accelermetor.z();

  
  // 重力センサ値の取得
  imu::Vector<3> gravity = self->bno.getVector(Adafruit_BNO055::VECTOR_GRAVITY);
  self->grv_x_sum += gravity.x();
  self->grv_y_sum += gravity.y();
  self->grv_z_sum += gravity.z();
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
  self->eulre_x_sum += euler.x();
  self->eulre_y_sum += euler.y();
  self->eulre_z_sum += euler.z();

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

  self->count++;
  if (self->count < self->sumCount)
    return;
  self->send_bno055_data();
}

auto BNO055::send_bno055_data(void) -> void {
  MatrixXd acc(3, 1);
  acc(0, 0) = acc_x_sum / sumCount;
  acc(1, 0) = -acc_z_sum / sumCount;
  acc(2, 0) = -acc_y_sum / sumCount;
  MatrixXd grv(3, 1);
  grv(0, 0) = grv_x_sum / sumCount;
  grv(1, 0) = -grv_z_sum / sumCount;
  grv(2, 0) = -grv_y_sum / sumCount;

  double eulre_x = eulre_x_sum / sumCount; //y軸回転
  double eulre_y = eulre_y_sum / sumCount; //z軸回転
  double eulre_z = eulre_z_sum / sumCount; //x軸回転

  // 回転行列の作成
  MatrixXd R = rotate3DY(-eulre_x) * rotate3DZ(-eulre_y) * rotate3DX(eulre_z);

  MatrixXd grv_grobal = R * grv;
  MatrixXd acc_grobal = R * acc - grv_grobal;

  uint8_t system, gyro, accel, mag = 0;
  bno.getCalibration(&system, &gyro, &accel, &mag);

  char data[128];
  std::snprintf(data, sizeof(data), "Acc: %.2f %.2f %.2f Dir: %.2f %.2f %.2f grv: %.2f %.2f %.2f Acg: %.2f %.2f %.2f sys: %d %d %d %d", acc(0, 0), acc(1, 0),
                acc(2, 0), eulre_x, eulre_y, eulre_z, grv(0, 0), grv(1, 0), grv(2, 0), acc_grobal(0, 0), acc_grobal(1, 0), acc_grobal(2, 0), system, gyro, accel, mag);
  Serial.println(data);
  acc_x_sum   = 0;
  acc_y_sum   = 0;
  acc_z_sum   = 0;
  grv_x_sum   = 0;
  grv_y_sum   = 0;
  grv_z_sum   = 0;
  eulre_x_sum = 0;
  eulre_y_sum = 0;
  eulre_z_sum = 0;
  count       = 0;
}
