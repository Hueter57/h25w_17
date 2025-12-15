#include <BNO055.hpp>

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
    while (1){
      digitalWrite(statePin, HIGH);
      delay(100);
      digitalWrite(statePin, LOW);
      delay(100);
    }
      ;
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

  // 加速度センサ値の取得と表示
  imu::Vector<3> accelermetor = self->bno.getVector(Adafruit_BNO055::VECTOR_ACCELEROMETER);
  self->acc_x_sum += accelermetor.x();
  self->acc_y_sum += accelermetor.y();
  self->acc_z_sum += accelermetor.z();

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
  self->eulreX += euler.x();
  self->eulreY += euler.y();
  self->eulreZ += euler.z();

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
  Serial.printf("Ac_xyz: %.2f %.2f %.2f", acc_x_sum / sumCount, acc_y_sum / sumCount, acc_z_sum / sumCount);
  Serial.printf(" DIR_xyz: %.2f %.2f %.2f", eulreX / sumCount, eulreY / sumCount, eulreZ / sumCount);
  Serial.println();
  acc_x_sum = 0;
  acc_y_sum = 0;
  acc_z_sum = 0;
  eulreX    = 0;
  eulreY    = 0;
  eulreZ    = 0;
  count     = 0;
}
