#pragma once

#include <Adafruit_BNO055.h>
#include <Adafruit_Sensor.h>
#include <Ticker.h>
#include <Wire.h>
#include <utility/imumaths.h>
#include <ArduinoEigen.h>
#include <EEPROM.h>

using namespace Eigen;

class BNO055 {
private:
  int statePin = 0;
  int calibPin = 0;

  MatrixXd zero_count = MatrixXd::Zero(3, 1);
  MatrixXd velocity = MatrixXd::Zero(3, 1);
  MatrixXd position = MatrixXd::Zero(3, 1);

  MatrixXd acc_sum = MatrixXd::Zero(3, 1);
  MatrixXd acc_grobal = MatrixXd::Zero(3, 1);
  MatrixXd acc_offset = MatrixXd::Zero(3, 1);
  
  MatrixXd grv_sum = MatrixXd::Zero(3, 1);

  MatrixXd eulre_sum = MatrixXd::Zero(3, 1);

  int             count = 0;
  Adafruit_BNO055 bno   = Adafruit_BNO055(55, 0x28);

  const int      sumCount = 10;
  const int      interval = 1;
  Ticker         bno055ticker;  //タイマー割り込み用のインスタンス
  static BNO055 *instance;
  static void    static_get_bno055_data_wrapper();

public:
  BNO055(int pin1, int pin2);
  auto setup(void) -> void;
  auto send_bno055_data(void) -> void;
  auto reset_position(void) -> void;
  auto set_offset(void) -> void;
};