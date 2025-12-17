#pragma once

#include <Adafruit_BNO055.h>
#include <Adafruit_Sensor.h>
#include <Ticker.h>
#include <Wire.h>
#include <utility/imumaths.h>
#include <ArduinoEigen.h>


class BNO055 {
private:
  int statePin = 0;

  double acc_x_sum = 0;
  double acc_y_sum = 0;
  double acc_z_sum = 0;
  
  double grv_x_sum = 0;
  double grv_y_sum = 0;
  double grv_z_sum = 0;

  double eulre_x_sum = 0;
  double eulre_y_sum = 0;
  double eulre_z_sum = 0;

  int             count = 0;
  Adafruit_BNO055 bno   = Adafruit_BNO055(55, 0x28);

  const int      sumCount = 10;
  const int      interval = 10;
  Ticker         bno055ticker;  //タイマー割り込み用のインスタンス
  static BNO055 *instance;
  static void    static_get_bno055_data_wrapper();

public:
  BNO055(int pin1);
  auto setup(void) -> void;
  auto send_bno055_data(void) -> void;
};