// Boating With The Baileys - Engine Monitor using SensESP v3
// SensESP v3 Engine monitor - FEB2026 (Demo Tested ON V3)

#include <memory>
#include <Arduino.h>

#include <Adafruit_BMP280.h>
#include <Wire.h>
#include <cmath>
#include <limits>
#include <functional>

#include "sensesp_onewire/onewire_temperature.h"
#include "sensesp/ui/config_item.h"

#include "sensesp.h"
#include "sensesp/sensors/analog_input.h"
#include "sensesp/sensors/digital_input.h"
#include "sensesp/sensors/sensor.h"
#include "sensesp/signalk/signalk_output.h"
#include "sensesp/system/lambda_consumer.h"
#include "sensesp_app_builder.h"
#include "sensesp/transforms/linear.h"
#include "sensesp/transforms/moving_average.h"
#include "sensesp/transforms/analogvoltage.h"
#include "sensesp/transforms/curveinterpolator.h"
#include "sensesp/transforms/voltagedivider.h"
#include "sensesp/sensors/digital_input.h"
#include "sensesp/transforms/frequency.h"

using namespace sensesp;
using namespace sensesp::onewire;
using namespace reactesp;


class TemperatureInterpreter : public CurveInterpolator {
 public:
  TemperatureInterpreter(String config_path = "")
      : CurveInterpolator(NULL, config_path) {
    // Populate a lookup table to translate the ohm values returned by
    // our temperature sender to degrees Kelvin
    clear_samples();
    // addSample(CurveInterpolator::Sample(knownOhmValue, knownKelvin));
    add_sample(CurveInterpolator::Sample(20, 393.15));
    add_sample(CurveInterpolator::Sample(30, 383.15));
    add_sample(CurveInterpolator::Sample(40, 373.15));
    add_sample(CurveInterpolator::Sample(55, 363.15));
    add_sample(CurveInterpolator::Sample(70, 353.15));
    add_sample(CurveInterpolator::Sample(100, 343.15));
    add_sample(CurveInterpolator::Sample(140, 333.15));
    add_sample(CurveInterpolator::Sample(200, 323.15));
    add_sample(CurveInterpolator::Sample(300, 317.15));
    add_sample(CurveInterpolator::Sample(400, 313.15)); 
  }
};

class FuelInterpreter : public CurveInterpolator {
 public:
  FuelInterpreter(String config_path = "")
      : CurveInterpolator(NULL, config_path) {
    // Populate a lookup table to translate RPM to m3/s
    clear_samples();
    // addSample(CurveInterpolator::Sample(RPM, m3/s));
    add_sample(CurveInterpolator::Sample(500, 0.00000011));
    add_sample(CurveInterpolator::Sample(1000, 0.00000019));
    add_sample(CurveInterpolator::Sample(1500, 0.0000003));
    add_sample(CurveInterpolator::Sample(1800, 0.00000041));
    add_sample(CurveInterpolator::Sample(2000, 0.00000052));
    add_sample(CurveInterpolator::Sample(2200, 0.00000066));
    add_sample(CurveInterpolator::Sample(2400, 0.00000079));
    add_sample(CurveInterpolator::Sample(2600, 0.00000097));
    add_sample(CurveInterpolator::Sample(2800, 0.00000124));
    add_sample(CurveInterpolator::Sample(3000, 0.00000153));
    add_sample(CurveInterpolator::Sample(3200, 0.00000183));
    add_sample(CurveInterpolator::Sample(3400, 0.000002));
    add_sample(CurveInterpolator::Sample(3800, 0.00000205));  
  }
};

  Adafruit_BMP280 bmp280;

  float read_temp_callback() { return (bmp280.readTemperature() + 273.15f);} 
  float read_pressure_callback() { return (bmp280.readPressure());}

  // File-local callbacks for RepeatSensor to avoid any lambda return-type
  // deduction issues in the cross-compiler.
  static float engine_room_temp_cb_func() {
    static float last_temp = static_cast<float>(std::numeric_limits<float>::quiet_NaN());
    float c = bmp280.readTemperature();
    if (!isnan(c)) {
      last_temp = c;
      ESP_LOGI("BMP280", "read_temp_callback: %.2f C", c);
    } else {
      ESP_LOGW("BMP280", "read_temp_callback: NaN, keeping last %.2f C", last_temp);
    }
    if (isnan(last_temp)) {
      return static_cast<float>(std::numeric_limits<float>::quiet_NaN());
    }
    return (last_temp + 273.15f);
  }

  static float engine_room_pressure_cb_func() {
    static float last_p = static_cast<float>(std::numeric_limits<float>::quiet_NaN());
    float p = bmp280.readPressure();
    if (!isnan(p) && p > 0) {
      last_p = p;
      ESP_LOGI("BMP280", "read_pressure_callback: %.2f", p);
    } else {
      ESP_LOGW("BMP280", "read_pressure_callback: invalid (%.2f), keeping last %.2f", p, last_p);
    }
    return last_p;
  }

// The setup function performs one-time application initialization.
void setup() {
  // Serial must be ready before anything else so early boot logs are captured.
  SetupSerialDebug(115200);
  SetupLogging(ESP_LOG_DEBUG);

  // Construct the global SensESPApp() object
  SensESPAppBuilder builder;
  // Disable the built-in System Status LED to avoid LED pattern crashes
  // during debugging/diagnosis. Passing a null shared_ptr prevents the
  // app from creating the SystemStatusLed instance.
  std::shared_ptr<SystemStatusLed> no_system_led = nullptr;
  builder.set_system_status_led(no_system_led);
  sensesp_app = builder.get_app();

///  1-Wire Temp Sensors ///
/// Exhaust Temp Sensors ///

  DallasTemperatureSensors* dts = new DallasTemperatureSensors(17);

  auto* exhaust_temp =
      new OneWireTemperature(dts, 1000, "/Exhaust Temperature/oneWire");

    ConfigItem(exhaust_temp)
      ->set_title("1. Exhaust Temp - Sender")
      ->set_description("Device ID of the engine exhaust sender")
      ->set_sort_order(100);

    auto exhaust_temp_calibration =
      new Linear(1.0, 0.0, "/Exhaust_Temperature/linear");

    ConfigItem(exhaust_temp_calibration)
      ->set_title("1. Exhaust Temp - Calibration")
      ->set_description("Calibration for the exhaust temperature sensor")
      ->set_sort_order(110);

    auto exhaust_temp_sk_output = new SKOutputFloat(
      "propulsion.engine.exhaustTemperature", "/Exhaust_Temperature/skPath");
     
     ConfigItem(exhaust_temp_sk_output)
      ->set_title("1. Exhaust Temp - Signal K Path")
      ->set_description("Signal K path for the exhaust temperature")
      ->set_sort_order(120);

    exhaust_temp->connect_to(exhaust_temp_calibration)
      ->connect_to(exhaust_temp_sk_output);

/// Oil Temp Sensors ///

  auto oil_temp =
      new OneWireTemperature(dts, 1000, "/Oil Temperature/oneWire");

    ConfigItem(oil_temp)
      ->set_title("2. Oil Temp - Sender")
      ->set_description("Device ID of the engine oil sender")
      ->set_sort_order(200);

    auto oil_temp_calibration =
      new Linear(1.0, 0.0, "/oil_Temperature/linear");

    ConfigItem(oil_temp_calibration)
      ->set_title("2. Oil Temp - Calibration")
      ->set_description("Calibration for the oil temperature sensor")
      ->set_sort_order(210);

    auto oil_temp_sk_output = new SKOutputFloat(
      "propulsion.engine.oilTemperature", "/oil_Temperature/skPath");
     
     ConfigItem(oil_temp_sk_output)
      ->set_title("2. Oil Temp - Signal K Path")
      ->set_description("Signal K path for the oil temperature")
      ->set_sort_order(220);

    oil_temp->connect_to(oil_temp_calibration)
      ->connect_to(oil_temp_sk_output);


 //RPM Application/////

  auto* rpm_counter = new DigitalInputCounter(16, INPUT_PULLUP, RISING, 500);

  auto* rpm_frequency = new Frequency(1.0, "/Engine RPM/calibrate");
  ConfigItem(rpm_frequency)
    ->set_title("3. Engine RPM - Calibration")
    ->set_description("Multiplier applied to pulse frequency (default 1.0 = Hz)")
    ->set_sort_order(300);

  auto* rpm_avg = new MovingAverage(2, 1.0, "/Engine RPM/movingAVG");
  ConfigItem(rpm_avg)
    ->set_title("3. Engine RPM - Moving Average")
    ->set_description("Number of samples to average for RPM output")
    ->set_sort_order(310);

  auto* rpm_sk_output = new SKOutputFloat("propulsion.engine.revolutions", "/Engine RPM/sk_path");
  ConfigItem(rpm_sk_output)
    ->set_title("3. Engine RPM - Signal K Path")
    ->set_description("Signal K path for engine revolutions (Hz)")
    ->set_sort_order(320);

  rpm_counter->connect_to(rpm_frequency)
             ->connect_to(rpm_avg)
             ->connect_to(rpm_sk_output);

  // Fuel rate chain: Hz * 60 = RPM, looked up in fuel curve
  auto* fuel_avg = new MovingAverage(4, 1.0, "/Engine Fuel/movingAVG");
  ConfigItem(fuel_avg)
    ->set_title("4. Fuel Rate - Moving Average")
    ->set_description("Number of samples to average for fuel rate")
    ->set_sort_order(400);

  auto* fuel_curve = new FuelInterpreter("/Engine Fuel/curve");
  ConfigItem(fuel_curve)
    ->set_title("4. Fuel Rate - Curve")
    ->set_description("RPM to fuel rate (m\u00b3/s) lookup table")
    ->set_sort_order(410);

  auto* fuel_sk_output = new SKOutputFloat("propulsion.engine.fuel.rate", "/Engine Fuel/sk_path");
  ConfigItem(fuel_sk_output)
    ->set_title("4. Fuel Rate - Signal K Path")
    ->set_description("Signal K path for engine fuel rate")
    ->set_sort_order(420);

  rpm_counter->connect_to(new Frequency(60))
             ->connect_to(fuel_avg)
             ->connect_to(fuel_curve)
             ->connect_to(fuel_sk_output);

/// BMP280 SENSOR CODE - Engine Room Temp Sensor ////  

  // 0x77 is the default address. Some chips use 0x76, which is shown here.
  // If you need to use the TwoWire library instead of the Wire library, there
  // is a different constructor: see bmp280.h

  // Ensure I2C is initialized and scan for devices
  Wire.begin();
  bool found = false;
  ESP_LOGI("I2C", "Scanning I2C bus for devices...");
  for (uint8_t addr = 3; addr < 120; ++addr) {
    Wire.beginTransmission(addr);
    uint8_t r = Wire.endTransmission();
    if (r == 0) {
      ESP_LOGI("I2C", "Found device at 0x%02X", addr);
      found = true;
    }
  }

  if (!found) {
    ESP_LOGW("I2C", "No devices found on I2C bus");
  }

  // Try initializing BMP280 at both common addresses
  if (bmp280.begin(0x76)) {
    ESP_LOGI("BMP280", "BMP280 initialized at 0x76");
  } else if (bmp280.begin(0x77)) {
    ESP_LOGI("BMP280", "BMP280 initialized at 0x77");
  } else {
    ESP_LOGE("BMP280", "Could not initialise BMP280 at 0x76 or 0x77");
  }

    // Create a RepeatSensor with float output that reads the temperature
    // using the function defined above. Also add an instrumented read
    // that logs the Celsius value for debugging.
        // Shorten interval to 2s for faster feedback during debugging
        auto* engine_room_temp = new RepeatSensor<float>(2000, engine_room_temp_cb_func);

            auto* engine_room_pressure = new RepeatSensor<float>(60000, engine_room_pressure_cb_func);

  // Send the temperature to the Signal K server as a Float
  // Only forward valid (non-NaN) temperature readings to Signal K.
  engine_room_temp->connect_to(new LambdaTransform<float, float>([](float v) -> float {
    if (isnan(v)) {
      ESP_LOGW("BMP280", "Skipping NaN engine room temperature");
    } else {
      ESP_LOGI("SENSOR", "engine_room_temp (C)= %.2f", v - 273.15f);
    }
    return v; // NaN propagates to SKOutput as null; SK server ignores null updates
  }))->connect_to(new SKOutputFloat("propulsion.engineRoom.temperature"));

  // Only forward valid (non-NaN) pressure readings to Signal K.
  engine_room_pressure->connect_to(new LambdaTransform<float, float>([](float v) -> float {
    if (!isnan(v) && v > 0) {
      ESP_LOGI("SENSOR", "engine_room_pressure = %.2f Pa", v);
    }
    return v;
  }))->connect_to(new SKOutputFloat("propulsion.engineRoom.pressure"));

//// Engine Temp Config ////

const float Vin = 3.3;
const float R1 = 120.0;

// Read ADC pin 36 as millivolts (uses ESP32 ADC calibration), convert to volts
auto* analog_input = new RepeatSensor<float>(2000, []() -> float {
  return analogReadMilliVolts(36) / 1000.0f;
});

// Voltage divider converts ADC voltage to sender resistance in ohms
auto* sender_resistance = new VoltageDividerR2(R1, Vin, "/Engine Temp/sender");
ConfigItem(sender_resistance)
  ->set_title("5. Coolant Temp - Sender")
  ->set_description("Voltage divider: set R1 (series resistor, ohms) and Vin (supply voltage)")
  ->set_sort_order(500);

analog_input->connect_to(sender_resistance);

// Ohm-to-Kelvin lookup curve
auto* temp_curve = new TemperatureInterpreter("/Engine Temp/curve");
ConfigItem(temp_curve)
  ->set_title("5. Coolant Temp - Curve")
  ->set_description("Sender resistance (ohms) to temperature (Kelvin) lookup table")
  ->set_sort_order(510);

// Fine calibration offset/scale
auto* temp_calibration = new Linear(1.0, 0.9, "/Engine Temp/calibrate");
ConfigItem(temp_calibration)
  ->set_title("5. Coolant Temp - Calibration")
  ->set_description("Linear calibration: scale and offset applied after curve lookup")
  ->set_sort_order(520);

auto* temp_avg = new MovingAverage(4, 1.0, "/Engine Temp/movingAVG");
ConfigItem(temp_avg)
  ->set_title("5. Coolant Temp - Moving Average")
  ->set_description("Number of samples to average for engine temperature")
  ->set_sort_order(530);

auto* temp_sk_output = new SKOutputFloat("propulsion.engine.temperature", "/Engine Temp/sk_path");
ConfigItem(temp_sk_output)
  ->set_title("5. Coolant Temp - Signal K Path")
  ->set_description("Signal K path for engine coolant temperature")
  ->set_sort_order(540);

sender_resistance->connect_to(temp_curve)
      ->connect_to(temp_calibration)
      ->connect_to(temp_avg)
      ->connect_to(temp_sk_output);

// Raw sender resistance in ohms
auto* temp_raw_sk_output = new SKOutputFloat("propulsion.engine.temperature.senderResistance", "/Engine Temp/raw_sk_path");
ConfigItem(temp_raw_sk_output)
  ->set_title("5. Coolant Temp - Raw Resistance SK Path")
  ->set_description("Signal K path for the raw sender resistance in ohms")
  ->set_sort_order(550);

sender_resistance->connect_to(temp_raw_sk_output);

//// Bilge Monitor /////
// Sends 1 (water present) or 0 (clear) as a numeric boolean to Signal K.
auto* bilge = new DigitalInputState(25, INPUT_PULLUP, 5000);

bilge->connect_to(new LambdaTransform<int, float>([](int input) -> float {
  return (input == 1) ? 1.0f : 0.0f;
}))->connect_to(new SKOutputFloat("propulsion.engine.bilge", "/Bilge/sk_path"));



  // Start the SensESP internals (networking, tasks, etc.) and return to
  // the Arduino main loop. Do NOT block here — allow the Arduino runtime
  // to call `loop()` which drives the SensESP event loop.
  sensesp_app->start();


}

void loop() { event_loop()->tick(); }