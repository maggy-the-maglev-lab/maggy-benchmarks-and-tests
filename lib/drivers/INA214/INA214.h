/*
 * INA214 current-shunt monitor driver for Teensy/Arduino.
 *
 * Since the INA214 is an analog sensor, it does not require any serial bus for communication.
 * This driver assumes the output from the sensor is connected to one of the microcontroller's
 * internal ADC pins.
 *
 * Author: Theodor Johansson (tajohans@ntnu.no)
 */

#ifndef INA214_H
#define INA214_H

#include <stdint.h>

namespace INA214 {

/*  Configuration -------------------------------------------------------*/

// Gain from the voltage across the shunt to the output [V/V]
constexpr double GAIN = 100.0;

// ADC resolution and hardware averaging
constexpr uint8_t ADC_RESOLUTION_BITS = 10;
constexpr uint8_t ADC_AVERAGING       = 4;

// ADC reference voltage [V]
constexpr double ADC_REFERENCE_V = 3.3;


/*  Types ---------------------------------------------------------------*/

// Per-sensor state
struct Sensor {
  uint8_t pin;
  double  shunt_ohm;
  double  reference_V; // Voltage on REF (ideal output at zero current)
};


/*  Conversions ---------------------------------------------------------*/

// Convert an ADC code to the voltage on the pin [V]
static constexpr double code_V(uint16_t code) { return code * ADC_REFERENCE_V / (1UL << ADC_RESOLUTION_BITS); }

// Convert an ADC code to the current through the shunt [A]: I = (V - reference) / (gain * shunt)
static constexpr double code_A(uint16_t code, const Sensor &sensor) {
  return (code_V(code) - sensor.reference_V) / (GAIN * sensor.shunt_ohm);
}


/*  Functions prototypes ------------------------------------------------*/

// Configure the ADC and the sensor's analog input
void init_sensor(Sensor *sensor, uint8_t pin);

// Read the current through the shunt [A]
double get_current_A(const Sensor *sensor);

} // namespace INA214

#endif // INA214_H
