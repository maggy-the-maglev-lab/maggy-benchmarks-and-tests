# Driver tests on the host

Unit tests for the pure functions of the TMAG5170 and INA214 drivers.

```sh
pio test -e native
```

Anything that talks to a sensor over SPI, or reads one with the ADC, must be tested on a Teensy instead.
