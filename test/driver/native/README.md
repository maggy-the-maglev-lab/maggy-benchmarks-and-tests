# Driver tests on the host

Unit tests for the TMAG5170 driver's pure functions.

```sh
pio test -e native
```

Anything that talks to a sensor over SPI must be tested on a Teensy instead.
