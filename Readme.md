# Joba_JbdBms

Talk to a Jiabaida Battery Management System over RS485. Tested with an ESP32 and a JBD-SP04S010A. Might also work with UART.

* See more on JBD commands and wiring in include/jbdbms.h
* `getSettings()` reads the protection thresholds, delays and capacity table from the BMS EEPROM
  (cell/pack under and over voltage with release levels, current and temperature limits, balancer).
  The BMS only answers in "factory mode", so the call enters it, reads about 40 registers (a few
  seconds) and leaves it again without saving. The BMS may not protect the pack while in factory mode:
  call it on request, not periodically. Register map from
  https://gitlab.com/bms-tools/bms-tools (MIT). Tested against a simulated BMS only (test/host), not yet on hardware.
* `setSettings(edit, ctx, &result)` (2.3) changes protection limits safely: one factory session reads everything,
  your `edit` callback changes a copy, only the registers that differ are written (voltages, delays, current and
  temperature limits only: capacity, state of charge table, balancer, shunt, NTC and cell configuration give
  `SET_REFUSED` before anything is written), every written register is read back, and only then the settings are
  saved (0x2828) and read again from a fresh session. On any error the session is left without saving.
  Value ranges are up to the callback. The save command `0x2828` and the RAM semantics of register writes are
  taken from the bms-tools register map and not yet proven on hardware: first use it with unchanged values
  (`SET_NOCHANGE`) and check with `getSettings()` after a BMS reset.
* `execute()` takes the size of the result buffer; a longer reply is dropped, never written past it.
* See usage in examples/ directory
    * Hello: print battery voltage to demonstrate JbdBms usage
    * Test: uses all functions and prints results to check functionality
    * Monitor: regularly check values of the device and report changes (on serial, syslog and influx db). 
      Also provide values as json and allow toggling mosfet status for charging and discharging on a simple web interface. 
      ```
      > influx -precision rfc3339 --database JbdBms --execute "select * from Status where time > '2022-10-24T07:32:26Z' and time < '2022-10-24T07:33:55Z' order by time"
      name: Status
      TODO provide real example...
      ```
* Init the serial port with 9600 baud (TODO check 8N1) before calling JbdBms class methods.
    * ESP32 HardwareSerial, default pins
      ```c
      Serial2.begin(9600, SERIAL_8N1);
      ```
    * ESP8266 SoftwareSerial
      ```c
      SoftwareSerial port;
      ... 
      port.begin(9600, SWSERIAL_8N1, rx_pin, tx_pin);
      ```
    * ESP8266 hardware serial with alternate rx/tx pins 13/15 (not tested)
      ```c
      Serial.begin(9600); Serial.swap();
      ```
* Complete example
   * Get Status
   ```c
   #include <Arduino.h>
   #include <jbdbms.h>

   #define RS485_DIR_PIN 22             // Explicit DE/!RE pin, -1 if board does automatic direction

   JbdBms jbdbms(Serial2);              // Uses ESP32 2nd serial port to communicate with RS485 (or UART?) adapter

   void setup() {
      Serial.begin(115200);
      Serial2.begin(9600, SERIAL_8N1);  // Init serial port with default pins 16 and 17 for RX and TX
      jbdbms.begin(RS485_DIR_PIN);      // Init RS485 communication
   }

   void loop() {
      JbdBms::Status_t status;
      
      if (jbdbms.getStatus(status)) {   // Get current global status
         Serial.printf("Voltage: %u\n", status.voltage);
      }

      delay(10000);
   }
   ```

Thank you Jaibaida for providing the relevant protocol information!

Comments welcome,
Joachim Banzhaf
