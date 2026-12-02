#ifndef JBDBMS
#define JBDBMS

/* 
Class to communicate with a Jabaida Battery Management System via RS485

The device understands 3 read commands and one write command: 
1) Read capacity, balance, temperature and status of mosfets
2) Read cell voltages (2 bytes for millivolts of each cell)
3) Read ascii hardware id (type or serial?)
4) Write status of charge and discharge mosfets on or off
In "factory mode" it also reads and writes its EEPROM settings (registers, see getSettings(), setSettings())

Commands sent to the device look like this:
1st byte of each frame is always 0xdd
2nd byte is 0xa5 for reading and 0x5a for writing 
3rd byte is the command (3=status, 4=voltages, 5=hardware, e1=set mosfets)
4th byte is length of following data (0 if no data)
5th byte starts data of given length, if any
5+length byte is high byte of checksum (calculation: -sum(3rd byte, ..., last data byte))
6+length byte is low byte of checksum
7+length byte is always 0x77

The device answers with 0xdd, command, returncode, length, data, checksum, 0x77
returncode is 0 for ok or 0x80 on error, checksum is also calculated from 3rd byte on.

The checksum of the frames is handled internally by the lib, as well as lengths in the data region. 

Notes: 
* Not every detail is tested, only what I needed for my setup. Bug reports welcome.
* Different wirings are possible. eSmart3 has 5V logic levels and ESP32 uses 3.3V. 
  Some RS485 boards have builtin 5V<->3.3V level shifters and automatic direction selection (recommended).
  Other RS485 boards (like mine) have only 5V DI/RO and use DE/!RE for manual direction selection. 
  For those boards a level shifter for 3 lines is needed (I used a TXS108E/YF08E)
* The RS485 board (and level shifter) needs a 5V supply. The jbd bms 5V from the UART port can be used.
  But these 5V are too weak (TODO: testing?) for powering ESP32 boards (at least with WLAN enabled).

Example wiring with level shifter
            ____________
_____      |         !RE|--+   _____________       __________
j    |     |          DE|--+--|B3         A3|-----|IO22      |
b  A-|-----|A-        DI|-----|B2         A2|-----|RX2       |
d  B+|-----|B+ MAX485 RO|-----|B1 TXB0108 A1|-----|TX2 ESP32 |    _________     ____
b    |     |         VCC|-----|VCCB     VCCA|--+--|3.3V   TX1|---|RX  USB- |   | PC |
m    |     |_________GND|--+--|GND________OE|--+  |       RX1|---|TX Serial|===|USB |
s____|                     +--------------------+-|GND____Vin|---|VCC      |   |____|
                                                +----------------|GND______|

Author: Joachim.Banzhaf@gmail.com
License: GPL V2
*/

#include <Arduino.h>
#include <Stream.h>

// Don't use padding in structures to match what jbd bms devices need
#pragma pack(2)

class JbdBms {
public:
    // Datatypes used by the device

    typedef enum direction { READ=0xa5, WRITE=0x5a } direction_t;

    typedef struct request_header {
        uint8_t start, direction, command, length;
    } request_header_t;

    typedef struct response_header {
        uint8_t start, command, returncode, length;
    } response_header_t;

    // Enum values represent states of 2 bits
    typedef enum mosfet { MOSFET_NONE, MOSFET_CHARGE, MOSFET_DISCHARGE, MOSFET_BOTH } mosfet_t;

    typedef enum cmd {
        FACTORY = 0,        // write 0x5678 to enter factory mode
        EXIT_FACTORY = 1,   // write 0x0000 to leave it without saving (0x2828 would save)
        PASSWORD = 6,       // write 6 (length) + 6 password bytes before entering, if a password is set
        STATUS = 3,
        CELLS,
        HARDWARE,
        MOSFET = 0xe1
    } cmd_t;

    typedef enum returncode {
        OK,
        ERR = 0x80
    } returncode_t;

    // Result of setSettings()
    typedef enum setresult {
        SET_OK,            // changed, saved and read back from a fresh factory session
        SET_NOCHANGE,      // the edit changed nothing: nothing written
        SET_ABORTED,       // the edit callback said no: nothing written
        SET_REFUSED,       // the edit touched a register that is not writable here: nothing written
        SET_IO_ERROR,      // a command failed: nothing saved (unless the final read failed: then unknown)
        SET_VERIFY_ERROR   // a register did not read back as written: nothing saved (or, after the save, saved wrong)
    } setresult_t;

    typedef struct temperature {
        uint8_t hi, lo;  // big endian uint16_t starting at odd address 
    } temperature_t;

    typedef struct Status {
        uint16_t voltage;            // in 10 mV
        int16_t current;             // in 10 mA, positive means charge, negative discharge
        uint16_t remainingCapacity;  // in 10 mAh last full capacity
        uint16_t nominalCapacity;    // in 10 mAh 
        uint16_t cycles;
        uint16_t productionDate;     // |7 bits year since 2000|4 bit month 1..12|5bit day 1..31|
        uint16_t balanceLow;         // bit is set if cell is balanced (cell 1..16)
        uint16_t balanceHigh;        // bit is set if cell is balanced (cell 17..32)
        uint16_t fault;              // bit is set if fault protection is active (see static protection functions)
        uint8_t version;             // bms firmware version
        uint8_t currentCapacity;     // percentage 
        uint8_t mosfetStatus;        // see mosfet_t
        uint8_t cells;
        uint8_t ntcs;                // following this are the ntc temperatures in 0.1K, 2 bytes each
        temperature_t temperatures[8];  // Jiabaida software uses 8 fields. Enough for my BMS type
    } Status_t;

    typedef struct Cells {
        uint16_t voltages[32];  // max 32 cells supported
    } Cells_t;

    typedef struct Hardware {
        char id[32];  // max 31 chars + EOS (not sent)
    } Hardware_t;

    // Settings stored in the BMS EEPROM (see getSettings() and setSettings()). Registers as documented by
    // https://gitlab.com/bms-tools/bms-tools (JBD_REGISTER_MAP.md), not by Jiabaida itself.
    // Raw device units, so nothing is lost: 10 mV for pack voltages, mV for cell voltages,
    // 10 mA for currents, 0.1 K for temperatures (2731 = 0 °C), seconds for delays.
    typedef struct Settings {
        uint16_t designCapacity;    // 0x10 in 10 mAh
        uint16_t cycleCapacity;     // 0x11 in 10 mAh
        uint16_t cellVoltage100;    // 0x12 mV at 100 % (state of charge estimate)
        uint16_t cellVoltage80;     // 0x32
        uint16_t cellVoltage60;     // 0x33
        uint16_t cellVoltage40;     // 0x34
        uint16_t cellVoltage20;     // 0x35
        uint16_t cellVoltage0;      // 0x13 mV at 0 %
        uint16_t selfDischarge;     // 0x14 in 0.1 %
        uint16_t packOvp;           // 0x20 pack over voltage protection, 10 mV
        uint16_t packOvpRelease;    // 0x21
        uint16_t packUvp;           // 0x22 pack under voltage protection, 10 mV
        uint16_t packUvpRelease;    // 0x23
        uint16_t cellOvp;           // 0x24 cell over voltage protection, mV
        uint16_t cellOvpRelease;    // 0x25
        uint16_t cellUvp;           // 0x26 cell under voltage protection, mV
        uint16_t cellUvpRelease;    // 0x27
        uint16_t cellOvpHigh;       // 0x36 second (higher) cell over voltage level, mV
        uint16_t cellUvpHigh;       // 0x37 second (lower) cell under voltage level, mV
        uint8_t  cellUvpDelay;      // 0x3d byte 0 (seconds, see register map)
        uint8_t  cellOvpDelay;      // 0x3d byte 1
        uint8_t  packUvpDelay;      // 0x3c byte 0
        uint8_t  packOvpDelay;      // 0x3c byte 1
        uint8_t  highDelays;        // 0x39 byte 0: bits 7:6 cell uvp high, bits 5:4 cell ovp high delay code
        uint8_t  shortCircuitRelease;  // 0x39 byte 1 in seconds
        int16_t  chargeOcp;         // 0x28 charge over current, 10 mA
        int16_t  dischargeOcp;      // 0x29 discharge over current, 10 mA (negative)
        uint8_t  chargeOcpDelay;    // 0x3e byte 0
        uint8_t  chargeOcpRelease;  // 0x3e byte 1
        uint8_t  dischargeOcpDelay; // 0x3f byte 0
        uint8_t  dischargeOcpRelease;  // 0x3f byte 1
        uint16_t chargeOvertemp;    // 0x18 0.1 K
        uint16_t chargeOvertempRelease;     // 0x19
        uint16_t chargeUndertemp;   // 0x1a
        uint16_t chargeUndertempRelease;    // 0x1b
        uint16_t dischargeOvertemp; // 0x1c
        uint16_t dischargeOvertempRelease;  // 0x1d
        uint16_t dischargeUndertemp;        // 0x1e
        uint16_t dischargeUndertempRelease; // 0x1f
        uint16_t balanceStart;      // 0x2a mV
        uint16_t balanceWindow;     // 0x2b mV
        uint16_t shuntResistance;   // 0x2c in 0.1 mOhm
        uint16_t functionConfig;    // 0x2d bit 2 balancer, bit 3 balance while charging
        uint16_t ntcConfig;         // 0x2e bit n: NTC n+1 enabled
        uint16_t cells;             // 0x2f
    } Settings_t;



    // Basic methods

    // Object represents device at serial port. Send commands with minimal delay given.
    // If prev is not NULL, JbdBms uses it to store millis() of last stream access and
    // expects other stream users to do the same (Joba_ESmart3 does the same)
    JbdBms( Stream &serial, uint32_t *prev = NULL, uint8_t command_delay_ms = 60 );

    // Init dir_pin. -1 if RS485 hardware sets direction automatically
    void begin( int dir_pin = -1 );

    // Send header and command then receive header and result (not including crc)
    // resultSize is the capacity of result: a longer reply is read and dropped (never written
    // beyond result) and execute() returns false. The default is the longest reply the device sends.
    // Return true if header and command are written and result and header are read successfully
    bool execute( request_header_t &header, uint8_t *command, uint8_t *result, size_t resultSize = 64 );


    // Commands. Return true if execute() was successful

    bool getStatus( Status_t &data );
    bool getCells( Cells_t &data );
    bool getHardware( Hardware_t &data );

    bool setMosfetStatus( mosfet_t status );


    // Settings. The BMS only answers register reads and writes of its EEPROM settings in "factory mode".
    // getSettings() enters it, reads all registers and leaves it again, without saving anything.
    // It takes a few seconds, and the protection of the BMS while in factory mode is not documented,
    // so call it on request only, not periodically. password: 6 bytes, only needed if one was set in
    // the BMS (default: none). Return true if all registers were read.

    bool enterFactory( const uint8_t *password = NULL );
    bool exitFactory( bool save = false );   // leave factory mode, save = false discards what was written
    bool inFactory() const { return _factory; }
    bool readRegister( uint8_t reg, uint8_t *data, size_t size, size_t *length = NULL );  // factory mode only
    bool writeRegister( uint8_t reg, uint8_t hi, uint8_t lo );   // factory mode only, RAM until saved
    bool getSettings( Settings_t &data, const uint8_t *password = NULL );

    // Change settings, safely: one factory session reads everything (current), calls edit(current, wanted, ctx)
    // with wanted = a copy of current, and writes only the registers where wanted differs. Only the protection
    // registers (voltages, delays, current and temperature limits) are writable: a change in any other
    // (capacity, state of charge table, balancer, shunt, NTC and cell configuration) gives SET_REFUSED
    // before anything is written. Every written register is read back; on any error the session is left
    // WITHOUT saving, so the EEPROM keeps its old values. Only if all read back correctly the settings are saved
    // (0x2828) and read again from a fresh factory session; result (optional) gets those values.
    // Takes several seconds (about 3 reads of all registers). The ranges of the values are the callback's job.
    typedef bool (*SettingsEdit)( const Settings_t &current, Settings_t &wanted, void *ctx );
    setresult_t setSettings( SettingsEdit edit, void *ctx, Settings_t *result = NULL, const uint8_t *password = NULL );


    // Static helper functions

    static uint16_t swap( uint16_t *data ) { return *data = (*data >> 8) | (*data << 8); }  // lsb first
    static uint16_t deciKelvin( temperature_t temperature ) { return (uint16_t)temperature.hi << 8 | temperature.lo; }
    static int16_t deciCelsius( temperature_t temperature ) { return deciKelvin(temperature) - 2731; }
    static uint16_t year( uint16_t prodDate ) { return (prodDate >> 9) + 2000; }
    static uint8_t month( uint16_t prodDate ) { return (prodDate >> 5) & 0xf; }
    static uint8_t day( uint16_t prodDate ) { return prodDate & 0x1f; }
    static const char *balance( const Status_t &data );

    static bool isCellOvervoltage( uint16_t fault )           { return fault & 0x0001; }
    static bool isCellUndervoltage( uint16_t fault )          { return fault & 0x0002; }
    static bool isOvervoltage( uint16_t fault )               { return fault & 0x0004; }
    static bool isUndervoltage( uint16_t fault )              { return fault & 0x0008; }
    static bool isChargeOvertemperature( uint16_t fault )     { return fault & 0x0010; }
    static bool isChargeUndertemperature( uint16_t fault )    { return fault & 0x0020; }
    static bool isDischargeOvertemperature( uint16_t fault )  { return fault & 0x0040; }
    static bool isDischargeUndertemperature( uint16_t fault ) { return fault & 0x0080; }
    static bool isChargeOvercurrent( uint16_t fault )         { return fault & 0x0100; }
    static bool isDischargeOvercurrent( uint16_t fault )      { return fault & 0x0200; }
    static bool isShortCircuit( uint16_t fault )              { return fault & 0x0400; }
    static bool isIcError( uint16_t fault )                   { return fault & 0x0800; }
    static bool isMosfetSoftwareLock( uint16_t fault )        { return fault & 0x1000; }

private:
    uint16_t genRequestCrc( request_header_t &header, uint8_t *data );
    uint16_t genResponseCrc( response_header_t &header, uint8_t *data );
    uint16_t genCrc( uint8_t byte, uint8_t len, uint8_t *data );
    bool isValid( response_header_t &header, uint8_t *data, uint16_t crc );
    bool prepareCmd( request_header_t &header, uint8_t *command, uint16_t &crc );
    bool readAll( Settings_t &data );          // all settings registers, factory mode must be on
    bool leaveFactory( bool save );            // exitFactory() until the BMS confirmed, at most 3 times

    Stream &_serial;
    uint8_t _delay;
    uint32_t _prev_local;
    uint32_t *_prev;
    int _dir_pin;
    bool _factory = false;
    uint8_t _length = 0;  // data length of the last reply (max 64)
};

#endif
