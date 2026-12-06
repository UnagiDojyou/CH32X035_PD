// ===================================================================================
// Libraries, Definitions and Macros
// ===================================================================================
#include <config.h>                       // user configurations
#include <gpio.h>                         // GPIO functions
#include "usbpd_sink.h"                   // USB PD sink functions
#include <usb_cdc.h>

#define TARGET_VOLTAGE    6000            // define target voltage in millivolts
#define TARGET_CURRENT    2000            // define target current in milliampere
#define PIN_ONOFF PA5

static void CDC_reset_bootloader(void) {
  DLY_ms(100);
  RST_bootloader();
}

// Match a complete line across CDC packets. Reject extra or mismatched characters.
static void CDC_poll_commands(void) {
  static const char command[] = "bootloader";
  static uint8_t position = 0;
  static uint8_t invalid = 0;
  for(uint8_t port = 0; port < 2; port++) {
    // Bound each visit so a continuous stream cannot starve PD or the other CDC.
    for(uint8_t count = 0; count < 64; count++) {
      char c;
      if(port) {
        // CDC2 IN is reserved for received PD packets. Discard OUT data.
        if(!CDC2_tryRead(&c)) break;
        continue;                          // Commands use CDC1 only.
      } else if(!CDC_tryRead(&c)) break;
      if(c == '\r' || c == '\n') {
        uint8_t boot = !invalid && position == sizeof(command) - 1;
        position = 0;
        invalid = 0;
        if(boot) CDC_reset_bootloader();
      } else if(!invalid) {
        if(position < sizeof(command) - 1 && c == command[position]) position++;
        else invalid = 1;
      }
    }
  }
  CDC2_flush();
}

// Keep both CDC ports responsive while the PD library waits for a contract.
void PD_wait_callback(void) {
  CDC_poll_commands();
}

static void CDC_delay(uint16_t milliseconds) {
  while(milliseconds--) {
    CDC_poll_commands();
    DLY_ms(1);
  }
}

void print_PDO_list() {
  CDC_println("PDO List:");
  for (uint8_t i = 1; i <= PD_getPDONum(); i++) {
    switch (PD_getPDOType(i)) {
      case PDO_TYPE_FIXED:
        CDC_printD(i);
        CDC_print(" ");
        CDC_print("Fixed ");
        CDC_printD(PD_getPDOMaxVoltage(i));
        CDC_print("mV ");
        CDC_printD(PD_getPDOMaxCurrent(i));
        CDC_println("mA");
        break;
      case PDO_TYPE_PPS:
        CDC_printD(i);
        CDC_print(" ");
        CDC_print("PPS ");
        CDC_printD(PD_getPDOMinVoltage(i));
        CDC_print("-");
        CDC_printD(PD_getPDOMaxVoltage(i));
        CDC_print("mV ");
        CDC_printD(PD_getPDOMaxCurrent(i));
        CDC_print("mA");
        if (PD_getPPSPowerLimited(i)) {
          CDC_println(" Limited");
        } else {
          CDC_println("");
        }
        break;
      case PDO_TYPE_SPR_AVS:
        CDC_printD(i);
        CDC_print(" ");
        CDC_print("SPR AVS ");
        CDC_printD(PD_getPDOMinVoltage(i));
        CDC_print("-");
        CDC_printD(PD_getPDOMaxVoltage(i));
        CDC_print("mV ");
        CDC_printD(PD_getPDOMaxCurrentWithVoltage(i, 9000));
        CDC_print("mA@9-15V ");
        CDC_printD(PD_getPDOMaxCurrentWithVoltage(i, 20000));
        CDC_println("mA@15-20V");
        break;
      case PDO_TYPE_EPR_AVS:
        CDC_printD(i);
        CDC_print(" ");
        CDC_print("EPR AVS ");
        CDC_printD(PD_getPDOMinVoltage(i));
        CDC_print("-");
        CDC_printD(PD_getPDOMaxVoltage(i));
        CDC_print("mV ");
        CDC_printD(PD_getPDOPower(i));
        CDC_println("W");
        break;
      default:
        CDC_printD(i);
        CDC_println(" Unknown PDO Type");
        break;
    }
  }
}

static uint8_t configure_source(void) {
  CDC_print("PD Version");
  CDC_printD(PD_getRevision());
  CDC_println("");
  print_PDO_list();

  if (PD_setPDO(1, 5000)) {
    CDC_println("PDO Set 5V");
    CDC_delay(1000);
  } else {
    CDC_println("Fail to set 5V");
    return 0;
  }

  if (PD_getEPRCapable()) {
    if (PD_setEPRMode(1)) {
      CDC_println("EPR Mode Set");
      print_PDO_list();
      for (uint16_t i = 0; i < 1000; i++) {
        CDC_poll_commands();
        uint8_t event = PD_Loop();
        if (event == PD_LOOP_HARD_RESET || event == PD_LOOP_DISCONNECTED) return 0;
        DLY_ms(1);
      }
      if (PD_setEPRMode(0)) {
        CDC_println("EPR Mode exit");
      } else {
        CDC_println("Fail to exit EPR Mode!");
        return 0;
      }
    } else {
      CDC_println("Fail to set EPR Mode!");
      return 0;
    }
  } else {
    CDC_println("EPR Mode is not supported");
  }

  DLY_ms(5);
  if (PD_setVoltage(TARGET_VOLTAGE)) {
    CDC_printD(TARGET_VOLTAGE);
    CDC_println(" mV Set");
    return 1;
  } else {
    CDC_printD(TARGET_VOLTAGE);
    CDC_println(" mV Set Failed");
    return 0;
  }
}

// ===================================================================================
// Main Function
// ===================================================================================
int main(void) {
  PIN_output(PIN_ONOFF);
  PIN_low(PIN_ONOFF);
  CDC_init();
  while (1) {
    uint8_t count = 0;
    while (!PD_connect()) {
      if (++count > 10) {
        CDC_print(".");
        count = 0;
      }
      CDC_delay(100);
    }

    uint8_t configured = configure_source();
    while (1) {
      CDC_poll_commands();
      uint8_t event = PD_Loop();
      if (event == PD_LOOP_HARD_RESET) {
        CDC_println("PD Hard Reset; waiting for Source");
        break;
      }
      if (event == PD_LOOP_DISCONNECTED) {
        CDC_println("PD disconnected; waiting for Source");
        break;
      }
      if (event == PD_LOOP_PDO_UPDATED && configured) {
        PD_setMismatch(0);
        if (PD_setVoltage(TARGET_VOLTAGE)) {
          CDC_printD(TARGET_VOLTAGE);
          CDC_println(" mV Set");
        } else {
          DLY_ms(5);
          PD_setMismatch(1);
          PD_setVoltage(5000);
        }
        print_PDO_list();
      }
      DLY_ms(1);
    }
  }
}
