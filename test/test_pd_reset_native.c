// Include the real implementation to inspect its private state and DMA buffer.
#include <assert.h>
#include <stdio.h>
#include <string.h>
#include "usbpd_sink.c"

USBPD_TypeDef testUSBPD;
RCC_TypeDef testRCC;
AFIO_TypeDef testAFIO;
GPIO_TypeDef testGPIO;
SysTick_Type testSTK;
uint8_t testPDIRQ;
static uint8_t pendingReset;
static uint8_t ccVoltage;
static uint8_t offerContract;
static void source_step(void);

uint8_t PD_test_cc_voltage(uint8_t port) {
  return ccVoltage == port;
}

void PD_test_enableIRQ(void) {
  testPDIRQ = 1;
  if(pendingReset) {
    pendingReset = 0;
    testUSBPD.STATUS = USBPD_IF_RX_RESET | USBPD_BMC_AUX_SOP1_HRST;
    USBPD_IRQHandler();
  } else if(offerContract) source_step();
}

void PD_test_status_write(uint8_t mask) {
  testUSBPD.STATUS &= ~(mask & ~USBPD_BMC_AUX);
}

static void attached(uint8_t cc2) {
  memset(&testUSBPD, 0, sizeof(testUSBPD));
  PD_reset();
  testUSBPD.CONFIG = USBPD_PD_DMA_EN | USBPD_IE_RX_ACT | USBPD_IE_RX_RESET |
                     USBPD_IE_TX_END | (cc2 ? USBPD_CC_SEL : 0);
  PD_control.CC_State = PD_control.CC_LastState = CC_GET_SOURCE_CAP;
  PD_control.USBPD_READY = 1;
  PD_control.SinkMessageID = 5;
  PD_control.SourcePDONum = PD_control.SourceFixedNum = 1;
  PD_control.EPR_Mode = PD_EPR_MODE_EPR;
  PD_control.SourceCapIsEPR = 1;
  PD_control.SetRequestType = REQ_EPR_AVS;
  PD_control.SetVoltage = 28000;
  PD_control.LastSetVoltage = 28000;
  PD_control.WaitTime = 42;
  testPDIRQ = 1;
  ccVoltage = cc2 ? 2 : 1;
  PD_RX_mode();
}

static void receive(const uint8_t *data, unsigned length) {
  memcpy(PD_TR_buffer, data, length);
  testUSBPD.BMC_BYTE_CNT = length;
  testUSBPD.STATUS = USBPD_IF_RX_ACT | USBPD_BMC_AUX_SOP0;
  USBPD_IRQHandler();
}

static void tx_end(void) {
  testUSBPD.STATUS = USBPD_IF_TX_END;
  USBPD_IRQHandler();
}

static void source_step(void) {
  if(PD_control.CC_State == CC_CONNECT) {
    const uint8_t caps[] = {0xa1, 0x11, 0x2c, 0x91, 0x01, 0x08, 0, 0, 0, 0};
    receive(caps, sizeof(caps));
    tx_end();
  } else if(testUSBPD.CONTROL & USBPD_PD_TX_EN) {
    USBPD_MessageHeader_t mh = {.d16 = *(uint16_t*)PD_TR_buffer};
    assert(mh.MessageHeader.MessageType == USBPD_DATA_MSG_REQUEST);
    assert(mh.MessageHeader.MessageID == 0);
    assert(PD_control.SourceFixedNum == 1 && PD_control.SetPDONum == 1);
    offerContract = 0;
    tx_end();
    const uint8_t goodcrc[] = {0xa1, 0x01, 0, 0, 0, 0};
    const uint8_t accept[] = {0xa3, 0x03, 0, 0, 0, 0};
    const uint8_t ready[] = {0xa6, 0x05, 0, 0, 0, 0};
    receive(goodcrc, sizeof(goodcrc));
    receive(accept, sizeof(accept));
    tx_end();
    receive(ready, sizeof(ready));
    tx_end();
  }
}

static void hard_reset(void) {
  for(unsigned cc2 = 0; cc2 < 2; cc2++) {
    for(unsigned flags = 0; flags < 8; flags++) {
      attached(cc2);
      testUSBPD.CONTROL = (flags & 4) ? USBPD_PD_TX_EN | USBPD_BMC_START : 0;
      testUSBPD.PORT_CC1 |= USBPD_CC_LVE;
      testUSBPD.PORT_CC2 |= USBPD_CC_LVE;
      testUSBPD.STATUS = USBPD_IF_RX_RESET | USBPD_BMC_AUX_SOP1_HRST |
                        ((flags & 1) ? USBPD_IF_RX_ACT : 0) |
                        ((flags & 2) ? USBPD_IF_TX_END : 0);
      USBPD_IRQHandler();
      assert(!(testUSBPD.CONTROL & (USBPD_PD_TX_EN | USBPD_BMC_START)));
      assert(!testPDIRQ && PD_control.CC_State == CC_IDLE);
      assert((testUSBPD.PORT_CC1 & USBPD_CC_PD) && (testUSBPD.PORT_CC2 & USBPD_CC_PD));
      assert(!(testUSBPD.PORT_CC1 & USBPD_CC_LVE));
      assert(!(testUSBPD.PORT_CC2 & USBPD_CC_LVE));
      assert(!PD_control.USBPD_READY && !PD_control.SinkMessageID);
      assert(!PD_control.SourcePDONum && !PD_control.WaitTime);
      assert(!PD_control.SourceGoodCRCOver && !PD_control.SinkGoodCRCOver);
      assert(PD_control.EPR_Mode == PD_EPR_MODE_SPR);
      assert(PD_control.SetVoltage == 5000 && PD_control.SetRequestType == REQ_FIXED);
      assert(!(testUSBPD.STATUS & (USBPD_IF_RX_RESET | USBPD_IF_RX_ACT | USBPD_IF_TX_END)));
      for(unsigned i = 0; i < 10; i++) {
        assert(PD_Loop() == PD_LOOP_HARD_RESET);
        DLY_ms(5);
      }
      assert(!PD_negotiate());
      assert(!testPDIRQ && !(testUSBPD.CONTROL & (USBPD_PD_TX_EN | USBPD_BMC_START)));
      offerContract = 1;
      assert(PD_connect());
      assert((testUSBPD.CONFIG & USBPD_CC_SEL) == (cc2 ? USBPD_CC_SEL : 0));
      assert(PD_control.USBPD_READY && PD_control.SinkMessageID == 1);
      assert(!offerContract && PD_Loop() == PD_LOOP_NONE);
    }
  }
  puts("PASS Hard Reset: simultaneous flags, latched indication, explicit PD_connect and new contract with ID=0 on CC1/CC2");
}

static void cable_reset(void) {
  attached(1);
  testUSBPD.STATUS = USBPD_IF_RX_RESET | USBPD_BMC_AUX_SOP2_CRST;
  USBPD_IRQHandler();
  assert(PD_control.USBPD_READY && PD_control.SourcePDONum == 1);
  assert(PD_control.SinkMessageID == 5 && PD_control.SetVoltage == 28000);
  assert(PD_control.EPR_Mode == PD_EPR_MODE_EPR && testPDIRQ);
  assert(testUSBPD.CONTROL & USBPD_BMC_START);
  assert(!(testUSBPD.STATUS & USBPD_IF_RX_RESET));
  assert(PD_Loop() == PD_LOOP_NONE);
  puts("PASS Cable Reset: SOP contract/EPR/Message ID preserved and receiver re-armed");
}

static void detach(void) {
  attached(0);
  ccVoltage = 0;
  testSTK.CNTL = UINT32_MAX - 10u * DLY_MS_TIME;
  // Calling the main loop quickly must not turn a transient low into detach.
  for(unsigned i = 0; i < 1000; i++) assert(PD_Loop() == PD_LOOP_NONE);
  assert(PD_control.USBPD_READY && testPDIRQ);
  DLY_ms(29);
  assert(PD_Loop() == PD_LOOP_NONE);
  DLY_ms(1);
  assert(PD_Loop() == PD_LOOP_DISCONNECTED);
  assert(!PD_control.USBPD_READY && !PD_control.SourcePDONum);
  assert(!PD_control.SinkMessageID && PD_control.EPR_Mode == PD_EPR_MODE_SPR);
  assert(PD_control.CC_State == CC_IDLE && !testPDIRQ);
  assert(PD_Loop() == PD_LOOP_DISCONNECTED);

  ccVoltage = 2;
  offerContract = 1;
  for(unsigned i = 0; i < 12; i++) {
    DLY_ms(5);
    assert(PD_Loop() == PD_LOOP_DISCONNECTED);
  }
  assert(!PD_negotiate());
  assert(offerContract && !testPDIRQ && !PD_control.USBPD_READY);
  assert(!(testUSBPD.CONTROL & (USBPD_PD_TX_EN | USBPD_BMC_START)));
  assert(PD_connect());
  assert(!offerContract && PD_Loop() == PD_LOOP_NONE);
  assert((testUSBPD.CONFIG & USBPD_CC_SEL) && PD_control.SinkMessageID == 1);
  puts("PASS detach: elapsed debounce and timer wrap, explicit PD_connect required after reattachment");

  // PD_negotiate also polls CC. Its caller still gets the event from PD_Loop.
  ccVoltage = 0;
  assert(!PD_negotiate());
  assert(PD_Loop() == PD_LOOP_DISCONNECTED);
  assert(PD_Loop() == PD_LOOP_DISCONNECTED);
  assert(!PD_connect()); // Source still absent; main must retry.
  assert(!testPDIRQ && PD_Loop() == PD_LOOP_NONE);
  ccVoltage = 1;
  offerContract = 1;
  for(unsigned i = 0; i < 12; i++) assert(PD_Loop() == PD_LOOP_NONE);
  assert(offerContract && !testPDIRQ);
  assert(PD_connect());
  assert(PD_control.USBPD_READY && !offerContract);
  puts("PASS detach during blocking negotiation: main retries PD_connect while the Source is absent");
}

static void pending_reset(void) {
  attached(0);
  pendingReset = 1;
  assert(PD_Loop() == PD_LOOP_HARD_RESET);
  assert(!pendingReset && !testPDIRQ && !PD_control.USBPD_READY);
  assert(PD_control.CC_State == CC_IDLE && PD_control.CC_LastState == CC_IDLE);
  assert(!(testUSBPD.CONTROL & USBPD_BMC_START));
  offerContract = 1;
  assert(PD_connect());
  pendingReset = 1;
  uint32_t started = testSTK.CNTL;
  assert(!PD_negotiate());
  assert(testSTK.CNTL - started < 20u * DLY_MS_TIME);
  assert(PD_Loop() == PD_LOOP_HARD_RESET);
  puts("PASS pending Hard Reset: reported during PD_Loop and aborts a blocking negotiation");
}

static void reconnect(void) {
  for(unsigned port = 1; port <= 2; port++) {
    ccVoltage = port;
    // No Source_Capabilities are injected. Each call detects the new line and
    // leaves PD idle when it times out, with all old contract state gone.
    assert(!PD_connect());
    assert(PD_control.CC_State == CC_IDLE && !testPDIRQ);
    assert((testUSBPD.CONFIG & USBPD_CC_SEL) == (port == 2 ? USBPD_CC_SEL : 0));
    assert(!PD_control.SinkMessageID && !PD_control.SourcePDONum);
    assert(PD_control.EPR_Mode == PD_EPR_MODE_SPR);
    assert(!(testUSBPD.CONTROL & USBPD_BMC_START));
    assert(PD_Loop() == PD_LOOP_NONE);
  }
  puts("PASS PD_connect retry: re-detect CC1/CC2 orientation and discard old contract/IDs");
}

int main(void) {
  hard_reset();
  cable_reset();
  detach();
  pending_reset();
  reconnect();
}
