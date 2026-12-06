#!/usr/bin/env python3
"""Exercise the PD reset/reconnect state machine with W1C register semantics."""
from pathlib import Path
import re
import shutil
import subprocess
import tempfile

root = Path(__file__).resolve().parent.parent
with tempfile.TemporaryDirectory(prefix='ch32-pd-reset-') as directory:
    build = Path(directory)
    for header in (root / 'include').glob('*.h'):
        shutil.copy(header, build / header.name)
    shutil.copy(root / 'config.h', build / 'config.h')
    # Exercise the library without CDC; production is also built with CDC enabled.
    header = (root / 'usbpd_sink.h').read_text().replace('#define PD_CDC_LOG 1', '#define PD_CDC_LOG 0')
    (build / 'usbpd_sink.h').write_text(header)
    source = (root / 'usbpd_sink.c').read_text().replace('__attribute__((interrupt))', '')
    # A plain RAM register cannot reproduce write-one-to-clear behavior.
    def status_write(match):
        value = match[2]
        if match[1] == '|=':
            value = f'USBPD->STATUS | ({value})'
        return f'PD_test_status_write({value});'
    source = re.sub(r'USBPD->STATUS\s*(\|=|=)\s*([^;]+);', status_write, source)
    # PA_CC_AI is a read-only comparator result, not writable RAM.
    for port in (1, 2):
        source = source.replace(f'USBPD->PORT_CC{port} & USBPD_PA_CC_AI', f'PD_test_cc_voltage({port})')
    (build / 'usbpd_sink.c').write_text(source)
    (build / 'system.h').write_text('''#pragma once
#include "ch32x035.h"
#define SYS_USE_VECTORS 1
#undef USBPD
#undef RCC
#undef AFIO
#undef GPIOB
#undef STK
extern USBPD_TypeDef testUSBPD;
extern RCC_TypeDef testRCC;
extern AFIO_TypeDef testAFIO;
extern GPIO_TypeDef testGPIO;
extern SysTick_Type testSTK;
extern uint8_t testPDIRQ;
#define USBPD (&testUSBPD)
#define RCC (&testRCC)
#define AFIO (&testAFIO)
#define GPIOB (&testGPIO)
#define STK (&testSTK)
#define DLY_MS_TIME 48000
void PD_test_status_write(uint8_t mask);
void PD_test_enableIRQ(void);
uint8_t PD_test_cc_voltage(uint8_t port);
static inline void DLY_ms(uint32_t n) { testSTK.CNTL += n * DLY_MS_TIME; }
static inline void DLY_us(uint32_t n) { testSTK.CNTL += n * 48; }
static inline void NVIC_SetPriority(IRQn_Type irq, uint8_t priority) { (void)irq; (void)priority; }
static inline uint8_t NVIC_GetStatusIRQ(IRQn_Type irq) { (void)irq; return testPDIRQ; }
static inline void NVIC_DisableIRQ(IRQn_Type irq) { (void)irq; testPDIRQ = 0; }
static inline void NVIC_EnableIRQ(IRQn_Type irq) { (void)irq; PD_test_enableIRQ(); }
''')
    executable = build / 'test-pd-reset'
    subprocess.run(['cc', '-std=gnu11', '-O2', '-Wall', '-Wextra',
                    '-Wno-pointer-to-int-cast', '-DF_CPU=48000000', '-I', str(build),
                    str(root / 'test' / 'test_pd_reset_native.c'), '-o', str(executable)], check=True)
    subprocess.run([str(executable)], check=True)
