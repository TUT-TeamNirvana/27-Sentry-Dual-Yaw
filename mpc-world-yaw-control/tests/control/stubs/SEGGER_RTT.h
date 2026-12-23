#ifndef MOCK_SEGGER_RTT_H
#define MOCK_SEGGER_RTT_H
#define SEGGER_RTT_MODE_NO_BLOCK_SKIP 0
int SEGGER_RTT_ConfigUpBuffer(unsigned, const char *, void *, unsigned, unsigned);
unsigned SEGGER_RTT_Write(unsigned, const void *, unsigned);
int SEGGER_RTT_printf(unsigned, const char *, ...);
#endif
