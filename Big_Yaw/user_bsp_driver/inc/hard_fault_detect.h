#ifndef HAD_FAULT_DETECT_H
#define HAD_FAULT_DETECT_H
#include "main.h"
/* ---------------------------------------------------------------------------
 * 故障现场捕获
 * 把异常压栈的 R0-R3/R12/LR/PC/xPSR 以及 CFSR/HFSR/BFAR/MMFAR 存进全局变量，
 * 出问题后在调试器变量窗口看 g_fault.pc / g_fault_cfsr 即可，不用手工算栈偏移。
 *   CFSR bit16 IACCVIOL / bit17 INVSTATE / bit24 UNALIGNED / bit25 DIVBYZERO ...
 * ------------------------------------------------------------------------- */
typedef struct
{
  uint32_t r0;
  uint32_t r1;
  uint32_t r2;
  uint32_t r3;
  uint32_t r12;
  uint32_t lr;
  uint32_t pc;      /* <== 出错的那条指令地址 */
  uint32_t psr;
} fault_frame_t;
extern void fault_capture(void);

#endif
