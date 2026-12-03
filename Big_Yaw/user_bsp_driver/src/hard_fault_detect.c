
#include "hard_fault_detect.h"
/*
Author ： 大肥鱼，Debug时进入hard_fault就直接扔给他帮你查问题就行，
出现hard_fault的原因有很多,查起来也很费劲，
想要读取代码里的问题点AI查可以快速定位（不过可能问一次花的钱挺多的，8~10块钱）
*/
volatile fault_frame_t g_fault;
volatile uint32_t g_fault_sp    = 0U;
volatile uint32_t g_fault_cfsr  = 0U;
volatile uint32_t g_fault_hfsr  = 0U;
volatile uint32_t g_fault_bfar  = 0U;
volatile uint32_t g_fault_mmfar = 0U;
volatile uint32_t g_fault_count = 0U;

void fault_capture(void)
{
  uint32_t *sp;

  /* EXC_RETURN 的 bit2 决定异常帧压在 MSP 还是 PSP 上 */
  __asm volatile ("tst   lr, #4      \n\t"
                  "ite   eq          \n\t"
                  "mrseq %0, msp     \n\t"
                  "mrsne %0, psp     \n\t"
                  : "=r" (sp));

  g_fault_sp    = (uint32_t)sp;
  g_fault.r0    = sp[0];
  g_fault.r1    = sp[1];
  g_fault.r2    = sp[2];
  g_fault.r3    = sp[3];
  g_fault.r12   = sp[4];
  g_fault.lr    = sp[5];
  g_fault.pc    = sp[6];
  g_fault.psr   = sp[7];

  g_fault_cfsr  = SCB->CFSR;
  g_fault_hfsr  = SCB->HFSR;
  g_fault_bfar  = SCB->BFAR;
  g_fault_mmfar = SCB->MMFAR;
  g_fault_count++;
}
