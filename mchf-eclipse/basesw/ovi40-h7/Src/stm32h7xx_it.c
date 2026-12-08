/**
  ******************************************************************************
  * @file    stm32h7xx_it.c
  * @brief   Interrupt Service Routines.
  ******************************************************************************
  *
  * COPYRIGHT(c) 2018 STMicroelectronics
  *
  * Redistribution and use in source and binary forms, with or without modification,
  * are permitted provided that the following conditions are met:
  *   1. Redistributions of source code must retain the above copyright notice,
  *      this list of conditions and the following disclaimer.
  *   2. Redistributions in binary form must reproduce the above copyright notice,
  *      this list of conditions and the following disclaimer in the documentation
  *      and/or other materials provided with the distribution.
  *   3. Neither the name of STMicroelectronics nor the names of its contributors
  *      may be used to endorse or promote products derived from this software
  *      without specific prior written permission.
  *
  * THIS SOFTWARE IS PROVIDED BY THE COPYRIGHT HOLDERS AND CONTRIBUTORS "AS IS"
  * AND ANY EXPRESS OR IMPLIED WARRANTIES, INCLUDING, BUT NOT LIMITED TO, THE
  * IMPLIED WARRANTIES OF MERCHANTABILITY AND FITNESS FOR A PARTICULAR PURPOSE ARE
  * DISCLAIMED. IN NO EVENT SHALL THE COPYRIGHT HOLDER OR CONTRIBUTORS BE LIABLE
  * FOR ANY DIRECT, INDIRECT, INCIDENTAL, SPECIAL, EXEMPLARY, OR CONSEQUENTIAL
  * DAMAGES (INCLUDING, BUT NOT LIMITED TO, PROCUREMENT OF SUBSTITUTE GOODS OR
  * SERVICES; LOSS OF USE, DATA, OR PROFITS; OR BUSINESS INTERRUPTION) HOWEVER
  * CAUSED AND ON ANY THEORY OF LIABILITY, WHETHER IN CONTRACT, STRICT LIABILITY,
  * OR TORT (INCLUDING NEGLIGENCE OR OTHERWISE) ARISING IN ANY WAY OUT OF THE USE
  * OF THIS SOFTWARE, EVEN IF ADVISED OF THE POSSIBILITY OF SUCH DAMAGE.
  *
  ******************************************************************************
  */
/* Includes ------------------------------------------------------------------*/
#include "stm32h7xx_hal.h"
#include "stm32h7xx.h"
#include "stm32h7xx_it.h"
#if defined(PMR171_BOARD) && !defined(BOOTLOADER_BUILD)
#include "pmr171_fault.h"   /* a fault drops TX and resets, never loops keyed */
#define PMR171_FAULT() Pmr171Fault_Reset()
/* the vectors are pmr171_fault.c's entries, which record the fault first */
#define HardFault_Handler  Pmr171Fault_HardFaultC
#define MemManage_Handler  Pmr171Fault_MemManageC
#define UsageFault_Handler Pmr171Fault_UsageFaultC
#define NMI_Handler        Pmr171Fault_NmiC
#else
#define PMR171_FAULT() do { } while (0)
#endif

/* USER CODE BEGIN 0 */

/* USER CODE END 0 */

/* External variables --------------------------------------------------------*/
extern PCD_HandleTypeDef hpcd_USB_OTG_FS;
extern HCD_HandleTypeDef hhcd_USB_OTG_HS;
extern DMA_HandleTypeDef hdma_sai1_a;
extern DMA_HandleTypeDef hdma_sai1_b;
extern DMA_HandleTypeDef hdma_sai2_a;
extern DMA_HandleTypeDef hdma_sai2_b;
extern DMA_HandleTypeDef hdma_spi2_tx;
extern SPI_HandleTypeDef hspi2;

/******************************************************************************/
/*            Cortex Processor Interruption and Exception Handlers         */ 
/******************************************************************************/

/**
* @brief This function handles Non maskable interrupt.
*/
void NMI_Handler(void)
{
  /* USER CODE BEGIN NonMaskableInt_IRQn 0 */

  /* USER CODE END NonMaskableInt_IRQn 0 */
  /* USER CODE BEGIN NonMaskableInt_IRQn 1 */

  /* USER CODE END NonMaskableInt_IRQn 1 */
}

/**
* @brief This function handles Hard fault interrupt.
*/
void HardFault_Handler(void)
{
  /* USER CODE BEGIN HardFault_IRQn 0 */
  PMR171_FAULT();

  /* USER CODE END HardFault_IRQn 0 */
  while (1)
  {
    /* USER CODE BEGIN W1_HardFault_IRQn 0 */
    /* USER CODE END W1_HardFault_IRQn 0 */
  }
  /* USER CODE BEGIN HardFault_IRQn 1 */

  /* USER CODE END HardFault_IRQn 1 */
}

/**
* @brief This function handles Memory management fault.
*/
void MemManage_Handler(void)
{
  /* USER CODE BEGIN MemoryManagement_IRQn 0 */
  PMR171_FAULT();

  /* USER CODE END MemoryManagement_IRQn 0 */
  while (1)
  {
    /* USER CODE BEGIN W1_MemoryManagement_IRQn 0 */
    /* USER CODE END W1_MemoryManagement_IRQn 0 */
  }
  /* USER CODE BEGIN MemoryManagement_IRQn 1 */

  /* USER CODE END MemoryManagement_IRQn 1 */
}

/**
* @brief This function handles Undefined instruction or illegal state.
*/
void UsageFault_Handler(void)
{
  /* USER CODE BEGIN UsageFault_IRQn 0 */
  PMR171_FAULT();

  /* USER CODE END UsageFault_IRQn 0 */
  while (1)
  {
    /* USER CODE BEGIN W1_UsageFault_IRQn 0 */
    /* USER CODE END W1_UsageFault_IRQn 0 */
  }
  /* USER CODE BEGIN UsageFault_IRQn 1 */

  /* USER CODE END UsageFault_IRQn 1 */
}

/**
* @brief This function handles System service call via SWI instruction.
*/
void SVC_Handler(void)
{
  /* USER CODE BEGIN SVCall_IRQn 0 */

  /* USER CODE END SVCall_IRQn 0 */
  /* USER CODE BEGIN SVCall_IRQn 1 */

  /* USER CODE END SVCall_IRQn 1 */
}

/**
* @brief This function handles Debug monitor.
*/
void DebugMon_Handler(void)
{
  /* USER CODE BEGIN DebugMonitor_IRQn 0 */

  /* USER CODE END DebugMonitor_IRQn 0 */
  /* USER CODE BEGIN DebugMonitor_IRQn 1 */

  /* USER CODE END DebugMonitor_IRQn 1 */
}
#ifndef BOOTLOADER_BUILD
/**
* @brief This function handles Pendable request for system service.
*/
extern void UiDriver_TaskHandler_HighPrioTasks();

void PendSV_Handler(void)
{
  /* USER CODE BEGIN PendSV_IRQn 0 */
    UiDriver_TaskHandler_HighPrioTasks();
  /* USER CODE END PendSV_IRQn 0 */
  /* USER CODE BEGIN PendSV_IRQn 1 */

  /* USER CODE END PendSV_IRQn 1 */
}
#endif

/**
* @brief This function handles System tick timer.
*/
#ifdef PMR171_BOARD
volatile uint64_t pmr171_ms64;  // ms since boot, past HAL_GetTick's 49.7-day wrap: the crypt and hop glue's one tick
void Pmr171Keys_EncoderEdge(void);
void Pmr171Hop_Tick1ms(void);
#endif
void SysTick_Handler(void)
{
  /* USER CODE BEGIN SysTick_IRQn 0 */

  /* USER CODE END SysTick_IRQn 0 */
  HAL_IncTick();
  HAL_SYSTICK_IRQHandler();
  /* USER CODE BEGIN SysTick_IRQn 1 */
#ifdef PMR171_BOARD
  pmr171_ms64++;              // read whole with IRQs off: Pmr171Crypt_TickUs
  Pmr171Keys_EncoderEdge();   // the main encoder's 1 kHz poll (drivers/pmr171/pmr171_keys_glue.c)
#ifdef PMR171_CAT
  Pmr171Hop_Tick1ms();        // receive hopping's dwell edges; returns at once while Hop is off
#endif
#endif

  /* USER CODE END SysTick_IRQn 1 */
}

/******************************************************************************/
/* STM32H7xx Peripheral Interrupt Handlers                                    */
/* Add here the Interrupt Handlers for the used peripherals.                  */
/* For the available peripheral interrupt handler names,                      */
/* please refer to the startup file (startup_stm32h7xx.s).                    */
/******************************************************************************/

/**
* @brief This function handles EXTI line0 interrupt.
*/
void EXTI0_IRQHandler(void)
{
  /* USER CODE BEGIN EXTI0_IRQn 0 */

  /* USER CODE END EXTI0_IRQn 0 */
  HAL_GPIO_EXTI_IRQHandler(GPIO_PIN_0);
  /* USER CODE BEGIN EXTI0_IRQn 1 */

  /* USER CODE END EXTI0_IRQn 1 */
}

/**
* @brief This function handles EXTI line1 interrupt.
*/
void EXTI1_IRQHandler(void)
{
  /* USER CODE BEGIN EXTI1_IRQn 0 */

  /* USER CODE END EXTI1_IRQn 0 */
  HAL_GPIO_EXTI_IRQHandler(GPIO_PIN_1);
  /* USER CODE BEGIN EXTI1_IRQn 1 */

  /* USER CODE END EXTI1_IRQn 1 */
}

#ifdef PMR171_BOARD
#include "pmr171_pttpin_glue.h"
/* The PTT and key lines (firmware/pttpin's table): each acts only on a pending line */
void EXTI2_IRQHandler(void)     { Pmr171PttPin_Irq(2, 2); }
void EXTI9_5_IRQHandler(void)   { Pmr171PttPin_Irq(5, 9); }
void EXTI15_10_IRQHandler(void) { Pmr171PttPin_Irq(10, 15); }
#endif

/**
* @brief This function handles DMA1 stream4 global interrupt.
*/
void DMA1_Stream4_IRQHandler(void)
{
  /* USER CODE BEGIN DMA1_Stream4_IRQn 0 */

  /* USER CODE END DMA1_Stream4_IRQn 0 */
  HAL_DMA_IRQHandler(&hdma_spi2_tx);
  /* USER CODE BEGIN DMA1_Stream4_IRQn 1 */

  /* USER CODE END DMA1_Stream4_IRQn 1 */
}

/**
* @brief This function handles SPI2 global interrupt.
*/
void SPI2_IRQHandler(void)
{
  /* USER CODE BEGIN SPI2_IRQn 0 */

  /* USER CODE END SPI2_IRQn 0 */
  HAL_SPI_IRQHandler(&hspi2);
  /* USER CODE BEGIN SPI2_IRQn 1 */

  /* USER CODE END SPI2_IRQn 1 */
}

/**
* @brief This function handles DMA2 stream0 global interrupt.
*/
void DMA2_Stream0_IRQHandler(void)
{
  /* USER CODE BEGIN DMA2_Stream0_IRQn 0 */

  /* USER CODE END DMA2_Stream0_IRQn 0 */
  HAL_DMA_IRQHandler(&hdma_sai1_b);
  /* USER CODE BEGIN DMA2_Stream0_IRQn 1 */

  /* USER CODE END DMA2_Stream0_IRQn 1 */
}

/**
* @brief This function handles DMA2 stream1 global interrupt.
*/
void DMA2_Stream1_IRQHandler(void)
{
  /* USER CODE BEGIN DMA2_Stream1_IRQn 0 */

  /* USER CODE END DMA2_Stream1_IRQn 0 */
  HAL_DMA_IRQHandler(&hdma_sai1_a);
  /* USER CODE BEGIN DMA2_Stream1_IRQn 1 */

  /* USER CODE END DMA2_Stream1_IRQn 1 */
}

/**
* @brief This function handles DMA2 stream2 global interrupt.
*/
void DMA2_Stream2_IRQHandler(void)
{
  /* USER CODE BEGIN DMA2_Stream2_IRQn 0 */

  /* USER CODE END DMA2_Stream2_IRQn 0 */
#ifdef PMR171_BOARD // stream 2 serves SAI2 block B here (drivers/pmr171/pmr171_sai.c)
  HAL_DMA_IRQHandler(&hdma_sai2_b);
#else
  HAL_DMA_IRQHandler(&hdma_sai2_a);
#endif
  /* USER CODE BEGIN DMA2_Stream2_IRQn 1 */

  /* USER CODE END DMA2_Stream2_IRQn 1 */
}

/**
* @brief This function handles DMA2 stream6 global interrupt.
*/
void DMA2_Stream6_IRQHandler(void)
{
  /* USER CODE BEGIN DMA2_Stream6_IRQn 0 */

  /* USER CODE END DMA2_Stream6_IRQn 0 */
#ifdef PMR171_BOARD // stream 6 serves SAI2 block A here (drivers/pmr171/pmr171_sai.c)
  HAL_DMA_IRQHandler(&hdma_sai2_a);
#else
  HAL_DMA_IRQHandler(&hdma_sai2_b);
#endif
  /* USER CODE BEGIN DMA2_Stream6_IRQn 1 */

  /* USER CODE END DMA2_Stream6_IRQn 1 */
}

/**
* @brief This function handles USB On The Go HS global interrupt.
*/
void OTG_HS_IRQHandler(void)
{
  /* USER CODE BEGIN OTG_HS_IRQn 0 */

  /* USER CODE END OTG_HS_IRQn 0 */
  HAL_HCD_IRQHandler(&hhcd_USB_OTG_HS);
  /* USER CODE BEGIN OTG_HS_IRQn 1 */

  /* USER CODE END OTG_HS_IRQn 1 */
}

/**
* @brief This function handles USB On The Go FS global interrupt.
*/
void OTG_FS_IRQHandler(void)
{
  /* USER CODE BEGIN OTG_FS_IRQn 0 */

  /* USER CODE END OTG_FS_IRQn 0 */
  HAL_PCD_IRQHandler(&hpcd_USB_OTG_FS);
  /* USER CODE BEGIN OTG_FS_IRQn 1 */

  /* USER CODE END OTG_FS_IRQn 1 */
}

/* USER CODE BEGIN 1 */

/* USER CODE END 1 */
/************************ (C) COPYRIGHT STMicroelectronics *****END OF FILE****/

#ifdef PMR171_BOARD // EXTI 4 is the PMR-171's main encoder, A on PD4 (drivers/pmr171/pmr171_keys_glue.c)
#include "pmr171_keys_glue.h"
void EXTI4_IRQHandler(void)   // left off: the encoder is polled from SysTick
{
    __HAL_GPIO_EXTI_CLEAR_IT(GPIO_PIN_4);
}
#endif

#if defined(PMR171_BOARD) && !defined(BOOTLOADER_BUILD)
#undef HardFault_Handler
#undef MemManage_Handler
#undef UsageFault_Handler
#undef NMI_Handler
/* The fault vectors: write the heartbeat's fault record (marker, CFSR, HFSR, BFAR, IPSR;
 * PC and LR unknown) with registers only, so a bad MSP still leaves it, then pass the
 * stacked frame (MSP or PSP, from EXC_RETURN bit 2) to Pmr171Fault_Record. The handlers
 * above are renamed *C and unused. Pmr171Fault_Default is startup's Default_Handler
 * (any IRQ with no handler), Pmr171Fault_BusFault a BusFault outside UHSDR's probe. */
#define PMR171_FAULT_ENTRY(name) \
    void name(void) __attribute__((naked)); \
    void name(void) \
    { \
        __asm volatile("movw r1, #0x0000\n" "movt r1, #0x2000\n" "movw r2, #0xED28\n" "movt r2, #0xE000\n" \
                       "ldr r3, [r2]\n" "str r3, [r1, #28]\n" "ldr r3, [r2, #4]\n" "str r3, [r1, #32]\n" \
                       "ldr r3, [r2, #16]\n" "str r3, [r1, #36]\n" "mrs r3, ipsr\n" "str r3, [r1, #40]\n" \
                       "mvn r3, #0\n" "str r3, [r1, #20]\n" "str r3, [r1, #24]\n" \
                       "movw r3, #0xFA17\n" "movt r3, #0xFA17\n" "str r3, [r1, #16]\n" "dsb\n" \
                       "tst lr, #4\n" "ite eq\n" "mrseq r0, msp\n" "mrsne r0, psp\n" \
                       "b Pmr171Fault_Record\n"); \
    }
PMR171_FAULT_ENTRY(HardFault_Handler)
PMR171_FAULT_ENTRY(MemManage_Handler)
PMR171_FAULT_ENTRY(UsageFault_Handler)
PMR171_FAULT_ENTRY(NMI_Handler)
PMR171_FAULT_ENTRY(Pmr171Fault_Default)
PMR171_FAULT_ENTRY(Pmr171Fault_BusFault)
#endif
