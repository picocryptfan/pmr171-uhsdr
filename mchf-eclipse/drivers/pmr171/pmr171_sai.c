/*  PMR-171 SAI set-up (-DPMR171_BOARD), in place of UHSDR's OVI40 two-codec set-up.
 *
 *  As the stock firmware runs it (docs/hardware-reference.md, Audio and IQ stream):
 *  one stereo stream on SAI2, 48 kHz from PLL2P (12.288 MHz), I2S standard, two slots.
 *  - Block A: master transmitter, MCLK, SCK, SD and FS on PI4-PI7 (AF10), DMA2 stream 6.
 *  - Block B: slave receiver, synchronous to block A, SD on PA0 (AF10), DMA2 stream 2.
 *  Both start 16-bit (halfword DMA) and are switched to 32-bit (word DMA) before the
 *  stream starts.  SAI1 is never set up (nor is it by the stock), and no codec is
 *  written over a bus: the codec is set by its pins.
 *
 *  tools/saicheck runs this file with the fork's HAL on the host and compares the
 *  SAI registers, DMA set-up and pins with the stock's. */
#include "pmr171_sai.h"
#include "pmr171_full_pins.h"

extern DMA_HandleTypeDef hdma_sai2_a;
extern DMA_HandleTypeDef hdma_sai2_b;

static uint32_t pmr171_sai2_clients;

static void Pmr171Sai_Block(SAI_HandleTypeDef* hsai, SAI_Block_TypeDef* block, uint32_t mode, uint32_t synchro)
{
    hsai->Instance = block;
    hsai->Init.AudioMode = mode;
    hsai->Init.Synchro = synchro;
    hsai->Init.OutputDrive = SAI_OUTPUTDRIVE_DISABLE;
    if (mode == SAI_MODEMASTER_TX)
    {
        hsai->Init.NoDivider = SAI_MASTERDIVIDER_ENABLE;
        hsai->Init.AudioFrequency = SAI_AUDIO_FREQUENCY_48K;
    }
    hsai->Init.FIFOThreshold = SAI_FIFOTHRESHOLD_EMPTY;
    hsai->Init.SynchroExt = SAI_SYNCEXT_DISABLE;
    hsai->Init.MonoStereoMode = SAI_STEREOMODE;
    hsai->Init.CompandingMode = SAI_NOCOMPANDING;
    hsai->Init.TriState = SAI_OUTPUT_NOTRELEASED;
    if (HAL_SAI_InitProtocol(hsai, SAI_I2S_STANDARD, SAI_PROTOCOL_DATASIZE_16BIT, 2) != HAL_OK)
    {
        _Error_Handler(__FILE__, __LINE__);
    }
}

void Pmr171Sai_Init(void)
{
    Pmr171Sai_Block(&hsai_BlockA2, SAI2_Block_A, SAI_MODEMASTER_TX, SAI_ASYNCHRONOUS);
    Pmr171Sai_Block(&hsai_BlockB2, SAI2_Block_B, SAI_MODESLAVE_RX, SAI_SYNCHRONOUS);
}

static void Pmr171Sai_Dma(SAI_HandleTypeDef* hsai, DMA_HandleTypeDef* hdma, DMA_Stream_TypeDef* stream,
        uint32_t request, uint32_t direction)
{
    hdma->Instance = stream;
    hdma->Init.Request = request;
    hdma->Init.Direction = direction;
    hdma->Init.PeriphInc = DMA_PINC_DISABLE;
    hdma->Init.MemInc = DMA_MINC_ENABLE;
    hdma->Init.PeriphDataAlignment = DMA_PDATAALIGN_HALFWORD;
    hdma->Init.MemDataAlignment = DMA_MDATAALIGN_HALFWORD;
    hdma->Init.Mode = DMA_CIRCULAR;
    hdma->Init.Priority = DMA_PRIORITY_LOW;
    hdma->Init.FIFOMode = DMA_FIFOMODE_ENABLE;
    hdma->Init.FIFOThreshold = DMA_FIFO_THRESHOLD_FULL;
    hdma->Init.MemBurst = DMA_MBURST_SINGLE;
    hdma->Init.PeriphBurst = DMA_PBURST_SINGLE;
    if (HAL_DMA_Init(hdma) != HAL_OK)
    {
        _Error_Handler(__FILE__, __LINE__);
    }
    // one stream per block, as the HAL wants both pointers set
    __HAL_LINKDMA(hsai, hdmarx, *hdma);
    __HAL_LINKDMA(hsai, hdmatx, *hdma);
}

// The only place the SAI pins are set up (tools/check-pmr171-pins.py holds that).
__attribute__((noinline)) void Pmr171Sai_MspInit(SAI_HandleTypeDef* hsai)
{
    GPIO_InitTypeDef gpio = { 0 };

    if (hsai->Instance != SAI2_Block_A && hsai->Instance != SAI2_Block_B)
    {
        return;
    }
    if (pmr171_sai2_clients++ == 0)
    {
        __HAL_RCC_SAI2_CLK_ENABLE();
    }
    gpio.Mode = GPIO_MODE_AF_PP;
    gpio.Pull = GPIO_NOPULL;
    gpio.Speed = GPIO_SPEED_FREQ_LOW;
    gpio.Alternate = GPIO_AF10_SAI2;

    if (hsai->Instance == SAI2_Block_A)
    {
        __HAL_RCC_GPIOI_CLK_ENABLE();
        gpio.Pin = PMR171_FULL_SAI2_MCLK_A_PIN | PMR171_FULL_SAI2_SCK_A_PIN | PMR171_FULL_SAI2_SD_A_PIN
                | PMR171_FULL_SAI2_FS_A_PIN;
        HAL_GPIO_Init(PMR171_FULL_SAI2_MCLK_A_PORT, &gpio);
        Pmr171Sai_Dma(hsai, &hdma_sai2_a, DMA2_Stream6, DMA_REQUEST_SAI2_A, DMA_MEMORY_TO_PERIPH);
    }
    else
    {
        __HAL_RCC_GPIOA_CLK_ENABLE();
        gpio.Pin = PMR171_FULL_SAI2_SD_B_PIN;
        HAL_GPIO_Init(PMR171_FULL_SAI2_SD_B_PORT, &gpio);
        Pmr171Sai_Dma(hsai, &hdma_sai2_b, DMA2_Stream2, DMA_REQUEST_SAI2_B, DMA_PERIPH_TO_MEMORY);
    }
}

static void Pmr171Sai_32Bits(SAI_HandleTypeDef* hsai)
{
    hsai->hdmarx->Init.PeriphDataAlignment = DMA_PDATAALIGN_WORD;
    hsai->hdmarx->Init.MemDataAlignment = DMA_MDATAALIGN_WORD;
    HAL_DMA_Init(hsai->hdmarx);
    HAL_SAI_InitProtocol(hsai, SAI_I2S_STANDARD, SAI_PROTOCOL_DATASIZE_32BIT, 2);
}

void Pmr171Sai_Set32Bits(void)
{
    Pmr171Sai_32Bits(&hsai_BlockA2);
    Pmr171Sai_32Bits(&hsai_BlockB2);
}
