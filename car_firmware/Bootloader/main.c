#include "ota.h"
#include "communication_config.h"
#include "stm32f4xx_hal.h"
#include <string.h>

/* The loader always starts from hardware reset and keeps HSI at 16 MHz. */
#define BOOT_CLOCK_HZ 16000000u

static void gpio_mode(GPIO_TypeDef *port, unsigned pin, unsigned mode)
{
    const unsigned shift = pin * 2u;
    MODIFY_REG(port->MODER, 3u << shift, mode << shift);
}

static void pull_up(GPIO_TypeDef *port, unsigned pin)
{
    const unsigned shift = pin * 2u;
    MODIFY_REG(port->PUPDR, 3u << shift, 1u << shift);
}

static void configure_safe_outputs(void)
{
    __HAL_RCC_GPIOA_CLK_ENABLE();
    __HAL_RCC_GPIOB_CLK_ENABLE();
    /* Hold both servo signals, wheel PWM and TB6612 direction inputs low. */
    static const uint8_t pins_a[] = {2, 3, 6, 7, 8, 9};
    GPIOA->BSRR = (GPIO_PIN_2 | GPIO_PIN_3 | GPIO_PIN_6 | GPIO_PIN_7 |
                   GPIO_PIN_8 | GPIO_PIN_9) << 16u;
    GPIOB->BSRR = (GPIO_PIN_0 | GPIO_PIN_1) << 16u;
    pull_up(GPIOA, 0);
    for (size_t i = 0; i < sizeof(pins_a); ++i) {
        gpio_mode(GPIOA, pins_a[i], 1);
    }
    gpio_mode(GPIOB, 0, 1);
    gpio_mode(GPIOB, 1, 1);
}

/* TIM2 is a free-running millisecond clock. It keeps
   counting through single-bank flash stalls, without interrupt handlers. */
uint32_t HAL_GetTick(void)
{
    return TIM2->CNT;
}

static void start_timer(void)
{
    __HAL_RCC_TIM2_CLK_ENABLE();
    TIM2->PSC = BOOT_CLOCK_HZ / 1000u - 1u;
    TIM2->ARR = UINT32_MAX;
    TIM2->EGR = TIM_EGR_UG;
    TIM2->CR1 = TIM_CR1_CEN;
}

static void start_maintenance(void)
{
    /* Readback must always see the newly programmed flash. */
    __HAL_FLASH_INSTRUCTION_CACHE_DISABLE();
    __HAL_FLASH_DATA_CACHE_DISABLE();
    __HAL_FLASH_INSTRUCTION_CACHE_RESET();
    __HAL_FLASH_DATA_CACHE_RESET();

    __HAL_RCC_USART1_CLK_ENABLE();
    /* USART1 TX on PA15, RX on PA10, both AF7. */
    MODIFY_REG(GPIOA->AFR[1], (15u << 28) | (15u << 8), (7u << 28) | (7u << 8));
    pull_up(GPIOA, 10);
    pull_up(GPIOA, 15);
    gpio_mode(GPIOA, 10, 2);
    gpio_mode(GPIOA, 15, 2);
    USART1->BRR = (BOOT_CLOCK_HZ + WL1_COMMAND_UART_BAUD / 2u) / WL1_COMMAND_UART_BAUD;
    USART1->CR1 = USART_CR1_UE | USART_CR1_TE | USART_CR1_RE;
}

const uint8_t *ota_flash_view(uint32_t address, size_t length)
{
    if (address < OTA_SLOT_START || address >= OTA_SLOT_END || length > OTA_SLOT_END - address) {
        return NULL;
    }
    return (const uint8_t *)(uintptr_t)address;
}

static int unlock_flash(void)
{
    if (HAL_FLASH_Unlock() != HAL_OK) {
        return 0;
    }
    __HAL_FLASH_CLEAR_FLAG(FLASH_FLAG_EOP | FLASH_FLAG_OPERR | FLASH_FLAG_WRPERR |
                           FLASH_FLAG_PGAERR | FLASH_FLAG_PGPERR | FLASH_FLAG_PGSERR |
                           FLASH_FLAG_RDERR);
    return 1;
}

int ota_flash_erase(void)
{
    if (!unlock_flash()) {
        return 0;
    }
    /* HAL erases in ascending order. The committed header in sector 2
       disappears before any other application sector can be touched. */
    FLASH_EraseInitTypeDef request = {
        .TypeErase = FLASH_TYPEERASE_SECTORS,
        .VoltageRange = FLASH_VOLTAGE_RANGE_3,
        .Sector = FLASH_SECTOR_2,
        .NbSectors = FLASH_SECTOR_6 - FLASH_SECTOR_2 + 1u,
    };
    uint32_t failed_sector;
    const HAL_StatusTypeDef result = HAL_FLASHEx_Erase(&request, &failed_sector);
    HAL_FLASH_Lock();
    return result == HAL_OK;
}

int ota_flash_write(uint32_t address, const uint8_t *data, size_t length)
{
    if (data == NULL || length == 0 || (address & 3u) || !ota_flash_view(address, length)) {
        return 0;
    }
    if (!unlock_flash()) {
        return 0;
    }
    int success = 1;
    while (length != 0) {
        uint32_t word = UINT32_MAX;
        const size_t count = length < sizeof(word) ? length : sizeof(word);
        memcpy(&word, data, count);
        volatile const uint32_t *stored = (volatile const uint32_t *)(uintptr_t)address;
        if (*stored != word) {
            if (*stored != UINT32_MAX ||
                HAL_FLASH_Program(FLASH_TYPEPROGRAM_WORD, address, word) != HAL_OK ||
                *stored != word) {
                success = 0;
                break;
            }
        }
        address += sizeof(word);
        data += count;
        length -= count;
    }
    HAL_FLASH_Lock();
    return success;
}

static int uart_wait(uint32_t flag)
{
    const uint32_t start = HAL_GetTick();
    while (!(USART1->SR & flag)) {
        if ((uint32_t)(HAL_GetTick() - start) >= 100u) {
            return 0;
        }
    }
    return 1;
}

void ota_send(const uint8_t *data, size_t length)
{
    for (size_t i = 0; i < length; ++i) {
        if (!uart_wait(USART_SR_TXE)) {
            return;
        }
        USART1->DR = data[i];
    }
    uart_wait(USART_SR_TC); /* Deliver the final stop bit before a RUN reset. */
}

void ota_run(void)
{
    NVIC_SystemReset();
}

static __attribute__((noreturn)) void jump_to_application(void)
{
    const uint32_t *vectors = (const uint32_t *)(uintptr_t)OTA_APP_START;
    const uint32_t stack = vectors[0];
    const uint32_t reset = vectors[1];
    __disable_irq();
    __HAL_RCC_TIM2_FORCE_RESET();
    __HAL_RCC_TIM2_RELEASE_RESET();
    __HAL_RCC_TIM2_CLK_DISABLE();
    SysTick->CTRL = 0;
    SysTick->VAL = 0;
    const unsigned banks = (SCnSCB->ICTR & 0x0fu) + 1u;
    for (unsigned i = 0; i < banks; ++i) {
        NVIC->ICER[i] = UINT32_MAX;
        NVIC->ICPR[i] = UINT32_MAX;
    }
    SCB->ICSR = SCB_ICSR_PENDSTCLR_Msk | SCB_ICSR_PENDSVCLR_Msk;
    SCB->VTOR = OTA_APP_START;
    __DSB();
    __ISB();
    /* No compiler-generated stack access may follow the MSP change. */
    __asm volatile("msr msp, %0\n cpsie i\n bx %1" :: "r"(stack), "r"(reset) : "memory");
    __builtin_unreachable();
}

int main(void)
{
    configure_safe_outputs();
    start_timer();
    /* Allow the PA0 pull-up and the mechanical reset/key combination to settle. */
    while (HAL_GetTick() < 20u) { }
    if ((GPIOA->IDR & GPIO_PIN_0) && ota_app_valid()) {
        jump_to_application();
    }
    start_maintenance();
    uint32_t last_byte = HAL_GetTick();
    /* No connection window: an unbootable image or a held key allows a
       client to connect even after a slow Bluetooth module power-up. */
    for (;;) {
        const uint32_t now = HAL_GetTick();
        if ((uint32_t)(now - last_byte) >= 1000u) {
            ota_rx_timeout();
            last_byte = now;
        }
        const uint32_t status = USART1->SR;
        if (status & (USART_SR_ORE | USART_SR_FE | USART_SR_NE | USART_SR_PE)) {
            (void)USART1->DR; /* SR followed by DR clears receive errors. */
            ota_rx_timeout();
        } else if (status & USART_SR_RXNE) {
            ota_rx((uint8_t)USART1->DR);
            last_byte = HAL_GetTick();
        }
    }
}
