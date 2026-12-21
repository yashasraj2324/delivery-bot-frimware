#include "cubemx_transport.h"

#include <string.h>

#include "main.h"

#include "FreeRTOS.h"
#include "cmsis_os2.h"
#include "hdlc.h"
#include "semphr.h"
#include "task.h"

#include <rmw_microros/rmw_microros.h>

#define DMA_RX_BUF_SIZE   2048U
#define TX_DMA_TIMEOUT_MS 200U

extern UART_HandleTypeDef huart1;

static uint8_t dma_rx_buf[DMA_RX_BUF_SIZE];
static volatile uint16_t dma_rx_tail = 0U;
static volatile uint8_t rx_err_reset_pending = 0U;
static hdlc_decoder_t rx_dec;

static uint8_t tx_dma_buf[HDLC_MAX_FRAME_BYTES * 2U + 4U];
static SemaphoreHandle_t tx_sem = NULL;
static StaticSemaphore_t tx_sem_buf;

static UART_HandleTypeDef *s_uart = NULL;

static UART_HandleTypeDef *resolve_uart(struct uxrCustomTransport *transport)
{
    if ((transport != NULL) && (transport->args != NULL)) {
        return (UART_HandleTypeDef *)transport->args;
    }
    if (s_uart != NULL) {
        return s_uart;
    }
    return &huart1;
}

bool cubemx_transport_open(struct uxrCustomTransport *transport)
{
    UART_HandleTypeDef *uart = resolve_uart(transport);
    if (uart == NULL) {
        return false;
    }
    s_uart = uart;

    if (tx_sem == NULL) {
        tx_sem = xSemaphoreCreateBinaryStatic(&tx_sem_buf);
        if (tx_sem == NULL) {
            return false;
        }
        (void)xSemaphoreGive(tx_sem);
    } else {
        (void)HAL_UART_AbortTransmit(uart);
        (void)xSemaphoreTake(tx_sem, 0U);
        (void)xSemaphoreGive(tx_sem);
    }

    (void)HAL_UART_AbortReceive(uart);
    __HAL_UART_CLEAR_OREFLAG(uart);
    __HAL_UART_CLEAR_FEFLAG(uart);
    __HAL_UART_CLEAR_NEFLAG(uart);
    __HAL_UART_CLEAR_PEFLAG(uart);

    dma_rx_tail = 0U;
    rx_err_reset_pending = 0U;
    hdlc_decoder_init(&rx_dec);
    memset(dma_rx_buf, 0, sizeof(dma_rx_buf));

    if (HAL_UART_Receive_DMA(uart, dma_rx_buf, DMA_RX_BUF_SIZE) != HAL_OK) {
        return false;
    }

    return true;
}

bool cubemx_transport_close(struct uxrCustomTransport *transport)
{
    UART_HandleTypeDef *uart = resolve_uart(transport);
    if (uart == NULL) {
        return false;
    }

    if (tx_sem != NULL) {
        if (xSemaphoreTake(tx_sem, pdMS_TO_TICKS(TX_DMA_TIMEOUT_MS)) != pdTRUE) {
            (void)HAL_UART_AbortTransmit(uart);
        }
        (void)xSemaphoreGive(tx_sem);
    } else {
        (void)HAL_UART_AbortTransmit(uart);
    }

    (void)HAL_UART_AbortReceive(uart);
    dma_rx_tail = 0U;
    rx_err_reset_pending = 0U;
    hdlc_decoder_init(&rx_dec);

    return true;
}

size_t cubemx_transport_write(struct uxrCustomTransport *transport,
                              const uint8_t *buf,
                              size_t len,
                              uint8_t *err)
{
    UART_HandleTypeDef *uart = resolve_uart(transport);
    if (err != NULL) {
        *err = 0U;
    }

    if ((uart == NULL) || (buf == NULL) || (len == 0U) || (tx_sem == NULL)) {
        if (err != NULL) {
            *err = 1U;
        }
        return 0U;
    }

    if (xSemaphoreTake(tx_sem, pdMS_TO_TICKS(TX_DMA_TIMEOUT_MS)) != pdTRUE) {
        (void)HAL_UART_AbortTransmit(uart);
        (void)xSemaphoreGive(tx_sem);
        if (err != NULL) {
            *err = 1U;
        }
        return 0U;
    }

    size_t frame_len = hdlc_encode(buf, len, tx_dma_buf, sizeof(tx_dma_buf));
    if ((frame_len == 0U) || (frame_len > (size_t)UINT16_MAX)) {
        (void)xSemaphoreGive(tx_sem);
        if (err != NULL) {
            *err = 1U;
        }
        return 0U;
    }

    if (HAL_UART_Transmit_DMA(uart, tx_dma_buf, (uint16_t)frame_len) != HAL_OK) {
        (void)HAL_UART_AbortTransmit(uart);
        (void)xSemaphoreGive(tx_sem);
        if (err != NULL) {
            *err = 1U;
        }
        return 0U;
    }

    return len;
}

size_t cubemx_transport_read(struct uxrCustomTransport *transport,
                             uint8_t *buf,
                             size_t len,
                             int timeout,
                             uint8_t *err)
{
    UART_HandleTypeDef *uart = resolve_uart(transport);
    if (err != NULL) {
        *err = 0U;
    }

    if ((uart == NULL) || (uart->hdmarx == NULL) || (buf == NULL) || (len == 0U)) {
        if (err != NULL) {
            *err = 1U;
        }
        return 0U;
    }

    uint32_t start_ms = HAL_GetTick();
    uint32_t wait_ms = (timeout > 0) ? (uint32_t)timeout : 0U;
    bool had_overflow = false;

    for (;;) {
        taskENTER_CRITICAL();
        if (rx_err_reset_pending != 0U) {
            rx_err_reset_pending = 0U;
            dma_rx_tail = 0U;
            hdlc_decoder_init(&rx_dec);
        }
        taskEXIT_CRITICAL();

        uint32_t ndtr = __HAL_DMA_GET_COUNTER(uart->hdmarx);
        uint16_t head = (uint16_t)((DMA_RX_BUF_SIZE - (ndtr % DMA_RX_BUF_SIZE)) % DMA_RX_BUF_SIZE);

        while (dma_rx_tail != head) {
            uint8_t byte = dma_rx_buf[dma_rx_tail];
            dma_rx_tail = (uint16_t)((dma_rx_tail + 1U) % DMA_RX_BUF_SIZE);

            const uint8_t *payload = NULL;
            size_t payload_len = 0U;
            uint32_t prev_overflows = rx_dec.overflow_errors;

            int rc = hdlc_decoder_feed(&rx_dec, byte, &payload, &payload_len);
            if (rx_dec.overflow_errors != prev_overflows) {
                had_overflow = true;
            }

            if (rc == 1) {
                if (payload_len > len) {
                    memcpy(buf, payload, len);
                    if (err != NULL) {
                        *err = 1U;
                    }
                    return len;
                }
                memcpy(buf, payload, payload_len);
                return payload_len;
            }
        }

        if ((uint32_t)(HAL_GetTick() - start_ms) >= wait_ms) {
            break;
        }
        osDelay(1U);
    }

    if (had_overflow && (err != NULL)) {
        *err = 1U;
    }
    return 0U;
}

void HAL_UART_TxCpltCallback(UART_HandleTypeDef *huart)
{
    if ((huart != NULL) && (huart->Instance == USART1) && (tx_sem != NULL)) {
        BaseType_t xHigherPriorityTaskWoken = pdFALSE;
        (void)xSemaphoreGiveFromISR(tx_sem, &xHigherPriorityTaskWoken);
        portYIELD_FROM_ISR(xHigherPriorityTaskWoken);
    }
}

void HAL_UART_ErrorCallback(UART_HandleTypeDef *huart)
{
    if ((huart != NULL) && (huart->Instance == USART1)) {
        __HAL_UART_CLEAR_OREFLAG(huart);
        __HAL_UART_CLEAR_FEFLAG(huart);
        __HAL_UART_CLEAR_NEFLAG(huart);
        __HAL_UART_CLEAR_PEFLAG(huart);

        if (huart->RxState != HAL_UART_STATE_READY) {
            (void)HAL_UART_AbortReceive(huart);
        }
        rx_err_reset_pending = 1U;
        (void)HAL_UART_Receive_DMA(huart, dma_rx_buf, DMA_RX_BUF_SIZE);
    }
}
