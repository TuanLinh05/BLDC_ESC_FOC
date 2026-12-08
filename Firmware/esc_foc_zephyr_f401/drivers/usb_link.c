/*
 * usb_link.c — Native USB Type-C CDC ACM Virtual COM Port (PA11/PA12) for Zephyr 3.7.0.
 *
 * Zero-stutter design (v3.5):
 *   - Zephyr's CDC ACM driver dispatches usb_irq_cb() from USB_WORK_Q (thread context),
 *     allowing k_mutex protection of g_usb_tx_rb and g_rx_rb without long irq_lock() spans.
 *   - STM32 usb_dc_stm32.c invokes usb_status_cb() from OTG_FS_IRQn (priority 5 < FOC prio 0),
 *     so ring-buffer resets on disconnect/reset/suspend are deferred safely via k_work!
 */

#include "usb_link.h"

#include <errno.h>
#include <string.h>
#include <zephyr/device.h>
#include <zephyr/drivers/uart.h>
#include <zephyr/kernel.h>
#include <zephyr/sys/atomic.h>
#include <zephyr/sys/ring_buffer.h>
#include <zephyr/usb/usb_device.h>

static const struct device *const g_usb_dev = DEVICE_DT_GET(DT_NODELABEL(cdc_acm_uart0));

RING_BUF_DECLARE(g_rx_rb,     512);
RING_BUF_DECLARE(g_usb_tx_rb, 4096);
K_SEM_DEFINE(g_rx_sem, 0, 1);
K_MUTEX_DEFINE(g_tx_mutex);
K_MUTEX_DEFINE(g_rx_mutex);

static volatile bool g_usb_configured = false;
static volatile bool g_usb_rx_seen    = false;
static atomic_t      g_reset_pending  = ATOMIC_INIT(0);

static void flush_ring_buffers_thread(void)
{
    if (!atomic_cas(&g_reset_pending, 1, 0)) {
        return;
    }
    (void)k_mutex_lock(&g_tx_mutex, K_FOREVER);
    ring_buf_reset(&g_usb_tx_rb);
    (void)k_mutex_unlock(&g_tx_mutex);

    (void)k_mutex_lock(&g_rx_mutex, K_FOREVER);
    ring_buf_reset(&g_rx_rb);
    (void)k_mutex_unlock(&g_rx_mutex);
}

static void usb_reset_work_handler(struct k_work *work)
{
    ARG_UNUSED(work);
    flush_ring_buffers_thread();
}

K_WORK_DEFINE(g_usb_reset_work, usb_reset_work_handler);

static void usb_status_cb(enum usb_dc_status_code status, const uint8_t *param)
{
    ARG_UNUSED(param);

    if (status == USB_DC_CONFIGURED) {
        g_usb_configured = true;
    } else if (status == USB_DC_DISCONNECTED || status == USB_DC_RESET ||
               status == USB_DC_SUSPEND) {
        g_usb_configured = false;
        g_usb_rx_seen    = false;
        atomic_set(&g_reset_pending, 1);
        (void)k_work_submit(&g_usb_reset_work);
    }
}

static void usb_irq_cb(const struct device *dev, void *user_data)
{
    ARG_UNUSED(user_data);
    flush_ring_buffers_thread();

    while (uart_irq_update(dev) && uart_irq_is_pending(dev)) {
        if (uart_irq_rx_ready(dev)) {
            uint8_t tmp[64];
            int     bytes_read;
            while ((bytes_read = uart_fifo_read(dev, tmp, sizeof(tmp))) > 0) {
                g_usb_rx_seen = true;
                (void)k_mutex_lock(&g_rx_mutex, K_FOREVER);
                (void)ring_buf_put(&g_rx_rb, tmp, (uint32_t)bytes_read);
                (void)k_mutex_unlock(&g_rx_mutex);
                k_sem_give(&g_rx_sem);
            }
        }

        if (uart_irq_tx_ready(dev)) {
            uint8_t  tmp[64];
            uint32_t avail = 0u;
            (void)k_mutex_lock(&g_tx_mutex, K_FOREVER);
            avail = ring_buf_peek(&g_usb_tx_rb, tmp, sizeof(tmp));
            (void)k_mutex_unlock(&g_tx_mutex);

            if (avail == 0u) {
                uart_irq_tx_disable(dev);
            } else {
                int sent = uart_fifo_fill(dev, tmp, (int)avail);
                if (sent > 0) {
                    (void)k_mutex_lock(&g_tx_mutex, K_FOREVER);
                    (void)ring_buf_get(&g_usb_tx_rb, tmp, (uint32_t)sent);
                    (void)k_mutex_unlock(&g_tx_mutex);
                } else {
                    break;
                }
            }
        }
    }
}

int usb_link_init(void)
{
    if (!device_is_ready(g_usb_dev)) {
        return -ENODEV;
    }

    int rc = usb_enable(usb_status_cb);
    if (rc != 0) {
        return rc;
    }

    uart_irq_callback_set(g_usb_dev, usb_irq_cb);
    uart_irq_rx_enable(g_usb_dev);
    return 0;
}

bool usb_link_is_configured(void)
{
    return g_usb_configured;
}

bool usb_link_is_open(void)
{
    if (!g_usb_configured) {
        return false;
    }
    uint32_t dtr = 0u;
    if (uart_line_ctrl_get(g_usb_dev, UART_LINE_CTRL_DTR, &dtr) != 0) {
        return false;
    }
    return dtr != 0u;
}

uint32_t usb_link_tx_space(void)
{
    (void)k_mutex_lock(&g_tx_mutex, K_FOREVER);
    uint32_t sp = ring_buf_space_get(&g_usb_tx_rb);
    (void)k_mutex_unlock(&g_tx_mutex);
    return sp;
}

bool usb_link_write_str(const char *text)
{
    if (text == NULL) {
        return false;
    }
    size_t len = strlen(text);
    if (len == 0u) {
        return true;
    }
    if (!usb_link_is_open() && !(g_usb_configured && g_usb_rx_seen)) {
        return false;
    }
    flush_ring_buffers_thread();

    bool queued = false;
    (void)k_mutex_lock(&g_tx_mutex, K_FOREVER);
    if (ring_buf_space_get(&g_usb_tx_rb) >= (uint32_t)len) {
        (void)ring_buf_put(&g_usb_tx_rb, (const uint8_t *)text, (uint32_t)len);
        queued = true;
    }
    (void)k_mutex_unlock(&g_tx_mutex);

    if (queued) {
        /* Trigger TX work AFTER releasing g_tx_mutex -> zero lock inversion with USB_WORK_Q */
        uart_irq_tx_enable(g_usb_dev);
    }
    return queued;
}

bool usb_link_read_byte(uint8_t *out_ch)
{
    if (out_ch == NULL) {
        return false;
    }
    (void)k_mutex_lock(&g_rx_mutex, K_FOREVER);
    uint32_t got = ring_buf_get(&g_rx_rb, out_ch, 1u);
    (void)k_mutex_unlock(&g_rx_mutex);
    return got == 1u;
}

int usb_link_wait_rx(int32_t timeout_ms)
{
    k_timeout_t wait_time = (timeout_ms < 0) ? K_FOREVER : K_MSEC(timeout_ms);
    return k_sem_take(&g_rx_sem, wait_time);
}
