#include <zephyr/kernel.h>
#include <zephyr/device.h>
#include <zephyr/logging/log.h>
#include <zephyr/usb/usb_device.h>

#include "radio_driver.h"

LOG_MODULE_REGISTER(main, LOG_LEVEL_DBG);

int main(void)
{
    const struct device *dev;

    /* USB Console */
    dev = DEVICE_DT_GET(DT_CHOSEN(zephyr_console));

    if (!device_is_ready(dev))
    {
        LOG_ERR("Console device not ready");
        return -1;
    }

    if (usb_enable(NULL))
    {
        LOG_ERR("USB initialization failed");
        return -1;
    }

    /* Wait for USB enumeration */
    k_sleep(K_SECONDS(2));

    LOG_INF("==================================");
    LOG_INF("      LLCC68 RECEIVER START");
    LOG_INF("==================================");

    if (ConfigureLora() != 0)
    {
        LOG_ERR("LoRa initialization failed");
        return -1;
    }

    LOG_INF("LoRa Initialized");

    while (1)
    {
        const char *msg;

        LOG_INF("Waiting for packets...");

        msg = receiveData();

        if (msg != NULL)
        {
            LOG_INF("--------------------------------");
            LOG_INF("Packet Received");
            LOG_INF("%s", msg);
            LOG_INF("--------------------------------");
        }

        k_msleep(100);
    }

    return 0;
}