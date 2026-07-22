
#include <zephyr/kernel.h>
#include <zephyr/drivers/gpio.h>
#include <zephyr/logging/log.h>
#include <zephyr/device.h>
#include <zephyr/drivers/spi.h>
#include "llcc68_driver.h"
#include <zephyr/shell/shell.h>
#include <zephyr/version.h>
#include <ctype.h>
#include <stdlib.h>
#include <zephyr/drivers/uart.h>
#include "radio_driver.h"
#include <zephyr/usb/usb_device.h>
#include <zephyr/usb/usbd.h>
#include <zephyr/drivers/sensor.h>
#include <hal/nrf_ficr.h>
#include <stdio.h>

LOG_MODULE_REGISTER(main, LOG_LEVEL_DBG);

#define LED_PIN 17
#define DEV_ID 07

#define INA219_NODE DT_NODELABEL(ina219)


void print_device_id(void)
{
    uint32_t id0 = NRF_FICR->DEVICEID[0];
    uint32_t id1 = NRF_FICR->DEVICEID[1];
 
    printf("Device ID: %08X%08X\n", id1, id0);
}

 void retx() {
        if ((data[0] & 0x0F) == (us[0] & 0x0F))
        {
          LOG_INF("duplicate data received, skipping transmission");
        }
        else
        {
            strcpy(us, data);

            LOG_INF("New data received, transmitting...");

            /* ================= TX LED ================= */

            for (int i = 0; i < 3; i++) {
                gpio_pin_toggle(gpio0, LED_PIN);
                k_msleep(800);
            }

            k_sleep(K_SECONDS(5));

            sendData(data);

            LOG_INF("Data transmitted: %s", data);
        }
    }


void ch_hlth () {
    
}

int main(void)
{
    float bat_v ;
    usb_enable(NULL);

    /* ================= GPIO ================= */

    gpio0 = DEVICE_DT_GET(DT_NODELABEL(gpio0));

    if (!device_is_ready(gpio0)) {
        LOG_ERR("GPIO device not ready");
        return 0;
    }

    gpio_pin_configure(gpio0, LED_PIN, GPIO_OUTPUT);

    /* ================= INA219 ================= */

   

    /* ================= Console ================= */

    dev = DEVICE_DT_GET(DT_CHOSEN(zephyr_console));

    if (!device_is_ready(dev)) {
        return 0;
    }

    k_sleep(K_SECONDS(2));

    char *data;
    char us[256] = {0};

    print_device_id();

    ConfigureLora();

    while (true)
    {
        LOG_INF("Waiting to receive data...");

        /* ================= RX LED ================= */

        for (int i = 0; i < 5; i++) {
            gpio_pin_toggle(gpio0, LED_PIN);
            k_msleep(200);
        }

        /* ================= RECEIVE ================= */

        data = receiveData();

        LOG_INF("Data received: %s", data);

        /* ===================================================== */
        /* ================= BATTERY MONITOR =================== */
        /* ===================================================== */
        char[64] bat_wrn ;
        
        if (bat_v < 5.00) {
            sprintf(bat_wrn,"%d,battery_critical",DEV_ID);
            sendData (bat_wrn);
        }
            
       

        /* ===================================================== */
        switch (data[0] & 0xF0) {
            case 0xA0 :
                retx();
                break;
            case 0xB0 :
                ch_hlth();
                break;

        }
       
    }


    return 0;
}
