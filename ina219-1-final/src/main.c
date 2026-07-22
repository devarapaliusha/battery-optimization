#include <zephyr/kernel.h>
#include <zephyr/device.h>
#include <zephyr/drivers/i2c.h>
#include <zephyr/logging/log.h>
#include <zephyr/usb/usb_device.h>
#include <stdio.h>
#include "radio_driver.h"

LOG_MODULE_REGISTER(main, LOG_LEVEL_DBG);



/* ================================================================== */
/*                       INA219 CONFIGURATION                         */
/* ================================================================== */

/*
 * Default I2C address when A0=GND, A1=GND.
 * Change if your breakout has different solder jumpers:
 *   A1 A0  Address
 *   G  G   0x40  (default)
 *   G  V   0x41
 *   G  SDA 0x42
 *   G  SCL 0x43
 *   V  G   0x44
 *   V  V   0x45
 *   V  SDA 0x46
 *   V  SCL 0x47
 *   ... etc.
 */
#define INA219_ADDR                 0x40

/* INA219 Register addresses */
#define INA219_REG_CONFIG           0x00
#define INA219_REG_SHUNT_VOLTAGE    0x01
#define INA219_REG_BUS_VOLTAGE      0x02
#define INA219_REG_POWER            0x03
#define INA219_REG_CURRENT          0x04
#define INA219_REG_CALIBRATION      0x05
#define DEVICE_HEALTH_CMD      0x03
#define DEVICE_HEALTH_REPORT   0x04

/*
 * Configuration register value 0x399F decodes as:
 *
 *   Bits  Field   Value   Meaning
 *   15    RST     0       No reset
 *   14-13 BRNG    01      32 V bus voltage full-scale
 *   12-11 PG      11      ±320 mV shunt voltage range (PGA ×1)
 *   10-7  BADC    0011    12-bit bus ADC, single sample (532 µs)
 *   6-3   SADC    0011    12-bit shunt ADC, single sample (532 µs)
 *   2-0   MODE    111     Shunt + Bus, continuous
 */
#define INA219_CONFIG_VALUE         0x399F

/*
 * Calibration for 0.1 Ω shunt resistor (standard on most breakout
 * boards including Adafruit).
 *
 *   Max expected current  = 3.2 A
 *   Current_LSB           = 3.2 A / 32768 ≈ 0.1 mA  (rounded)
 *   Calibration register  = 0.04096 / (Current_LSB × R_shunt)
 *                         = 0.04096 / (0.0001 × 0.1) = 4096
 *   Power_LSB             = 20 × Current_LSB = 2.0 mW
 *
 * If your board has a DIFFERENT shunt resistor, recalculate:
 *   Cal = trunc(0.04096 / (Current_LSB × R_shunt))
 */
#define INA219_SHUNT_OHM            0.1f
#define INA219_CAL_VALUE            4096
#define INA219_CURRENT_LSB_MA       0.1f    /* mA per LSB */
#define INA219_POWER_LSB_MW         2.0f    /* mW per LSB */

/* ================================================================== */
/*                         DATA STRUCTURE                              */
/* ================================================================== */

struct ina219_data {
    float supply_voltage_v;     /* Battery / supply voltage (V)     */
    float bus_voltage_v;        /* Voltage across the load (V)      */
    float shunt_voltage_mv;     /* Voltage across shunt resistor (mV) */
    float current_ma;           /* Load current (mA)                */
    float power_mw;             /* Load power (mW)                  */
    int   battery_percent;      /* Estimated Li-ion SOC (%)         */
};

/* ================================================================== */
/*                            GLOBALS                                  */
/* ================================================================== */

static const struct device *i2c_dev;

/* ================================================================== */
/*                     INA219 LOW-LEVEL I2C                           */
/* ================================================================== */

/**
 * Write a 16-bit value to an INA219 register.
 */
static int ina219_write_reg(uint8_t reg, uint16_t val)
{
    uint8_t buf[3];
    buf[0] = reg;
    buf[1] = (uint8_t)(val >> 8);
    buf[2] = (uint8_t)(val & 0xFF);
    return i2c_write(i2c_dev, buf, 3, INA219_ADDR);
}

/**
 * Read a 16-bit value from an INA219 register (signed).
 */
static int ina219_read_reg(uint8_t reg, int16_t *val)
{
    uint8_t buf[2];
    int ret;

    ret = i2c_write_read(i2c_dev, INA219_ADDR,
                         &reg, 1, buf, 2);
    if (ret != 0) {
        return ret;
    }

    *val = (int16_t)((buf[0] << 8) | buf[1]);
    return 0;
}

/* ================================================================== */
/*                     INA219 INIT & DETECT                           */
/* ================================================================== */

/**
 * Probe the INA219 by reading the configuration register.
 */
static bool ina219_detect(void)
{
    int16_t cfg;
    return (ina219_read_reg(INA219_REG_CONFIG, &cfg) == 0);
}

/**
 * Configure the INA219: calibration + operating mode.
 */
static int ina219_init(void)
{
    int ret;

    /* 1. Write calibration register */
    ret = ina219_write_reg(INA219_REG_CALIBRATION, INA219_CAL_VALUE);
    if (ret != 0) {
        LOG_ERR("INA219 calibration write failed: %d", ret);
        return ret;
    }

    /* 2. Write configuration register */
    ret = ina219_write_reg(INA219_REG_CONFIG, INA219_CONFIG_VALUE);
    if (ret != 0) {
        LOG_ERR("INA219 config write failed: %d", ret);
        return ret;
    }

    /* Wait for the first conversion to finish */
    k_msleep(15);

    printk("INA219 configured  (Cal=%u, Config=0x%04X, Rshunt=%.2f ohm)\n",
           INA219_CAL_VALUE, INA219_CONFIG_VALUE, (double)INA219_SHUNT_OHM);
    return 0;
}

/* ================================================================== */
/*                   BATTERY SOC ESTIMATION                            */
/* ================================================================== */

/*
 * Piecewise-linear approximation of a single Li-ion cell discharge curve.
 *
 * ⚠  The voltage is measured UNDER LOAD.  Battery internal resistance
 *    causes the terminal voltage to sag when the motor is running, so
 *    the SOC estimate will read lower than the true resting-charge level.
 *    For the most accurate reading, check SOC when the motor is OFF.
 */
static int estimate_battery_soc(float v)
{
    int soc;

    if (v >= 4.20f) return 100;
    if (v <= 3.30f) return 0;

    if (v >= 4.10f)      soc = (int)(90.0f + (v - 4.10f) * 10.0f);   /* 4.10-4.20 → 90-100 % */
    else if (v >= 4.00f) soc = (int)(80.0f + (v - 4.00f) * 10.0f);   /* 4.00-4.10 → 80-90  % */
    else if (v >= 3.90f) soc = (int)(60.0f + (v - 3.90f) * 20.0f);   /* 3.90-4.00 → 60-80  % */
    else if (v >= 3.80f) soc = (int)(40.0f + (v - 3.80f) * 20.0f);   /* 3.80-3.90 → 40-60  % */
    else if (v >= 3.70f) soc = (int)(20.0f + (v - 3.70f) * 20.0f);   /* 3.70-3.80 → 20-40  % */
    else if (v >= 3.60f) soc = (int)(10.0f + (v - 3.60f) * 10.0f);   /* 3.60-3.70 → 10-20  % */
    else if (v >= 3.50f) soc = (int)( 5.0f + (v - 3.50f) *  5.0f);   /* 3.50-3.60 →  5-10  % */
    else                 soc = (int)((v - 3.30f) * 2.5f);              /* 3.30-3.50 →  0-5   % */

    if (soc > 100) soc = 100;
    if (soc < 0)   soc = 0;

    return soc;
}


/* Device Health Report Packet
 *
 * Byte0 : Device Health Report (0x04)
 * Byte1 : Battery Percentage
 * Byte2 : Battery Voltage (integer part)
 * Byte3 : Battery Voltage (decimal *100)
 * Byte4 : Status
 *
 * Status:
 * 0 = Critical (<3.3V)
 * 1 = Low      (3.3V - 3.7V)
 * 2 = Normal   (>3.7V)
 */

static void prepare_device_health_report(struct ina219_data *d,
                                         uint8_t report[5])
{
    report[0] = DEVICE_HEALTH_REPORT;

    report[1] = (uint8_t)d->battery_percent;

    report[2] = (uint8_t)d->supply_voltage_v;

    report[3] = (uint8_t)((d->supply_voltage_v -
                          report[2]) * 100);

    if (d->supply_voltage_v < 3.3f)
    {
        report[4] = 0;
    }
    else if (d->supply_voltage_v < 3.7f)
    {
        report[4] = 1;
    }
    else
    {
        report[4] = 2;
    }
}

/* ================================================================== */
/*                    READ ALL MEASUREMENTS                            */
/* ================================================================== */

/**
 * Read shunt voltage, bus voltage, current, and power from the INA219,
 * then derive supply voltage and battery SOC.
 *
 * Circuit (high-side sensing):
 *   Battery+ ──► VIN+ ──[Rshunt]──► VIN- ──► Motor+ ──► Motor- ──► GND (Battery-)
 *
 *   V_supply = V_bus + V_shunt   (≈ battery terminal voltage)
 *   I_load   = V_shunt / R_shunt
 */
static int ina219_read_all(struct ina219_data *d)
{
    int16_t raw;
    int ret;

    /* ---- Shunt voltage (reg 0x01): signed, LSB = 10 µV = 0.01 mV ---- */
    ret = ina219_read_reg(INA219_REG_SHUNT_VOLTAGE, &raw);
    if (ret != 0) {
        LOG_ERR("Shunt voltage read failed");
        return ret;
    }
    d->shunt_voltage_mv = (float)raw * 0.01f;

    /* ---- Bus voltage (reg 0x02): bits [15:3], LSB = 4 mV ---- */
    ret = ina219_read_reg(INA219_REG_BUS_VOLTAGE, &raw);
    if (ret != 0) {
        LOG_ERR("Bus voltage read failed");
        return ret;
    }

    uint16_t raw_bus = (uint16_t)raw;

    if (raw_bus & 0x0002) {
        LOG_WRN("INA219 math overflow!");
    }

    d->bus_voltage_v = (float)(raw_bus >> 3) * 0.004f;

    /* ---- Current (reg 0x04): signed, value × Current_LSB ---- */
    ret = ina219_read_reg(INA219_REG_CURRENT, &raw);
    if (ret != 0) {
        LOG_ERR("Current read failed");
        return ret;
    }
    d->current_ma = (float)raw * INA219_CURRENT_LSB_MA;

    /* ---- Power (reg 0x03): unsigned, value × Power_LSB ---- */
    ret = ina219_read_reg(INA219_REG_POWER, &raw);
    if (ret != 0) {
        LOG_ERR("Power read failed");
        return ret;
    }
    d->power_mw = (float)((uint16_t)raw) * INA219_POWER_LSB_MW;

    /* ---- Derived values ---- */
    d->supply_voltage_v = d->bus_voltage_v
                        + (d->shunt_voltage_mv / 1000.0f);

    d->battery_percent = estimate_battery_soc(d->supply_voltage_v);

    return 0;
}

/* ================================================================== */
/*                       USB CDC ACM INIT                              */
/* ================================================================== */

static void usb_init(void)
{
    int ret = usb_enable(NULL);
    if (ret != 0) {
        LOG_ERR("USB init failed: %d", ret);
        return;
    }
    k_sleep(K_SECONDS(2));
    printk("\nUSB CDC ACM READY\n");
}

/* ================================================================== */
/*                              MAIN                                   */
/* ================================================================== */

int main(void)
{
    struct ina219_data data;
    int ret;

    /* ---- USB console ---- */
    usb_init();

    /* ---- I2C device ---- */
    i2c_dev = DEVICE_DT_GET(DT_NODELABEL(i2c0));
    if (!device_is_ready(i2c_dev)) {
        LOG_ERR("I2C0 device not ready!");
        return 0;
    }
    printk("I2C0 ready\n");

    /* ---- Detect INA219 on the bus ---- */
    if (!ina219_detect()) {
        LOG_ERR("INA219 not found at address 0x%02X!", INA219_ADDR);
        LOG_ERR("Check wiring: SDA, SCL, VCC, GND");
        return 0;
    }
    printk("INA219 detected at 0x%02X\n", INA219_ADDR);

    /* ---- Configure INA219 ---- */
    ret = ina219_init();
    if (ret != 0) {
        LOG_ERR("INA219 configuration failed!");
        return 0;
    }

    printk("\n");
    printk("==========================================\n");
    printk("   INA219 Battery Monitor Started\n");
    printk("   Battery : Li-ion (max ~4.2 V)\n");
    printk("   Load    : DC Motor (VIN+/VIN-)\n");
    printk("   Shunt   : %.2f ohm\n", (double)INA219_SHUNT_OHM);
    printk("==========================================\n\n");

    /* ---- Main loop ---- */
    while (1) {

        ret = ina219_read_all(&data);

        if (ret == 0)
        {
            printk("==========================================\n");
            printk(" Battery Voltage  : %7.3f V\n", (double)data.supply_voltage_v);
            printk(" Load Voltage     : %7.3f V\n", (double)data.bus_voltage_v);
            printk(" Shunt Voltage    : %8.3f mV\n", (double)data.shunt_voltage_mv);
            printk(" Load Current     : %8.2f mA\n", (double)data.current_ma);
            printk(" Load Power       : %8.2f mW\n", (double)data.power_mw);
            printk(" Battery Level    : %3d %%\n", data.battery_percent);

            uint8_t health_report[5];
            prepare_device_health_report(&data, health_report);

            printk("Device Health Report Packet:\n");

            for (int i = 0; i < 5; i++)
            {
                printk("0x%02X ", health_report[i]);
            }

            printk("\n");
            printk("==========================================\n\n");
        }
        else
        {
            LOG_WRN("INA219 read failed");
        }

        k_sleep(K_SECONDS(5));
    }   // <-- closes while(1)

    return 0;
}       // <-- closes main()