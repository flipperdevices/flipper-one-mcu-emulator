/* m33mu -- an ARMv8-M Emulator
 *
 * SPDX-License-Identifier: AGPL-3.0-or-later
 */
#ifndef M33MU_CPU_RP2350_BOARD_H
#define M33MU_CPU_RP2350_BOARD_H

#include "m33mu/types.h"
#include "rp2350/rp2350_i2c_dev.h"

/*
 * The Flipper One board the models sit on: which MCU line, bus, address and
 * expander pin each part uses, and the resistors on them.  Net names follow
 * the Control A.4 and Main A.4 schematics; the models' M33MU_* variables
 * still override what they take from here.
 */

/* MCU lines (GPIOn) */
enum {
    BOARD_GPIO_DISPLAY_TE = 5,
    BOARD_GPIO_DISPLAY_BACKLIGHT_PWM = 6,
    BOARD_GPIO_HAPTIC_EN = 7,
    BOARD_GPIO_TOUCHPAD_RDY = 9,
    BOARD_GPIO_LED_RED = 10,
    BOARD_GPIO_LED_POWER_EN = 11,
    BOARD_GPIO_DISPLAY_BACKLIGHT_EN = 13,
    BOARD_GPIO_DISPLAY_CS = 17,
    BOARD_GPIO_LED_GREEN = 24,
    BOARD_GPIO_CPU_SPI_CS = 25,
    BOARD_GPIO_CPU_SPI_SCK = 26,
    BOARD_GPIO_CPU_SPI_ACTIVE = 27,
    BOARD_GPIO_CPU_SPI_MOSI = 28,
    BOARD_GPIO_GROUP1_LED_DIN = 29,
    BOARD_GPIO_GROUP2_LED_DIN = 30,
    BOARD_GPIO_GROUP3_LED_DIN = 31,
    BOARD_GPIO_AUDIO_HEADSET_INT = 34,
    BOARD_GPIO_LED_BLUE = 35,
    BOARD_GPIO_MAIN_BOARD_RESET = 38,
    BOARD_GPIO_MAIN_EXPANDER_INTN = 39,
    BOARD_GPIO_CPU_INTN = 42,
    BOARD_GPIO_KEY_LED_EXPANDER_RSTN = 43,
    BOARD_GPIO_HP_DETECT = 45,
    BOARD_GPIO_KEY_LED_EXPANDER_INTN = 46
};

/* I2C parts: the bus each sits on and its 7-bit address */
#define BOARD_BUS_CONTROL MM_RP2350_I2C_BUS0 /* I2C control, GPIO20/21 */
#define BOARD_BUS_MAIN MM_RP2350_I2C_PIO     /* I2C main, GPIO22/23, a PIO bus */
#define BOARD_ADDR_KEY_LED_EXPANDER 0x20u    /* Control, PCAL6416A U8 */
#define BOARD_ADDR_HAPTIC 0x5au              /* Control, DRV2605L */
#define BOARD_ADDR_TOUCHPAD 0x56u            /* Control, IQS7211E */
#define BOARD_ADDR_MAIN_EXPANDER 0x20u       /* Main, PCAL6416A U31 */
#define BOARD_ADDR_TYPEC 0x22u               /* Main, FUSB302B */
#define BOARD_ADDR_UP_PORTS_MUX 0x47u        /* Main, HD3SS3220 */
#define BOARD_ADDR_CHARGER 0x6bu             /* Main, BQ25798 */
#define BOARD_ADDR_GAUGE 0x55u               /* Main, BQ28Z620 */
#define BOARD_ADDR_POWER_MONITOR 0x45u       /* Main, INA219 */
#define BOARD_ADDRS_RAIL_MONITORS "0x40,0x41,0x43,0x44,0x46" /* Main, INA4230s */

/* the expanders */
enum mm_rp2350_expander { BOARD_EXP_KEY_LED, BOARD_EXP_MAIN, BOARD_EXP_COUNT };

/* Key/LED Expander pins (bit 8 + n = P1_n) */
enum {
    BOARD_KEY_LED_GROUP3_LED_PWR = 13, /* P1_5 */
    BOARD_KEY_LED_GROUP2_LED_PWR = 14, /* P1_6 */
    BOARD_KEY_LED_GROUP1_LED_PWR = 15  /* P1_7 */
};

/* Main Expander pins (bit 8 + n = P1_n) */
enum {
    BOARD_MAIN_GPIO_5V0_FLTN = 0,
    BOARD_MAIN_GPIO_3V3_FLTN = 1,
    BOARD_MAIN_BQ25798_INTN = 2,
    BOARD_MAIN_FUSB302_INTN = 3,
    BOARD_MAIN_MUX_INT_N = 4,
    BOARD_MAIN_TYPE_C_UP_SWITCH_PG = 5,
    BOARD_MAIN_TYPE_A_UP_SW_PG = 6,
    BOARD_MAIN_MUX_EN = 7,
    BOARD_MAIN_USB2_0_SEL = 8,
    BOARD_MAIN_HUB_PWR_EN = 9,
    BOARD_MAIN_TYPE_A_UP_SW_EN = 10,
    BOARD_MAIN_VCC5V0_DEVICE_S0_EN = 11,
    BOARD_MAIN_VCC5V0_SYS_S5_EN = 12,
    BOARD_MAIN_GPIO_5V0_EN = 13,
    BOARD_MAIN_GPIO_3V3_EN = 14,
    BOARD_MAIN_MASKROM = 15
};

#define BOARD_BIT(pin) ((mm_u16)(1u << (pin)))

struct mm_rp2350_board_expander {
    const char *name;
    mm_u32 bus;
    mm_u8 addr;
    int int_gpio;
    int reset_gpio;
    /* what a pin nothing drives reads, from the board's resistors */
    mm_u16 idle_high;
};
const struct mm_rp2350_board_expander *mm_rp2350_board_expander(enum mm_rp2350_expander e);

/* A resistor on an MCU line: up or down, and how strong. */
struct mm_rp2350_board_pull {
    int gpio;
    mm_bool up;
    mm_u32 ohms;
};
const struct mm_rp2350_board_pull *mm_rp2350_board_pulls(mm_u32 *count);

#endif /* M33MU_CPU_RP2350_BOARD_H */
