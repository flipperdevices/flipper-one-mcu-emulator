/* m33mu -- an ARMv8-M Emulator
 *
 * SPDX-License-Identifier: AGPL-3.0-or-later
 *
 * The Flipper One board: the expanders and the resistors on the MCU's
 * lines (Control A.4 and Main A.4 schematics).  See rp2350_board.h.
 */
#include "rp2350/rp2350_board.h"

static const struct mm_rp2350_board_expander k_expanders[BOARD_EXP_COUNT] = {
    /* P0_0..P1_4 keys, 47k up, the key to ground; P1_5..P1_7 the LED
     * groups' load switch enables, 100k down */
    {"Control", BOARD_BUS_CONTROL, BOARD_ADDR_KEY_LED_EXPANDER, BOARD_GPIO_KEY_LED_EXPANDER_INTN,
     BOARD_GPIO_KEY_LED_EXPANDER_RSTN, 0x1fffu},
    /* P0_1..P0_6 fault, interrupt and power-good lines, 47k or 200k up;
     * P0_0 a divider off the GPIO 5 V rail, taken as high (the rail is not
     * modelled); P0_7 its pull-up not fitted; P1_x enables, 47k or 100k
     * down (the firmware reads them back at start and takes high host rails
     * for a running host) */
    {"Main", BOARD_BUS_MAIN, BOARD_ADDR_MAIN_EXPANDER, BOARD_GPIO_MAIN_EXPANDER_INTN,
     BOARD_GPIO_MAIN_BOARD_RESET, 0x007fu},
};

const struct mm_rp2350_board_expander *mm_rp2350_board_expander(enum mm_rp2350_expander e)
{
    return (unsigned)e < BOARD_EXP_COUNT ? &k_expanders[e] : 0;
}

/* Through the X4/X8 interconnect where the line goes on to the Main board. */
static const struct mm_rp2350_board_pull k_pulls[] = {
    {0, MM_TRUE, 10000u},                                  /* QSPI_SS1, R24 */
    {1, MM_FALSE, 100000u},                                /* nBOOT_DISABLE, R93 */
    {BOARD_GPIO_DISPLAY_TE, MM_FALSE, 100000u},            /* R59 */
    {BOARD_GPIO_HAPTIC_EN, MM_FALSE, 100000u},             /* R82 */
    {BOARD_GPIO_TOUCHPAD_RDY, MM_TRUE, 2200u},             /* R77 */
    {BOARD_GPIO_LED_POWER_EN, MM_FALSE, 100000u},          /* R3 */
    {BOARD_GPIO_DISPLAY_BACKLIGHT_EN, MM_FALSE, 100000u},  /* R62 */
    {20, MM_TRUE, 2200u},                                  /* I2C control SDA, R19 */
    {21, MM_TRUE, 2200u},                                  /* I2C control SCL, R20 */
    {22, MM_TRUE, 4700u},                                  /* I2C main SDA, R21 */
    {23, MM_TRUE, 4700u},                                  /* I2C main SCL, R22 */
    {BOARD_GPIO_CPU_SPI_CS, MM_TRUE, 47000u},              /* R23 */
    {BOARD_GPIO_AUDIO_HEADSET_INT, MM_TRUE, 47000u},       /* R403 on Main */
    /* R86; on Main the line reaches EXPANDER_RSTn and RESET_L through
     * diodes that pass only a low, each with its own pull-up */
    {BOARD_GPIO_MAIN_BOARD_RESET, MM_TRUE, 10000u},
    {BOARD_GPIO_MAIN_EXPANDER_INTN, MM_TRUE, 47000u},      /* R16 on Main */
    {BOARD_GPIO_CPU_INTN, MM_TRUE, 47000u},                /* R9 on Main */
    {BOARD_GPIO_KEY_LED_EXPANDER_RSTN, MM_TRUE, 10000u},   /* R31 */
    {BOARD_GPIO_KEY_LED_EXPANDER_INTN, MM_TRUE, 10000u},   /* R30 */
};

const struct mm_rp2350_board_pull *mm_rp2350_board_pulls(mm_u32 *count)
{
    if (count != 0) *count = (mm_u32)(sizeof(k_pulls) / sizeof(k_pulls[0]));
    return k_pulls;
}
