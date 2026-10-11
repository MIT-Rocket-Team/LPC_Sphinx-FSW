/* Host-side test of the portable core. Compiles to nothing in firmware builds.
 * Build: gcc -DICM40609_HOST_TEST -Wall -Wextra -std=c11 -I. \
 *            icm40609_host_test.c icm40609_drv.c -o /tmp/t && /tmp/t */
#ifdef ICM40609_HOST_TEST
#include "icm40609_drv.h"
#include "icm40609_regs.h"
#include <assert.h>
#include <stdio.h>

static uint8_t regs[256];

static int fake_txrx(void *c, const uint8_t *tx, uint8_t *rx, size_t len)
{
    (void)c;
    uint8_t a = tx[0] & 0x7F;
    rx[0] = 0;
    if (tx[0] & 0x80) { for (size_t i = 1; i < len; i++) rx[i] = regs[(uint8_t)(a + i - 1)]; }
    else              { regs[a] = tx[1]; rx[1] = 0; }
    return 0;
}
static void d_us(void *c, uint32_t u) { (void)c; (void)u; }
static void d_ms(void *c, uint32_t m) { (void)c; (void)m; }

int main(void)
{
    icm40609_t d; icm40609_raw_t raw; icm40609_sample_t s;
    icm40609_bus_t bus = { fake_txrx, d_us, d_ms, 0 };
    icm40609_config_t cfg = { ICM40609_ACCEL_FS_16G, ICM40609_GYRO_FS_2000DPS,
                              ICM40609_ODR_1KHZ, ICM40609_ODR_1KHZ, true };

    regs[ICM40609_REG_WHO_AM_I] = ICM40609_WHO_AM_I_VALUE;
    assert(icm40609_init(&d, &bus, &cfg) == ICM40609_OK);
    assert(regs[ICM40609_REG_PWR_MGMT0] == (ICM40609_PWR_ACCEL_LN | ICM40609_PWR_GYRO_LN));

    regs[ICM40609_REG_WHO_AM_I] = 0x00;
    assert(icm40609_init(&d, &bus, &cfg) == ICM40609_ERR_ID);
    regs[ICM40609_REG_WHO_AM_I] = ICM40609_WHO_AM_I_VALUE;
    assert(icm40609_init(&d, &bus, &cfg) == ICM40609_OK);

    /* accel Z = 2048 counts (+1 g at +-16 g); gyro X = -1640 counts (about -100 dps at 2000 dps FS) */
    regs[0x23] = 0x08; regs[0x24] = 0x00;
    regs[0x25] = 0xF9; regs[0x26] = 0x98;
    assert(icm40609_read_raw(&d, &raw) == ICM40609_OK);
    assert(raw.accel[2] == 2048 && raw.gyro[0] == -1640);
    icm40609_scale(&d, &raw, &s);
    printf("accel_z=%.3f g  gyro_x=%.2f dps\n", s.accel_g[2], s.gyro_dps[0]);
    assert(s.accel_g[2] > 0.999f && s.accel_g[2] < 1.001f);
    assert(s.gyro_dps[0] < -99.9f && s.gyro_dps[0] > -100.2f);
    puts("host tests passed");
    return 0;
}
#else
typedef int icm40609_host_test_disabled;   /* keep the TU non-empty */
#endif
