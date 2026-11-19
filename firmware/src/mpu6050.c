/* MPU6050 sürücüsü — bkz. include/mpu6050.h.
 *
 * Yazmaçlar (InvenSense RM-MPU-6000A-00 rev 4.2):
 *   0x19 SMPLRT_DIV   örnekleme bölücü
 *   0x1A CONFIG       dijital alçak geçiren filtre (DLPF)
 *   0x1B GYRO_CONFIG  jiroskop aralığı (bit 4:3)
 *   0x1C ACCEL_CONFIG ivmeölçer aralığı (bit 4:3)
 *   0x3B..0x48        ACCEL_X/Y/Z, TEMP, GYRO_X/Y/Z — her biri 2 bayt, büyük uç önce
 *   0x6B PWR_MGMT_1   uyku / saat kaynağı / sıfırlama
 *   0x75 WHO_AM_I
 */
#include "stm32f4xx_hal.h"
#include "mpu6050.h"

#define MPU_ADDR       (0x68U << 1) /* HAL 8 bitlik adres ister */
#define REG_SMPLRT_DIV 0x19U
#define REG_CONFIG     0x1AU
#define REG_GYRO_CFG   0x1BU
#define REG_ACCEL_CFG  0x1CU
#define REG_DATA       0x3BU
#define REG_PWR_MGMT_1 0x6BU
#define REG_WHO_AM_I   0x75U
#define I2C_TIMEOUT_MS 5U

static I2C_HandleTypeDef hi2c1;
static uint8_t who;
static mpu6050_gyro_fs_t gyro_fs;

static int write_reg(uint8_t reg, uint8_t val)
{
    return HAL_I2C_Mem_Write(&hi2c1, MPU_ADDR, reg, I2C_MEMADD_SIZE_8BIT, &val, 1, I2C_TIMEOUT_MS) == HAL_OK ? 0 : -1;
}

static int read_regs(uint8_t reg, uint8_t *buf, uint16_t n)
{
    return HAL_I2C_Mem_Read(&hi2c1, MPU_ADDR, reg, I2C_MEMADD_SIZE_8BIT, buf, n, I2C_TIMEOUT_MS) == HAL_OK ? 0 : -1;
}

/* Hat kurtarma: kart bir okumanın ortasında resetlenirse sensör SDA'yı LOW
 * tutarak yarım kalan baytı bitirmeyi bekler, hat kilitlenir ve her I2C
 * işlemi "meşgul" döner. Çözüm standart: SCL'yi elle 9 kez tıklat (sensör
 * baytını bitirip SDA'yı bırakır), sonra bir STOP koşulu üret. */
static void bus_recover(void)
{
    GPIO_InitTypeDef g = {0};

    g.Pin = GPIO_PIN_6 | GPIO_PIN_7;
    g.Mode = GPIO_MODE_OUTPUT_OD;
    g.Pull = GPIO_PULLUP;
    g.Speed = GPIO_SPEED_FREQ_HIGH;
    HAL_GPIO_WritePin(GPIOB, GPIO_PIN_6 | GPIO_PIN_7, GPIO_PIN_SET);
    HAL_GPIO_Init(GPIOB, &g);

    for (int i = 0; i < 9; i++) {
        HAL_GPIO_WritePin(GPIOB, GPIO_PIN_6, GPIO_PIN_RESET);
        for (volatile int d = 0; d < 200; d++) {
        }
        HAL_GPIO_WritePin(GPIOB, GPIO_PIN_6, GPIO_PIN_SET);
        for (volatile int d = 0; d < 200; d++) {
        }
    }
    /* STOP: SCL HIGH iken SDA LOW -> HIGH. */
    HAL_GPIO_WritePin(GPIOB, GPIO_PIN_7, GPIO_PIN_RESET);
    for (volatile int d = 0; d < 200; d++) {
    }
    HAL_GPIO_WritePin(GPIOB, GPIO_PIN_7, GPIO_PIN_SET);
}

static void i2c_setup(void)
{
    GPIO_InitTypeDef g = {0};

    __HAL_RCC_GPIOB_CLK_ENABLE();
    __HAL_RCC_I2C1_CLK_ENABLE();

    HAL_I2C_DeInit(&hi2c1);
    bus_recover();

    /* I2C hatları açık-akaçlı (open-drain): pin yalnız LOW'a çeker, HIGH'ı
     * direnç sağlar. GY-521'in kendi pull-up'ları var; iç pull-up yedek. */
    g.Pin = GPIO_PIN_6 | GPIO_PIN_7;
    g.Mode = GPIO_MODE_AF_OD;
    g.Pull = GPIO_PULLUP;
    g.Speed = GPIO_SPEED_FREQ_HIGH;
    g.Alternate = GPIO_AF4_I2C1;
    HAL_GPIO_Init(GPIOB, &g);

    /* Çevre birimini sıfırla: kilitli kalmış BUSY bayrağını temizler. */
    __HAL_RCC_I2C1_FORCE_RESET();
    __HAL_RCC_I2C1_RELEASE_RESET();

    hi2c1.Instance = I2C1;
    hi2c1.Init.ClockSpeed = 400000;
    hi2c1.Init.DutyCycle = I2C_DUTYCYCLE_2;
    hi2c1.Init.OwnAddress1 = 0;
    hi2c1.Init.AddressingMode = I2C_ADDRESSINGMODE_7BIT;
    hi2c1.Init.DualAddressMode = I2C_DUALADDRESS_DISABLE;
    hi2c1.Init.GeneralCallMode = I2C_GENERALCALL_DISABLE;
    hi2c1.Init.NoStretchMode = I2C_NOSTRETCH_DISABLE;
    HAL_I2C_Init(&hi2c1);
}

int mpu6050_init(mpu6050_gyro_fs_t fs)
{
    i2c_setup();
    who = 0;

    if (read_regs(REG_WHO_AM_I, &who, 1) != 0) {
        return -1;
    }
    if (who != 0x68U && who != 0x70U && who != 0x98U && who != 0x72U) {
        return -2;
    }

    /* Sıfırla, 100 ms bekle (veri sayfası), sonra uykudan çıkar ve saat
     * kaynağını X jiroskobunun PLL'i yap (iç RC osilatörden kararlı). */
    if (write_reg(REG_PWR_MGMT_1, 0x80U) != 0) {
        return -3;
    }
    HAL_Delay(100);
    if (write_reg(REG_PWR_MGMT_1, 0x01U) != 0
        || write_reg(REG_CONFIG, 0x03U) != 0       /* DLPF: ivme 44 Hz, jiro 42 Hz, 1 kHz */
        || write_reg(REG_SMPLRT_DIV, 0x00U) != 0   /* 1 kHz / (1 + 0) */
        || write_reg(REG_ACCEL_CFG, 0x00U) != 0) { /* ±2 g, 16384 LSB/g */
        return -3;
    }
    if (mpu6050_set_gyro_fs(fs) != 0) {
        return -3;
    }
    HAL_Delay(50); /* PLL ve filtre otursun */
    return 0;
}

uint8_t mpu6050_who_am_i(void)
{
    return who;
}

int mpu6050_set_gyro_fs(mpu6050_gyro_fs_t fs)
{
    if (write_reg(REG_GYRO_CFG, (uint8_t)((uint8_t)fs << 3)) != 0) {
        return -1;
    }
    gyro_fs = fs;
    return 0;
}

mpu6050_gyro_fs_t mpu6050_gyro_fs(void)
{
    return gyro_fs;
}

int mpu6050_read(mpu6050_raw_t *out)
{
    uint8_t b[14];

    if (read_regs(REG_DATA, b, sizeof(b)) != 0) {
        return -1;
    }
    out->accel[0] = (int16_t)((b[0] << 8) | b[1]);
    out->accel[1] = (int16_t)((b[2] << 8) | b[3]);
    out->accel[2] = (int16_t)((b[4] << 8) | b[5]);
    out->temp = (int16_t)((b[6] << 8) | b[7]);
    out->gyro[0] = (int16_t)((b[8] << 8) | b[9]);
    out->gyro[1] = (int16_t)((b[10] << 8) | b[11]);
    out->gyro[2] = (int16_t)((b[12] << 8) | b[13]);
    return 0;
}
