#include "board_touch.h"
#include "lcd.h"
#include "main.h"

#define CLK(value) HAL_GPIO_WritePin(TOUCH_CLK_GPIO_Port, TOUCH_CLK_Pin, (value))
#define DATA(value) HAL_GPIO_WritePin(TOUCH_DATA_GPIO_Port, TOUCH_DATA_Pin, (value))
#define SELECT(value) HAL_GPIO_WritePin(TOUCH_CS_RST_GPIO_Port, TOUCH_CS_RST_Pin, (value))

static uint16_t panel_id;
static uint32_t cycles_per_us;

/* 功能：用 DWT 周期计数器产生微秒级总线延时。 */
static void delay_us(uint32_t us)
{
    const uint32_t start = DWT->CYCCNT;
    while ((uint32_t)(DWT->CYCCNT - start) < cycles_per_us * us)
    {
    }
}

/* 功能：读取触摸数据线电平。 */
static bool data_high(void)
{
    return HAL_GPIO_ReadPin(TOUCH_DATA_GPIO_Port, TOUCH_DATA_Pin) == GPIO_PIN_SET;
}

/* 功能：读取低有效触摸中断脚，判断屏幕是否被按下。 */
bool Touch_IsPressed(void)
{
    return HAL_GPIO_ReadPin(TOUCH_IRQ_GPIO_Port, TOUCH_IRQ_Pin) == GPIO_PIN_RESET;
}

/* 功能：向 XPT2046 发送转换命令并读取 12 位采样值。 */
static uint16_t xpt_read(uint8_t command)
{
    uint16_t result = 0;
    CLK(GPIO_PIN_RESET);
    SELECT(GPIO_PIN_RESET);
    for (unsigned bit = 0; bit < 8; ++bit)
    {
        CLK(GPIO_PIN_RESET);
        DATA((command & 0x80U) ? GPIO_PIN_SET : GPIO_PIN_RESET);
        delay_us(2);
        CLK(GPIO_PIN_SET);
        delay_us(2);
        command <<= 1;
    }

    delay_us(6);
    /* Match the reference's turnaround clock before the 16-bit reply. */
    CLK(GPIO_PIN_RESET);
    delay_us(2);
    CLK(GPIO_PIN_SET);
    delay_us(2);
    for (unsigned bit = 0; bit < 16; ++bit)
    {
        CLK(GPIO_PIN_RESET);
        delay_us(2);
        CLK(GPIO_PIN_SET);
        result = (uint16_t)((result << 1) |
                            (HAL_GPIO_ReadPin(TOUCH_MISO_GPIO_Port, TOUCH_MISO_Pin) == GPIO_PIN_SET));
        delay_us(2);
    }
    SELECT(GPIO_PIN_SET);
    CLK(GPIO_PIN_RESET);
    return result >> 4;
}

/* 功能：对 XPT2046 进行多次采样并过滤极端值。 */
static uint16_t xpt_filtered(uint8_t command)
{
    uint16_t min = 4095, max = 0;
    uint32_t sum = 0;
    for (unsigned i = 0; i < 5; ++i)
    {
        uint16_t value = xpt_read(command);
        if (value < min)
            min = value;
        if (value > max)
            max = value;
        sum += value;
    }
    return (uint16_t)((sum - min - max) / 3U);
}

/* 功能：在软件 I²C 总线上发送起始条件。 */
static void i2c_start(void)
{
    DATA(GPIO_PIN_SET);
    CLK(GPIO_PIN_SET);
    delay_us(5);
    DATA(GPIO_PIN_RESET);
    delay_us(5);
    CLK(GPIO_PIN_RESET);
}

/* 功能：在软件 I²C 总线上发送停止条件。 */
static void i2c_stop(void)
{
    DATA(GPIO_PIN_RESET);
    delay_us(5);
    CLK(GPIO_PIN_SET);
    delay_us(5);
    DATA(GPIO_PIN_SET);
    delay_us(5);
}

/* 功能：发送一个字节并读取从设备应答。 */
static bool i2c_write(uint8_t value)
{
    for (unsigned bit = 0; bit < 8; ++bit)
    {
        DATA((value & 0x80U) ? GPIO_PIN_SET : GPIO_PIN_RESET);
        delay_us(5);
        CLK(GPIO_PIN_SET);
        delay_us(5);
        CLK(GPIO_PIN_RESET);
        value <<= 1;
    }
    DATA(GPIO_PIN_SET);
    delay_us(5);
    CLK(GPIO_PIN_SET);
    delay_us(5);
    const bool acknowledged = !data_high();
    CLK(GPIO_PIN_RESET);
    return acknowledged;
}

/* 功能：从软件 I²C 总线读取一个字节，根据参数发送应答。 */
static uint8_t i2c_read(bool acknowledge)
{
    uint8_t value = 0;
    DATA(GPIO_PIN_SET);
    for (unsigned bit = 0; bit < 8; ++bit)
    {
        delay_us(5);
        CLK(GPIO_PIN_SET);
        delay_us(5);
        value = (uint8_t)((value << 1) | data_high());
        CLK(GPIO_PIN_RESET);
    }
    DATA(acknowledge ? GPIO_PIN_RESET : GPIO_PIN_SET);
    delay_us(5);
    CLK(GPIO_PIN_SET);
    delay_us(5);
    CLK(GPIO_PIN_RESET);
    DATA(GPIO_PIN_SET);
    return value;
}

/* 功能：写入 FT5426 的单字节寄存器。 */
static void ft_write(uint8_t reg, uint8_t value)
{
    i2c_start();
    if (i2c_write(0x70) && i2c_write(reg))
    {
        i2c_write(value);
    }
    i2c_stop();
}

/* 功能：读取 FT5426 的第一个有效触点并计算屏幕坐标。 */
static bool ft_read(uint16_t *x, uint16_t *y)
{
    i2c_start();
    bool ok = i2c_write(0x70) && i2c_write(0x02);
    if (ok)
    {
        i2c_start();
        ok = i2c_write(0x71);
    }
    if (!ok || (i2c_read(true) & 0x0FU) == 0)
    {
        if (ok)
            (void)i2c_read(false);
        i2c_stop();
        return false;
    }

    const uint8_t x_high = i2c_read(true);
    const uint8_t x_low = i2c_read(true);
    const uint8_t y_high = i2c_read(true);
    const uint8_t y_low = i2c_read(false);
    i2c_stop();
    if ((x_high >> 6) != 0 && (x_high >> 6) != 2)
        return false;
    *x = (uint16_t)(((x_high & 0x0FU) << 8) | x_low);
    *y = (uint16_t)(((y_high & 0x0FU) << 8) | y_low);
    return true;
}

/* 功能：根据 LCD 控制器型号初始化对应的触摸面板。 */
void Touch_Init(uint16_t display_id)
{
    panel_id = display_id;
    cycles_per_us = HAL_RCC_GetHCLKFreq() / 1000000U;
    CoreDebug->DEMCR |= CoreDebug_DEMCR_TRCENA_Msk;
    DWT->CTRL |= DWT_CTRL_CYCCNTENA_Msk;

    if (panel_id == 0x1963)
    {
        SELECT(GPIO_PIN_RESET);
        HAL_Delay(25);
        SELECT(GPIO_PIN_SET);
        HAL_Delay(50);
        ft_write(0x00, 0);
        ft_write(0xA4, 0);
        ft_write(0x80, 18);
        ft_write(0x88, 12);
    }
    else if (panel_id == 0x9341)
    {
        /* Use push-pull for XPT2046 SPI. The FT5426 needs open-drain I2C. */
        GPIO_InitTypeDef gpio = {
            .Pin = TOUCH_CLK_Pin,
            .Mode = GPIO_MODE_OUTPUT_PP,
            .Pull = GPIO_PULLUP,
            .Speed = GPIO_SPEED_FREQ_LOW};
        HAL_GPIO_Init(TOUCH_CLK_GPIO_Port, &gpio);
        gpio.Pin = TOUCH_DATA_Pin;
        HAL_GPIO_Init(TOUCH_DATA_GPIO_Port, &gpio);
        CLK(GPIO_PIN_RESET);
        (void)xpt_read(0x90);
    }
}

/* 功能：读取有效触点，电阻屏返回 ADC 值，电容屏返回屏幕坐标。 */
bool Touch_ReadRaw(uint16_t *x, uint16_t *y)
{
    if (panel_id == 0x1963)
        return ft_read(x, y);
    if (panel_id != 0x9341 || !Touch_IsPressed())
        return false;

    /* The display runs in landscape. Use the reference's swapped channels. */
    *x = xpt_filtered(0x90);
    *y = xpt_filtered(0xD0);
    return *x > 0 && *x < 4095 && *y > 0 && *y < 4095 && Touch_IsPressed();
}

/* 功能：按板厂 24 号例程进行两次滤波采样，用定点运算换算电阻屏横屏坐标。 */
bool Touch_ReadScreen(uint16_t *x, uint16_t *y)
{
    if (panel_id != 0x9341 || !Touch_IsPressed())
        return false;

    uint16_t ax = xpt_filtered(0x90), ay = xpt_filtered(0xD0);
    if (ax < 50 || ay < 50)
        return false;
    uint16_t bx = xpt_filtered(0x90), by = xpt_filtered(0xD0);
    if (bx < 50 || by < 50)
        return false;
    const int dx = (int)ax - (int)bx;
    const int dy = (int)ay - (int)by;
    if (dx > 50 || dx < -50 || dy > 50 || dy < -50)
        return false;

    const int32_t raw_x = ((int32_t)ax + bx) / 2;
    const int32_t raw_y = ((int32_t)ay + by) / 2;
    const int32_t sx = (34800000000LL - 9195402LL * raw_x) / 100000000LL;
    const int32_t sy = (6736275LL * raw_y - 1900000000LL) / 100000000LL;
    if (sx < 0 || sy < 0 || sx >= 320 || sy >= 240)
        return false;
    *x = (uint16_t)sx;
    *y = (uint16_t)sy;
    return Touch_IsPressed();
}
