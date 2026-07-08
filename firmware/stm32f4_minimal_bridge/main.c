#include <stdint.h>

#define REG32(addr) (*(volatile uint32_t *)(addr))

#define RCC_BASE 0x40023800UL
#define GPIOA_BASE 0x40020000UL
#define GPIOB_BASE 0x40020400UL
#define GPIOC_BASE 0x40020800UL
#define GPIOD_BASE 0x40020C00UL
#define USART1_BASE 0x40011000UL
#define SYSTICK_BASE 0xE000E010UL

#define RCC_AHB1ENR REG32(RCC_BASE + 0x30UL)
#define RCC_APB1ENR REG32(RCC_BASE + 0x40UL)
#define RCC_APB2ENR REG32(RCC_BASE + 0x44UL)

#define GPIOA_MODER REG32(GPIOA_BASE + 0x00UL)
#define GPIOA_OTYPER REG32(GPIOA_BASE + 0x04UL)
#define GPIOA_OSPEEDR REG32(GPIOA_BASE + 0x08UL)
#define GPIOA_PUPDR REG32(GPIOA_BASE + 0x0CUL)
#define GPIOA_AFRH REG32(GPIOA_BASE + 0x24UL)

#define GPIOB_MODER REG32(GPIOB_BASE + 0x00UL)
#define GPIOB_OTYPER REG32(GPIOB_BASE + 0x04UL)
#define GPIOB_OSPEEDR REG32(GPIOB_BASE + 0x08UL)
#define GPIOB_PUPDR REG32(GPIOB_BASE + 0x0CUL)
#define GPIOB_AFRH REG32(GPIOB_BASE + 0x24UL)

#define GPIOC_MODER REG32(GPIOC_BASE + 0x00UL)
#define GPIOC_OTYPER REG32(GPIOC_BASE + 0x04UL)
#define GPIOC_OSPEEDR REG32(GPIOC_BASE + 0x08UL)
#define GPIOC_PUPDR REG32(GPIOC_BASE + 0x0CUL)
#define GPIOC_AFRH REG32(GPIOC_BASE + 0x24UL)

#define GPIOD_MODER REG32(GPIOD_BASE + 0x00UL)
#define GPIOD_OTYPER REG32(GPIOD_BASE + 0x04UL)
#define GPIOD_OSPEEDR REG32(GPIOD_BASE + 0x08UL)
#define GPIOD_PUPDR REG32(GPIOD_BASE + 0x0CUL)
#define GPIOD_AFRL REG32(GPIOD_BASE + 0x20UL)

#define USART1_SR REG32(USART1_BASE + 0x00UL)
#define USART1_DR REG32(USART1_BASE + 0x04UL)
#define USART1_BRR REG32(USART1_BASE + 0x08UL)
#define USART1_CR1 REG32(USART1_BASE + 0x0CUL)
#define USART1_CR2 REG32(USART1_BASE + 0x10UL)
#define USART1_CR3 REG32(USART1_BASE + 0x14UL)

#define USART2_BASE 0x40004400UL
#define USART2_SR REG32(USART2_BASE + 0x00UL)
#define USART2_DR REG32(USART2_BASE + 0x04UL)
#define USART2_BRR REG32(USART2_BASE + 0x08UL)
#define USART2_CR1 REG32(USART2_BASE + 0x0CUL)
#define USART2_CR2 REG32(USART2_BASE + 0x10UL)
#define USART2_CR3 REG32(USART2_BASE + 0x14UL)

#define UART4_BASE 0x40004C00UL
#define UART4_SR REG32(UART4_BASE + 0x00UL)
#define UART4_DR REG32(UART4_BASE + 0x04UL)
#define UART4_BRR REG32(UART4_BASE + 0x08UL)
#define UART4_CR1 REG32(UART4_BASE + 0x0CUL)
#define UART4_CR2 REG32(UART4_BASE + 0x10UL)
#define UART4_CR3 REG32(UART4_BASE + 0x14UL)

#define SYST_CSR REG32(SYSTICK_BASE + 0x00UL)
#define SYST_RVR REG32(SYSTICK_BASE + 0x04UL)
#define SYST_CVR REG32(SYSTICK_BASE + 0x08UL)

#define USART_SR_RXNE (1UL << 5)
#define USART_SR_TXE (1UL << 7)
#define USART_CR1_RE (1UL << 2)
#define USART_CR1_TE (1UL << 3)
#define USART_CR1_UE (1UL << 13)

#define HIWONDER_TEST_SERVO_ID 1U
#define SERVO_POSITION_INVALID 0xFFFFFFFFUL
#define HIWONDER_SERVO_NUDGE_DELTA 20U
#define HIWONDER_SERVO_MOVE_TIME_MS 700U

#define IMU_MAX_FRAME_LEN 32U
#define IMU_FRAME_HEADER_1 0x7EU
#define IMU_FRAME_HEADER_2 0x23U
#define IMU_FUNC_VERSION 0x01U
#define IMU_FUNC_RAW 0x04U
#define IMU_FUNC_QUAT 0x16U
#define IMU_FUNC_EULER 0x26U
#define IMU_FUNC_BARO 0x32U
#define IMU_FUNC_STATUS 0x81U
#define IMU_LEN_RAW 0x17U
#define IMU_LEN_EULER 0x11U
#define IMU_RAW_TRACE_LEN 16U

static volatile uint32_t g_ms;
static uint32_t g_hiwonder_voltage_mv;
static uint32_t g_hiwonder_rx_count;
static uint32_t g_hiwonder_frame_count;
static uint32_t g_hiwonder_query_count;
static uint32_t g_hiwonder_pos_query_count;
static uint32_t g_hiwonder_pos_frame_count;
static uint32_t g_hiwonder_bad_frame_count;
static uint32_t g_last_servo_id;
static uint32_t g_last_servo_position = SERVO_POSITION_INVALID;
static uint32_t g_test_servo_position = SERVO_POSITION_INVALID;
static uint32_t g_valid_servo_count;
static uint32_t g_nudge_command_count;
static uint32_t g_nudge_reject_count;
static uint32_t g_nudge_state;
static uint32_t g_nudge_start_position;
static uint32_t g_nudge_target_position;
static uint32_t g_nudge_due_ms;
static uint32_t g_imu_rx_count;
static uint32_t g_imu_frame_count;
static uint32_t g_imu_gyro_frame_count;
static uint32_t g_imu_angle_frame_count;
static uint32_t g_imu_bad_frame_count;
static uint32_t g_imu_last_frame_ms;
static uint32_t g_imu_header_count;
static uint32_t g_imu_header2_count;
static uint32_t g_imu_type_reject_count;
static uint32_t g_imu_last_byte;
static uint32_t g_imu_last_type;
static uint32_t g_imu_baud_index;
static uint32_t g_imu_current_baud;
static uint32_t g_imu_query_count;
static uint32_t g_imu_read_response_count;
static uint32_t g_imu_last_read_addr;
static uint8_t g_imu_frame_buf[IMU_MAX_FRAME_LEN];
static uint32_t g_imu_frame_len;
static uint32_t g_imu_expected_len;
static uint8_t g_imu_recent_bytes[IMU_RAW_TRACE_LEN];
static uint32_t g_imu_recent_index;
static int32_t g_imu_roll_x10000;
static int32_t g_imu_pitch_x10000;
static int32_t g_imu_yaw_x10000;
static int32_t g_imu_wz_x10000;

void SysTick_Handler(void)
{
    g_ms++;
}

static void uart1_init(void)
{
    RCC_AHB1ENR |= (1UL << 0);
    RCC_APB2ENR |= (1UL << 4);

    /* PA9=USART1_TX, PA10=USART1_RX, AF7. */
    GPIOA_MODER &= ~((3UL << (9 * 2)) | (3UL << (10 * 2)));
    GPIOA_MODER |= (2UL << (9 * 2)) | (2UL << (10 * 2));
    GPIOA_OTYPER &= ~((1UL << 9) | (1UL << 10));
    GPIOA_OSPEEDR |= (3UL << (9 * 2)) | (3UL << (10 * 2));
    GPIOA_PUPDR &= ~((3UL << (9 * 2)) | (3UL << (10 * 2)));
    GPIOA_PUPDR |= (1UL << (10 * 2));
    GPIOA_AFRH &= ~((0xFUL << ((9 - 8) * 4)) | (0xFUL << ((10 - 8) * 4)));
    GPIOA_AFRH |= (7UL << ((9 - 8) * 4)) | (7UL << ((10 - 8) * 4));

    USART1_CR1 = 0;
    USART1_CR2 = 0;
    USART1_CR3 = 0;
    USART1_BRR = 139UL; /* 16 MHz HSI / 115200, oversampling by 16. */
    USART1_CR1 = USART_CR1_RE | USART_CR1_TE | USART_CR1_UE;
}

static void uart2_init(void)
{
    RCC_AHB1ENR |= (1UL << 3);
    RCC_APB1ENR |= (1UL << 17);

    /* PD5=USART2_TX, PD6=USART2_RX, AF7. Hiwonder secondary UART is 9600 8N1. */
    GPIOD_MODER &= ~((3UL << (5 * 2)) | (3UL << (6 * 2)));
    GPIOD_MODER |= (2UL << (5 * 2)) | (2UL << (6 * 2));
    GPIOD_OTYPER &= ~((1UL << 5) | (1UL << 6));
    GPIOD_OSPEEDR |= (3UL << (5 * 2)) | (3UL << (6 * 2));
    GPIOD_PUPDR &= ~((3UL << (5 * 2)) | (3UL << (6 * 2)));
    GPIOD_PUPDR |= (1UL << (6 * 2));
    GPIOD_AFRL &= ~((0xFUL << (5 * 4)) | (0xFUL << (6 * 4)));
    GPIOD_AFRL |= (7UL << (5 * 4)) | (7UL << (6 * 4));

    USART2_CR1 = 0;
    USART2_CR2 = 0;
    USART2_CR3 = 0;
    USART2_BRR = 0x683UL; /* 16 MHz HSI / 9600, oversampling by 16. */
    USART2_CR1 = USART_CR1_RE | USART_CR1_TE | USART_CR1_UE;
}

static void uart3_set_baud_index(uint32_t index)
{
    uint32_t brr = 0x683UL;
    uint32_t baud = 9600U;

    if (index == 1U) {
        brr = 139UL;
        baud = 115200U;
    } else if (index == 2U) {
        brr = 0x1A1UL;
        baud = 38400U;
    } else if (index == 3U) {
        brr = 0x116UL;
        baud = 57600U;
    } else if (index == 4U) {
        brr = 0xD05UL;
        baud = 4800U;
    } else if (index == 5U) {
        brr = 0x341UL;
        baud = 19200U;
    } else if (index == 6U) {
        brr = 69UL;
        baud = 230400U;
    } else if (index == 7U) {
        brr = 35UL;
        baud = 460800U;
    } else if (index == 8U) {
        brr = 17UL;
        baud = 921600U;
    }

    g_imu_baud_index = index;
    g_imu_current_baud = baud;
    g_imu_frame_len = 0;
    g_imu_expected_len = 0;
    UART4_CR1 = 0;
    UART4_BRR = brr;
    UART4_CR1 = USART_CR1_RE | USART_CR1_TE | USART_CR1_UE;
}

static void uart3_init(void)
{
    RCC_AHB1ENR |= (1UL << 2);
    RCC_APB1ENR |= (1UL << 19);

    /* PC10=UART4_TX, PC11=UART4_RX, AF8. Yahboom IMU default is 115200 8N1. */
    GPIOC_MODER &= ~((3UL << (10 * 2)) | (3UL << (11 * 2)));
    GPIOC_MODER |= (2UL << (10 * 2)) | (2UL << (11 * 2));
    GPIOC_OTYPER &= ~((1UL << 10) | (1UL << 11));
    GPIOC_OSPEEDR |= (3UL << (10 * 2)) | (3UL << (11 * 2));
    GPIOC_PUPDR &= ~((3UL << (10 * 2)) | (3UL << (11 * 2)));
    GPIOC_PUPDR |= (1UL << (11 * 2));
    GPIOC_AFRH &= ~((0xFUL << ((10 - 8) * 4)) | (0xFUL << ((11 - 8) * 4)));
    GPIOC_AFRH |= (8UL << ((10 - 8) * 4)) | (8UL << ((11 - 8) * 4));

    UART4_CR1 = 0;
    UART4_CR2 = 0;
    UART4_CR3 = 0;
    uart3_set_baud_index(1U);
}

static void systick_init(void)
{
    SYST_RVR = 16000UL - 1UL;
    SYST_CVR = 0;
    SYST_CSR = 0x7UL;
}

static void uart_putc(char ch)
{
    while ((USART1_SR & USART_SR_TXE) == 0U) {
    }
    USART1_DR = (uint32_t)(uint8_t)ch;
}

static void uart2_putc(uint8_t ch)
{
    while ((USART2_SR & USART_SR_TXE) == 0U) {
    }
    USART2_DR = (uint32_t)ch;
}

static void uart3_putc(uint8_t ch)
{
    while ((UART4_SR & USART_SR_TXE) == 0U) {
    }
    UART4_DR = (uint32_t)ch;
}

static int uart_getc_nonblock(char *out)
{
    if ((USART1_SR & USART_SR_RXNE) == 0U) {
        return 0;
    }
    *out = (char)(USART1_DR & 0xFFU);
    return 1;
}

static int uart2_getc_nonblock(uint8_t *out)
{
    if ((USART2_SR & USART_SR_RXNE) == 0U) {
        return 0;
    }
    *out = (uint8_t)(USART2_DR & 0xFFU);
    return 1;
}

static int uart3_getc_nonblock(uint8_t *out)
{
    if ((UART4_SR & USART_SR_RXNE) == 0U) {
        return 0;
    }
    *out = (uint8_t)(UART4_DR & 0xFFU);
    return 1;
}

static void uart_puts(const char *s)
{
    while (*s != '\0') {
        uart_putc(*s++);
    }
}

static void uart_put_u32(uint32_t value);
static void imu_poll_rx(void);

static void uart_put_hex_nibble(uint32_t value)
{
    value &= 0xFU;
    if (value < 10U) {
        uart_putc((char)('0' + value));
    } else {
        uart_putc((char)('A' + (value - 10U)));
    }
}

static void uart_put_hex_byte(uint8_t value)
{
    uart_put_hex_nibble((uint32_t)value >> 4);
    uart_put_hex_nibble((uint32_t)value);
}

static void uart_put_fixed_x10000(int32_t value)
{
    uint32_t abs_value;
    uint32_t whole;
    uint32_t frac;

    if (value < 0) {
        uart_putc('-');
        abs_value = (uint32_t)(-value);
    } else {
        abs_value = (uint32_t)value;
    }

    whole = abs_value / 10000U;
    frac = abs_value % 10000U;
    uart_put_u32(whole);
    uart_putc('.');
    uart_putc((char)('0' + ((frac / 1000U) % 10U)));
    uart_putc((char)('0' + ((frac / 100U) % 10U)));
    uart_putc((char)('0' + ((frac / 10U) % 10U)));
    uart_putc((char)('0' + (frac % 10U)));
}

static int16_t read_le_i16(const uint8_t *p)
{
    return (int16_t)((uint16_t)p[0] | ((uint16_t)p[1] << 8));
}

static uint32_t read_le_u32(const uint8_t *p)
{
    return (uint32_t)p[0] |
        ((uint32_t)p[1] << 8) |
        ((uint32_t)p[2] << 16) |
        ((uint32_t)p[3] << 24);
}

static int32_t div_round_32768_i32(int32_t num)
{
    if (num >= 0) {
        return (num + 16384) / 32768;
    }
    return (num - 16384) / 32768;
}

static int32_t imu_gyro_raw_to_rad_s_x10000(int16_t raw)
{
    int32_t raw_i32 = (int32_t)raw;

    return raw_i32 * 10 + div_round_32768_i32(raw_i32 * 21386);
}

static int32_t imu_float_le_to_x10000(const uint8_t *p)
{
    uint32_t bits = read_le_u32(p);
    uint32_t sign = bits >> 31;
    uint32_t exp = (bits >> 23) & 0xFFU;
    uint32_t mant = bits & 0x7FFFFFU;
    int32_t shift;
    int64_t scaled;

    if (exp == 0U || exp == 0xFFU) {
        return 0;
    }

    mant |= 0x800000U;
    shift = (int32_t)exp - 150;
    scaled = (int64_t)mant * 10000;
    if (shift >= 0) {
        if (shift > 20) {
            scaled = 2147483647LL;
        } else {
            scaled <<= (uint32_t)shift;
        }
    } else {
        uint32_t rshift = (uint32_t)(-shift);

        if (rshift < 63U) {
            scaled = (scaled + (1LL << (rshift - 1U))) >> rshift;
        } else {
            scaled = 0;
        }
    }
    if (sign != 0U) {
        scaled = -scaled;
    }
    if (scaled > 2147483647LL) {
        return 2147483647;
    }
    if (scaled < -2147483647LL - 1LL) {
        return (int32_t)(-2147483647 - 1);
    }
    return (int32_t)scaled;
}

static void imu_send_version_query(void)
{
    static const uint8_t frame[] = {0x7EU, 0x23U, 0x07U, 0x80U, 0x01U, 0x00U, 0x29U};
    uint32_t i;

    for (i = 0; i < sizeof(frame); i++) {
        uart3_putc(frame[i]);
    }
    g_imu_last_read_addr = IMU_FUNC_VERSION;
    g_imu_query_count++;
}

static void uart_put_u32(uint32_t value)
{
    char buf[10];
    uint32_t i = 0;

    if (value == 0U) {
        uart_putc('0');
        return;
    }

    while (value > 0U && i < sizeof(buf)) {
        buf[i++] = (char)('0' + (value % 10U));
        value /= 10U;
    }
    while (i > 0U) {
        uart_putc(buf[--i]);
    }
}

static void hiwonder_send_voltage_query(void)
{
    static const uint8_t query[] = {0x55U, 0x55U, 0x02U, 0x0FU};
    uint32_t i;

    for (i = 0; i < sizeof(query); i++) {
        uart2_putc(query[i]);
    }
    g_hiwonder_query_count++;
}

static void hiwonder_send_servo_pos_query(uint8_t id)
{
    uint8_t query[] = {0x55U, 0x55U, 0x04U, 0x15U, 0x01U, 0x01U};
    uint32_t i;

    query[5] = id;
    for (i = 0; i < sizeof(query); i++) {
        uart2_putc(query[i]);
    }
    g_hiwonder_pos_query_count++;
}

static void hiwonder_send_servo_move(uint8_t id, uint16_t position, uint16_t time_ms)
{
    uint8_t frame[] = {
        0x55U, 0x55U, 0x08U, 0x03U, 0x01U, 0x00U, 0x00U, 0x01U, 0x00U, 0x00U};
    uint32_t i;

    frame[5] = (uint8_t)(time_ms & 0xFFU);
    frame[6] = (uint8_t)((time_ms >> 8) & 0xFFU);
    frame[7] = id;
    frame[8] = (uint8_t)(position & 0xFFU);
    frame[9] = (uint8_t)((position >> 8) & 0xFFU);
    for (i = 0; i < sizeof(frame); i++) {
        uart2_putc(frame[i]);
    }
}

static void hiwonder_process_byte(uint8_t byte)
{
    static uint8_t frame[32];
    static uint32_t len;
    uint32_t expected_len;

    g_hiwonder_rx_count++;

    if (len == 0U) {
        if (byte != 0x55U) {
            return;
        }
        frame[len++] = byte;
        return;
    }

    if (len == 1U) {
        if (byte != 0x55U) {
            len = (byte == 0x55U) ? 1U : 0U;
            return;
        }
        frame[len++] = byte;
        return;
    }

    if (len >= sizeof(frame)) {
        len = 0;
        g_hiwonder_bad_frame_count++;
        return;
    }

    frame[len++] = byte;
    if (len < 3U) {
        return;
    }

    expected_len = 2U + (uint32_t)frame[2];
    if (expected_len > sizeof(frame) || expected_len < 4U) {
        len = 0;
        g_hiwonder_bad_frame_count++;
        return;
    }
    if (len < expected_len) {
        return;
    }

    if (frame[2] == 0x04U && frame[3] == 0x0FU) {
        g_hiwonder_voltage_mv = (uint32_t)frame[4] | ((uint32_t)frame[5] << 8);
        g_hiwonder_frame_count++;
    } else if (frame[2] == 0x06U && frame[3] == 0x15U && frame[4] == 0x01U) {
        uint32_t id = frame[5];
        uint32_t position = (uint32_t)frame[6] | ((uint32_t)frame[7] << 8);

        g_last_servo_id = id;
        g_last_servo_position = position;
        if (id == HIWONDER_TEST_SERVO_ID) {
            g_test_servo_position = position;
        }
        if (id == HIWONDER_TEST_SERVO_ID && position <= 1000U) {
            g_valid_servo_count++;
        }
        g_hiwonder_pos_frame_count++;
        g_hiwonder_frame_count++;
    } else {
        g_hiwonder_bad_frame_count++;
    }
    len = 0;
}

static void hiwonder_poll_rx(void)
{
    uint8_t byte;
    uint32_t guard = 0;

    while (guard++ < 64U && uart2_getc_nonblock(&byte)) {
        hiwonder_process_byte(byte);
    }
}

static void hiwonder_poll_for_ms(uint32_t duration_ms)
{
    uint32_t start = g_ms;

    while ((uint32_t)(g_ms - start) < duration_ms) {
        hiwonder_poll_rx();
        imu_poll_rx();
    }
}

static void imu_process_frame(const uint8_t *frame, uint32_t frame_len)
{
    uint32_t i;
    uint32_t checksum = 0;
    uint8_t func;

    if (frame_len < 5U ||
        frame[0] != IMU_FRAME_HEADER_1 ||
        frame[1] != IMU_FRAME_HEADER_2 ||
        frame[2] != frame_len) {
        g_imu_bad_frame_count++;
        return;
    }

    for (i = 0; i < frame_len - 1U; i++) {
        checksum += frame[i];
    }
    if (((uint8_t)checksum) != frame[frame_len - 1U]) {
        g_imu_bad_frame_count++;
        return;
    }

    func = frame[3];
    g_imu_last_type = func;

    if (func == IMU_FUNC_RAW && frame_len == IMU_LEN_RAW) {
        int16_t wz_raw = read_le_i16(&frame[14]);

        g_imu_wz_x10000 = imu_gyro_raw_to_rad_s_x10000(wz_raw);
        g_imu_gyro_frame_count++;
        g_imu_frame_count++;
        g_imu_last_frame_ms = g_ms;
    } else if (func == IMU_FUNC_EULER && frame_len == IMU_LEN_EULER) {
        g_imu_roll_x10000 = imu_float_le_to_x10000(&frame[4]);
        g_imu_pitch_x10000 = imu_float_le_to_x10000(&frame[8]);
        g_imu_yaw_x10000 = imu_float_le_to_x10000(&frame[12]);
        g_imu_angle_frame_count++;
        g_imu_frame_count++;
        g_imu_last_frame_ms = g_ms;
    } else if (func == IMU_FUNC_VERSION ||
        func == IMU_FUNC_QUAT ||
        func == IMU_FUNC_BARO ||
        func == IMU_FUNC_STATUS) {
        g_imu_read_response_count++;
        g_imu_frame_count++;
        g_imu_last_frame_ms = g_ms;
    } else {
        g_imu_type_reject_count++;
    }
}

static void imu_process_byte(uint8_t byte)
{
    g_imu_rx_count++;
    g_imu_last_byte = byte;
    g_imu_recent_bytes[g_imu_recent_index & (IMU_RAW_TRACE_LEN - 1U)] = byte;
    g_imu_recent_index++;

    if (g_imu_frame_len == 0U) {
        if (byte != IMU_FRAME_HEADER_1) {
            return;
        }
        g_imu_header_count++;
        g_imu_frame_buf[g_imu_frame_len++] = byte;
        return;
    }

    if (g_imu_frame_len == 1U) {
        if (byte != IMU_FRAME_HEADER_2) {
            g_imu_type_reject_count++;
            g_imu_last_type = byte;
            g_imu_frame_len = (byte == IMU_FRAME_HEADER_1) ? 1U : 0U;
            return;
        }
        g_imu_header2_count++;
        g_imu_frame_buf[g_imu_frame_len++] = byte;
        return;
    }

    if (g_imu_frame_len == 2U) {
        if (byte < 5U || byte > IMU_MAX_FRAME_LEN) {
            g_imu_bad_frame_count++;
            g_imu_frame_len = 0;
            g_imu_expected_len = 0;
            return;
        }
        g_imu_expected_len = byte;
        g_imu_frame_buf[g_imu_frame_len++] = byte;
        return;
    }

    g_imu_frame_buf[g_imu_frame_len++] = byte;
    if (g_imu_frame_len >= g_imu_expected_len) {
        imu_process_frame(g_imu_frame_buf, g_imu_expected_len);
        g_imu_frame_len = 0;
        g_imu_expected_len = 0;
    }
}

static void imu_poll_rx(void)
{
    uint8_t byte;
    uint32_t guard = 0;

    while (guard++ < 96U && uart3_getc_nonblock(&byte)) {
        imu_process_byte(byte);
    }
}

static void imu_autobaud_poll(void)
{
    /* Fixed at 115200 during hardware bring-up so oscilloscope and logs agree. */
}

static void imu_query_poll(void)
{
    static uint32_t last_query_ms;

    if (g_imu_frame_count > 0U) {
        return;
    }
    if ((uint32_t)(g_ms - last_query_ms) < 1000U) {
        return;
    }

    last_query_ms = g_ms;
    imu_send_version_query();
}

static int line_contains(const char *line, const char *needle)
{
    uint32_t i;

    if (*needle == '\0') {
        return 1;
    }

    for (i = 0; line[i] != '\0'; i++) {
        uint32_t j = 0;
        while (line[i + j] == needle[j] && needle[j] != '\0') {
            j++;
        }
        if (needle[j] == '\0') {
            return 1;
        }
    }

    return 0;
}

static uint32_t parse_seq_or_zero(const char *line)
{
    uint32_t i;

    for (i = 0; line[i] != '\0'; i++) {
        if (line[i] == 's' && line[i + 1] == 'e' && line[i + 2] == 'q') {
            while (line[i] != '\0' && line[i] != ':') {
                i++;
            }
            if (line[i] == ':') {
                uint32_t value = 0;
                i++;
                while (line[i] == ' ') {
                    i++;
                }
                while (line[i] >= '0' && line[i] <= '9') {
                    value = value * 10U + (uint32_t)(line[i] - '0');
                    i++;
                }
                return value;
            }
        }
    }

    return 0;
}

static void publish_servo_test_event(const char *event)
{
    uart_puts("{\"type\":\"servo_test\",\"event\":\"");
    uart_puts(event);
    uart_puts("\",\"id\":");
    uart_put_u32(HIWONDER_TEST_SERVO_ID);
    uart_puts(",\"from\":");
    uart_put_u32(g_nudge_start_position);
    uart_puts(",\"target\":");
    uart_put_u32(g_nudge_target_position);
    uart_puts(",\"cmds\":");
    uart_put_u32(g_nudge_command_count);
    uart_puts(",\"rejects\":");
    uart_put_u32(g_nudge_reject_count);
    uart_puts("}\n");
}

static void start_servo_nudge(void)
{
    uint32_t current = g_test_servo_position;
    uint32_t target;

    g_nudge_command_count++;
    if (g_nudge_state != 0U) {
        g_nudge_reject_count++;
        publish_servo_test_event("reject");
        return;
    }

    if (current == SERVO_POSITION_INVALID || current > 1000U) {
        current = 500U;
    }

    if (current >= 500U) {
        target = (current > HIWONDER_SERVO_NUDGE_DELTA) ?
            (current - HIWONDER_SERVO_NUDGE_DELTA) : current;
    } else {
        target = (current + HIWONDER_SERVO_NUDGE_DELTA <= 1000U) ?
            (current + HIWONDER_SERVO_NUDGE_DELTA) : current;
    }

    if (target == current) {
        g_nudge_reject_count++;
        publish_servo_test_event("reject");
        return;
    }

    g_nudge_start_position = current;
    g_nudge_target_position = target;
    hiwonder_send_servo_move(
        (uint8_t)HIWONDER_TEST_SERVO_ID,
        (uint16_t)g_nudge_target_position,
        (uint16_t)HIWONDER_SERVO_MOVE_TIME_MS);
    g_nudge_state = 1U;
    g_nudge_due_ms = g_ms + HIWONDER_SERVO_MOVE_TIME_MS + 300U;
    publish_servo_test_event("nudge");
}

static void servo_nudge_poll(void)
{
    if (g_nudge_state == 1U && g_ms >= g_nudge_due_ms) {
        hiwonder_send_servo_move(
            (uint8_t)HIWONDER_TEST_SERVO_ID,
            (uint16_t)g_nudge_start_position,
            (uint16_t)HIWONDER_SERVO_MOVE_TIME_MS);
        g_nudge_state = 2U;
        g_nudge_due_ms = g_ms + HIWONDER_SERVO_MOVE_TIME_MS + 300U;
        publish_servo_test_event("return");
    } else if (g_nudge_state == 2U && g_ms >= g_nudge_due_ms) {
        g_nudge_state = 0U;
        publish_servo_test_event("done");
    }
}

static void publish_base_state(uint32_t seq)
{
    uint32_t battery_mv = g_hiwonder_voltage_mv;
    int32_t yaw_x10000 = 0;
    int32_t wz_x10000 = 0;

    if (battery_mv == 0U) {
        battery_mv = 12000U;
    }
    if (g_imu_angle_frame_count > 0U) {
        yaw_x10000 = g_imu_yaw_x10000;
    }
    if (g_imu_gyro_frame_count > 0U) {
        wz_x10000 = g_imu_wz_x10000;
    }

    uart_puts("{\"type\":\"base_state\",\"seq\":");
    uart_put_u32(seq);
    uart_puts(",\"x\":0.0000,\"y\":0.0000,\"yaw\":");
    uart_put_fixed_x10000(yaw_x10000);
    uart_puts(",\"vx\":0.0000,\"vy\":0.0000,\"wz\":");
    uart_put_fixed_x10000(wz_x10000);
    uart_puts(",\"battery\":");
    uart_put_u32(battery_mv / 1000U);
    uart_putc('.');
    uart_put_u32((battery_mv % 1000U) / 100U);
    uart_put_u32((battery_mv % 100U) / 10U);
    uart_puts(",\"estop\":false}\n");
}

static void publish_imu_status(void)
{
    uint32_t age_ms = 0xFFFFFFFFUL;
    uint32_t raw_count = g_imu_recent_index;
    uint32_t raw_start;
    uint32_t i;

    if (g_imu_last_frame_ms != 0U) {
        age_ms = (uint32_t)(g_ms - g_imu_last_frame_ms);
    }
    if (raw_count > IMU_RAW_TRACE_LEN) {
        raw_count = IMU_RAW_TRACE_LEN;
    }
    raw_start = g_imu_recent_index - raw_count;

    uart_puts("{\"type\":\"imu_status\",\"rx\":");
    uart_put_u32(g_imu_rx_count);
    uart_puts(",\"baud\":");
    uart_put_u32(g_imu_current_baud);
    uart_puts(",\"frames\":");
    uart_put_u32(g_imu_frame_count);
    uart_puts(",\"gyro\":");
    uart_put_u32(g_imu_gyro_frame_count);
    uart_puts(",\"angle\":");
    uart_put_u32(g_imu_angle_frame_count);
    uart_puts(",\"bad\":");
    uart_put_u32(g_imu_bad_frame_count);
    uart_puts(",\"q\":");
    uart_put_u32(g_imu_query_count);
    uart_puts(",\"rr\":");
    uart_put_u32(g_imu_read_response_count);
    uart_puts(",\"addr\":");
    uart_put_u32(g_imu_last_read_addr);
    uart_puts(",\"hdr\":");
    uart_put_u32(g_imu_header_count);
    uart_puts(",\"hdr2\":");
    uart_put_u32(g_imu_header2_count);
    uart_puts(",\"type_reject\":");
    uart_put_u32(g_imu_type_reject_count);
    uart_puts(",\"last\":");
    uart_put_u32(g_imu_last_byte);
    uart_puts(",\"last_type\":");
    uart_put_u32(g_imu_last_type);
    uart_puts(",\"age_ms\":");
    if (age_ms == 0xFFFFFFFFUL) {
        uart_puts("-1");
    } else {
        uart_put_u32(age_ms);
    }
    uart_puts(",\"roll\":");
    uart_put_fixed_x10000(g_imu_roll_x10000);
    uart_puts(",\"pitch\":");
    uart_put_fixed_x10000(g_imu_pitch_x10000);
    uart_puts(",\"yaw\":");
    uart_put_fixed_x10000(g_imu_yaw_x10000);
    uart_puts(",\"wz\":");
    uart_put_fixed_x10000(g_imu_wz_x10000);
    uart_puts(",\"raw\":\"");
    for (i = 0; i < raw_count; i++) {
        if (i != 0U) {
            uart_putc(' ');
        }
        uart_put_hex_byte(g_imu_recent_bytes[(raw_start + i) & (IMU_RAW_TRACE_LEN - 1U)]);
    }
    uart_putc('"');
    uart_puts("}\n");
}

static void publish_hiwonder_status(void)
{
    uart_puts("{\"type\":\"hiwonder_status\",\"mv\":");
    uart_put_u32(g_hiwonder_voltage_mv);
    uart_puts(",\"id\":");
    uart_put_u32(HIWONDER_TEST_SERVO_ID);
    uart_puts(",\"pos\":");
    if (g_test_servo_position == SERVO_POSITION_INVALID) {
        uart_puts("-1");
    } else {
        uart_put_u32(g_test_servo_position);
    }
    uart_puts(",\"last_id\":");
    uart_put_u32(g_last_servo_id);
    uart_puts(",\"last_pos\":");
    if (g_last_servo_position == SERVO_POSITION_INVALID) {
        uart_puts("-1");
    } else {
        uart_put_u32(g_last_servo_position);
    }
    uart_puts(",\"valid_count\":");
    uart_put_u32(g_valid_servo_count);
    uart_puts(",\"rx\":");
    uart_put_u32(g_hiwonder_rx_count);
    uart_puts(",\"frames\":");
    uart_put_u32(g_hiwonder_frame_count);
    uart_puts(",\"vq\":");
    uart_put_u32(g_hiwonder_query_count);
    uart_puts(",\"pq\":");
    uart_put_u32(g_hiwonder_pos_query_count);
    uart_puts(",\"pf\":");
    uart_put_u32(g_hiwonder_pos_frame_count);
    uart_puts(",\"bad\":");
    uart_put_u32(g_hiwonder_bad_frame_count);
    uart_puts(",\"nudge\":");
    uart_put_u32(g_nudge_state);
    uart_puts(",\"target\":");
    uart_put_u32(g_nudge_target_position);
    uart_puts("}\n");
}

int main(void)
{
    char line[192];
    uint32_t line_len = 0;
    uint32_t state_seq = 1;
    uint32_t last_publish_ms = 0;
    uint32_t last_hiwonder_voltage_query_ms = 0;
    uint32_t last_hiwonder_pos_query_ms = 0;
    uint32_t last_hiwonder_status_ms = 0;
    uint32_t last_imu_status_ms = 0;
    uint32_t last_cmd_seq = 0;

    uart1_init();
    uart2_init();
    uart3_init();
    systick_init();

    publish_base_state(state_seq++);

    while (1) {
        char ch;
        hiwonder_poll_rx();
        imu_poll_rx();
        imu_query_poll();
        imu_autobaud_poll();

        if (uart_getc_nonblock(&ch)) {
            if (ch == '\r') {
                continue;
            }
            if (ch == '\n') {
                line[line_len] = '\0';
                if (line_contains(line, "cmd_vel")) {
                    last_cmd_seq = parse_seq_or_zero(line);
                    if (last_cmd_seq != 0U) {
                        publish_base_state(last_cmd_seq);
                    }
                } else if (line_contains(line, "servo_nudge") &&
                    line_contains(line, "enable") &&
                    line_contains(line, "true")) {
                    start_servo_nudge();
                }
                line_len = 0;
            } else if (line_len + 1U < sizeof(line)) {
                line[line_len++] = ch;
            } else {
                line_len = 0;
            }
        }

        if ((uint32_t)(g_ms - last_publish_ms) >= 50U) {
            last_publish_ms = g_ms;
            publish_base_state(state_seq++);
        }

        if (g_ms > 500U && (uint32_t)(g_ms - last_hiwonder_pos_query_ms) >= 200U) {
            last_hiwonder_pos_query_ms = g_ms;
            hiwonder_send_servo_pos_query((uint8_t)HIWONDER_TEST_SERVO_ID);
            hiwonder_poll_for_ms(30U);
        }

        servo_nudge_poll();

        if (g_ms > 700U && (uint32_t)(g_ms - last_hiwonder_voltage_query_ms) >= 1000U) {
            last_hiwonder_voltage_query_ms = g_ms;
            hiwonder_send_voltage_query();
            hiwonder_poll_for_ms(30U);
        }

        if (g_ms > 1000U && (uint32_t)(g_ms - last_hiwonder_status_ms) >= 1000U) {
            last_hiwonder_status_ms = g_ms;
            publish_hiwonder_status();
        }

        if (g_ms > 1000U && (uint32_t)(g_ms - last_imu_status_ms) >= 1000U) {
            last_imu_status_ms = g_ms;
            publish_imu_status();
        }
    }
}
