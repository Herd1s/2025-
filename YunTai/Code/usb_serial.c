#include "usb_serial.h"
#include "main.h"
#include <string.h>

/* 最长有效载荷是 "-32768,-32768"。缓冲区按长度解析，不需要字符串结束符。 */
static char payload[sizeof("-32768,-32768") - 1];
static uint8_t used;
static uint8_t collecting;
static volatile Coord_ST pending_frame;
static volatile uint8_t has_pending_frame;
Coord_ST coord;

static void publish(int16_t x, int16_t y, uint8_t valid)
{
    Coord_ST frame = {x, y, HAL_GetTick(), valid};
    uint32_t mask = __get_PRIMASK();
    __disable_irq();
    pending_frame = frame;
    has_pending_frame = 1;
    __set_PRIMASK(mask);
}

static int read_coordinate(const char **cursor, const char *end, int16_t *out)
{
    const char *p = *cursor;
    int negative = p < end && *p == '-';
    if (p < end && (*p == '-' || *p == '+')) {
        ++p;
    }
    if (p == end || *p < '0' || *p > '9') {
        return 0;
    }
    int32_t value = 0;
    do {
        value = value * 10 + (*p++ - '0');
        if (value > (negative ? 32768 : 32767)) {
            return 0;
        }
    } while (p < end && *p >= '0' && *p <= '9');
    *cursor = p;
    *out = (int16_t)(negative ? -value : value);
    return 1;
}

static void finish_frame(void)
{
    const char *p = payload;
    const char *end = payload + used;
    int16_t x, y;
    if (used == 4 && memcmp(payload, "STOP", 4) == 0) {
        publish(0, 0, 0);
    } else if (read_coordinate(&p, end, &x) && p < end && *p++ == ',' &&
               read_coordinate(&p, end, &y) && p == end) {
        publish(x, y, 1);
    }
    /* 畸形帧不刷新时间戳。连续收到无效数据时控制板仍会超时停机。 */
}

void USB_DataReceived(const uint8_t *buf, uint32_t len)
{
    for (uint32_t i = 0; i < len; ++i) {
        char byte = (char)buf[i];
        if (byte == '(') {
            collecting = 1;
            used = 0;
        } else if (collecting) {
            if (byte == ')') {
                finish_frame();
                collecting = 0;
            } else if (used < sizeof(payload)) {
                payload[used++] = byte;
            } else {
                collecting = 0;  /* 丢弃超长帧；下一个左括号即可重新同步 */
            }
        }
    }
}

void USB_ResetReceiver(void)
{
    collecting = 0;
    used = 0;
    publish(0, 0, 0);
}

void Serial_Logic(void)
{
    /* 临界区只复制一帧。没有新帧就保留定时器的超时状态。 */
    uint32_t mask = __get_PRIMASK();
    __disable_irq();
    if (has_pending_frame) {
        coord = pending_frame;
        has_pending_frame = 0;
    }
    __set_PRIMASK(mask);
}
