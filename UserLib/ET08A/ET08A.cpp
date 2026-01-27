#include "ET08A.h"
#include <string.h>
#include <stdlib.h>

void ET08A::decode(uint8_t rx_buff[12]) {
    rx = rx_buff[1] | ((rx_buff[2] & 0x07) << 8) - 1024;
    ry = (((rx_buff[2] & 0xf8) >> 3) | ((rx_buff[3] & 0x3f) << 5)) - 1024;
    ly = (((rx_buff[3] & 0xc0) >> 6) | ((rx_buff[4] & 0xff) << 2) | ((rx_buff[5] & 0x01) << 10)) - 1024;
    lx = (((rx_buff[5] & 0xfe) >> 1) | ((rx_buff[6] & 0x0f)) << 7) - 1024;

    uint16_t s_temp[4];
    s_temp[0] = ((rx_buff[6] & 0xf0) >> 4) | ((rx_buff[7] & 0x7f)) << 4;
    s_temp[1] = ((rx_buff[7] & 0x80) >> 7) | (rx_buff[8] << 1) | ((rx_buff[9] & 0x03) << 9);
    s_temp[2] = ((rx_buff[9] & 0xfc) >> 2) | ((rx_buff[10] & 0x1f) << 6);
    s_temp[3] = ((rx_buff[10] & 0xe0) >> 5) | (rx_buff[11] << 3);
    if (s_temp[0] == 1024) sa = 2;
    else if (s_temp[0] == 353) sa = 1;

    if (s_temp[1] == 1024) sb = 3;
    else if (s_temp[1] == 1694) sb = 2;
    else if (s_temp[1] == 353) sb = 1;

    if (s_temp[2] == 1024) sc = 3;
    else if (s_temp[2] == 1694) sc = 2;
    else if (s_temp[2] == 353) sc = 1;

    if (s_temp[3] == 1694) sd = 2;
    else if (s_temp[3] == 353) sd = 1;


    // 保护，大于675都认为是无效值(实际应该在671以内，但是由于经常飘，故给5的余量)
    lx = (abs(lx) > 675) ? 0 : lx;
    ly = (abs(ly) > 675) ? 0 : ly;
    rx = (abs(rx) > 675) ? 0 : rx;
    ry = (abs(ry) > 675) ? 0 : ry;
}