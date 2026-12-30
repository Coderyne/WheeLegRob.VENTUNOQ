#include "vofa_protocol.h"
#include "unitree.h"
#include "dm_imu.h"
#include <assert.h>
#include <math.h>
#include <stdio.h>
#include <string.h>

int main(void)
{
    static const uint16_t crc[6] = {0xbaba, 0xb44d, 0xb1e0, 0xa9a3, 0xac0e, 0xa2f9};
    uint8_t cmd[UT_TX];
    assert(!UT_ZeroTorque(0, cmd) && !UT_ZeroTorque(7, cmd));
    for (unsigned id = 1; id <= 6; ++id)
    {
        memset(cmd, 0xff, sizeof cmd);
        assert(UT_ZeroTorque(id, cmd));
        assert(cmd[0] == 0xfe && cmd[1] == 0xee && cmd[2] == 0x90 + id);
        for (unsigned i = 3; i < 15; ++i)
            assert(cmd[i] == 0);
        assert((cmd[15] | (cmd[16] << 8)) == crc[id - 1]);
    }
    uint8_t fb[UT_RX] = {0xfd, 0xee, 0x14, 0,  0xff, 1, 0,    0,
                         0x80, 0xff, 0xff, 39, 3,    0, 0xa5, 0x19};
    UT_Feedback motors[6] = {0};
    assert(UT_Decode(4, fb, &motors[3]) == UT_OK);
    assert(motors[3].encoder == -32768 && motors[3].error == 3 && motors[3].torque_q8 == -256);
    assert(UT_Decode(1, fb, &motors[0]) == UT_BAD_ID);
    fb[7] ^= 1;
    assert(UT_Decode(4, fb, &motors[3]) == UT_BAD_CRC);
    fb[0] = 0xfe;
    assert(UT_Decode(4, fb, &motors[3]) == UT_BAD_HEADER);
    assert(motors[3].encoder == -32768 && motors[0].encoder == 0);

    uint8_t packet[116];
    INS_t ins = {.ins_flag = 1};
    Vofa_PackImu(&ins, 12, 7, packet);
    float counts[UT_COUNT] = {100, 101, 102, 103, 104, 105};
    Vofa_AppendMotors(packet + VOFA_IMU_BYTES - 4, counts, 0x3f, NULL);
    float ch[12];
    memcpy(ch, packet, sizeof ch);
    assert(ch[3] == 1 && ch[4] == 12 && ch[5] == 7);
    for (unsigned i = 0; i < 6; ++i)
        assert(ch[6 + i] == 100 + i);
    assert(!memcmp(packet + 48, (uint8_t[]){0, 0, 0x80, 0x7f}, 4));
    Vofa_AppendMotors(packet + 24, counts, 0x3d, NULL);
    memcpy(ch, packet, sizeof ch);
    assert(ch[6] == 100 && isnan(ch[7]) && ch[8] == 102);
    float diag[DIAG_COUNT] = {234, 1, 1, 0, 0, 904, 0.19f, 0.23f};
    Vofa_AppendMotors(packet + 24, counts, 0x3f, diag);
    float extended[28];
    memcpy(extended, packet, sizeof extended);
    assert(extended[11] == 105 && extended[12] == 234);
    assert(extended[13] == 1.0f);
    assert(!memcmp(extended + 12, diag, sizeof diag));
    diag[1] = 0;
    Vofa_AppendMotors(packet + 24, counts, 0x3f, diag);
    memcpy(extended, packet, sizeof extended);
    assert(extended[12] == 234 && extended[13] == 0.0f);
    assert(!memcmp(packet + 112, (uint8_t[]){0, 0, 0x80, 0x7f}, 4));
    puts(
        "PASS: ID 1-6 zero torque, CRC, ID rejection, signed position, 12/28-channel JustFloat and Xbox status");
}
