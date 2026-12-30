#pragma once
#include <stdbool.h>
#include <stdint.h>

bool VofaUart_Ready(void);
bool VofaUart_Abort(void);
/* 异步发送期间，调用方须保持帧数据不变。 */
bool VofaUart_Send(const uint8_t *frame, uint16_t size, bool blocking);
