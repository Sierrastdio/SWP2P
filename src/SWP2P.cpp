/**********************************************************************************************************
 * SWP2P
 * Copyright (c) 2026 Sierrastdio
 *
 * SWP2P is free software: you can redistribute it and/or modify
 * it under the terms of the GNU Lesser General Public License as published by
 * the Free Software Foundation, either version 3 of the License, or
 * (at your option) any later version.
 *
 * SWP2P is distributed in the hope that it will be useful,
 * but WITHOUT ANY WARRANTY; without even the implied warranty of
 * MERCHANTABILITY or FITNESS FOR A PARTICULAR PURPOSE.  See the
 * GNU Lesser General Public License for more details.
 *
 *            <http://www.gnu.org/licenses/>.
 *********************************************************************************************************/

#include "SWP2P.h"
static_assert((SWP2P_FIFO_DEPTH & (SWP2P_FIFO_DEPTH - 1)) == 0, "SWP2P_FIFO_DEPTH must be a power of 2");

uint8_t SWP2PBase::_nodeId = 0;
volatile uint8_t SWP2PBase::_rxFifo[SWP2P_FIFO_DEPTH];
volatile uint8_t SWP2PBase::_rxSrcFifo[SWP2P_FIFO_DEPTH]; // [발신자 ID 수정]
volatile uint8_t SWP2PBase::_rxHead = 0;
volatile uint8_t SWP2PBase::_rxTail = 0;
volatile uint8_t SWP2PBase::_rxCount = 0;
#if SWP2P_ENABLE_BAD_FIFO
volatile uint8_t SWP2PBase::_rxBadFifo[SWP2P_FIFO_DEPTH];
volatile uint8_t SWP2PBase::_rxBadSrcFifo[SWP2P_FIFO_DEPTH];
volatile uint8_t SWP2PBase::_rxBadHead = 0;
volatile uint8_t SWP2PBase::_rxBadTail = 0;
volatile uint8_t SWP2PBase::_rxBadCount = 0;
#endif

// _txState -> GPIOR1, _rxState -> GPIOR2 (SWP2P.h의 #define 참고, 별도 정의 불필요)
uint8_t SWP2PBase::_txDestId = 0;
uint8_t SWP2PBase::_txData = 0;
uint8_t SWP2PBase::_txBuffer[SWP2P_MAX_BURST];
uint8_t SWP2PBase::_txLen = 0;
uint8_t SWP2PBase::_txCrc = 0;
uint8_t SWP2PBase::_txIdx = 0;
uint16_t SWP2PBase::_txArbReg = 0;
uint8_t SWP2PBase::_txDataReg = 0;
uint8_t SWP2PBase::_arbChunkCount = 0;
uint8_t SWP2PBase::_txDataChunkCount = 0;
uint8_t SWP2PBase::_ackWaitCount = 0; // [버그4 수정]

uint8_t SWP2PBase::_slotCounter = 0; // 슬롯 중재 카운터 (idle 시 CLK 상승 에지마다 증가)
#if SWP2P_ROUND_ROBIN
uint8_t SWP2PBase::_slotBase = 0;
uint8_t SWP2PBase::_lastSenderId = 0;
#endif

// ---- Dynamic Clock Scaling ----
uint16_t SWP2PBase::_ocrArb = 0;
uint16_t SWP2PBase::_ocrData = 0;

uint8_t SWP2PBase::_rxAddrByte = 0;
uint8_t SWP2PBase::_rxSrcByte = 0;
uint8_t SWP2PBase::_rxDataByte = 0;
uint8_t SWP2PBase::_rxChunkCount = 0;
volatile uint8_t SWP2PBase::_rxLen = 0;
uint8_t SWP2PBase::_rxByteIdx = 0;
volatile uint8_t SWP2PBase::_rxWireCrc = 0;
volatile uint16_t SWP2PBase::_rxFrameHeader = 0;
volatile uint8_t SWP2PBase::_rxFrameSrc = 0;
volatile uint8_t SWP2PBase::_rxPendingData[SWP2P_MAX_BURST];

void SWP2PBase::_fifoPush(uint8_t val, uint8_t srcId)
{ // [발신자 ID 수정]
    if (_rxCount >= SWP2P_FIFO_DEPTH)
    {
        return;
    }
    _rxFifo[_rxHead] = val;
    _rxSrcFifo[_rxHead] = srcId; // 데이터와 같은 인덱스에 발신자 ID도 같이 저장 (한 큐에서 동기화 유지)
    // _rxHead = (_rxHead + 1) % SWP2P_FIFO_DEPTH 연산을 비트 마스크로 고속 처리
    // SWP2P_FIFO_DEPTH가 16(0x10 = 0001 0000)일 때, (SWP2P_FIFO_DEPTH - 1) = 15(0x0F = 0000 1111)
    // 0000 1111 마스킹을 통해 인덱스가 15를 초과하면 자동으로 0으로 순환(Circular Queue)
    _rxHead = (_rxHead + 1) & (SWP2P_FIFO_DEPTH - 1);
    _rxCount++;
}

#if SWP2P_ENABLE_BAD_FIFO
void SWP2PBase::_fifoPushBad(uint8_t val, uint8_t srcId)
{
    if (_rxBadCount >= SWP2P_FIFO_DEPTH)
    {
        return;
    }
    _rxBadFifo[_rxBadHead] = val;
    _rxBadSrcFifo[_rxBadHead] = srcId;
    _rxBadHead = (_rxBadHead + 1) & (SWP2P_FIFO_DEPTH - 1);
    _rxBadCount++;
}
#endif

// ---- ISR 정의는 더 이상 여기 없음 ----
// 함수 포인터 간접호출 오버헤드를 없애기 위해, 실제 사용하는 PRESET으로
// ISR을 컴파일타임에 직접 바인딩해야 한다. 노드를 선언한 .ino/.cpp에서
// 아래처럼 한 번만 호출하면 된다:
//
//   SWP2P<PRESET_W1_D4> node(1);
//   SWP2P_BIND_ISRS(PRESET_W1_D4);
//
