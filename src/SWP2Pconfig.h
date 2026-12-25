#ifndef SWP2P_CONFIG_H
#define SWP2P_CONFIG_H

// Compile-time library sizing and protocol flags. These macros add no runtime code.
#define SWP2P_FIFO_DEPTH 16
#define SWP2P_MAX_BURST  16 // TX buffer capacity; LEN width is derived at compile time (1..255).
                            // RAM 절약 위해 우선 16으로 제한 (필요시 늘리면 됨).
#define SWP2P_MAX_SLOTS  63 // 슬롯 중재 최대 슬롯 수 (최대 노드 ID와 동일: 0~62)

// 라운드로빈 공정성 옵션 (0: 고정 ID 슬롯 우선순위, 1: 직전 송신 노드 다음 노드부터 슬롯 시작)
#ifndef SWP2P_ROUND_ROBIN
#define SWP2P_ROUND_ROBIN 0
#endif

// ---- 주소 인코딩 ----
// Wire header is DEST(6), SRC(6), BURST(1), MSB first; IDs 0..62, 63 broadcast.
// SWP2P_BURST_BIT is an internal marker in _txDestId, not a wire-byte bit.
#define SWP2P_NODE_MASK 0x3F // 0011 1111
#define SWP2P_BURST_BIT 0x80
#define SWP2P_BROADCAST 0x3F // 0011 1111

#define FLAG_IS_SENDING   0
#define FLAG_IS_BUSY      1
#define FLAG_IS_MY_PACKET 3
#define FLAG_ACK_FAILED   5 // 직전 송신이 ACK를 못 받고 타임아웃됐는지 (isAckFailed()로 조회)

// GPIOR0 플래그 비트 연산 추적 주석 추가
#define SET_FLAG(b) (GPIOR0 |= (1 << (b)))  // 플래그 비트 b 마스크: 0000 0001 << b
#define CLR_FLAG(b) (GPIOR0 &= ~(1 << (b))) // 플래그 비트 b 마스크: 0000 0001 << b
#define GET_FLAG(b) (GPIOR0 & (1 << (b)))   // 플래그 비트 b 마스크: 0000 0001 << b

#endif
