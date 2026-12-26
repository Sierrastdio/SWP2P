#ifndef SWP2P_CONFIG_H
#define SWP2P_CONFIG_H

// Compile-time library sizing and protocol flags. These macros add no runtime code.
#define SWP2P_FIFO_DEPTH 16
#define SWP2P_MAX_BURST  16 // TX buffer capacity; LEN width is derived at compile time (1..255).
                            // RAM 절약 위해 우선 16으로 제한 (필요시 늘리면 됨).
#define SWP2P_MAX_SLOTS  63 // 슬롯 중재 최대 슬롯 수 (최대 노드 ID와 동일: 0~62)

// Set to 1 here (or as a global compiler definition) to retain CRC-invalid payloads.
#ifndef SWP2P_ENABLE_BAD_FIFO
#define SWP2P_ENABLE_BAD_FIFO 0
#endif

// 라운드로빈 공정성 옵션 (0: 고정 ID 슬롯 우선순위, 1: 직전 송신 노드 다음 노드부터 슬롯 시작)
// 0 : 매 전송이 끝날 때 슬롯을 0으로 초기화합니다. 여러 노드가 계속 대기 중이면 낮은 ID가 먼저 기회를 얻기 쉽습니다.
// 1 : 직전 송신자가 ID 3이었다면 다음 순회는 4부터 시작합니다. 각 idle CLK 상승 에지에서 카운터가 증가하고, 끝에 도달하면 0으로 돌아갑니다.
#ifndef SWP2P_ROUND_ROBIN
#define SWP2P_ROUND_ROBIN 0
#endif

// ---- 주소 인코딩 ----
// Wire header is DEST(6), SRC(6), BURST(1), MSB first; IDs 0..62, 63 broadcast.
// SWP2P_BURST_BIT is an internal marker in _txDestId, not a wire-byte bit.
#define SWP2P_NODE_MASK 0x3F // 0011 1111
#define SWP2P_BURST_BIT 0x80
#define SWP2P_BROADCAST 0x3F // 0011 1111

#define FLAG_IS_SENDING    0
#define FLAG_IS_BUSY       1
#define FLAG_IS_CLK_MASTER 2
#define FLAG_IS_MY_PACKET  3
#define FLAG_ACK_FAILED    5 // 직전 송신이 ACK를 못 받고 타임아웃됐는지 (isAckFailed()로 조회)

#define SET_FLAG(b) (GPIOR0 |= (1 << (b)))  // 플래그 비트 b 마스크: 0000 0001 << b
#define CLR_FLAG(b) (GPIOR0 &= ~(1 << (b))) // 플래그 비트 b 마스크: 0000 0001 << b
#define GET_FLAG(b) (GPIOR0 & (1 << (b)))   // 플래그 비트 b 마스크: 0000 0001 << b

#endif
