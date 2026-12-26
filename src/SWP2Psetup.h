#ifndef SWP2P_SETUP_H
#define SWP2P_SETUP_H

// begin() configuration is defined out of line for readability. As an inline
// template definition it adds no runtime indirection.
    // dataFreq를 생략하면(0) clkFreq와 동일하게 취급되어 기존과 완전히 동일하게 동작한다
    // (=동적 클럭 기능을 켜지 않은 기존 사용자 코드는 아무 영향 없음).
    // dataFreq를 지정하면: HEADER/ACK 구간은 clkFreq(저속, 안전 우선), DATA(페이로드) 구간만
    // dataFreq(고속)로 잠깐 가속했다가 ACK 대기에 들어가는 순간 다시 clkFreq로 돌아온다.
    // dataFreq 값은 "이론상 최댓값"이 아니라 실측으로 정해야 한다 - 이 버스에 붙은 노드 중
    // 가장 느린 노드(WIDTH가 넓을수록, ISR이 무거울수록 느림)가 감내 못하면 에지를 놓쳐
    // 프레임이 깨진다. CRC 없이 속도를 올리면 깨진 데이터도 조용히 통과할 수 있으니 주의.
template <DataPreset PRESET>
inline void SWP2P<PRESET>::begin(bool clkIsOutput, unsigned long clkFreq, unsigned long dataFreq)
    {
        GPIOR0 = 0;
        _txState = 0; // GPIOR1
        _rxState = 0; // GPIOR2

        if (clkIsOutput)
        {
            SET_FLAG(FLAG_IS_CLK_MASTER);
        }
        else
        {
            CLR_FLAG(FLAG_IS_CLK_MASTER);
        }
        _ocrArb = _freqToOcr(clkFreq);
        _ocrData = _freqToOcr(dataFreq != 0 ? dataFreq : clkFreq);

        // PD2 입력 설정: DDRD &= ~(1 << PD2)
        DDRD &= ~(1 << PD2); // PD2, bit 2: 0000 0100
        // PD2 풀업 해제: PORTD &= ~(1 << PD2)
        PORTD &= ~(1 << PD2); // PD2, bit 2: 0000 0100

        PORTD &= ~(1 << PD3); // 마스크 PD3, bit 3: 0000 1000; D3 출력 0
        DDRD &= ~(1 << PD3);  // 마스크 PD3, bit 3: 0000 1000; D3 입력 설정
        PORTB &= ~(1 << PB0); // 마스크 PB0, bit 0: 0000 0001; PB0 출력 0
        DDRB &= ~(1 << PB0);  // 마스크 PB0, bit 0: 0000 0001; PB0 입력 설정

        _frameDataRelease();

        _slotCounter = 0;
#if SWP2P_ROUND_ROBIN
        _slotBase = 0;
        _lastSenderId = 0;
#endif

        if (clkIsOutput)
        {
            // 안전 가드: D9(PB1)를 데이터 핀으로 사용하는 프리셋은 Timer1 OC1A(PB1) 출력과
            // 핀이 겹치므로 CLK 마스터로 동작할 수 없음 (슬레이브 begin(false)로만 사용 가능)
            // PRESET은 템플릿 상수라 최적화 시 상수 조건으로 접힌다. if constexpr는
            // Arduino AVR 기본 gnu++11 설정에서 컴파일되지 않으므로 일반 if를 사용한다.
            if (PRESET == PRESET_W1_D9 || PRESET == PRESET_W2_D9_D10 || PRESET == PRESET_W4_D9_D12)
            {
                return;
            }
            DDRB |= (1 << PB1); // 마스크 PB1, bit 1: 0000 0010; PB1 출력 설정
            setupTimer1(clkFreq);
        }
        else
        {
            TCCR1A = 0;           // 초기화 마스크: 0000 0000
            TCCR1B = (1 << CS10); // CS10, bit 0: 0000 0001 (Timer1 분주비 1 설정)
        }

        // TCCR1B: 노이즈 캔슬러(ICNC1) 및 엣지 세팅
        TCCR1B |= (1 << ICNC1); // ICNC1, bit 7: 1000 0000 (노이즈 캔슬러 ON)
        TCCR1B |= (1 << ICES1); // ICES1, bit 6: 0100 0000 (Rising Edge 캡처)
        TIMSK1 |= (1 << ICIE1); // ICIE1, bit 5: 0010 0000 (Capture 인터럽트 ON)

        // EICRA: INT0 설정 (ISC01, ISC00 비트)
        EICRA &= ~((1 << ISC01) | (1 << ISC00)); // ISC01: 0000 0010, ISC00: 0000 0001; 함께 0000 0011 (INT0 초기화)
        EICRA |= (1 << ISC00);                   // ISC00, bit 0: 0000 0001 (INT0 Logical Change)
        EIMSK |= (1 << INT0);                    // INT0, bit 0: 0000 0001 (INT0 Enable)

        // EICRA: INT1 설정 (ISC11, ISC10 비트)
        // 주의: Low Level(00)로 두면 D3(BUSY)가 LOW인 "동안"만 인터럽트가 걸리고, HIGH로
        // 복귀하는 상승 엣지(=버스 idle 전환)를 감지할 방법이 없다. _onBusyEdge()의
        // idle 분기(FLAG_IS_BUSY를 푸는 유일한 지점)가 바로 그 상승 엣지에서 실행돼야
        // 하므로, Any Logical Change(01)로 바꿔서 양쪽 엣지를 모두 잡아야 한다.
        // (이게 없으면 최초 1회 통신 후 FLAG_IS_BUSY가 영구히 안 풀림 -> 이후 전송 전부 조용히 무시됨)
        EICRA &= ~((1 << ISC11) | (1 << ISC10)); // ISC11: 0000 1000, ISC10: 0000 0100; 함께 0000 1100 (INT1 초기화)
        EICRA |= (1 << ISC10);                   // ISC10, bit 2: 0000 0100 (INT1 Any Logical Change)
        EIMSK |= (1 << INT1);                    // INT1, bit 1: 0000 0010 (INT1 Enable)

        sei();
    }

#endif
