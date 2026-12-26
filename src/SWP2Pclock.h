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

#ifndef SWP2P_CLOCK_H
#define SWP2P_CLOCK_H

// Frequency conversion and Timer1 setup are kept here so the protocol state
// machine can include clock control without duplicating its implementation.
inline uint16_t SWP2PBase::_freqToOcr(unsigned long freq)
{
    if (freq == 0)
    {
        freq = 1;
    }
    unsigned long raw = F_CPU / (2UL * freq);
    if (raw < 1UL)
    {
        raw = 1UL;
    }
    if (raw > 65536UL)
    {
        raw = 65536UL;
    }
    return (uint16_t)(raw - 1UL);
}

inline void SWP2PBase::setupTimer1(unsigned long freq)
{
    TCCR1A = 0;
    TCCR1B = 0;
    TCNT1 = 0;
    OCR1A = _freqToOcr(freq);
    TCCR1A |= (1 << COM1A0);
    TCCR1B |= (1 << WGM12) | (1 << CS10);
}

inline void SWP2PBase::stopTimer1()
{
    TCCR1B = 0;
}

inline void SWP2PBase::_clkGoFast()
{
    if (GET_FLAG(FLAG_IS_CLK_MASTER))
    {
        OCR1A = _ocrData;
        TCNT1 = 0;
    }
}

inline void SWP2PBase::_clkGoSlow()
{
    if (GET_FLAG(FLAG_IS_CLK_MASTER))
    {
        OCR1A = _ocrArb;
        TCNT1 = 0;
    }
}

#endif
