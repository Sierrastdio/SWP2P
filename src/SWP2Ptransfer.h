#ifndef SWP2P_TRANSFER_H
#define SWP2P_TRANSFER_H

// Public send/receive APIs are kept in this included template header.
// Inline definitions preserve the original call and code-generation behavior.

template <DataPreset PRESET>
inline bool SWP2P<PRESET>::send(uint8_t destId, uint8_t data)
{
    return sendBurst(destId, &data, 1);
}

template <DataPreset PRESET>
inline bool SWP2P<PRESET>::sendBurst(uint8_t destId, const uint8_t *buf, uint8_t len)
{
    if (buf == nullptr || len == 0 || len > SWP2P_MAX_BURST)
    {
        return false;
    }

    if (GET_FLAG(FLAG_IS_SENDING) || GET_FLAG(FLAG_IS_BUSY))
    {
        return false;
    }

    uint8_t d = destId & SWP2P_NODE_MASK;
    if (len > 1)
    {
        d |= SWP2P_BURST_BIT;
    }
    _txDestId = d;
    _txLen = len;
    _txIdx = 0;

    uint16_t crcHeader = ((uint16_t)(d & SWP2P_NODE_MASK) << 7) |
        ((uint16_t)_nodeId << 1) | (len > 1);
    _txCrc = _crc8Bits(0, crcHeader, 13);
    if (len > 1)
    {
        _txCrc = _crc8Bits(_txCrc, len - 2, LEN_BITS);
    }

    if (len == 1)
    {
        _txData = buf[0];
    }
    else
    {
        for (uint8_t i = 0; i < len; i++)
        {
            _txBuffer[i] = buf[i];
            _txCrc = _crc8Byte(_txCrc, buf[i]);
        }
    }
    if (len == 1)
    {
        _txCrc = _crc8Byte(_txCrc, buf[0]);
    }

    _txState = 1;
    SET_FLAG(FLAG_IS_SENDING);
    return true;
}

template <DataPreset PRESET>
template <uint8_t CAP>
inline bool SWP2P<PRESET>::buff(SWP2PBuffer<CAP> &buf, bool bit)
{
    return buf.pushBit(bit);
}

template <DataPreset PRESET>
template <uint8_t CAP>
inline bool SWP2P<PRESET>::buff(SWP2PBuffer<CAP> &buf, uint8_t byteVal, bool)
{
    return buf.pushByte(byteVal);
}

template <DataPreset PRESET>
template <uint8_t CAP>
inline void SWP2P<PRESET>::buffFree(SWP2PBuffer<CAP> &buf)
{
    buf.clearAll();
}

template <DataPreset PRESET>
template <uint8_t CAP>
inline void SWP2P<PRESET>::buffFree(SWP2PBuffer<CAP> &buf, uint8_t idx)
{
    buf.clearBuffer(idx);
}

template <DataPreset PRESET>
template <uint8_t CAP>
inline bool SWP2P<PRESET>::sendBurst(uint8_t destId, SWP2PBuffer<CAP> &buf)
{
    static_assert(CAP <= SWP2P_MAX_BURST,
        "SWP2PBuffer CAP exceeds SWP2P_MAX_BURST - reduce CAP or increase SWP2P_MAX_BURST");
    return sendBurst(destId, buf.data, buf.len());
}

template <DataPreset PRESET>
template <uint8_t CAP>
inline bool SWP2P<PRESET>::sendBurst(uint8_t destId, SWP2PBuffer<CAP> &buf,
    uint8_t offset, uint8_t len)
{
    static_assert(CAP <= SWP2P_MAX_BURST,
        "SWP2PBuffer CAP exceeds SWP2P_MAX_BURST - reduce CAP or increase SWP2P_MAX_BURST");
    if ((uint16_t)offset + len > buf.len())
    {
        return false;
    }
    return sendBurst(destId, buf.data + offset, len);
}

template <DataPreset PRESET>
inline bool SWP2P<PRESET>::available()
{
    _processPendingRx();
    return _rxCount > 0;
}

#if SWP2P_ENABLE_BAD_FIFO
template <DataPreset PRESET>
inline bool SWP2P<PRESET>::badAvailable()
{
    _processPendingRx();
    return _rxBadCount > 0;
}
#endif

template <DataPreset PRESET>
inline bool SWP2P<PRESET>::read(uint8_t &data, uint8_t &srcId)
{
    _processPendingRx();
    if (_rxCount == 0)
    {
        return false;
    }
    data = _rxFifo[_rxTail];
    srcId = _rxSrcFifo[_rxTail];
    _rxTail = (_rxTail + 1) & (SWP2P_FIFO_DEPTH - 1);
    ATOMIC_BLOCK(ATOMIC_RESTORESTATE)
    {
        _rxCount--;
    }
    return true;
}

#if SWP2P_ENABLE_BAD_FIFO
template <DataPreset PRESET>
inline bool SWP2P<PRESET>::readBad(uint8_t &data, uint8_t &srcId)
{
    _processPendingRx();
    if (_rxBadCount == 0)
    {
        return false;
    }
    data = _rxBadFifo[_rxBadTail];
    srcId = _rxBadSrcFifo[_rxBadTail];
    _rxBadTail = (_rxBadTail + 1) & (SWP2P_FIFO_DEPTH - 1);
    ATOMIC_BLOCK(ATOMIC_RESTORESTATE)
    {
        _rxBadCount--;
    }
    return true;
}
#endif

template <DataPreset PRESET>
inline uint8_t SWP2P<PRESET>::readBytes(uint8_t *outBuf, uint8_t *srcBuf, uint8_t maxLen)
{
    uint8_t count = 0;
    while (count < maxLen && available())
    {
        read(outBuf[count], srcBuf[count]);
        count++;
    }
    return count;
}

template <DataPreset PRESET>
inline bool SWP2P<PRESET>::peek(uint8_t &data, uint8_t &srcId)
{
    _processPendingRx();
    if (_rxCount == 0)
    {
        return false;
    }
    data = _rxFifo[_rxTail];
    srcId = _rxSrcFifo[_rxTail];
    return true;
}

template <DataPreset PRESET>
inline void SWP2P<PRESET>::flush()
{
    ATOMIC_BLOCK(ATOMIC_RESTORESTATE)
    {
        _rxHead = 0;
        _rxTail = 0;
        _rxCount = 0;
#if SWP2P_ENABLE_BAD_FIFO
        _rxBadHead = 0;
        _rxBadTail = 0;
        _rxBadCount = 0;
#endif
    }
}

template <DataPreset PRESET>
inline bool SWP2P<PRESET>::isSending() const
{
    return GET_FLAG(FLAG_IS_SENDING);
}

template <DataPreset PRESET>
inline bool SWP2P<PRESET>::isBusy() const
{
    return GET_FLAG(FLAG_IS_BUSY);
}

template <DataPreset PRESET>
inline bool SWP2P<PRESET>::isAckFailed()
{
    bool failed = GET_FLAG(FLAG_ACK_FAILED);
    CLR_FLAG(FLAG_ACK_FAILED);
    return failed;
}

#endif
