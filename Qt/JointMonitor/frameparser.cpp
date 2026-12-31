#include "frameparser.h"
#include <QTextCodec>

quint16 FrameParser::crc16(const quint8 *p, int n)
{
    quint16 crc = 0xFFFF;
    for (int i = 0; i < n; ++i) {
        crc ^= (quint16)p[i] << 8;
        for (int b = 0; b < 8; ++b) {
            if (crc & 0x8000)
                crc = (quint16)((crc << 1) ^ 0x1021);
            else
                crc = (quint16)(crc << 1);
        }
    }
    return crc;
}

QVector<TelemetryFrame> FrameParser::append(const QByteArray &data)
{
    QVector<TelemetryFrame> out;
    m_buf.append(data);

    for (;;) {
        int idx = m_buf.indexOf(QByteArray("\xAA\x55", 2));
        if (idx < 0) {
            /* 没有帧头：若不是以 0xAA 结尾，整段当文本；否则保留最后一个 0xAA 等下一包 */
            if (!m_buf.isEmpty() && (quint8)m_buf.at(m_buf.size() - 1) == 0xAA) {
                feedText(m_buf.left(m_buf.size() - 1));
                m_buf = m_buf.right(1);
            } else {
                feedText(m_buf);
                m_buf.clear();
            }
            break;
        }
        if (idx > 0) {
            feedText(m_buf.left(idx));
            m_buf.remove(0, idx);
        }
        if (m_buf.size() < 3) break;

        const int len = (quint8)m_buf.at(2);
        if (len != 18 && len != 19) {  /* 不是我们的帧，跳过帧头继续搜 */
            m_buf.remove(0, 1);
            continue;
        }
        if (m_buf.size() < 3 + len + 2) break;

        const quint8 *p = (const quint8 *)m_buf.constData();
        const quint16 crcCalc = crc16(p, 3 + len);
        const quint16 crcRecv = rdU16(p + 3 + len);
        if (crcCalc != crcRecv) {
            m_buf.remove(0, 1);
            continue;
        }
        if (len == 19 && p[3] != 1) {  /* 未知 kind：当垃圾跳过 */
            m_buf.remove(0, 1);
            continue;
        }

        const quint8 *q = p + ((len == 19) ? 4 : 3);
        TelemetryFrame f;
        f.t_ms       = rdU32(q + 0);
        f.raw_mNm    = rdI16(q + 4);
        f.f_mNm      = rdI16(q + 6);
        f.vel_cps    = rdI32(q + 8);
        f.pos_cnt    = rdI32(q + 12);
        f.cur_permil = rdI16(q + 16);
        if (len == 19) m_tail.append(f);   /* 尾段帧：不进实时曲线 */
        else           out.append(f);

        m_buf.remove(0, 3 + len + 2);
    }
    return out;
}

void FrameParser::feedText(const QByteArray &bytes)
{
    m_line.append(bytes);
    for (;;) {
        int nl = m_line.indexOf('\n');
        if (nl < 0) {
            if (m_line.size() > 1024) m_line.clear();
            break;
        }
        QByteArray s = m_line.left(nl);
        m_line.remove(0, nl + 1);
        if (s.endsWith('\r')) s.chop(1);
        if (!s.isEmpty()) {
            /* 固件 printf 是 GBK（Keil 工程编码），不是 UTF-8 */
            static QTextCodec *gbk = QTextCodec::codecForName("GBK");
            m_lines.append(gbk ? gbk->toUnicode(s) : QString::fromUtf8(s));
        }
    }
}

QVector<QString> FrameParser::takeTextLines()
{
    QVector<QString> r = m_lines;
    m_lines.clear();
    return r;
}

QVector<TelemetryFrame> FrameParser::takeTailFrames()
{
    QVector<TelemetryFrame> r = m_tail;
    m_tail.clear();
    return r;
}
