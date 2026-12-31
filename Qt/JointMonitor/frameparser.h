#ifndef FRAMEPARSER_H
#define FRAMEPARSER_H

#include <QByteArray>
#include <QString>
#include <QVector>

/* 遥测帧（23 字节，小端，RUN 中 25 Hz）：
 *   AA 55 | len=18 | t_ms(u32) | raw(i16, mN·m) | f(i16, mN·m)
 *   | vel(i32, counts/s) | pos(i32, counts) | cur(i16, ‰) | crc16(u16, CCITT)
 * 尾段帧（24 字节，小端，停机后补发的 4 ms/行 缓存）：
 *   AA 55 | len=19 | kind=1 | 同上 18 字节 | crc16(u16, CCITT)
 * crc16 覆盖 [0 .. 3+len)，不包含最后 2 字节 CRC 本身。
 */
struct TelemetryFrame {
    quint32 t_ms      = 0;
    qint16  raw_mNm   = 0;
    qint16  f_mNm     = 0;
    qint32  vel_cps   = 0;
    qint32  pos_cnt   = 0;
    qint16  cur_permil = 0;
};

class FrameParser
{
public:
    QVector<TelemetryFrame> append(const QByteArray &data);
    QVector<TelemetryFrame> takeTailFrames();
    QVector<QString> takeTextLines();

private:
    void feedText(const QByteArray &bytes);

    QByteArray m_buf;
    QByteArray m_line;
    QVector<QString> m_lines;
    QVector<TelemetryFrame> m_tail;

    static quint16 crc16(const quint8 *p, int n);
    static quint16 rdU16(const quint8 *p)
    { return (quint16)((quint16)p[0] | ((quint16)p[1] << 8)); }
    static qint16 rdI16(const quint8 *p)
    { return (qint16)rdU16(p); }
    static quint32 rdU32(const quint8 *p)
    { return (quint32)p[0] | ((quint32)p[1] << 8)
           | ((quint32)p[2] << 16) | ((quint32)p[3] << 24); }
    static qint32 rdI32(const quint8 *p)
    { return (qint32)rdU32(p); }
};

#endif // FRAMEPARSER_H
