#include "frameparser.h"
#include <cstdio>
#include <cstring>

int main(int argc, char **argv)
{
    if (argc < 2) return 1;
    QByteArray raw = QByteArray::fromHex(argv[1]);
    FrameParser p;
    QVector<TelemetryFrame> fs = p.append(raw);
    for (const TelemetryFrame &f : fs) {
        printf("FRAME t=%u raw=%d f=%d vel=%d pos=%d cur=%d\n",
               f.t_ms, (int)f.raw_mNm, (int)f.f_mNm, (int)f.vel_cps,
               (int)f.pos_cnt, (int)f.cur_permil);
    }
    QVector<TelemetryFrame> tails = p.takeTailFrames();
    for (const TelemetryFrame &f : tails) {
        printf("TAIL t=%u raw=%d f=%d vel=%d pos=%d cur=%d\n",
               f.t_ms, (int)f.raw_mNm, (int)f.f_mNm, (int)f.vel_cps,
               (int)f.pos_cnt, (int)f.cur_permil);
    }
    QVector<QString> ls = p.takeTextLines();
    for (const QString &s : ls)
        printf("TEXT %s\n", s.toUtf8().constData());
    return 0;
}
