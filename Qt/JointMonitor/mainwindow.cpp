#include "mainwindow.h"

#include <QApplication>
#include <QWidget>
#include <QVBoxLayout>
#include <QHBoxLayout>
#include <QGridLayout>
#include <QComboBox>
#include <QPushButton>
#include <QLabel>
#include <QPlainTextEdit>
#include <QStatusBar>
#include <QTimer>
#include <QFileDialog>
#include <QFile>
#include <QTextStream>
#include <QMessageBox>
#include <QSerialPort>
#include <QSerialPortInfo>
#include <QPen>
#include <QPainter>
#include <QtMath>

namespace {
const double VEL_TO_RADS = 1.0 / 83443.0;    // counts/s -> rad/s
const double POS_TO_DEG  = 360.0 / 524288.0; // counts   -> deg
const int    MAX_POINTS  = 700;              // 20s @ 25Hz 再留余量
const int    TRIM_POINTS = 150;

bool writeFramesCsv(const QString &path, const QVector<TelemetryFrame> &frames)
{
    QFile f(path);
    if (!f.open(QIODevice::WriteOnly | QIODevice::Text)) {
        QMessageBox::warning(nullptr, QStringLiteral("失败"), f.errorString());
        return false;
    }
    QTextStream ts(&f);
    ts << "t_ms,raw_Nm,f_Nm,vel_rads,pos_deg,cur_permil\n";
    for (const TelemetryFrame &fr : frames) {
        ts << fr.t_ms << ','
           << QString::number(fr.raw_mNm / 1000.0, 'f', 4) << ','
           << QString::number(fr.f_mNm / 1000.0, 'f', 4) << ','
           << QString::number(fr.vel_cps * VEL_TO_RADS, 'f', 4) << ','
           << QString::number(fr.pos_cnt * POS_TO_DEG, 'f', 3) << ','
           << fr.cur_permil << '\n';
    }
    f.close();
    return true;
}
}

/* =========================== ChartPanel =========================== */

ChartPanel::ChartPanel(const QString &title,
                       const QStringList &names,
                       const QList<QColor> &colors,
                       const QString &yUnit,
                       QWidget *parent)
    : QChartView(parent)
{
    m_chart = new QChart();
    m_chart->setTitle(title);
    m_chart->setAnimationOptions(QChart::NoAnimation);
    m_chart->legend()->setVisible(true);
    m_chart->legend()->setAlignment(Qt::AlignBottom);
    m_chart->setMargins(QMargins(4, 4, 4, 4));

    for (int i = 0; i < names.size(); ++i) {
        QLineSeries *s = new QLineSeries(this);
        s->setName(names.at(i));
        s->setPen(QPen(colors.value(i, Qt::blue), 1.6));
        m_chart->addSeries(s);
        m_series.append(s);
        m_points.append(QVector<QPointF>());
    }

    m_axX = new QValueAxis(this);
    m_axX->setTitleText(QStringLiteral("t (s)"));
    m_axX->setLabelFormat("%.1f");
    m_axX->setTickCount(5);
    m_axY = new QValueAxis(this);
    m_axY->setTitleText(yUnit);
    m_axY->setLabelFormat("%.3f");
    m_axY->setTickCount(5);

    m_chart->addAxis(m_axX, Qt::AlignBottom);
    m_chart->addAxis(m_axY, Qt::AlignLeft);
    for (int i = 0; i < m_series.size(); ++i) {
        m_series.at(i)->attachAxis(m_axX);
        m_series.at(i)->attachAxis(m_axY);
    }

    setChart(m_chart);
    setRenderHint(QPainter::Antialiasing, true);
    setMinimumHeight(200);
}

void ChartPanel::addPoint(double t, const QVector<double> &ys)
{
    const int n = qMin(m_series.size(), ys.size());
    for (int i = 0; i < n; ++i) {
        m_series.at(i)->append(t, ys.at(i));
        m_points[i].append(QPointF(t, ys.at(i)));
        while (m_points[i].size() > MAX_POINTS) {
            m_points[i].remove(0, TRIM_POINTS);
            if (m_series.at(i)->count() > TRIM_POINTS)
                m_series.at(i)->removePoints(0, TRIM_POINTS);
        }
    }
    rescale(t, (t - m_lastScaleT) > 0.2);
}

void ChartPanel::rescale(double t, bool force)
{
    if (!force) return;
    m_lastScaleT = t;

    bool has = false;
    double yMin = 0.0, yMax = 0.0;
    for (int i = 0; i < m_points.size(); ++i) {
        for (const QPointF &p : m_points.at(i)) {
            if (!has) { yMin = yMax = p.y(); has = true; }
            else { yMin = qMin(yMin, p.y()); yMax = qMax(yMax, p.y()); }
        }
    }
    if (!has) return;

    double span = yMax - yMin;
    if (span < 1e-6) {
        span = qMax(1e-3, qAbs(yMax) * 0.05);
        yMin -= span;
        yMax += span;
    } else {
        yMin -= span * 0.08;
        yMax += span * 0.08;
    }

    const double xMin = t - 20.0;
    m_axX->setRange(xMin, t);
    m_axY->setRange(yMin, yMax);
}

void ChartPanel::clear()
{
    for (int i = 0; i < m_series.size(); ++i) {
        m_series.at(i)->clear();
        m_points[i].clear();
    }
}

/* =========================== MainWindow =========================== */

MainWindow::MainWindow(QWidget *parent)
    : QMainWindow(parent)
{
    setWindowTitle(QStringLiteral("关节模组 SFC 在线监视 (JointMonitor)"));
    resize(1280, 820);

    /* ---- 顶部工具条 ---- */
    QWidget *top = new QWidget(this);
    QHBoxLayout *h = new QHBoxLayout(top);
    h->setContentsMargins(8, 6, 8, 6);

    h->addWidget(new QLabel(QStringLiteral("串口:"), top));
    m_portBox = new QComboBox(top);
    m_portBox->setMinimumWidth(140);
    h->addWidget(m_portBox);

    QPushButton *btnRefresh = new QPushButton(QStringLiteral("刷新"), top);
    connect(btnRefresh, &QPushButton::clicked, this, &MainWindow::onRefreshPorts);
    h->addWidget(btnRefresh);

    h->addWidget(new QLabel(QStringLiteral("波特率:"), top));
    m_baudBox = new QComboBox(top);
    m_baudBox->addItems(QStringList() << "115200" << "460800" << "921600");
    h->addWidget(m_baudBox);

    m_btnConnect = new QPushButton(QStringLiteral("连接"), top);
    connect(m_btnConnect, &QPushButton::clicked, this, &MainWindow::onConnectClicked);
    h->addWidget(m_btnConnect);

    h->addSpacing(16);
    m_btnStart = new QPushButton(QStringLiteral("START"), top);
    m_btnStop  = new QPushButton(QStringLiteral("STOP"), top);
    m_btnClear = new QPushButton(QStringLiteral("清空曲线"), top);
    m_btnExport = new QPushButton(QStringLiteral("导出 CSV"), top);
    connect(m_btnStart,  &QPushButton::clicked, this, &MainWindow::onStartClicked);
    connect(m_btnStop,   &QPushButton::clicked, this, &MainWindow::onStopClicked);
    connect(m_btnClear,  &QPushButton::clicked, this, &MainWindow::onClear);
    connect(m_btnExport, &QPushButton::clicked, this, &MainWindow::onExport);
    h->addWidget(m_btnStart);
    h->addWidget(m_btnStop);
    h->addWidget(m_btnClear);
    h->addWidget(m_btnExport);
    h->addStretch(1);

    m_lblConn = new QLabel(QStringLiteral("未连接"), top);
    h->addWidget(m_lblConn);

    /* ---- 2x2 曲线区 ---- */
    QGridLayout *grid = new QGridLayout();
    grid->setSpacing(4);

    m_chTau = new ChartPanel(QStringLiteral("力矩"),
                             QStringList() << QStringLiteral("raw") << QStringLiteral("f (重力补偿后)"),
                             QList<QColor>() << QColor(0, 114, 189) << QColor(217, 83, 25),
                             QStringLiteral("N·m"));
    m_chVel = new ChartPanel(QStringLiteral("速度指令"),
                             QStringList() << QStringLiteral("vel"),
                             QList<QColor>() << QColor(0, 150, 80),
                             QStringLiteral("rad/s"));
    m_chPos = new ChartPanel(QStringLiteral("位置"),
                             QStringList() << QStringLiteral("pos"),
                             QList<QColor>() << QColor(140, 80, 200),
                             QStringLiteral("deg"));
    m_chCur = new ChartPanel(QStringLiteral("电流"),
                             QStringList() << QStringLiteral("cur"),
                             QList<QColor>() << QColor(200, 120, 0),
                             QStringLiteral("‰"));

    grid->addWidget(m_chTau, 0, 0);
    grid->addWidget(m_chVel, 0, 1);
    grid->addWidget(m_chPos, 1, 0);
    grid->addWidget(m_chCur, 1, 1);

    /* ---- 日志框 ---- */
    m_log = new QPlainTextEdit(this);
    m_log->setReadOnly(true);
    m_log->setMaximumBlockCount(2000);
    m_log->setFixedHeight(120);
    m_log->setPlaceholderText(QStringLiteral("串口文本输出（ADM/SFC 日志、dump）会显示在这里"));

    QWidget *central = new QWidget(this);
    QVBoxLayout *v = new QVBoxLayout(central);
    v->setContentsMargins(0, 0, 0, 0);
    v->addWidget(top);
    v->addLayout(grid, 1);
    v->addWidget(m_log);
    setCentralWidget(central);

    m_lblStats = new QLabel(QStringLiteral("等待数据…"), this);
    statusBar()->addWidget(m_lblStats, 1);

    /* ---- 串口 ---- */
    m_ser = new QSerialPort(this);
    connect(m_ser, &QSerialPort::readyRead, this, &MainWindow::onReadyRead);

    onRefreshPorts();
    setConnectedUi(false);

    m_statTimer.start();
    QTimer *tm = new QTimer(this);
    connect(tm, &QTimer::timeout, this, &MainWindow::onUpdateStats);
    tm->start(1000);
}

MainWindow::~MainWindow()
{
    if (m_ser && m_ser->isOpen()) m_ser->close();
}

void MainWindow::onRefreshPorts()
{
    const QString cur = m_portBox ? m_portBox->currentText() : QString();
    m_portBox->clear();
    const QList<QSerialPortInfo> list = QSerialPortInfo::availablePorts();
    for (const QSerialPortInfo &pi : list) {
        QString text = pi.portName();
        if (!pi.description().isEmpty()) text += " - " + pi.description();
        m_portBox->addItem(pi.portName(), text);
    }
    int idx = -1;
    for (int i = 0; i < m_portBox->count(); ++i)
        if (m_portBox->itemText(i) == cur && !cur.isEmpty()) { idx = i; break; }
    if (idx < 0) {
        for (int i = 0; i < m_portBox->count(); ++i)
            if (m_portBox->itemText(i) == "COM6") { idx = i; break; }
    }
    if (idx >= 0) m_portBox->setCurrentIndex(idx);
}

void MainWindow::setConnectedUi(bool on)
{
    m_btnConnect->setText(on ? QStringLiteral("断开") : QStringLiteral("连接"));
    m_portBox->setEnabled(!on);
    m_baudBox->setEnabled(!on);
    m_btnStart->setEnabled(on);
    m_btnStop->setEnabled(on);
}

void MainWindow::onConnectClicked()
{
    if (m_ser->isOpen()) {
        m_ser->close();
        setConnectedUi(false);
        m_lblConn->setText(QStringLiteral("未连接"));
        m_log->appendPlainText(QStringLiteral("[APP] 已断开"));
        return;
    }

    const QString port = m_portBox->currentText();
    if (port.isEmpty()) {
        QMessageBox::warning(this, QStringLiteral("提示"), QStringLiteral("没有可用的串口"));
        return;
    }

    m_ser->setPortName(port);
    m_ser->setBaudRate(m_baudBox->currentText().toInt());
    m_ser->setDataBits(QSerialPort::Data8);
    m_ser->setParity(QSerialPort::NoParity);
    m_ser->setStopBits(QSerialPort::OneStop);
    m_ser->setFlowControl(QSerialPort::NoFlowControl);

    if (!m_ser->open(QIODevice::ReadWrite)) {
        QMessageBox::warning(this, QStringLiteral("打开失败"),
                             QStringLiteral("无法打开 %1：%2").arg(port, m_ser->errorString()));
        return;
    }
    m_parser = FrameParser();
    m_lblConn->setText(QStringLiteral("已连接 %1 @ %2").arg(port, m_baudBox->currentText()));
    setConnectedUi(true);
    m_log->appendPlainText(QStringLiteral("[APP] 已打开 %1 @ %2").arg(port, m_baudBox->currentText()));
}

void MainWindow::sendCmd(const QByteArray &cmd)
{
    if (!m_ser->isOpen()) return;
    m_ser->write(cmd);
    m_log->appendPlainText(QStringLiteral(">>> ") + QString::fromLatin1(cmd).trimmed());
}

void MainWindow::onStartClicked()
{
    sendCmd("START\n");
}

void MainWindow::onStopClicked()
{
    sendCmd("STOP\n");
}

void MainWindow::onClear()
{
    m_chTau->clear();
    m_chVel->clear();
    m_chPos->clear();
    m_chCur->clear();
    m_frames.clear();
    m_tailFrames.clear();
    m_hasLast = false;
    m_lblStats->setText(QStringLiteral("已清空"));
}

void MainWindow::onExport()
{
    if (m_frames.isEmpty() && m_tailFrames.isEmpty()) {
        QMessageBox::information(this, QStringLiteral("提示"), QStringLiteral("还没有数据"));
        return;
    }
    QString path = QFileDialog::getSaveFileName(this, QStringLiteral("导出 CSV"),
                                                QStringLiteral("sfc_trace.csv"),
                                                QStringLiteral("CSV 文件 (*.csv)"));
    if (path.isEmpty()) return;

    if (!m_frames.isEmpty() && writeFramesCsv(path, m_frames))
        m_log->appendPlainText(QStringLiteral("[APP] 已导出 %1 帧 -> %2").arg(m_frames.size()).arg(path));

    if (!m_tailFrames.isEmpty()) {
        QString tailPath = path;
        if (tailPath.endsWith(QStringLiteral(".csv"), Qt::CaseInsensitive))
            tailPath.chop(4);
        tailPath += QStringLiteral("_tail.csv");
        if (writeFramesCsv(tailPath, m_tailFrames))
            m_log->appendPlainText(QStringLiteral("[APP] 尾段 %1 帧（4 ms/行）-> %2")
                                   .arg(m_tailFrames.size()).arg(tailPath));
    }
}

void MainWindow::onReadyRead()
{
    const QByteArray d = m_ser->readAll();
    if (d.isEmpty()) return;

    const QVector<TelemetryFrame> frames = m_parser.append(d);
    for (const TelemetryFrame &f : frames) handleFrame(f);

    const QVector<TelemetryFrame> tails = m_parser.takeTailFrames();
    if (!tails.isEmpty()) {
        if (m_tailFrames.isEmpty())
            m_log->appendPlainText(QStringLiteral("[APP] 收到停机尾段（4 ms/行），不画实时图；导出 CSV 时另存 *_tail.csv"));
        m_tailFrames += tails;
    }

    const QVector<QString> lines = m_parser.takeTextLines();
    for (const QString &l : lines) logText(l);
}

void MainWindow::handleFrame(const TelemetryFrame &f)
{
    m_frames.append(f);
    if (m_frames.size() > 300000) m_frames.remove(0, 10000);

    /* 时间轴：优先用帧里的 t_ms；若 0 则用本地计时 */
    double t = f.t_ms / 1000.0;
    if (t <= 0.0) t = m_statTimer.elapsed() / 1000.0;

    const double tauRaw = f.raw_mNm / 1000.0;
    const double tauF   = f.f_mNm / 1000.0;
    const double vel    = f.vel_cps * VEL_TO_RADS;
    const double pos    = f.pos_cnt * POS_TO_DEG;

    m_chTau->addPoint(t, QVector<double>() << tauRaw << tauF);
    m_chVel->addPoint(t, QVector<double>() << vel);
    m_chPos->addPoint(t, QVector<double>() << pos);
    m_chCur->addPoint(t, QVector<double>() << (double)f.cur_permil);

    m_lastTms = f.t_ms;
    m_hasLast = true;
    ++m_fpsCnt;
}

void MainWindow::logText(const QString &line)
{
    /* 兼容 ASCII 过渡格式：[T] t_ms,raw_mNm,f_mNm,vel_cps,pos_cnt,cur_permil */
    if (line.startsWith(QStringLiteral("[T]"))) {
        const QString rest = line.mid(3).trimmed();
        const QStringList p = rest.split(',');
        if (p.size() >= 6) {
            TelemetryFrame f;
            f.t_ms       = p.at(0).trimmed().toUInt();
            f.raw_mNm    = (qint16)p.at(1).trimmed().toInt();
            f.f_mNm      = (qint16)p.at(2).trimmed().toInt();
            f.vel_cps    = p.at(3).trimmed().toInt();
            f.pos_cnt    = p.at(4).trimmed().toInt();
            f.cur_permil = (qint16)p.at(5).trimmed().toInt();
            handleFrame(f);
            return;
        }
    }
    m_log->appendPlainText(line);
}

void MainWindow::onUpdateStats()
{
    const int fps = m_fpsCnt;
    m_fpsCnt = 0;
    if (m_hasLast) {
        const int cur = !m_frames.isEmpty() ? (int)m_frames.last().cur_permil
                                            : (!m_tailFrames.isEmpty() ? (int)m_tailFrames.last().cur_permil : 0);
        m_lblStats->setText(QStringLiteral("帧率 %1 Hz  |  已收 %2 帧  |  t = %3 s  |  最近 cur = %4 ‰  |  尾段 %5 帧")
                            .arg(fps)
                            .arg(m_frames.size())
                            .arg(m_lastTms / 1000.0, 0, 'f', 2)
                            .arg(cur)
                            .arg(m_tailFrames.size()));
    }
}
