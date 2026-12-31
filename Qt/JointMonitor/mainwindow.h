#ifndef MAINWINDOW_H
#define MAINWINDOW_H

#include <QMainWindow>
#include <QVector>
#include <QPointF>
#include <QElapsedTimer>
#include <QtCharts/QChartView>
#include <QtCharts/QChart>
#include <QtCharts/QLineSeries>
#include <QtCharts/QValueAxis>

#include "frameparser.h"

QT_CHARTS_USE_NAMESPACE

class QComboBox;
class QPushButton;
class QLabel;
class QPlainTextEdit;
class QSerialPort;

/* 一个曲线面板：1~2 条曲线，共用时间横轴，滚动显示最近 20 s */
class ChartPanel : public QChartView
{
    Q_OBJECT
public:
    ChartPanel(const QString &title,
               const QStringList &names,
               const QList<QColor> &colors,
               const QString &yUnit,
               QWidget *parent = nullptr);
    void addPoint(double t, const QVector<double> &ys);
    void clear();

private:
    void rescale(double t, bool force);

    QChart *m_chart;
    QValueAxis *m_axX;
    QValueAxis *m_axY;
    QVector<QLineSeries *> m_series;
    QVector<QVector<QPointF>> m_points;
    double m_lastScaleT = -1e9;
};

class MainWindow : public QMainWindow
{
    Q_OBJECT
public:
    explicit MainWindow(QWidget *parent = nullptr);
    ~MainWindow();

private slots:
    void onRefreshPorts();
    void onConnectClicked();
    void onStartClicked();
    void onStopClicked();
    void onClear();
    void onExport();
    void onReadyRead();
    void onUpdateStats();

private:
    void handleFrame(const TelemetryFrame &f);
    void logText(const QString &line);
    void sendCmd(const QByteArray &cmd);
    void setConnectedUi(bool on);

    QComboBox *m_portBox = nullptr;
    QComboBox *m_baudBox = nullptr;
    QPushButton *m_btnConnect = nullptr;
    QPushButton *m_btnStart = nullptr;
    QPushButton *m_btnStop = nullptr;
    QPushButton *m_btnClear = nullptr;
    QPushButton *m_btnExport = nullptr;
    QLabel *m_lblConn = nullptr;
    QLabel *m_lblStats = nullptr;
    QPlainTextEdit *m_log = nullptr;

    QSerialPort *m_ser = nullptr;
    FrameParser m_parser;

    ChartPanel *m_chTau = nullptr;
    ChartPanel *m_chVel = nullptr;
    ChartPanel *m_chPos = nullptr;
    ChartPanel *m_chCur = nullptr;

    QVector<TelemetryFrame> m_frames;
    QVector<TelemetryFrame> m_tailFrames;   /* 停机后补发的尾段（不画实时图） */
    quint32 m_lastTms = 0;
    bool    m_hasLast = false;

    QElapsedTimer m_statTimer;
    int m_fpsCnt = 0;
};

#endif // MAINWINDOW_H
