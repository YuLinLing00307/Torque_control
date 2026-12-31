QT       += core gui widgets serialport charts
CONFIG   += c++11
TARGET    = JointMonitor
TEMPLATE  = app

SOURCES += main.cpp \
           mainwindow.cpp \
           frameparser.cpp

HEADERS += mainwindow.h \
           frameparser.h

win32-g++ {
    QMAKE_CXXFLAGS += -finput-charset=UTF-8 -fexec-charset=UTF-8
}
