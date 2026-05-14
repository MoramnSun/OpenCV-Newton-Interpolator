QT       += core gui widgets
TARGET = shuzhifenxi
TEMPLATE = app
CONFIG += c++17

# 头文件路径
INCLUDEPATH += I:/qtview/opencv_3.4.2_Qt/include

# 库文件搜索路径
LIBS += -LI:/qtview/opencv_3.4.2_Qt/x86/lib

# 链接核心模块（用正确库名）
LIBS += -lopencv_core342
LIBS += -lopencv_imgcodecs342
LIBS += -lopencv_imgproc342
LIBS += -lopencv_highgui342

SOURCES += main.cpp
