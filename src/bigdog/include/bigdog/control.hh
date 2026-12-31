#pragma once
#include <QLabel>
#include <QKeyEvent>
#include <QCloseEvent>
#include <functional>

class ControlWindow : public QLabel {
    std::function<void(int)> send;
    // 只跟踪最后按下的方向键，旧键松开时不能打断新方向。
    int held = 0;
    void stop() {
        held = 0;
        send(0);
    }
public:
    explicit ControlWindow(std::function<void(int)> publish) : send(publish) {
        setWindowTitle("Bigdog · 键盘控制");
        setMargin(24);
        setText("按住移动，松开停车\n\nW 前进    S 后退    A 左转    D 右转\n\n空格 停车    Q 退出");
        setFocusPolicy(Qt::StrongFocus);
    }
    void keyPressEvent(QKeyEvent *e) override {
        if (e->isAutoRepeat()) return;
        int key = e->key();
        int index = QStringLiteral("WSAD").indexOf(QChar(key & 0xffff));
        if (key == Qt::Key_Q) close();
        else if (key == Qt::Key_Space) stop();
        else if (key < 128 && index >= 0) {
            held = key;
            send(10 + index);
        }
    }
    // 忽略系统自动重复产生的释放事件，避免长按时频繁启停。
    void keyReleaseEvent(QKeyEvent *e) override {
        if (!e->isAutoRepeat() && held && held == e->key()) stop();
    }
    void focusOutEvent(QFocusEvent *e) override {
        if (held) stop();
        QLabel::focusOutEvent(e);
    }
    void closeEvent(QCloseEvent *e) override {
        stop();
        e->accept();
    }
};
