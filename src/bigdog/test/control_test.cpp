#include "control.hh"
#include "feedback.hh"
#include <QApplication>
#include <vector>

int main(int argc, char **argv) {
    QApplication app(argc, argv);
    std::vector<int> sent;
    ControlWindow window([&](int code){ sent.push_back(code); });
    auto key = [&](int code, bool down) {
        QKeyEvent event(down ? QEvent::KeyPress : QEvent::KeyRelease, code, Qt::NoModifier);
        app.sendEvent(&window, &event);
    };
    for (int i=1; i<=9; ++i) {
        if (validCommand(i)) return 1;
        key('0'+i,true);
        key('0'+i,false);
    }
    for (char c : std::string("WSAD")) {
        key(c,true);
        key(c,false);
    }
    return sent != std::vector<int>{10,0,11,0,12,0,13,0};
}
