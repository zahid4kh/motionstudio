#pragma once
#include <QComboBox>
#include <QLabel>

// The server dialogs (Robot API, Modbus, OPC UA) offer "All network
// interfaces". On Windows, the first time a program listens on the network,
// Windows Firewall asks whether to let connections in. This hint, under the
// dialog's port row, says so while that choice is selected (Windows only).
inline QLabel* makeFirewallHint(QComboBox* bind) {
    auto* hint = new QLabel("Windows Firewall asks once whether MotionStudio may accept connections from the "
                            "network. Allow it (private networks are enough), or other machines can't connect.");
    hint->setObjectName("hint");
    hint->setWordWrap(true);
#ifdef Q_OS_WIN
    auto update = [hint, bind] { hint->setVisible(bind->currentData().toBool()); };
    QObject::connect(bind, &QComboBox::currentIndexChanged, hint, update);
    update();
#else
    Q_UNUSED(bind);
    hint->hide();
#endif
    return hint;
}
