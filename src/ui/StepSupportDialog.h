#pragma once
#include <QDialog>
#include <QElapsedTimer>
#include <QString>

class ComponentManager;
class QLabel;
class QProgressBar;
class QPushButton;

// Tools › STEP Import Support: shows where STEP import comes from and, on
// Windows, installs OpenCASCADE from inside the app (ComponentManager), uses
// an existing installation, checks, repairs or removes it. Linux builds only
// show "built in" or "not available". `components` may be null there.
class StepSupportDialog : public QDialog {
    Q_OBJECT
public:
    explicit StepSupportDialog(ComponentManager* components, QWidget* parent = nullptr);

    // Importing without OpenCASCADE: asks whether to install it and does, in
    // this dialog. True when STEP import is ready afterwards, so the caller
    // carries on with the same file. Without the installer: shows why STEP
    // import is unavailable and returns false.
    static bool offerInstall(ComponentManager* components, QWidget* parent);

    void startInstall();

protected:
    void reject() override;

private:
    enum class Mode { Status, Installing, Failed };
    void refresh();
    void useExisting();
    void checkFiles();
    void remove();
    void onProgress(int stage, qint64 done, qint64 total);
    void onFinished(bool ok, const QString& message);
    bool fromComponents() const;   // the OCCT in use is the one installed here

    ComponentManager* m_components;
    Mode m_mode = Mode::Status;
    QString m_failure;
    QString m_note;    // what the last action did, under the state
    QString m_noteTone;   // "ok", "error" or empty

    QLabel* m_state = nullptr;
    QLabel* m_about = nullptr;
    QLabel* m_noteLabel = nullptr;
    QLabel* m_stage = nullptr;
    QProgressBar* m_bar = nullptr;
    QLabel* m_rate = nullptr;
    QPushButton* m_install = nullptr;
    QPushButton* m_existing = nullptr;
    QPushButton* m_openFolder = nullptr;
    QPushButton* m_check = nullptr;
    QPushButton* m_repair = nullptr;
    QPushButton* m_remove = nullptr;
    QPushButton* m_retry = nullptr;
    QPushButton* m_copy = nullptr;
    QPushButton* m_cancel = nullptr;
    QPushButton* m_close = nullptr;

    QElapsedTimer m_clock;
    qint64 m_firstBytes = -1;
};
