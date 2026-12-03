#pragma once
#include <QDialog>
#include <QListWidget>
#include <QLabel>
#include "core/Catalog.h"

// Picks a starter project (Templates: replaces the scene) or a component
// to insert into the current scene (Components: the library)
class TemplateDialog : public QDialog {
    Q_OBJECT
public:
    enum class Kind { Templates, Components };
    explicit TemplateDialog(QWidget* parent = nullptr, Kind kind = Kind::Templates);

    // Returns the Qt resource path of the choice, e.g. ":/templates/robotic_arm.mstudio"
    QString selectedPath() const;
    QString selectedName() const;

private:
    using TemplateInfo = catalog::Entry;

    void populate();
    void onItemChanged(QListWidgetItem* item);

    QListWidget* m_list  = nullptr;
    QLabel*      m_desc  = nullptr;
    const QList<TemplateInfo>* m_items = nullptr;
};
