#pragma once
#include <QList>
#include <QString>

// What MotionStudio ships with: templates, components and help topics
// (Catalog.cpp). Their files are Qt resources (core.qrc).
namespace catalog {

// Registers core.qrc (a static library's resources need it); cheap to repeat
void initResources();

struct Entry {
    QString name;          // for people
    QString description;
    QString path;          // Qt resource, ":/templates/robot_cell.mstudio"
    QString icon;          // Lucide icon name (Theme::icon)
    QString id() const;    // the file's base name: "robot_cell"
};
const QList<Entry>& templates();     // starter projects: replace the scene
const QList<Entry>& components();    // the library: inserted into the scene
const Entry* findTemplate(const QString& nameOrId);
const Entry* findComponent(const QString& nameOrId);

struct HelpTopic { QString id, title, icon; };
const QList<HelpTopic>& helpTopics();
// The topic's Markdown, or a null string when there is none
QString helpSource(const QString& id);

} // namespace catalog
