#include "TemplateDialog.h"
#include <QVBoxLayout>
#include <QHBoxLayout>
#include <QDialogButtonBox>
#include <QPushButton>
#include "Theme.h"
#include "core/Catalog.h"

TemplateDialog::TemplateDialog(QWidget* parent, Kind kind) : QDialog(parent) {
    const bool components = kind == Kind::Components;
    m_items = components ? &catalog::components() : &catalog::templates();
    setWindowTitle(components ? "Insert Component" : "Open Template");
    setMinimumSize(540, 420);

    auto* vb = new QVBoxLayout(this);
    vb->setSpacing(10);
    vb->setContentsMargins(18, 16, 18, 16);

    auto* header = new QLabel(components ? "Insert a component into the scene" : "Choose a template to explore");
    header->setObjectName("dialogTitle");
    vb->addWidget(header);
    auto* sub = new QLabel(components
        ? "It is added at the centre of the view with its actuators and sensors. Names that are already "
          "used get a suffix (J1 → J1_2), and its expressions follow."
        : "Each one is a working automation example — load it, then press Play.");
    sub->setWordWrap(true);
    sub->setObjectName("hint");
    vb->addWidget(sub);

    m_list = new QListWidget(this);
    m_list->setObjectName("templateList");
    m_list->setIconSize(QSize(18, 18));
    m_list->setMinimumHeight(190);
    vb->addWidget(m_list);

    m_desc = new QLabel(this);
    m_desc->setObjectName("templateDesc");
    m_desc->setWordWrap(true);
    m_desc->setAlignment(Qt::AlignTop | Qt::AlignLeft);
    m_desc->setText("Select a template above to see its description.");
    vb->addWidget(m_desc);

    auto* btns = new QDialogButtonBox(QDialogButtonBox::Ok | QDialogButtonBox::Cancel, this);
    btns->button(QDialogButtonBox::Ok)->setText(components ? "Insert" : "Load Template");
    btns->button(QDialogButtonBox::Ok)->setIcon(Theme::icon(components ? "package" : "layout-template", Theme::Tint::OnAccent));
    btns->button(QDialogButtonBox::Ok)->setDefault(true);
    btns->button(QDialogButtonBox::Ok)->setEnabled(false);
    vb->addWidget(btns);

    populate();

    connect(m_list, &QListWidget::currentItemChanged, this,
        [this, btns](QListWidgetItem* item, QListWidgetItem*){
            onItemChanged(item);
            btns->button(QDialogButtonBox::Ok)->setEnabled(item != nullptr);
        });
    connect(m_list, &QListWidget::itemDoubleClicked, this, &TemplateDialog::accept);
    connect(btns, &QDialogButtonBox::accepted, this, &TemplateDialog::accept);
    connect(btns, &QDialogButtonBox::rejected, this, &TemplateDialog::reject);
}

void TemplateDialog::populate() {
    for(int i = 0; i < m_items->size(); ++i){
        auto* item = new QListWidgetItem(Theme::icon(m_items->at(i).icon), m_items->at(i).name, m_list);
        item->setData(Qt::UserRole, i);
    }
}

void TemplateDialog::onItemChanged(QListWidgetItem* item) {
    if(!item){ m_desc->setText("Select a template above to see its description."); return; }
    int idx = item->data(Qt::UserRole).toInt();
    if(idx < 0 || idx >= m_items->size()) return;
    m_desc->setText(m_items->at(idx).description);
}

QString TemplateDialog::selectedPath() const {
    auto* item = m_list->currentItem();
    if(!item) return {};
    int idx = item->data(Qt::UserRole).toInt();
    if(idx < 0 || idx >= m_items->size()) return {};
    return m_items->at(idx).path;
}

QString TemplateDialog::selectedName() const {
    auto* item = m_list->currentItem();
    return item ? item->text() : QString();
}
