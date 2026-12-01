#pragma once

class QAbstractButton;
class QComboBox;
class QDialogButtonBox;
class QDockWidget;
class QFormLayout;
class QGridLayout;
class QLabel;
class QListWidget;
class QListWidgetItem;
class QMainWindow;
class QPushButton;
class QScrollArea;
class QString;
class QWidget;

namespace robot_qt_viewer
{
    enum class UiActionRole
    {
        Standard,
        Primary,
        Accent,
        Destructive
    };

    QLabel* makePanelTitle(const QString& text, QWidget* parent);
    void makeHorizontallyCompressible(QWidget* widget);
    void widenDockForScrollContents(QMainWindow& window, QDockWidget& dock, const QScrollArea& scroll);
    void configureInspectorButton(QPushButton* button);
    void configureActionButton(QAbstractButton* button, UiActionRole role);
    void configureInspectorToggle(QAbstractButton* button);
    void configureDialogButtonBox(QDialogButtonBox* buttonBox);
    void configureInspectorGrid(QGridLayout* layout);
    void configureInspectorForm(QFormLayout* form);
    void configureInspectorList(QListWidget* list, bool alternatingRows = false, bool uniformItems = true);
    void configureInspectorCombo(QComboBox* combo, int minimumContentsLength = 8);
    void configureInspectorEntityCombo(QComboBox* combo, int minimumContentsLength = 12);
    QListWidgetItem* addInspectorListItem(QListWidget* list, const QString& text);
}

