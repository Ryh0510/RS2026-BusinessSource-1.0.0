#include "PaintingAnalysisDialogService.h"
#include "CoatingAnalysisLanguage.h"

#include <QDir>
#include <QFileDialog>
#include <QFileInfo>
#include <QMessageBox>
#include <QPushButton>

namespace robot_qt_viewer
{
    QString PaintingAnalysisDialogService::selectSpeedResultFile(QWidget* parent, const QString& sourcePath,
        const QString& languageCode, QString& format)
    {
        const auto tr = [&](const char* label) { return coatingAnalysisTranslate(languageCode, QString::fromLatin1(label)); };
        struct Choice { QString filter; QString format; QString suffix; };
        const Choice choices[] = {
            {tr("Speed Matrix CSV") + " (*.csv)", "csv", "csv"},
            {tr("Timed Trajectory") + " (*.txt)", "txt", "txt"},
            {tr("PAQ Trajectory") + " (*.paq.txt *.paq *.txt)", "paq", "paq.txt"},
            {tr("ABB RAPID Module") + " (*.mod)", "mod", "mod"},
            {tr("FANUC LS Program") + " (*.ls)", "ls", "ls"}
        };
        const QFileInfo source(sourcePath);
        QFileDialog dialog(parent, tr("Export Speed Optimization Result"));
        dialog.setAcceptMode(QFileDialog::AcceptSave);
        QStringList filters;
        for(const auto& choice : choices) filters.append(choice.filter);
        dialog.setNameFilters(filters);
        const auto& initial = source.suffix().compare("ls", Qt::CaseInsensitive) == 0 ? choices[4] : choices[0];
        dialog.selectNameFilter(initial.filter);
        dialog.setDefaultSuffix(initial.suffix);
        if(!sourcePath.isEmpty()) dialog.setDirectory(source.absoluteDir());
        dialog.selectFile(sourcePath.isEmpty() ? QStringLiteral("optimized_speed") : source.completeBaseName() + "_speed_opt");
        QObject::connect(&dialog, &QFileDialog::filterSelected, &dialog, [&](const QString& filter) {
            for(const auto& choice : choices)
                if(choice.filter == filter) dialog.setDefaultSuffix(choice.suffix);
        });
        if(dialog.exec() != QDialog::Accepted || dialog.selectedFiles().isEmpty()) return {};
        const int index = filters.indexOf(dialog.selectedNameFilter());
        if(index < 0) return {};
        const auto& choice = choices[index];
        format = choice.format;
        QString path = dialog.selectedFiles().front();
        const QString suffix = QFileInfo(path).suffix().toLower();
        if(suffix == format || (format == "paq" && suffix == "txt")) return path;

        // Qt's native and widget dialogs can keep a previous suffix when the filter changes.
        if(path.endsWith(".paq.txt", Qt::CaseInsensitive)) path.chop(8);
        else if(QStringList{"csv", "txt", "paq", "mod", "ls"}.contains(suffix)) path.chop(suffix.size() + 1);
        path += '.' + choice.suffix;
        if(QFileInfo::exists(path) && QMessageBox::question(parent, dialog.windowTitle(),
               tr("Replace existing file?") + '\n' + path) != QMessageBox::Yes) return {};
        return path;
    }

    QString PaintingAnalysisDialogService::selectModelFile(
        QWidget* parent,
        const QString& title,
        const QString& filter)
    {
        return QFileDialog::getOpenFileName(
            parent,
            title,
            QString(),
            filter);
    }

    bool PaintingAnalysisDialogService::selectModelUnitScale(
        QWidget* parent,
        const QString& modelPath,
        double& scaleToMeters)
    {
        QMessageBox dialog(parent);
        dialog.setWindowTitle(QStringLiteral("Model Unit"));
        dialog.setIcon(QMessageBox::Question);
        dialog.setText(QStringLiteral("Select the coordinate unit of %1.")
            .arg(QFileInfo(modelPath).fileName()));
        dialog.setInformativeText(QStringLiteral(
            "STL and OBJ files usually do not store unit metadata. "
            "Millimeters converts model coordinates to meters; meters keeps them unchanged."));

        QPushButton* millimeterButton = dialog.addButton(
            QStringLiteral("Millimeters (mm)"),
            QMessageBox::AcceptRole);
        QPushButton* meterButton = dialog.addButton(
            QStringLiteral("Meters (m)"),
            QMessageBox::AcceptRole);
        dialog.addButton(QMessageBox::Cancel);
        dialog.setDefaultButton(millimeterButton);
        dialog.exec();

        if(dialog.clickedButton() == millimeterButton) {
            scaleToMeters = 0.001;
            return true;
        }
        if(dialog.clickedButton() == meterButton) {
            scaleToMeters = 1.0;
            return true;
        }
        return false;
    }

    bool PaintingAnalysisDialogService::selectTrajectoryUnitScale(
        QWidget* parent,
        const QString& trajectoryPath,
        double& scaleToMeters)
    {
        QMessageBox dialog(parent);
        dialog.setWindowTitle(QStringLiteral("轨迹单位"));
        dialog.setIcon(QMessageBox::Question);
        dialog.setText(QStringLiteral("请选择轨迹文件 %1 的长度单位。")
            .arg(QFileInfo(trajectoryPath).fileName()));
        dialog.setInformativeText(QStringLiteral(
            "毫米 (mm)：位置和距离乘以 0.001 转换为米；米 (m)：保持不变。"
            "速度、加速度的长度单位同步转换；姿态不变，时间戳按秒读取。"
            "请按文件实际单位选择，模型和轨迹可以使用不同的源单位。"));
        QPushButton* millimeterButton = dialog.addButton(
            QStringLiteral("毫米 (mm)"), QMessageBox::AcceptRole);
        QPushButton* meterButton = dialog.addButton(
            QStringLiteral("米 (m)"), QMessageBox::AcceptRole);
        dialog.addButton(QMessageBox::Cancel);
        dialog.setDefaultButton(millimeterButton);
        dialog.exec();
        if(dialog.clickedButton() == millimeterButton) {
            scaleToMeters = 0.001;
            return true;
        }
        if(dialog.clickedButton() == meterButton) {
            scaleToMeters = 1.0;
            return true;
        }
        return false;
    }

    QString PaintingAnalysisDialogService::selectTrajectoryFile(
        QWidget* parent,
        const QString& title)
    {
        return QFileDialog::getOpenFileName(
            parent,
            title,
            QString(),
            QStringLiteral("Spray Trajectory (*.paq *.txt *.ls *.LS *.mod *.MOD *.ls.mod);;All Files (*.*)"));
    }
}
