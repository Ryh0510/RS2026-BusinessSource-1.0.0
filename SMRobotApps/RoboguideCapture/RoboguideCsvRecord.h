#pragma once
#include <QFile>
#include <QList>

namespace roboguide_csv {
inline bool csvRecord(QFile& file, QList<QByteArray>& fields)
{
    fields.clear();
    QByteArray field;
    bool quoted = false;
    while (!file.atEnd()) {
        const auto line = file.readLine();
        for (int i = 0; i < line.size(); ++i) {
            const char ch = line[i];
            if (ch == '"') {
                if (quoted && i+1 < line.size() && line.at(i+1) == '"') { field += '"'; ++i; }
                else quoted = !quoted;
            } else if (ch == ',' && !quoted) {
                fields.append(field.trimmed());
                field.clear();
            } else if (!quoted && (ch == '\n' || ch == '\r')) break;
            else field += ch;
        }
        if (!quoted) { fields.append(field.trimmed()); return true; }
    }
    return false;
}
}
