import io

path = r"C:\Users\ASUS\Desktop\MyCAM\src\app\MainWindow.cpp"

with io.open(path, "r", encoding="utf-8") as f:
    lines = f.read().split("\n")

# Find the line that starts the "grammar is fine" branch.
target = None
for i, line in enumerate(lines):
    if line.strip() == "if (result.ok && result.warningCount == 0)":
        target = i
        break

if target is None:
    raise SystemExit("anchor not found")

block = '''    // A hand-edited program that no longer matches the path: report the difference
    // PROMINENTLY, before the "grammar is fine" branch can claim all is well.
    //
    // Printing "校验通过" in green while the file differs by 2 mm would be exactly the
    // reassuring lie this check exists to prevent.
    if (m_gcodeEdited && haveRunoff && !runoff.ok)
    {
        QString text = reportQ.trimmed();

        text += QStringLiteral("\\n✎ 已手动修改：与原始刀路不同（这是预期的）\\n")
              + QString::fromStdString(runoff.summary);

        int shown = 0;
        for (const RunoffMismatch& m : runoff.mismatches)
        {
            if (shown >= 5)
                break;
            text += QStringLiteral("\\n  行%1 #%2 %3")
                        .arg(m.line < 0 ? 0 : m.line)
                        .arg(m.index)
                        .arg(QString::fromStdString(m.what));
            ++shown;
        }

        m_validationLabel->setStyleSheet(
            QStringLiteral("color:#b9770e; font-family:Consolas,monospace; font-size:11px;"));
        m_validationLabel->setText(text);
        statusBar()->showMessage(
            QStringLiteral("手动修改：语法通过，但位置已改变 %1 mm")
                .arg(runoff.worstDeviation, 0, 'f', 3),
            8000);
        return;
    }

'''.split("\n")

lines = lines[:target] + block + lines[target:]

with io.open(path, "w", encoding="utf-8") as f:
    f.write("\n".join(lines))

print("inserted at line", target + 1)