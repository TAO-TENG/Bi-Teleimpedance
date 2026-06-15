// force_display/src/force_display_window.cpp

#include "qt/force_display_window.h"
#include <QDateTime>
#include <QtMath>
#include <QApplication>

// ========== ForceBarWidget 实现 - 单方向力条指示器 ==========

ForceBarWidget::ForceBarWidget(const QString& axisName, QWidget* parent)
    : QWidget(parent), axisName_(axisName) {
    setMinimumSize(200, 250);
    setSizePolicy(QSizePolicy::Expanding, QSizePolicy::Expanding);
    setStyleSheet("background-color: #f5f5f5;");
}

void ForceBarWidget::setForce(double forceN) {
    force_ = forceN;
    update();
}

void ForceBarWidget::setMaxForce(double maxN) {
    maxForce_ = maxN;
    update();
}

void ForceBarWidget::setStale(bool stale) {
    isStale_ = stale;
    update();
}

void ForceBarWidget::setAxisColor(const QColor& color) {
    axisColor_ = color;
    update();
}

void ForceBarWidget::paintEvent(QPaintEvent* event) {
    Q_UNUSED(event);

    QPainter painter(this);
    painter.setRenderHint(QPainter::Antialiasing);

    drawBackground(painter);
    drawScale(painter);
    drawForceBar(painter);
    drawLargeForceValue(painter);  // 改用大数值显示
}

void ForceBarWidget::drawBackground(QPainter& painter) {
    int barWidth = 50;
    int barHeight = height() - 100;
    int barX = (width() - barWidth) / 2;
    int barY = 40;

    // 绘制轴名称
    QFont titleFont = painter.font();
    titleFont.setPointSize(14);
    titleFont.setBold(true);
    painter.setFont(titleFont);
    painter.setPen(axisColor_);
    painter.drawText(QRectF(0, 5, width(), 30), Qt::AlignCenter, axisName_ + " Force");

    // 绘制外框
    painter.setPen(QPen(QColor(150, 150, 150), 2));
    painter.setBrush(QColor(240, 240, 245));
    painter.drawRoundedRect(barX - 5, barY - 5, barWidth + 10, barHeight + 10, 8, 8);

    // 绘制内部背景 - 渐变色区域
    QLinearGradient bgGradient(barX, barY, barX, barY + barHeight);
    bgGradient.setColorAt(0, QColor(200, 50, 50, 80));     // 顶部红色（正向高力）
    bgGradient.setColorAt(0.35, QColor(200, 200, 0, 80)); // 黄色
    bgGradient.setColorAt(0.5, QColor(100, 200, 100, 80)); // 中间绿色（零）
    bgGradient.setColorAt(0.65, QColor(200, 200, 0, 80)); // 黄色
    bgGradient.setColorAt(1, QColor(50, 100, 200, 80));    // 底部蓝色（负向高力）

    painter.setPen(Qt::NoPen);
    painter.setBrush(bgGradient);
    painter.drawRect(barX, barY, barWidth, barHeight);

    // 绘制零线
    int zeroY = barY + barHeight / 2;
    painter.setPen(QPen(QColor(0, 150, 0), 2, Qt::DashLine));
    painter.drawLine(barX - 15, zeroY, barX + barWidth + 15, zeroY);

    // 零线标签
    painter.setPen(QColor(0, 150, 0));
    QFont font = painter.font();
    font.setPointSize(9);
    font.setBold(true);
    painter.setFont(font);
    painter.drawText(QRectF(barX + barWidth + 8, zeroY - 10, 25, 20),
                    Qt::AlignLeft | Qt::AlignVCenter, "0");
}

void ForceBarWidget::drawScale(QPainter& painter) {
    int barWidth = 50;
    int barHeight = height() - 100;
    int barX = (width() - barWidth) / 2;
    int barY = 40;

    QFont font = painter.font();
    font.setPointSize(8);
    font.setBold(false);
    painter.setFont(font);
    painter.setPen(QColor(100, 100, 100));

    // 绘制刻度线
    int numTicks = 10;
    for (int i = 0; i <= numTicks; ++i) {
        double ratio = static_cast<double>(i) / numTicks;
        int y = barY + static_cast<int>(ratio * barHeight);

        // 刻度线
        int tickLength = (i % 2 == 0) ? 8 : 4;
        painter.setPen(QPen(QColor(120, 120, 120), 1));
        painter.drawLine(barX - tickLength, y, barX, y);

        // 刻度值（只在偶数位置显示，跳过中间零点）
        if (i % 2 == 0 && i != numTicks / 2) {
            double forceValue = maxForce_ * (1.0 - 2.0 * ratio);  // 从+maxForce到-maxForce
            QString label = QString("%1").arg(forceValue, 0, 'f', 0);
            painter.setPen(QColor(80, 80, 80));
            painter.drawText(QRectF(barX - 40, y - 8, 30, 16),
                           Qt::AlignRight | Qt::AlignVCenter, label);
        }
    }
}

void ForceBarWidget::drawForceBar(QPainter& painter) {
    int barWidth = 50;
    int barHeight = height() - 100;
    int barX = (width() - barWidth) / 2;
    int barY = 40;
    int zeroY = barY + barHeight / 2;

    if (isStale_) {
        painter.setPen(QColor(150, 150, 150));
        QFont font = painter.font();
        font.setPointSize(20);
        font.setBold(true);
        painter.setFont(font);
        painter.drawText(QRectF(barX, barY, barWidth, barHeight), Qt::AlignCenter, "?");
        return;
    }

    // 限制力的显示范围
    double displayForce = qBound(-maxForce_, force_, maxForce_);
    double ratio = displayForce / maxForce_;  // -1 到 1

    // 计算力条的高度
    int forceBarHeight = static_cast<int>(qAbs(ratio) * barHeight / 2);

    // 根据力的大小确定颜色
    QColor barColor;
    double absRatio = qAbs(ratio);
    if (absRatio < 0.25) {
        barColor = QColor(0, 180, 0);  // 绿色 - 正常
    } else if (absRatio < 0.5) {
        barColor = QColor(180, 180, 0);  // 黄色 - 注意
    } else if (absRatio < 0.75) {
        barColor = QColor(255, 140, 0);  // 橙色 - 警告
    } else {
        barColor = QColor(220, 50, 50);  // 红色 - 危险
    }

    // 绘制力条
    painter.setPen(Qt::NoPen);

    int innerBarWidth = barWidth - 10;
    int innerBarX = barX + 5;

    if (displayForce >= 0) {
        // 正力（向上）- 从零线向上绘制
        QLinearGradient forceGradient(innerBarX, zeroY - forceBarHeight, innerBarX, zeroY);
        forceGradient.setColorAt(0, barColor);
        forceGradient.setColorAt(1, barColor.lighter(140));
        painter.setBrush(forceGradient);
        painter.drawRoundedRect(innerBarX, zeroY - forceBarHeight, innerBarWidth, forceBarHeight, 3, 3);

        // 顶部箭头
        if (forceBarHeight > 15) {
            painter.setBrush(barColor.darker(120));
            QPolygonF arrow;
            int arrowY = zeroY - forceBarHeight;
            int cx = innerBarX + innerBarWidth / 2;
            arrow << QPointF(cx, arrowY - 8)
                  << QPointF(cx - 12, arrowY + 4)
                  << QPointF(cx + 12, arrowY + 4);
            painter.drawPolygon(arrow);
        }
    } else {
        // 负力（向下）- 从零线向下绘制
        QLinearGradient forceGradient(innerBarX, zeroY, innerBarX, zeroY + forceBarHeight);
        forceGradient.setColorAt(0, barColor.lighter(140));
        forceGradient.setColorAt(1, barColor);
        painter.setBrush(forceGradient);
        painter.drawRoundedRect(innerBarX, zeroY, innerBarWidth, forceBarHeight, 3, 3);

        // 底部箭头
        if (forceBarHeight > 15) {
            painter.setBrush(barColor.darker(120));
            QPolygonF arrow;
            int arrowY = zeroY + forceBarHeight;
            int cx = innerBarX + innerBarWidth / 2;
            arrow << QPointF(cx, arrowY + 8)
                  << QPointF(cx - 12, arrowY - 4)
                  << QPointF(cx + 12, arrowY - 4);
            painter.drawPolygon(arrow);
        }
    }

    // 绘制当前值指示线
    int forceY = zeroY - static_cast<int>(ratio * barHeight / 2);
    painter.setPen(QPen(barColor.darker(130), 2));
    painter.drawLine(barX - 3, forceY, barX + barWidth + 3, forceY);

    // 超出范围指示
    if (qAbs(force_) > maxForce_) {
        painter.setPen(QPen(QColor(220, 50, 50), 2));
        QFont font = painter.font();
        font.setPointSize(10);
        font.setBold(true);
        painter.setFont(font);

        if (force_ > 0) {
            painter.drawText(QRectF(barX, barY - 18, barWidth, 15),
                           Qt::AlignCenter, "▲▲");
        } else {
            painter.drawText(QRectF(barX, barY + barHeight + 3, barWidth, 15),
                           Qt::AlignCenter, "▼▼");
        }
    }
}

void ForceBarWidget::drawLargeForceValue(QPainter& painter) {
    int barWidth = 50;
    int barHeight = height() - 100;
    int barX = (width() - barWidth) / 2;
    int barY = 40;
    int zeroY = barY + barHeight / 2;

    // 确定颜色
    QColor valueColor;
    if (isStale_) {
        valueColor = QColor(150, 150, 150);
    } else {
        double absRatio = qAbs(force_) / maxForce_;
        if (absRatio < 0.25) {
            valueColor = QColor(0, 160, 0);
        } else if (absRatio < 0.5) {
            valueColor = QColor(160, 160, 0);
        } else if (absRatio < 0.75) {
            valueColor = QColor(230, 140, 0);
        } else {
            valueColor = QColor(210, 50, 50);
        }
    }

    // === 在力条旁边显示大数值 ===
    QString forceText;
    if (isStale_) {
        forceText = "---";
    } else {
        forceText = QString("%1%2")
                   .arg(force_ >= 0 ? "+" : "")
                   .arg(force_, 0, 'f', 1);
    }

    // 数值框尺寸 - 更大！
    int boxWidth = 95;
    int boxHeight = 70;
    int boxX;
    int boxY = zeroY - boxHeight / 2;

    // 根据轴名称判断位置：X轴放右边，Z轴放左边
    if (axisName_.contains("Z", Qt::CaseInsensitive)) {
        // Z轴：数值框放在力条左边
        boxX = barX - boxWidth - 20;
    } else {
        // X轴：数值框放在力条右边
        boxX = barX + barWidth + 20;
    }

    // 确保数值框不超出widget边界
    if (boxX < 5) {
        boxX = 5;
    }
    if (boxX + boxWidth > width() - 5) {
        boxX = width() - boxWidth - 5;
    }

    // 背景框 - 更醒目的边框
    painter.setPen(QPen(valueColor, 3));
    painter.setBrush(QColor(255, 255, 255, 250));
    painter.drawRoundedRect(boxX, boxY, boxWidth, boxHeight, 10, 10);

    // 大字体数值 - 更大的字体！
    QFont valueFont = painter.font();
    valueFont.setPointSize(28);  // 从18增加到28
    valueFont.setBold(true);
    painter.setFont(valueFont);
    painter.setPen(valueColor);
    painter.drawText(QRectF(boxX, boxY + 5, boxWidth, boxHeight - 22),
                    Qt::AlignCenter, forceText);

    // 单位 - 稍大一点
    QFont unitFont = painter.font();
    unitFont.setPointSize(14);  // 从11增加到14
    unitFont.setBold(false);
    painter.setFont(unitFont);
    painter.setPen(QColor(80, 80, 80));
    painter.drawText(QRectF(boxX, boxY + boxHeight - 25, boxWidth, 22),
                    Qt::AlignCenter, "N");

    // === 底部汇总值 ===
    QFont bottomFont = painter.font();
    bottomFont.setPointSize(12);
    bottomFont.setBold(true);
    painter.setFont(bottomFont);

    QString bottomText;
    if (isStale_) {
        bottomText = "Σ: -- N";
    } else {
        bottomText = QString("Σ: %1%2 N")
                    .arg(force_ >= 0 ? "+" : "")
                    .arg(force_, 0, 'f', 1);
    }

    painter.setPen(valueColor);
    QRect textRect(0, barY + barHeight + 15, width(), 25);
    painter.drawText(textRect, Qt::AlignCenter, bottomText);
}

// ========== ForceVectorWidget 实现 - 二维力矢量显示 ==========

ForceVectorWidget::ForceVectorWidget(QWidget* parent)
    : QWidget(parent) {
    setMinimumSize(250, 250);
    setSizePolicy(QSizePolicy::Expanding, QSizePolicy::Expanding);
    setStyleSheet("background-color: #f5f5f5;");
}

void ForceVectorWidget::setForce(double forceX, double forceZ) {
    forceX_ = forceX;
    forceZ_ = forceZ;
    update();
}

void ForceVectorWidget::setMaxForce(double maxN) {
    maxForce_ = maxN;
    update();
}

void ForceVectorWidget::setStale(bool stale) {
    isStale_ = stale;
    update();
}

void ForceVectorWidget::paintEvent(QPaintEvent* event) {
    Q_UNUSED(event);

    QPainter painter(this);
    painter.setRenderHint(QPainter::Antialiasing);

    int side = qMin(width(), height());
    displayRadius_ = (side - 2 * margin_) / 2;
    center_ = QPointF(width() / 2.0, height() / 2.0);

    drawBackground(painter);
    drawGrid(painter);
    drawAxes(painter);
    drawForceVector(painter);
    drawForceInfo(painter);
}

void ForceVectorWidget::drawBackground(QPainter& painter) {
    // 绘制圆形背景
    QRadialGradient bgGradient(center_, displayRadius_);
    bgGradient.setColorAt(0, QColor(255, 255, 255));
    bgGradient.setColorAt(0.7, QColor(248, 248, 252));
    bgGradient.setColorAt(1, QColor(238, 238, 245));

    painter.setPen(QPen(QColor(180, 180, 200), 2));
    painter.setBrush(bgGradient);
    painter.drawEllipse(center_, displayRadius_, displayRadius_);

    // 绘制同心圆（力的等级圈）
    painter.setPen(QPen(QColor(200, 200, 210), 1, Qt::DotLine));
    painter.setBrush(Qt::NoBrush);
    for (int i = 1; i <= 4; ++i) {
        int r = displayRadius_ * i / 4;
        painter.drawEllipse(center_, r, r);
    }

    // 绘制安全区域（中心绿色圈）
    painter.setPen(Qt::NoPen);
    painter.setBrush(QColor(0, 180, 0, 30));
    int safeRadius = displayRadius_ / 4;
    painter.drawEllipse(center_, safeRadius, safeRadius);
}

void ForceVectorWidget::drawGrid(QPainter& painter) {
    painter.setPen(QPen(QColor(200, 200, 210), 1, Qt::DashLine));

    // 绘制十字线
    painter.drawLine(QPointF(center_.x() - displayRadius_, center_.y()),
                     QPointF(center_.x() + displayRadius_, center_.y()));
    painter.drawLine(QPointF(center_.x(), center_.y() - displayRadius_),
                     QPointF(center_.x(), center_.y() + displayRadius_));

    // 绘制45度斜线
    double diag = displayRadius_ * 0.707;  // cos(45°)
    painter.setPen(QPen(QColor(210, 210, 220), 1, Qt::DotLine));
    painter.drawLine(QPointF(center_.x() - diag, center_.y() - diag),
                     QPointF(center_.x() + diag, center_.y() + diag));
    painter.drawLine(QPointF(center_.x() - diag, center_.y() + diag),
                     QPointF(center_.x() + diag, center_.y() - diag));
}

void ForceVectorWidget::drawAxes(QPainter& painter) {
    QFont font = painter.font();
    font.setPointSize(10);
    font.setBold(true);
    painter.setFont(font);

    // X轴标签
    painter.setPen(QColor(200, 80, 80));
    painter.drawText(QRectF(center_.x() + displayRadius_ + 5, center_.y() - 10, 40, 20),
                    Qt::AlignLeft | Qt::AlignVCenter, "+X");
    painter.drawText(QRectF(center_.x() - displayRadius_ - 45, center_.y() - 10, 40, 20),
                    Qt::AlignRight | Qt::AlignVCenter, "-X");

    // Z轴标签
    painter.setPen(QColor(80, 80, 200));
    painter.drawText(QRectF(center_.x() - 15, center_.y() - displayRadius_ - 25, 30, 20),
                    Qt::AlignCenter, "+Z");
    painter.drawText(QRectF(center_.x() - 15, center_.y() + displayRadius_ + 5, 30, 20),
                    Qt::AlignCenter, "-Z");

    // 刻度值
    font.setPointSize(8);
    font.setBold(false);
    painter.setFont(font);
    painter.setPen(QColor(120, 120, 120));

    for (int i = 1; i <= 4; ++i) {
        double forceVal = maxForce_ * i / 4;
        QString label = QString("%1").arg(forceVal, 0, 'f', 0);
        int r = displayRadius_ * i / 4;
        painter.drawText(QRectF(center_.x() + r - 15, center_.y() + 5, 30, 15),
                        Qt::AlignCenter, label);
    }
}

void ForceVectorWidget::drawForceVector(QPainter& painter) {
    if (isStale_) {
        painter.setPen(QColor(150, 150, 150));
        QFont font = painter.font();
        font.setPointSize(24);
        font.setBold(true);
        painter.setFont(font);
        painter.drawText(rect(), Qt::AlignCenter, "?");
        return;
    }

    // 计算力的大小和比例
    double forceMag = qSqrt(forceX_ * forceX_ + forceZ_ * forceZ_);
    double ratio = qMin(forceMag / maxForce_, 1.0);

    // 计算箭头终点位置
    double scale = displayRadius_ / maxForce_;
    double endX = center_.x() + forceX_ * scale;
    double endY = center_.y() - forceZ_ * scale;  // Y轴翻转

    // 限制在圆内
    double dx = endX - center_.x();
    double dy = endY - center_.y();
    double dist = qSqrt(dx * dx + dy * dy);
    if (dist > displayRadius_ * 0.95) {
        double limitScale = displayRadius_ * 0.95 / dist;
        endX = center_.x() + dx * limitScale;
        endY = center_.y() + dy * limitScale;
    }

    QPointF endPoint(endX, endY);

    // 根据力的大小确定颜色
    QColor vectorColor;
    if (ratio < 0.25) {
        vectorColor = QColor(0, 180, 0);
    } else if (ratio < 0.5) {
        vectorColor = QColor(180, 180, 0);
    } else if (ratio < 0.75) {
        vectorColor = QColor(255, 140, 0);
    } else {
        vectorColor = QColor(220, 50, 50);
    }

    // 绘制发光效果
    for (int i = 3; i >= 1; --i) {
        QColor glowColor = vectorColor;
        glowColor.setAlpha(40 * i);
        painter.setPen(QPen(glowColor, 4 + i * 3, Qt::SolidLine, Qt::RoundCap));
        painter.drawLine(center_, endPoint);
    }

    // 绘制主矢量线
    painter.setPen(QPen(vectorColor, 4, Qt::SolidLine, Qt::RoundCap));
    painter.drawLine(center_, endPoint);

    // 绘制箭头
    if (forceMag > maxForce_ * 0.05) {
        double angle = qAtan2(-(endY - center_.y()), endX - center_.x());
        double arrowSize = 12;
        double arrowAngle = 0.5;  // 约28度

        QPolygonF arrowHead;
        arrowHead << endPoint
                  << QPointF(endPoint.x() - arrowSize * qCos(angle - arrowAngle),
                            endPoint.y() + arrowSize * qSin(angle - arrowAngle))
                  << QPointF(endPoint.x() - arrowSize * qCos(angle + arrowAngle),
                            endPoint.y() + arrowSize * qSin(angle + arrowAngle));

        painter.setPen(Qt::NoPen);
        painter.setBrush(vectorColor);
        painter.drawPolygon(arrowHead);
    }

    // 绘制中心点
    painter.setPen(QPen(QColor(80, 80, 80), 2));
    painter.setBrush(QColor(60, 60, 60));
    painter.drawEllipse(center_, 5, 5);

    // 绘制端点
    painter.setPen(QPen(vectorColor.darker(120), 2));
    painter.setBrush(vectorColor);
    painter.drawEllipse(endPoint, 8, 8);

    // 超出范围指示
    if (forceMag > maxForce_) {
        double angle = qAtan2(forceZ_, forceX_);
        double indicatorX = center_.x() + displayRadius_ * 0.85 * qCos(angle);
        double indicatorY = center_.y() - displayRadius_ * 0.85 * qSin(angle);

        painter.setPen(QPen(QColor(220, 50, 50), 2));
        QFont font = painter.font();
        font.setPointSize(14);
        font.setBold(true);
        painter.setFont(font);
        painter.drawText(QRectF(indicatorX - 15, indicatorY - 10, 30, 20),
                        Qt::AlignCenter, "!");
    }
}

void ForceVectorWidget::drawForceInfo(QPainter& painter) {
    double forceMag = qSqrt(forceX_ * forceX_ + forceZ_ * forceZ_);

    QFont font = painter.font();
    font.setPointSize(10);
    font.setBold(true);
    painter.setFont(font);

    QString infoText;
    QColor textColor;

    if (isStale_) {
        infoText = "No Data";
        textColor = QColor(150, 150, 150);
    } else {
        infoText = QString("Magnitude: %1 N").arg(forceMag, 0, 'f', 1);

        double ratio = forceMag / maxForce_;
        if (ratio < 0.25) {
            textColor = QColor(0, 160, 0);
        } else if (ratio < 0.5) {
            textColor = QColor(160, 160, 0);
        } else if (ratio < 0.75) {
            textColor = QColor(220, 130, 0);
        } else {
            textColor = QColor(200, 50, 50);
        }
    }

    painter.setPen(textColor);
    QRect textRect(10, height() - 25, width() - 20, 20);
    painter.drawText(textRect, Qt::AlignCenter, infoText);
}

// ========== ForcePanel 实现 ==========

ForcePanel::ForcePanel(QWidget* parent)
    : QFrame(parent) {
    setupUi();
}

void ForcePanel::setupUi() {
    setFrameStyle(QFrame::Box | QFrame::Raised);
    setLineWidth(2);
    setStyleSheet(
        "ForcePanel {"
        "  background-color: #ffffff;"
        "  border: 2px solid #cccccc;"
        "  border-radius: 10px;"
        "}"
    );

    QVBoxLayout* mainLayout = new QVBoxLayout(this);
    mainLayout->setSpacing(10);
    mainLayout->setContentsMargins(15, 15, 15, 15);

    // 标题
    QLabel* titleLabel = new QLabel("Combined Force Display");
    titleLabel->setAlignment(Qt::AlignCenter);
    titleLabel->setStyleSheet(
        "QLabel {"
        "  color: #6600aa;"
        "  font-size: 18px;"
        "  font-weight: bold;"
        "  padding: 8px;"
        "  background-color: #f4e8ff;"
        "  border-radius: 5px;"
        "}"
    );
    mainLayout->addWidget(titleLabel);

    // 主显示区域：力条和矢量图
    QHBoxLayout* displayLayout = new QHBoxLayout();
    displayLayout->setSpacing(15);

  // X方向力条
  xForceWidget_ = new ForceBarWidget("X-Axis");
  xForceWidget_->setAxisColor(QColor(200, 80, 80));
  xForceWidget_->setMinimumWidth(200);  // 确保足够宽度
  displayLayout->addWidget(xForceWidget_);

  // 力矢量图
  vectorWidget_ = new ForceVectorWidget();
  displayLayout->addWidget(vectorWidget_, 2);

  // Z方向力条
  zForceWidget_ = new ForceBarWidget("Z-Axis");
  zForceWidget_->setAxisColor(QColor(80, 80, 200));
  zForceWidget_->setMinimumWidth(200);  // 确保足够宽度
  displayLayout->addWidget(zForceWidget_);

    mainLayout->addLayout(displayLayout, 1);

    // 信息面板
    QFrame* infoFrame = new QFrame();
    infoFrame->setStyleSheet(
        "QFrame { background-color: #f5f5f8; border-radius: 8px; padding: 8px; }"
    );
    QGridLayout* infoLayout = new QGridLayout(infoFrame);
    infoLayout->setSpacing(10);
    infoLayout->setContentsMargins(15, 10, 15, 10);

    QString labelStyle = "QLabel { color: #555555; font-size: 12px; }";
    QString valueStyle = "QLabel { color: #333333; font-size: 14px; font-weight: bold; }";

    // 左机器人信息
    QLabel* leftTitleLabel = new QLabel("Left Robot");
    leftTitleLabel->setStyleSheet("QLabel { color: #cc6600; font-size: 13px; font-weight: bold; }");
    QLabel* leftXLabel = new QLabel("Fx:");
    leftXLabel->setStyleSheet(labelStyle);
    leftForceXValue_ = new QLabel("0.0 N");
    leftForceXValue_->setStyleSheet(valueStyle);
    QLabel* leftZLabel = new QLabel("Fz:");
    leftZLabel->setStyleSheet(labelStyle);
    leftForceZValue_ = new QLabel("0.0 N");
    leftForceZValue_->setStyleSheet(valueStyle);

    infoLayout->addWidget(leftTitleLabel, 0, 0, 1, 2, Qt::AlignCenter);
    infoLayout->addWidget(leftXLabel, 1, 0);
    infoLayout->addWidget(leftForceXValue_, 1, 1);
    infoLayout->addWidget(leftZLabel, 2, 0);
    infoLayout->addWidget(leftForceZValue_, 2, 1);

    // 分隔线
    QFrame* separator1 = new QFrame();
    separator1->setFrameShape(QFrame::VLine);
    separator1->setStyleSheet("QFrame { color: #cccccc; }");
    infoLayout->addWidget(separator1, 0, 2, 3, 1);

    // 右机器人信息
    QLabel* rightTitleLabel = new QLabel("Right Robot");
    rightTitleLabel->setStyleSheet("QLabel { color: #0066cc; font-size: 13px; font-weight: bold; }");
    QLabel* rightXLabel = new QLabel("Fx:");
    rightXLabel->setStyleSheet(labelStyle);
    rightForceXValue_ = new QLabel("0.0 N");
    rightForceXValue_->setStyleSheet(valueStyle);
    QLabel* rightZLabel = new QLabel("Fz:");
    rightZLabel->setStyleSheet(labelStyle);
    rightForceZValue_ = new QLabel("0.0 N");
    rightForceZValue_->setStyleSheet(valueStyle);

    infoLayout->addWidget(rightTitleLabel, 0, 3, 1, 2, Qt::AlignCenter);
    infoLayout->addWidget(rightXLabel, 1, 3);
    infoLayout->addWidget(rightForceXValue_, 1, 4);
    infoLayout->addWidget(rightZLabel, 2, 3);
    infoLayout->addWidget(rightForceZValue_, 2, 4);

    // 分隔线
    QFrame* separator2 = new QFrame();
    separator2->setFrameShape(QFrame::VLine);
    separator2->setStyleSheet("QFrame { color: #cccccc; }");
    infoLayout->addWidget(separator2, 0, 5, 3, 1);

    // 合力信息
    QLabel* totalTitleLabel = new QLabel("Combined");
    totalTitleLabel->setStyleSheet("QLabel { color: #6600aa; font-size: 13px; font-weight: bold; }");
    QLabel* totalXLabel = new QLabel("ΣFx:");
    totalXLabel->setStyleSheet(labelStyle);
    totalForceXValue_ = new QLabel("0.0 N");
    totalForceXValue_->setStyleSheet(valueStyle + " color: #cc4444;");
    QLabel* totalZLabel = new QLabel("ΣFz:");
    totalZLabel->setStyleSheet(labelStyle);
    totalForceZValue_ = new QLabel("0.0 N");
    totalForceZValue_->setStyleSheet(valueStyle + " color: #4444cc;");

    infoLayout->addWidget(totalTitleLabel, 0, 6, 1, 2, Qt::AlignCenter);
    infoLayout->addWidget(totalXLabel, 1, 6);
    infoLayout->addWidget(totalForceXValue_, 1, 7);
    infoLayout->addWidget(totalZLabel, 2, 6);
    infoLayout->addWidget(totalForceZValue_, 2, 7);

    mainLayout->addWidget(infoFrame);

    // 状态标签
    statusLabel_ = new QLabel("● Waiting for data...");
    statusLabel_->setAlignment(Qt::AlignCenter);
    statusLabel_->setStyleSheet("QLabel { color: #888888; font-size: 12px; }");
    mainLayout->addWidget(statusLabel_);
}

void ForcePanel::updateForce(double leftFx, double leftFz, double rightFx, double rightFz) {
    // 计算合力
    double totalFx = leftFx + rightFx;
    double totalFz = leftFz + rightFz + 0.0; // + 20 force_bias

    // 更新各个显示组件
    xForceWidget_->setForce(totalFx);
    xForceWidget_->setStale(false);

    zForceWidget_->setForce(totalFz);
    zForceWidget_->setStale(false);

    vectorWidget_->setForce(totalFx, totalFz);
    vectorWidget_->setStale(false);

    // 更新数值标签
    leftForceXValue_->setText(QString("%1 N").arg(leftFx, 0, 'f', 1));
    leftForceZValue_->setText(QString("%1 N").arg(leftFz, 0, 'f', 1));
    rightForceXValue_->setText(QString("%1 N").arg(rightFx, 0, 'f', 1));
    rightForceZValue_->setText(QString("%1 N").arg(rightFz, 0, 'f', 1));
    totalForceXValue_->setText(QString("%1 N").arg(totalFx, 0, 'f', 1));
    totalForceZValue_->setText(QString("%1 N").arg(totalFz, 0, 'f', 1));

    // 更新状态
    double totalMag = qSqrt(totalFx * totalFx + totalFz * totalFz);
    double maxForce = xForceWidget_->getMaxForce();
    double ratio = totalMag / maxForce;

    QString color;
    QString status;
    if (ratio < 0.25) {
        color = "#00cc00";
        status = "● Normal";
    } else if (ratio < 0.5) {
        color = "#aaaa00";
        status = "● Moderate";
    } else if (ratio < 0.75) {
        color = "#cc8800";
        status = "● High";
    } else {
        color = "#cc0000";
        status = "● Critical!";
    }

    statusLabel_->setText(status);
    statusLabel_->setStyleSheet(QString("QLabel { color: %1; font-size: 12px; font-weight: bold; }").arg(color));
}

void ForcePanel::setMaxForce(double maxN) {
    xForceWidget_->setMaxForce(maxN);
    zForceWidget_->setMaxForce(maxN);
    vectorWidget_->setMaxForce(maxN);
}

void ForcePanel::setStale(bool stale) {
    xForceWidget_->setStale(stale);
    zForceWidget_->setStale(stale);
    vectorWidget_->setStale(stale);

    if (stale) {
        statusLabel_->setText("● No data");
        statusLabel_->setStyleSheet("QLabel { color: #888888; font-size: 12px; }");
        leftForceXValue_->setText("--- N");
        leftForceZValue_->setText("--- N");
        rightForceXValue_->setText("--- N");
        rightForceZValue_->setText("--- N");
        totalForceXValue_->setText("--- N");
        totalForceZValue_->setText("--- N");
    }
}

// ========== ForceDisplayWindow 实现 ==========

ForceDisplayWindow::ForceDisplayWindow(QWidget* parent, rclcpp::Node::SharedPtr node)
    : QWidget(parent), node_(node) {
    setupUi();

    freshnessTimer_ = new QTimer(this);
    connect(freshnessTimer_, &QTimer::timeout, this, &ForceDisplayWindow::checkDataFreshness);
    freshnessTimer_->start(500);

    connect(this, &ForceDisplayWindow::forceUpdated,
            this, &ForceDisplayWindow::onForceUpdated,
            Qt::QueuedConnection);
}

ForceDisplayWindow::~ForceDisplayWindow() {
    freshnessTimer_->stop();
}

void ForceDisplayWindow::setupUi() {
    setWindowTitle("Dual Robot Force Monitor");
    setMinimumSize(950, 600);
    resize(1050, 650);

    setStyleSheet("QWidget { background-color: #f0f0f5; }");

    QVBoxLayout* outerLayout = new QVBoxLayout(this);
    outerLayout->setContentsMargins(15, 15, 15, 15);
    outerLayout->setSpacing(10);

    // 标题
    QLabel* titleLabel = new QLabel("Dual Robot Force Monitor");
    titleLabel->setAlignment(Qt::AlignCenter);
    titleLabel->setStyleSheet(
        "QLabel {"
        "  color: #333333;"
        "  font-size: 24px;"
        "  font-weight: bold;"
        "  padding: 12px;"
        "}"
    );
    outerLayout->addWidget(titleLabel);

    // 主面板
    forcePanel_ = new ForcePanel();
    forcePanel_->setMaxForce(maxForce_);
    outerLayout->addWidget(forcePanel_, 1);

    // 帮助信息
    QLabel* helpLabel = new QLabel(
        "This display shows the combined X and Z axis forces from both robots. "
        "The bar indicators show individual axis forces, while the vector display shows the combined force direction and magnitude."
    );
    helpLabel->setAlignment(Qt::AlignCenter);
    helpLabel->setWordWrap(true);
    helpLabel->setStyleSheet("QLabel { color: #666666; font-size: 11px; padding: 8px; }");
    outerLayout->addWidget(helpLabel);
}

void ForceDisplayWindow::addRobot(const QString& robotName, const QString& forceTopicName) {
    if (robotForceData_.find(robotName) != robotForceData_.end()) {
        return;
    }

    robotForceData_[robotName] = RobotForceData();
    createForceSubscription(robotName, forceTopicName);
}

void ForceDisplayWindow::setMaxForce(double maxN) {
    maxForce_ = maxN;
    if (forcePanel_) {
        forcePanel_->setMaxForce(maxN);
    }
}

void ForceDisplayWindow::createForceSubscription(const QString& robotName, const QString& topicName) {
    if (!node_) return;

    auto callback = [this, robotName](const geometry_msgs::msg::WrenchStamped::SharedPtr msg) {
        double forceX = msg->wrench.force.x;
        double forceZ = msg->wrench.force.z;
        emit forceUpdated(robotName, forceX, forceZ);
    };

    forceSubscribers_[robotName] = node_->create_subscription<geometry_msgs::msg::WrenchStamped>(
        topicName.toStdString(), 10, callback);
}

void ForceDisplayWindow::onForceUpdated(const QString& robotName, double forceX, double forceZ) {
    auto it = robotForceData_.find(robotName);
    if (it == robotForceData_.end()) return;

    it->second.forceX = forceX;
    it->second.forceZ = forceZ;
    it->second.lastUpdate = QDateTime::currentDateTime();
    it->second.isStale = false;

    updateForceDisplay();
}

void ForceDisplayWindow::updateForceDisplay() {
    double leftFx = 0, leftFz = 0;
    double rightFx = 0, rightFz = 0;
    bool hasLeft = false, hasRight = false;

    for (auto& pair : robotForceData_) {
        if (!pair.second.isStale) {
            if (pair.first.contains("left", Qt::CaseInsensitive)) {
                leftFx = pair.second.forceX;
                leftFz = pair.second.forceZ;
                hasLeft = true;
            } else if (pair.first.contains("right", Qt::CaseInsensitive)) {
                rightFx = pair.second.forceX;
                rightFz = pair.second.forceZ;
                hasRight = true;
            }
        }
    }

    if (hasLeft || hasRight) {
        forcePanel_->updateForce(leftFx, leftFz, rightFx, rightFz);
        forcePanel_->setStale(false);
    } else {
        forcePanel_->setStale(true);
    }
}

void ForceDisplayWindow::checkDataFreshness() {
    QDateTime now = QDateTime::currentDateTime();
    bool anyUpdated = false;

    for (auto& pair : robotForceData_) {
        if (pair.second.lastUpdate.isValid()) {
            bool wasStale = pair.second.isStale;
            pair.second.isStale = pair.second.lastUpdate.msecsTo(now) > STALE_TIMEOUT_MS;
            if (wasStale != pair.second.isStale) {
                anyUpdated = true;
            }
        } else {
            pair.second.isStale = true;
        }
    }

    if (anyUpdated) {
        updateForceDisplay();
    }
}