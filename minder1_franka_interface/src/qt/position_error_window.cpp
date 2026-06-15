// position_error_display/src/position_error_window.cpp

#include "qt/position_error_window.h"
#include <QDateTime>
#include <QtMath>
#include <QApplication>

// ========== CombinedTargetWidget 实现 ==========

CombinedTargetWidget::CombinedTargetWidget(QWidget* parent)
    : QWidget(parent) {
    setMinimumSize(300, 300);
    setSizePolicy(QSizePolicy::Expanding, QSizePolicy::Expanding);
    setStyleSheet("background-color: #f5f5f5;");
}

void CombinedTargetWidget::setError(double errorX, double errorZ) {
    errorX_ = errorX;
    errorZ_ = errorZ;
    update();
}

void CombinedTargetWidget::setMaxRange(double range) {
    maxRange_ = range;
    update();
}

void CombinedTargetWidget::setStale(bool stale) {
    isStale_ = stale;
    update();
}

QPointF CombinedTargetWidget::errorToPixel(double errorX, double errorZ) {
    double scale = targetRadius_ / maxRange_;
    double pixelX = center_.x() + errorX * scale;
    double pixelY = center_.y() - errorZ * scale;
    return QPointF(pixelX, pixelY);
}

void CombinedTargetWidget::paintEvent(QPaintEvent* event) {
    Q_UNUSED(event);

    QPainter painter(this);
    painter.setRenderHint(QPainter::Antialiasing);

    int side = qMin(width(), height());
    targetRadius_ = (side - 2 * margin_) / 2;
    center_ = QPointF(width() / 2.0, height() / 2.0);

    drawTarget(painter);
    drawAxisLabels(painter);
    drawErrorPoint(painter);
    drawErrorValues(painter);
}

void CombinedTargetWidget::drawTarget(QPainter& painter) {
    QColor ringColors[] = {
        QColor(0, 100, 0),
        QColor(0, 150, 0),
        QColor(200, 200, 0),
        QColor(255, 165, 0),
        QColor(200, 0, 0)
    };

    int numRings = 5;
    for (int i = numRings - 1; i >= 0; --i) {
        double ratio = (i + 1.0) / numRings;
        int radius = static_cast<int>(targetRadius_ * ratio);

        painter.setPen(Qt::NoPen);
        painter.setBrush(ringColors[i]);
        painter.drawEllipse(center_, radius, radius);

        painter.setPen(QPen(QColor(100, 100, 100), 1));
        painter.setBrush(Qt::NoBrush);
        painter.drawEllipse(center_, radius, radius);
    }

    painter.setPen(QPen(QColor(100, 100, 100), 1, Qt::DashLine));
    painter.drawLine(QPointF(center_.x() - targetRadius_, center_.y()),
                     QPointF(center_.x() + targetRadius_, center_.y()));
    painter.drawLine(QPointF(center_.x(), center_.y() - targetRadius_),
                     QPointF(center_.x(), center_.y() + targetRadius_));

    painter.setPen(Qt::NoPen);
    painter.setBrush(QColor(50, 50, 50));
    painter.drawEllipse(center_, 3, 3);
}

void CombinedTargetWidget::drawAxisLabels(QPainter& painter) {
    painter.setPen(QColor(80, 80, 80));
    QFont font = painter.font();
    font.setPointSize(10);
    painter.setFont(font);

    QString xPosLabel = QString("+X\n%1m").arg(maxRange_, 0, 'f', 3);
    QString xNegLabel = QString("-X\n%1m").arg(-maxRange_, 0, 'f', 3);
    painter.drawText(QRectF(center_.x() + targetRadius_ + 5, center_.y() - 20, 50, 40),
                     Qt::AlignLeft | Qt::AlignVCenter, xPosLabel);
    painter.drawText(QRectF(center_.x() - targetRadius_ - 55, center_.y() - 20, 50, 40),
                     Qt::AlignRight | Qt::AlignVCenter, xNegLabel);

    QString zPosLabel = QString("+Z %1m").arg(maxRange_, 0, 'f', 3);
    QString zNegLabel = QString("-Z %1m").arg(-maxRange_, 0, 'f', 3);
    painter.drawText(QRectF(center_.x() - 40, center_.y() - targetRadius_ - 30, 80, 20),
                     Qt::AlignCenter, zPosLabel);
    painter.drawText(QRectF(center_.x() - 40, center_.y() + targetRadius_ + 10, 80, 20),
                     Qt::AlignCenter, zNegLabel);
}

void CombinedTargetWidget::drawErrorPoint(QPainter& painter) {
    if (isStale_) {
        painter.setPen(QColor(150, 150, 150));
        QFont font = painter.font();
        font.setPointSize(24);
        font.setBold(true);
        painter.setFont(font);
        painter.drawText(rect(), Qt::AlignCenter, "?");
        return;
    }

    QPointF errorPos = errorToPixel(errorX_, errorZ_);

    double distance = qSqrt(qPow(errorPos.x() - center_.x(), 2) +
                           qPow(errorPos.y() - center_.y(), 2));
    if (distance > targetRadius_) {
        double angle = qAtan2(errorPos.y() - center_.y(), errorPos.x() - center_.x());
        errorPos.setX(center_.x() + targetRadius_ * 0.95 * qCos(angle));
        errorPos.setY(center_.y() + targetRadius_ * 0.95 * qSin(angle));

        painter.setPen(QPen(QColor(255, 100, 100), 2));
        painter.setBrush(QColor(255, 100, 100, 150));

        QPolygonF arrow;
        double arrowSize = 15;
        arrow << QPointF(errorPos.x() + arrowSize * qCos(angle),
                        errorPos.y() + arrowSize * qSin(angle))
              << QPointF(errorPos.x() + arrowSize * 0.5 * qCos(angle + 2.5),
                        errorPos.y() + arrowSize * 0.5 * qSin(angle + 2.5))
              << QPointF(errorPos.x() + arrowSize * 0.5 * qCos(angle - 2.5),
                        errorPos.y() + arrowSize * 0.5 * qSin(angle - 2.5));
        painter.drawPolygon(arrow);
    }

    int pointRadius = 10;

    QRadialGradient glow(errorPos, pointRadius * 2);
    glow.setColorAt(0, QColor(0, 150, 255, 200));
    glow.setColorAt(0.5, QColor(0, 150, 255, 100));
    glow.setColorAt(1, QColor(0, 150, 255, 0));
    painter.setPen(Qt::NoPen);
    painter.setBrush(glow);
    painter.drawEllipse(errorPos, pointRadius * 2, pointRadius * 2);

    painter.setBrush(QColor(0, 120, 200));
    painter.setPen(QPen(QColor(0, 80, 160), 2));
    painter.drawEllipse(errorPos, pointRadius, pointRadius);

    painter.setPen(QPen(QColor(0, 150, 255, 150), 1, Qt::DashLine));
    painter.drawLine(center_, errorPos);
}

void CombinedTargetWidget::drawErrorValues(QPainter& painter) {
    painter.setPen(QColor(50, 50, 50));
    QFont font = painter.font();
    font.setPointSize(11);
    font.setBold(true);
    painter.setFont(font);

    double distance = qSqrt(errorX_ * errorX_ + errorZ_ * errorZ_);

    QString infoText;
    if (isStale_) {
        infoText = "No Data";
    } else {
        infoText = QString("Center Distance: %1 mm").arg(distance * 1000, 0, 'f', 1);
    }

    QRect textRect(10, height() - 30, width() - 20, 25);
    painter.drawText(textRect, Qt::AlignCenter, infoText);
}

// ========== RotationIndicatorWidget 实现 - 水平地平线式 ==========

RotationIndicatorWidget::RotationIndicatorWidget(QWidget* parent)
    : QWidget(parent) {
    setMinimumSize(300, 300);
    setSizePolicy(QSizePolicy::Expanding, QSizePolicy::Expanding);
    setStyleSheet("background-color: #f5f5f5;");
}

void RotationIndicatorWidget::setRotation(double angleDeg) {
    rotationAngle_ = angleDeg;
    update();
}

void RotationIndicatorWidget::setMaxAngle(double maxDeg) {
    maxAngle_ = maxDeg;
    update();
}

void RotationIndicatorWidget::setStale(bool stale) {
    isStale_ = stale;
    update();
}

void RotationIndicatorWidget::paintEvent(QPaintEvent* event) {
    Q_UNUSED(event);

    QPainter painter(this);
    painter.setRenderHint(QPainter::Antialiasing);

    int side = qMin(width(), height());
    indicatorRadius_ = (side - 2 * margin_) / 2;
    center_ = QPointF(width() / 2.0, height() / 2.0);

    drawBackground(painter);
    drawAngleScale(painter);
    drawRotationLine(painter);
    drawAngleValue(painter);
}

void RotationIndicatorWidget::drawBackground(QPainter& painter) {
    // 绘制圆形背景
    QRadialGradient bgGradient(center_, indicatorRadius_);
    bgGradient.setColorAt(0, QColor(255, 255, 255));
    bgGradient.setColorAt(0.7, QColor(245, 245, 250));
    bgGradient.setColorAt(1, QColor(235, 235, 240));

    painter.setPen(QPen(QColor(180, 180, 200), 2));
    painter.setBrush(bgGradient);
    painter.drawEllipse(center_, indicatorRadius_, indicatorRadius_);

    // 绘制水平参考线（理想水平位置）
    painter.setPen(QPen(QColor(0, 180, 0), 2, Qt::DashLine));
    double lineHalfWidth = indicatorRadius_ * 0.85;
    painter.drawLine(QPointF(center_.x() - lineHalfWidth, center_.y()),
                     QPointF(center_.x() + lineHalfWidth, center_.y()));

    // 绘制安全区域（水平带状区域）
    double safeAngleRad = qDegreesToRadians(5.0);
    double safeHeight = indicatorRadius_ * qTan(safeAngleRad);

    painter.setPen(Qt::NoPen);
    painter.setBrush(QColor(0, 180, 0, 40));
    painter.drawRect(QRectF(center_.x() - lineHalfWidth, center_.y() - safeHeight,
                            lineHalfWidth * 2, safeHeight * 2));

    // 绘制警告区域
    double warnAngleRad = qDegreesToRadians(15.0);
    double warnHeight = indicatorRadius_ * qTan(warnAngleRad);

    painter.setBrush(QColor(200, 200, 0, 30));
    painter.drawRect(QRectF(center_.x() - lineHalfWidth, center_.y() - warnHeight,
                            lineHalfWidth * 2, warnHeight - safeHeight));
    painter.drawRect(QRectF(center_.x() - lineHalfWidth, center_.y() + safeHeight,
                            lineHalfWidth * 2, warnHeight - safeHeight));

    // 绘制中心标记
    painter.setPen(QPen(QColor(80, 80, 80), 2));
    painter.drawLine(QPointF(center_.x(), center_.y() - 10),
                     QPointF(center_.x(), center_.y() + 10));
}

void RotationIndicatorWidget::drawAngleScale(QPainter& painter) {
    painter.setPen(QColor(100, 100, 100));
    QFont font = painter.font();
    font.setPointSize(9);
    painter.setFont(font);

    double lineHalfWidth = indicatorRadius_ * 0.85;

    // 在左右两侧绘制角度刻度
    for (int angle = -30; angle <= 30; angle += 5) {
        // 计算该角度对应的Y偏移
        double angleRad = qDegreesToRadians(static_cast<double>(angle));
        double yOffset = lineHalfWidth * qTan(angleRad);

        // 限制显示范围
        if (qAbs(yOffset) > indicatorRadius_ * 0.9) continue;

        // 左侧刻度线
        double tickLength = (angle % 10 == 0) ? 15 : 8;
        if (angle % 10 == 0) {
            painter.setPen(QPen(QColor(80, 80, 80), 2));
        } else {
            painter.setPen(QPen(QColor(150, 150, 150), 1));
        }

        // 左侧
        painter.drawLine(QPointF(center_.x() - lineHalfWidth - tickLength, center_.y() + yOffset),
                        QPointF(center_.x() - lineHalfWidth, center_.y() + yOffset));
        // 右侧
        painter.drawLine(QPointF(center_.x() + lineHalfWidth, center_.y() - yOffset),
                        QPointF(center_.x() + lineHalfWidth + tickLength, center_.y() - yOffset));

        // 绘制刻度数字（只在10度间隔显示）
        if (angle % 10 == 0 && angle != 0) {
            painter.setPen(QColor(80, 80, 80));
            font.setPointSize(8);
            painter.setFont(font);

            // 左侧标签
            QString labelText = QString("%1°").arg(angle);
            painter.drawText(QRectF(center_.x() - lineHalfWidth - 45, center_.y() + yOffset - 10, 30, 20),
                           Qt::AlignRight | Qt::AlignVCenter, labelText);
        }
    }

    // 0度标签
    painter.setPen(QColor(0, 150, 0));
    font.setPointSize(10);
    font.setBold(true);
    painter.setFont(font);
    painter.drawText(QRectF(center_.x() - lineHalfWidth - 45, center_.y() - 10, 30, 20),
                   Qt::AlignRight | Qt::AlignVCenter, "0°");

    // 左右端点标签
    font.setPointSize(12);
    painter.setFont(font);

    painter.setPen(QColor(200, 80, 80));
    painter.drawText(QRectF(center_.x() - lineHalfWidth - 25, center_.y() + indicatorRadius_ * 0.5, 50, 25),
                   Qt::AlignCenter, "LEFT");

    painter.setPen(QColor(80, 80, 200));
    painter.drawText(QRectF(center_.x() + lineHalfWidth - 25, center_.y() - indicatorRadius_ * 0.5 - 25, 50, 25),
                   Qt::AlignCenter, "RIGHT");
}

void RotationIndicatorWidget::drawRotationLine(QPainter& painter) {
    if (isStale_) {
        painter.setPen(QColor(150, 150, 150));
        QFont font = painter.font();
        font.setPointSize(24);
        font.setBold(true);
        painter.setFont(font);
        painter.drawText(rect(), Qt::AlignCenter, "?");
        return;
    }

    double displayAngle = qBound(-maxAngle_, rotationAngle_, maxAngle_);
    double angleRad = qDegreesToRadians(displayAngle);

    double lineHalfWidth = indicatorRadius_ * 0.75;

    // 计算杠铃杆两端点位置
    // 左端点：x减小，如果左边高则y减小（屏幕坐标系y向下）
    // 右端点：x增大，如果左边高则y增大
    double leftY = center_.y() + lineHalfWidth * qTan(angleRad);
    double rightY = center_.y() - lineHalfWidth * qTan(angleRad);

    QPointF leftEnd(center_.x() - lineHalfWidth, leftY);
    QPointF rightEnd(center_.x() + lineHalfWidth, rightY);

    // 根据角度确定颜色
    QColor lineColor;
    double absAngle = qAbs(displayAngle);
    if (absAngle < 5) {
        lineColor = QColor(0, 200, 0);  // 绿色 - 水平
    } else if (absAngle < 15) {
        lineColor = QColor(220, 180, 0);  // 黄色 - 轻微倾斜
    } else {
        lineColor = QColor(220, 50, 50);  // 红色 - 严重倾斜
    }

    // 绘制发光效果
    for (int i = 4; i >= 1; --i) {
        QColor glowColor = lineColor;
        glowColor.setAlpha(30 * i);
        painter.setPen(QPen(glowColor, 6 + i * 3, Qt::SolidLine, Qt::RoundCap));
        painter.drawLine(leftEnd, rightEnd);
    }

    // 绘制主杠铃杆线条
    painter.setPen(QPen(lineColor, 6, Qt::SolidLine, Qt::RoundCap));
    painter.drawLine(leftEnd, rightEnd);

    // 绘制左端点（圆形配重）
    painter.setPen(QPen(lineColor.darker(120), 2));
    painter.setBrush(QColor(220, 100, 100));
    painter.drawEllipse(leftEnd, 12, 12);

    // 左端点标签 "L"
    painter.setPen(Qt::white);
    QFont font = painter.font();
    font.setPointSize(10);
    font.setBold(true);
    painter.setFont(font);
    painter.drawText(QRectF(leftEnd.x() - 6, leftEnd.y() - 7, 12, 14), Qt::AlignCenter, "L");

    // 绘制右端点（圆形配重）
    painter.setPen(QPen(lineColor.darker(120), 2));
    painter.setBrush(QColor(100, 100, 220));
    painter.drawEllipse(rightEnd, 12, 12);

    // 右端点标签 "R"
    painter.setPen(Qt::white);
    painter.drawText(QRectF(rightEnd.x() - 6, rightEnd.y() - 7, 12, 14), Qt::AlignCenter, "R");

    // 绘制中心支点
    painter.setPen(QPen(QColor(120, 120, 120), 2));
    painter.setBrush(QColor(180, 180, 190));

    // 支点三角形
    double pivotY = center_.y();  // 中心点Y位置
    QPolygonF pivot;
    pivot << QPointF(center_.x(), pivotY - 8)
          << QPointF(center_.x() - 10, pivotY + 10)
          << QPointF(center_.x() + 10, pivotY + 10);
    painter.drawPolygon(pivot);

    // 超出范围指示
    if (qAbs(rotationAngle_) > maxAngle_) {
        painter.setPen(QPen(QColor(220, 50, 50), 2));
        font.setPointSize(12);
        painter.setFont(font);

        if (rotationAngle_ > 0) {
            // 左边高，右边指向下
            painter.drawText(QRectF(rightEnd.x() - 15, rightEnd.y() + 20, 30, 20),
                            Qt::AlignCenter, "▼▼");
        } else {
            // 右边高，左边指向下
            painter.drawText(QRectF(leftEnd.x() - 15, leftEnd.y() + 20, 30, 20),
                            Qt::AlignCenter, "▼▼");
        }
    }
}

void RotationIndicatorWidget::drawAngleValue(QPainter& painter) {
    QFont font = painter.font();
    font.setPointSize(14);
    font.setBold(true);
    painter.setFont(font);

    QString angleText;
    QString statusText;
    QColor textColor;

    if (isStale_) {
        angleText = "No Data";
        statusText = "";
        textColor = QColor(150, 150, 150);
    } else {
        double absAngle = qAbs(rotationAngle_);
        angleText = QString("%1%2°")
                   .arg(rotationAngle_ >= 0 ? "+" : "")
                   .arg(rotationAngle_, 0, 'f', 2);

        if (absAngle < 5) {
            textColor = QColor(0, 180, 0);
            statusText = rotationAngle_ >= 0 ? "(Left slightly high)" : "(Right slightly high)";
            if (absAngle < 1) statusText = "(Level)";
        } else if (absAngle < 15) {
            textColor = QColor(200, 160, 0);
            statusText = rotationAngle_ > 0 ? "(Left high)" : "(Right high)";
        } else {
            textColor = QColor(220, 50, 50);
            statusText = rotationAngle_ > 0 ? "(Left too high!)" : "(Right too high!)";
        }
    }

    painter.setPen(textColor);
    QRect textRect(10, height() - 55, width() - 20, 25);
    painter.drawText(textRect, Qt::AlignCenter, angleText);

    // 状态文字
    font.setPointSize(10);
    font.setBold(false);
    painter.setFont(font);
    painter.setPen(QColor(100, 100, 100));
    QRect statusRect(10, height() - 30, width() - 20, 20);
    painter.drawText(statusRect, Qt::AlignCenter, statusText);
}

// ========== CombinedErrorPanel 实现 ==========

CombinedErrorPanel::CombinedErrorPanel(QWidget* parent)
    : QFrame(parent) {
    setupUi();
}

void CombinedErrorPanel::setupUi() {
    setFrameStyle(QFrame::Box | QFrame::Raised);
    setLineWidth(2);
    setStyleSheet(
        "CombinedErrorPanel {"
        "  background-color: #ffffff;"
        "  border: 2px solid #cccccc;"
        "  border-radius: 10px;"
        "}"
    );

    QVBoxLayout* layout = new QVBoxLayout(this);
    layout->setSpacing(10);
    layout->setContentsMargins(15, 15, 15, 15);

    QLabel* titleLabel = new QLabel("Center Position Error");
    titleLabel->setAlignment(Qt::AlignCenter);
    titleLabel->setStyleSheet(
        "QLabel {"
        "  color: #0088cc;"
        "  font-size: 16px;"
        "  font-weight: bold;"
        "  padding: 5px;"
        "  background-color: #e8f4f8;"
        "  border-radius: 5px;"
        "}"
    );
    layout->addWidget(titleLabel);

    targetWidget_ = new CombinedTargetWidget();
    layout->addWidget(targetWidget_, 1);

    QFrame* infoFrame = new QFrame();
    infoFrame->setStyleSheet(
        "QFrame { background-color: #f0f0f0; border-radius: 5px; padding: 5px; }"
    );
    QGridLayout* infoLayout = new QGridLayout(infoFrame);
    infoLayout->setSpacing(8);

    QString labelStyle = "QLabel { color: #666666; font-size: 12px; }";
    QString valueStyle = "QLabel { color: #333333; font-size: 14px; font-weight: bold; }";

    QLabel* xLabel = new QLabel("X Error:");
    xLabel->setStyleSheet(labelStyle);
    errorXLabel_ = new QLabel("0.000 mm");
    errorXLabel_->setStyleSheet(valueStyle);

    QLabel* zLabel = new QLabel("Z Error:");
    zLabel->setStyleSheet(labelStyle);
    errorZLabel_ = new QLabel("0.000 mm");
    errorZLabel_->setStyleSheet(valueStyle);

    QLabel* distLabel = new QLabel("Distance:");
    distLabel->setStyleSheet(labelStyle);
    distanceLabel_ = new QLabel("0.000 mm");
    distanceLabel_->setStyleSheet(valueStyle + "color: #0088cc;");

    infoLayout->addWidget(xLabel, 0, 0);
    infoLayout->addWidget(errorXLabel_, 0, 1);
    infoLayout->addWidget(zLabel, 1, 0);
    infoLayout->addWidget(errorZLabel_, 1, 1);
    infoLayout->addWidget(distLabel, 2, 0);
    infoLayout->addWidget(distanceLabel_, 2, 1);

    layout->addWidget(infoFrame);

    statusLabel_ = new QLabel("● Waiting for data...");
    statusLabel_->setAlignment(Qt::AlignCenter);
    statusLabel_->setStyleSheet("QLabel { color: #888888; font-size: 11px; }");
    layout->addWidget(statusLabel_);
}

void CombinedErrorPanel::updateError(double errorX, double errorZ) {
    targetWidget_->setError(errorX, errorZ);
    targetWidget_->setStale(false);

    errorXLabel_->setText(QString("%1 mm").arg(errorX * 1000, 7, 'f', 2));
    errorZLabel_->setText(QString("%1 mm").arg(errorZ * 1000, 7, 'f', 2));

    double distance = qSqrt(errorX * errorX + errorZ * errorZ);
    distanceLabel_->setText(QString("%1 mm").arg(distance * 1000, 7, 'f', 2));

    QString color;
    if (distance < 0.005) {
        color = "#00cc00";
        statusLabel_->setText("● Excellent");
    } else if (distance < 0.01) {
        color = "#66cc00";
        statusLabel_->setText("● Good");
    } else if (distance < 0.02) {
        color = "#cccc00";
        statusLabel_->setText("● Acceptable");
    } else if (distance < 0.05) {
        color = "#cc8800";
        statusLabel_->setText("● Needs adjustment");
    } else {
        color = "#cc0000";
        statusLabel_->setText("● Out of range!");
    }

    statusLabel_->setStyleSheet(QString("QLabel { color: %1; font-size: 12px; font-weight: bold; }").arg(color));
    distanceLabel_->setStyleSheet(QString("QLabel { color: %1; font-size: 14px; font-weight: bold; }").arg(color));
}

void CombinedErrorPanel::setMaxRange(double range) {
    targetWidget_->setMaxRange(range);
}

void CombinedErrorPanel::setStale(bool stale) {
    targetWidget_->setStale(stale);
    if (stale) {
        statusLabel_->setText("● No data");
        statusLabel_->setStyleSheet("QLabel { color: #888888; font-size: 11px; }");
        errorXLabel_->setText("--- mm");
        errorZLabel_->setText("--- mm");
        distanceLabel_->setText("--- mm");
    }
}

// ========== RotationPanel 实现 ==========

RotationPanel::RotationPanel(QWidget* parent)
    : QFrame(parent) {
    setupUi();
}

void RotationPanel::setupUi() {
    setFrameStyle(QFrame::Box | QFrame::Raised);
    setLineWidth(2);
    setStyleSheet(
        "RotationPanel {"
        "  background-color: #ffffff;"
        "  border: 2px solid #cccccc;"
        "  border-radius: 10px;"
        "}"
    );

    QVBoxLayout* layout = new QVBoxLayout(this);
    layout->setSpacing(10);
    layout->setContentsMargins(15, 15, 15, 15);

    QLabel* titleLabel = new QLabel("Level / Rotation Angle");
    titleLabel->setAlignment(Qt::AlignCenter);
    titleLabel->setStyleSheet(
        "QLabel {"
        "  color: #cc8800;"
        "  font-size: 16px;"
        "  font-weight: bold;"
        "  padding: 5px;"
        "  background-color: #fff8e8;"
        "  border-radius: 5px;"
        "}"
    );
    layout->addWidget(titleLabel);

    rotationWidget_ = new RotationIndicatorWidget();
    layout->addWidget(rotationWidget_, 1);

    QFrame* infoFrame = new QFrame();
    infoFrame->setStyleSheet(
        "QFrame { background-color: #f0f0f0; border-radius: 5px; padding: 5px; }"
    );
    QGridLayout* infoLayout = new QGridLayout(infoFrame);
    infoLayout->setSpacing(8);

    QString labelStyle = "QLabel { color: #666666; font-size: 12px; }";
    QString valueStyle = "QLabel { color: #333333; font-size: 14px; font-weight: bold; }";

    QLabel* heightDiffLabel = new QLabel("Height Diff:");
    heightDiffLabel->setStyleSheet(labelStyle);
    heightDiffLabel_value_ = new QLabel("0.000 mm");
    heightDiffLabel_value_->setStyleSheet(valueStyle);

    QLabel* angleLabel = new QLabel("Angle:");
    angleLabel->setStyleSheet(labelStyle);
    angleLabel_value_ = new QLabel("0.00°");
    angleLabel_value_->setStyleSheet(valueStyle + "color: #cc8800;");

    infoLayout->addWidget(heightDiffLabel, 0, 0);
    infoLayout->addWidget(heightDiffLabel_value_, 0, 1);
    infoLayout->addWidget(angleLabel, 1, 0);
    infoLayout->addWidget(angleLabel_value_, 1, 1);

    layout->addWidget(infoFrame);

    statusLabel_ = new QLabel("● Waiting for data...");
    statusLabel_->setAlignment(Qt::AlignCenter);
    statusLabel_->setStyleSheet("QLabel { color: #888888; font-size: 11px; }");
    layout->addWidget(statusLabel_);
}

void RotationPanel::updateRotation(double angleDeg, double heightDiffMeters) {
    rotationWidget_->setRotation(angleDeg);
    rotationWidget_->setStale(false);

    heightDiffLabel_value_->setText(QString("%1 mm").arg(heightDiffMeters * 1000, 7, 'f', 2));
    angleLabel_value_->setText(QString("%1°").arg(angleDeg, 6, 'f', 2));

    double absAngle = qAbs(angleDeg);
    QString color;
    if (absAngle < 5) {
        color = "#00cc00";
        statusLabel_->setText("● Level");
    } else if (absAngle < 10) {
        color = "#66cc00";
        statusLabel_->setText("● Slight tilt");
    } else if (absAngle < 15) {
        color = "#cccc00";
        statusLabel_->setText("● Tilted");
    } else {
        color = "#cc0000";
        statusLabel_->setText("● Severe tilt!");
    }

    statusLabel_->setStyleSheet(QString("QLabel { color: %1; font-size: 12px; font-weight: bold; }").arg(color));
    angleLabel_value_->setStyleSheet(QString("QLabel { color: %1; font-size: 14px; font-weight: bold; }").arg(color));
}

void RotationPanel::setMaxAngle(double maxDeg) {
    rotationWidget_->setMaxAngle(maxDeg);
}

void RotationPanel::setStale(bool stale) {
    rotationWidget_->setStale(stale);
    if (stale) {
        statusLabel_->setText("● No data");
        statusLabel_->setStyleSheet("QLabel { color: #888888; font-size: 11px; }");
        heightDiffLabel_value_->setText("--- mm");
        angleLabel_value_->setText("---°");
    }
}


// ========== PositionErrorWindow 实现 ==========

PositionErrorWindow::PositionErrorWindow(QWidget* parent, rclcpp::Node::SharedPtr node)
    : QWidget(parent), node_(node) {
    setupUi();

    freshnessTimer_ = new QTimer(this);
    connect(freshnessTimer_, &QTimer::timeout, this, &PositionErrorWindow::checkDataFreshness);
    freshnessTimer_->start(500);

    connect(this, &PositionErrorWindow::errorUpdated,
            this, &PositionErrorWindow::onErrorUpdated,
            Qt::QueuedConnection);
}

PositionErrorWindow::~PositionErrorWindow() {
    freshnessTimer_->stop();
}

void PositionErrorWindow::setupUi() {
    setWindowTitle("Dual Robot Position & Level Monitor");
    setMinimumSize(800, 500);
    resize(1000, 550);

    setStyleSheet("QWidget { background-color: #f0f0f5; }");

    QVBoxLayout* outerLayout = new QVBoxLayout(this);
    outerLayout->setContentsMargins(10, 10, 10, 10);

    QLabel* titleLabel = new QLabel("Dual Robot Alignment Monitor");
    titleLabel->setAlignment(Qt::AlignCenter);
    titleLabel->setStyleSheet(
        "QLabel {"
        "  color: #333333;"
        "  font-size: 22px;"
        "  font-weight: bold;"
        "  padding: 10px;"
        "}"
    );
    outerLayout->addWidget(titleLabel);

    QWidget* panelContainer = new QWidget();
    mainLayout_ = new QHBoxLayout(panelContainer);
    mainLayout_->setSpacing(20);
    mainLayout_->setContentsMargins(10, 10, 10, 10);

    // 创建两个面板
    combinedPanel_ = new CombinedErrorPanel();
    combinedPanel_->setMaxRange(maxRange_);
    mainLayout_->addWidget(combinedPanel_);

    rotationPanel_ = new RotationPanel();
    rotationPanel_->setMaxAngle(maxAngle_);
    mainLayout_->addWidget(rotationPanel_);

    outerLayout->addWidget(panelContainer, 1);

    QLabel* helpLabel = new QLabel(
        "Left: Combined center position error (average of both robots). "
        "Right: Level indicator based on height difference between left and right robots."
    );
    helpLabel->setAlignment(Qt::AlignCenter);
    helpLabel->setWordWrap(true);
    helpLabel->setStyleSheet("QLabel { color: #666666; font-size: 11px; padding: 5px; }");
    outerLayout->addWidget(helpLabel);
}

void PositionErrorWindow::addRobot(const QString& robotName, const QString& topicName) {
    if (robotData_.find(robotName) != robotData_.end()) {
        return;
    }

    robotData_[robotName] = RobotErrorData();
    createSubscription(robotName, topicName);
}

void PositionErrorWindow::setMaxRange(double range) {
    maxRange_ = range;
    if (combinedPanel_) {
        combinedPanel_->setMaxRange(range);
    }
}

void PositionErrorWindow::setMaxAngle(double angleDeg) {
    maxAngle_ = angleDeg;
    if (rotationPanel_) {
        rotationPanel_->setMaxAngle(angleDeg);
    }
}

void PositionErrorWindow::setRobotDistance(double distance) {
    robotDistance_ = distance;
}

void PositionErrorWindow::createSubscription(const QString& robotName, const QString& topicName) {
    if (!node_) return;

    auto callback = [this, robotName](const std_msgs::msg::Float64MultiArray::SharedPtr msg) {
        if (msg->data.size() >= 2) {
            double errorX = msg->data[0];
            double errorZ = msg->data[1];
            emit errorUpdated(robotName, errorX, errorZ);
        }
    };

    errorSubscribers_[robotName] = node_->create_subscription<std_msgs::msg::Float64MultiArray>(
        topicName.toStdString(), 10, callback);
}

void PositionErrorWindow::onErrorUpdated(const QString& robotName, double errorX, double errorZ) {
    auto it = robotData_.find(robotName);
    if (it == robotData_.end()) return;

    it->second.errorX = errorX;
    it->second.errorZ = errorZ;
    it->second.lastUpdate = QDateTime::currentDateTime();
    it->second.isStale = false;

    updateCombinedDisplay();
}

void PositionErrorWindow::updateCombinedDisplay() {
    int validCount = 0;
    double sumX = 0, sumZ = 0;
    double leftZ = 0, rightZ = 0;
    bool hasLeft = false, hasRight = false;

    for (auto& pair : robotData_) {
        if (!pair.second.isStale) {
            validCount++;
            sumX += pair.second.errorX;
            sumZ += pair.second.errorZ;

            // 根据名字判断左右机器人
            if (pair.first.contains("left", Qt::CaseInsensitive)) {
                leftZ = pair.second.errorZ;
                hasLeft = true;
            } else if (pair.first.contains("right", Qt::CaseInsensitive)) {
                rightZ = pair.second.errorZ;
                hasRight = true;
            }
        }
    }

    // 更新中心位置面板
    if (validCount > 0) {
        double avgX = sumX / validCount;
        double avgZ = sumZ / validCount;
        combinedPanel_->updateError(avgX, avgZ);
        combinedPanel_->setStale(false);
    } else {
        combinedPanel_->setStale(true);
    }

    // 更新旋转角度面板
    if (hasLeft && hasRight) {
        double heightDiff = leftZ - rightZ;
        double angleDeg = qRadiansToDegrees(qAtan2(heightDiff, robotDistance_));
        rotationPanel_->updateRotation(angleDeg, heightDiff);
        rotationPanel_->setStale(false);
    } else {
        rotationPanel_->setStale(true);
    }
}

void PositionErrorWindow::checkDataFreshness() {
    QDateTime now = QDateTime::currentDateTime();
    bool anyUpdated = false;

    for (auto& pair : robotData_) {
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
        updateCombinedDisplay();
    }
}