// position_error_display/include/qt/position_error_window.h

#pragma once

#include <QWidget>
#include <QVBoxLayout>
#include <QHBoxLayout>
#include <QGridLayout>
#include <QLabel>
#include <QFrame>
#include <QPainter>
#include <QTimer>
#include <QDateTime>
#include <QString>
#include <map>
#include <mutex>

#include <rclcpp/rclcpp.hpp>
#include <std_msgs/msg/float64_multi_array.hpp>

// ========== 中心位置误差标靶 ==========
class CombinedTargetWidget : public QWidget {
    Q_OBJECT
public:
    explicit CombinedTargetWidget(QWidget* parent = nullptr);

    void setError(double errorX, double errorZ);
    void setMaxRange(double range);
    void setStale(bool stale);

protected:
    void paintEvent(QPaintEvent* event) override;

private:
    void drawTarget(QPainter& painter);
    void drawAxisLabels(QPainter& painter);
    void drawErrorPoint(QPainter& painter);
    void drawErrorValues(QPainter& painter);
    QPointF errorToPixel(double errorX, double errorZ);

    double errorX_ = 0.0;
    double errorZ_ = 0.0;
    double maxRange_ = 0.05;
    bool isStale_ = true;

    QPointF center_;
    double targetRadius_ = 100;
    int margin_ = 50;
};

// ========== 旋转角度指示器 ==========
class RotationIndicatorWidget : public QWidget {
    Q_OBJECT
public:
    explicit RotationIndicatorWidget(QWidget* parent = nullptr);

    void setRotation(double angleDeg);
    void setMaxAngle(double maxDeg);
    void setStale(bool stale);

protected:
    void paintEvent(QPaintEvent* event) override;

private:
    void drawBackground(QPainter& painter);
    void drawAngleScale(QPainter& painter);
    void drawRotationLine(QPainter& painter);
    void drawAngleValue(QPainter& painter);

    double rotationAngle_ = 0.0;  // 度
    double maxAngle_ = 30.0;      // 最大显示角度
    bool isStale_ = true;

    QPointF center_;
    double indicatorRadius_ = 100;
    int margin_ = 50;
};

// ========== 组合位置误差面板 ==========
class CombinedErrorPanel : public QFrame {
    Q_OBJECT
public:
    explicit CombinedErrorPanel(QWidget* parent = nullptr);

    void updateError(double errorX, double errorZ);
    void setMaxRange(double range);
    void setStale(bool stale);

private:
    void setupUi();

    CombinedTargetWidget* targetWidget_;
    QLabel* errorXLabel_;
    QLabel* errorZLabel_;
    QLabel* distanceLabel_;
    QLabel* statusLabel_;
};

// ========== 旋转角度面板 ==========
class RotationPanel : public QFrame {
    Q_OBJECT
public:
    explicit RotationPanel(QWidget* parent = nullptr);

    void updateRotation(double angleDeg, double heightDiffMeters);
    void setMaxAngle(double maxDeg);
    void setStale(bool stale);

private:
    void setupUi();

    RotationIndicatorWidget* rotationWidget_;
    QLabel* heightDiffLabel_value_;
    QLabel* angleLabel_value_;
    QLabel* statusLabel_;
};

// ========== 主窗口 ==========
class PositionErrorWindow : public QWidget {
    Q_OBJECT
public:
    explicit PositionErrorWindow(QWidget* parent = nullptr,
                                  rclcpp::Node::SharedPtr node = nullptr);
    ~PositionErrorWindow();

    void addRobot(const QString& robotName, const QString& topicName);
    void setMaxRange(double range);
    void setMaxAngle(double angleDeg);
    void setRobotDistance(double distance);  // 设置两机器人间距（米）

signals:
    void errorUpdated(const QString& robotName, double errorX, double errorZ);

private slots:
    void onErrorUpdated(const QString& robotName, double errorX, double errorZ);
    void checkDataFreshness();

private:
    void setupUi();
    void createSubscription(const QString& robotName, const QString& topicName);
    void updateCombinedDisplay();

    struct RobotErrorData {
        double errorX = 0.0;
        double errorZ = 0.0;
        QDateTime lastUpdate;
        bool isStale = true;
    };

    rclcpp::Node::SharedPtr node_;
    std::map<QString, rclcpp::Subscription<std_msgs::msg::Float64MultiArray>::SharedPtr> errorSubscribers_;
    std::map<QString, RobotErrorData> robotData_;

    QHBoxLayout* mainLayout_;
    CombinedErrorPanel* combinedPanel_ = nullptr;
    RotationPanel* rotationPanel_ = nullptr;
    QTimer* freshnessTimer_;

    double maxRange_ = 0.05;   // 位置误差显示范围（米）
    double maxAngle_ = 30.0;   // 角度显示范围（度）
    double robotDistance_ = 0.1;  // 两机器人间水平距离（米），用于计算角度


    static constexpr int STALE_TIMEOUT_MS = 1000;
};