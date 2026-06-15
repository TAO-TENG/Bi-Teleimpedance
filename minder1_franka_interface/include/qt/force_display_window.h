// include/qt/force_display_window.h

#ifndef FORCE_DISPLAY_WINDOW_H
#define FORCE_DISPLAY_WINDOW_H

#include <QWidget>
#include <QFrame>
#include <QLabel>
#include <QVBoxLayout>
#include <QHBoxLayout>
#include <QGridLayout>
#include <QPainter>
#include <QTimer>
#include <QDateTime>
#include <QMap>
#include <rclcpp/rclcpp.hpp>
#include <geometry_msgs/msg/wrench_stamped.hpp>

// ========== ForceBarWidget - 单方向力条指示器 ==========
class ForceBarWidget : public QWidget {
    Q_OBJECT
public:
    explicit ForceBarWidget(const QString& axisName = "Force", QWidget* parent = nullptr);

    void setForce(double forceN);
    void setMaxForce(double maxN);
    void setStale(bool stale);
    void setAxisColor(const QColor& color);

    double getMaxForce() const { return maxForce_; }

protected:
    void paintEvent(QPaintEvent* event) override;

private:
    void drawBackground(QPainter& painter);
    void drawScale(QPainter& painter);
    void drawForceBar(QPainter& painter);
    void drawLargeForceValue(QPainter& painter);  // 添加这一行

    QString axisName_;
    double force_ = 0.0;
    double maxForce_ = 50.0;
    bool isStale_ = true;
    QColor axisColor_ = QColor(100, 100, 100);
};

// ========== ForceVectorWidget - 二维力矢量显示 ==========
class ForceVectorWidget : public QWidget {
    Q_OBJECT
public:
    explicit ForceVectorWidget(QWidget* parent = nullptr);

    void setForce(double forceX, double forceZ);
    void setMaxForce(double maxN);
    void setStale(bool stale);

protected:
    void paintEvent(QPaintEvent* event) override;

private:
    void drawBackground(QPainter& painter);
    void drawGrid(QPainter& painter);
    void drawAxes(QPainter& painter);
    void drawForceVector(QPainter& painter);
    void drawForceInfo(QPainter& painter);

    double forceX_ = 0.0;
    double forceZ_ = 0.0;
    double maxForce_ = 50.0;
    bool isStale_ = true;

    int margin_ = 30;
    int displayRadius_ = 100;
    QPointF center_;
};

// ========== ForcePanel - 组合力显示面板 ==========
class ForcePanel : public QFrame {
    Q_OBJECT
public:
    explicit ForcePanel(QWidget* parent = nullptr);

    void updateForce(double leftFx, double leftFz, double rightFx, double rightFz);
    void setMaxForce(double maxN);
    void setStale(bool stale);

private:
    void setupUi();

    ForceBarWidget* xForceWidget_ = nullptr;
    ForceBarWidget* zForceWidget_ = nullptr;
    ForceVectorWidget* vectorWidget_ = nullptr;

    QLabel* leftForceXValue_ = nullptr;
    QLabel* leftForceZValue_ = nullptr;
    QLabel* rightForceXValue_ = nullptr;
    QLabel* rightForceZValue_ = nullptr;
    QLabel* totalForceXValue_ = nullptr;
    QLabel* totalForceZValue_ = nullptr;
    QLabel* statusLabel_ = nullptr;
};

// ========== ForceDisplayWindow - 主窗口 ==========
class ForceDisplayWindow : public QWidget {
    Q_OBJECT
public:
    explicit ForceDisplayWindow(QWidget* parent = nullptr, rclcpp::Node::SharedPtr node = nullptr);
    ~ForceDisplayWindow();

    void addRobot(const QString& robotName, const QString& forceTopicName);
    void setMaxForce(double maxN);

signals:
    void forceUpdated(const QString& robotName, double forceX, double forceZ);

private slots:
    void onForceUpdated(const QString& robotName, double forceX, double forceZ);
    void checkDataFreshness();

private:
    void setupUi();
    void createForceSubscription(const QString& robotName, const QString& topicName);
    void updateForceDisplay();

    rclcpp::Node::SharedPtr node_;
    ForcePanel* forcePanel_ = nullptr;
    QTimer* freshnessTimer_ = nullptr;

    double maxForce_ = 50.0;

    struct RobotForceData {
        double forceX = 0.0;
        double forceZ = 0.0;
        QDateTime lastUpdate;
        bool isStale = true;
    };

    std::map<QString, RobotForceData> robotForceData_;
    std::map<QString, rclcpp::Subscription<geometry_msgs::msg::WrenchStamped>::SharedPtr> forceSubscribers_;

    static constexpr int STALE_TIMEOUT_MS = 1000;
};

#endif // FORCE_DISPLAY_WINDOW_H