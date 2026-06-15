// ros_qt_window.h
#ifndef ROS_QT_WINDOW_H
#define ROS_QT_WINDOW_H

#pragma once

#include <QWidget>
#include <QPushButton>
#include <QLineEdit>
#include <QVBoxLayout>
#include <QTimer>
#include <QThread>
#include <rclcpp/rclcpp.hpp>
#include <std_msgs/msg/empty.hpp>
#include <std_msgs/msg/float64_multi_array.hpp>
#include <std_msgs/msg/string.hpp>
#include <Eigen/Core>
#include <map>

class RosQtWindow : public QWidget {
  Q_OBJECT

public:
  explicit RosQtWindow(QWidget* parent, rclcpp::Node::SharedPtr node);
  ~RosQtWindow();

private slots:
    void onButtonClicked();
  void onButtonClicked_Watpoint();
  void onButtonClicked_variable_impedance();
  void onButtonClicked_externalControl();
  void updateMatrixDisplay(const QString& robot, const Eigen::MatrixXd& matrix);
  void checkRosStatus();

private:
  rclcpp::Node::SharedPtr node_;
  QPushButton* button_;
  QPushButton* button_waypoint;
  QPushButton* start_variable_impedance;
  QPushButton* start_external_control;
  QVBoxLayout* layout_;
  rclcpp::Publisher<std_msgs::msg::String>::SharedPtr pub_;
  QTimer* timer_;

  std::map<QString, QLineEdit*> displays_;
  std::map<QString, rclcpp::Subscription<std_msgs::msg::Float64MultiArray>::SharedPtr> subscribers_;

  void createRobotInterface(const QString& robot, const QString& topic);
};

#endif // ROS_QT_WINDOW_H