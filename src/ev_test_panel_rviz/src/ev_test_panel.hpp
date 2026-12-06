// SIM ONLY: thin RViz2 panel for the ev_test_runner backend.
// It renders /ev_test/status and /ev_test/scenarios (JSON in std_msgs/String) and calls the
// /ev_test/* std_srvs/Trigger services. It never runs shell commands; all logic, the safety
// lock and PASS/FAIL live in the backend (package ev_test_tools).
#pragma once

#include <QComboBox>
#include <QGridLayout>
#include <QGroupBox>
#include <QHBoxLayout>
#include <QJsonObject>
#include <QLabel>
#include <QMap>
#include <QPlainTextEdit>
#include <QProgressBar>
#include <QPushButton>
#include <QTimer>
#include <QVBoxLayout>

#include <chrono>
#include <mutex>
#include <string>
#include <vector>

#include <rclcpp/rclcpp.hpp>
#include <rviz_common/panel.hpp>
#include <std_msgs/msg/string.hpp>
#include <std_srvs/srv/trigger.hpp>

namespace ev_test_panel_rviz
{

class EvTestPanel : public rviz_common::Panel
{
  Q_OBJECT

public:
  explicit EvTestPanel(QWidget * parent = nullptr);
  void onInitialize() override;

private Q_SLOTS:
  void refresh();
  void showSection();

private:
  QPushButton * addButton(QGridLayout * grid, int row, int col, const QString & key, const QString & text,
                          int colspan = 1);
  void call(const QString & service);
  void callConfirmed(const QString & service, const QString & title, const QString & question);
  void buildIndicators(const QJsonObject & status);
  void buildScenarios(const QJsonObject & scen);
  static QString colorOf(const QString & name);
  static void setLight(QLabel * light, const QString & color);

  rclcpp::Node::SharedPtr node_;
  rclcpp::Subscription<std_msgs::msg::String>::SharedPtr status_sub_, scen_sub_;
  QMap<QString, rclcpp::Client<std_srvs::srv::Trigger>::SharedPtr> clients_;

  std::mutex mutex_;
  std::string status_json_, scen_json_;
  std::chrono::steady_clock::time_point status_time_;
  bool have_status_{false}, new_scen_{false};
  std::vector<std::string> responses_;

  QLabel * lock_label_{nullptr};
  QLabel * yield_state_{nullptr};
  QLabel * tau_label_{nullptr};
  QProgressBar * tau_bar_{nullptr};
  QLabel * verdict_{nullptr};
  QLabel * brief_{nullptr};
  QVBoxLayout * groups_layout_{nullptr};
  QGridLayout * scen_grid_{nullptr};
  QComboBox * scen_combo_{nullptr};
  QPlainTextEdit * section_{nullptr};
  QPlainTextEdit * checks_{nullptr};
  QPlainTextEdit * log_{nullptr};
  QMap<QString, QPushButton *> buttons_;
  QMap<QString, QPair<QLabel *, QLabel *>> items_;
  QJsonObject scenarios_;
  bool groups_built_{false};
  bool scen_built_{false};
  int log_seq_{-1};
  QString last_running_;
  QTimer * timer_{nullptr};
};

}  // namespace ev_test_panel_rviz
