// SIM ONLY: thin RViz2 panel for the ev_test_runner backend (see ev_test_panel.hpp).
#include "ev_test_panel.hpp"

#include <QJsonArray>
#include <QJsonDocument>
#include <QMessageBox>
#include <QScrollArea>
#include <QScrollBar>

#include <pluginlib/class_list_macros.hpp>
#include <rviz_common/display_context.hpp>

namespace ev_test_panel_rviz
{

namespace
{
const char * kBackendCmd = "ros2 launch ev_test_tools ev_test_runner.launch.py";

rclcpp::QoS latched()
{
  return rclcpp::QoS(1).reliable().transient_local();
}
}  // namespace

EvTestPanel::EvTestPanel(QWidget * parent) : rviz_common::Panel(parent)
{
  auto * outer = new QVBoxLayout(this);
  outer->setContentsMargins(0, 0, 0, 0);
  auto * scroll = new QScrollArea();
  scroll->setWidgetResizable(true);
  auto * content = new QWidget();
  auto * root = new QVBoxLayout(content);
  scroll->setWidget(content);
  outer->addWidget(scroll);

  auto * banner = new QLabel("SIM ONLY — planning simulator test panel.\nNever use on the vehicle.");
  banner->setAlignment(Qt::AlignCenter);
  banner->setStyleSheet("background:#b71c1c; color:white; font-size:16px; font-weight:bold; padding:4px;");
  root->addWidget(banner);
  lock_label_ = new QLabel("waiting for the backend");
  lock_label_->setWordWrap(true);
  root->addWidget(lock_label_);

  // big yield state and tau
  auto * big = new QGridLayout();
  yield_state_ = new QLabel("–");
  yield_state_->setStyleSheet("font-size:20px; font-weight:bold;");
  tau_label_ = new QLabel("τ –");
  tau_label_->setStyleSheet("font-size:20px; font-weight:bold;");
  tau_bar_ = new QProgressBar();
  tau_bar_->setRange(0, 100);
  tau_bar_->setTextVisible(false);
  tau_bar_->setMaximumHeight(10);
  big->addWidget(yield_state_, 0, 0);
  big->addWidget(tau_label_, 0, 1);
  big->addWidget(tau_bar_, 1, 0, 1, 2);
  root->addLayout(big);
  verdict_ = new QLabel("");
  verdict_->setWordWrap(true);
  verdict_->setStyleSheet("font-weight:bold;");
  root->addWidget(verdict_);

  // buttons
  auto * setup = new QGroupBox("Setup / prep (start the sim outside RViz)");
  auto * sg = new QGridLayout(setup);
  addButton(sg, 0, 0, "start_yield", "Start Yield+Supervisor");
  addButton(sg, 0, 1, "start_generator", "Start Generator");
  addButton(sg, 1, 0, "reset", "Reset");
  addButton(sg, 1, 1, "engage", "Engage");
  root->addWidget(setup);
  auto * scen = new QGroupBox("Scenarios (one at a time)");
  scen_grid_ = new QGridLayout(scen);
  root->addWidget(scen);
  auto * op = new QGroupBox("Operator / stop");
  auto * og = new QGridLayout(op);
  addButton(og, 0, 0, "confirm_resume", "Confirm resume");
  addButton(og, 0, 1, "release_yield", "Release yield");
  addButton(og, 1, 0, "operator_release", "Operator release (f2)");
  auto * rec = addButton(og, 1, 1, "watchdog_recovery", "Watchdog recovery");
  disconnect(rec, nullptr, nullptr, nullptr);
  connect(rec, &QPushButton::clicked, this, [this]() {
    callConfirmed("watchdog_recovery", "Watchdog recovery",
                  "Scene clear?\n\nThis runs MANUAL_RUN 5.2: STOP mode, reset_stop --confirm-scene-clear, "
                  "restart the node, wait for its heartbeat, engage.");
  });
  auto * stop = addButton(og, 2, 0, "stop", "STOP scenario");
  stop->setStyleSheet("background:#ffcc80; font-weight:bold;");
  auto * sd = addButton(og, 2, 1, "shutdown", "Shutdown (not the sim)");
  sd->setStyleSheet("background:#ef9a9a; font-weight:bold;");
  disconnect(sd, nullptr, nullptr, nullptr);
  connect(sd, &QPushButton::clicked, this, [this]() {
    callConfirmed("shutdown", "Shutdown", "Stop the yield node, supervisor and generator started by the "
                                          "backend? The sim keeps running.");
  });
  root->addWidget(op);

  brief_ = new QLabel("no status");
  brief_->setWordWrap(true);
  brief_->setStyleSheet("font-family:monospace; background:#263238; color:#e0f2f1; padding:3px;");
  root->addWidget(brief_);

  groups_layout_ = new QVBoxLayout();
  root->addLayout(groups_layout_);

  auto * info = new QGroupBox("Expected sequence / fail criteria");
  auto * il = new QVBoxLayout(info);
  scen_combo_ = new QComboBox();
  il->addWidget(scen_combo_);
  section_ = new QPlainTextEdit();
  section_->setReadOnly(true);
  section_->setMinimumHeight(220);
  il->addWidget(section_);
  connect(scen_combo_, QOverload<int>::of(&QComboBox::currentIndexChanged), this, &EvTestPanel::showSection);
  root->addWidget(info);

  auto * res = new QGroupBox("PASS / FAIL");
  auto * rl = new QVBoxLayout(res);
  checks_ = new QPlainTextEdit();
  checks_->setReadOnly(true);
  checks_->setMinimumHeight(160);
  checks_->setStyleSheet("font-family:monospace;");
  rl->addWidget(checks_);
  root->addWidget(res);

  auto * lg = new QGroupBox("Backend log");
  auto * ll = new QVBoxLayout(lg);
  log_ = new QPlainTextEdit();
  log_->setReadOnly(true);
  log_->setMinimumHeight(180);
  log_->setStyleSheet("font-family:monospace; font-size:10px;");
  ll->addWidget(log_);
  root->addWidget(lg);
  root->addStretch(1);
}

QPushButton * EvTestPanel::addButton(QGridLayout * grid, int row, int col, const QString & key,
                                     const QString & text, int colspan)
{
  auto * b = new QPushButton(text);
  b->setEnabled(false);
  grid->addWidget(b, row, col, 1, colspan);
  connect(b, &QPushButton::clicked, this, [this, key]() { call(key); });
  buttons_[key] = b;
  return b;
}

void EvTestPanel::onInitialize()
{
  node_ = getDisplayContext()->getRosNodeAbstraction().lock()->get_raw_node();
  status_sub_ = node_->create_subscription<std_msgs::msg::String>(
    "/ev_test/status", latched(), [this](std_msgs::msg::String::ConstSharedPtr msg) {
      std::lock_guard<std::mutex> lock(mutex_);
      status_json_ = msg->data;
      status_time_ = std::chrono::steady_clock::now();
      have_status_ = true;
    });
  scen_sub_ = node_->create_subscription<std_msgs::msg::String>(
    "/ev_test/scenarios", latched(), [this](std_msgs::msg::String::ConstSharedPtr msg) {
      std::lock_guard<std::mutex> lock(mutex_);
      scen_json_ = msg->data;
      new_scen_ = true;
    });
  timer_ = new QTimer(this);
  connect(timer_, &QTimer::timeout, this, &EvTestPanel::refresh);
  timer_->start(250);
}

void EvTestPanel::call(const QString & service)
{
  if (!node_) {
    return;
  }
  auto it = clients_.find(service);
  if (it == clients_.end()) {
    it = clients_.insert(service, node_->create_client<std_srvs::srv::Trigger>(
                                    ("/ev_test/" + service).toStdString()));
  }
  auto client = it.value();
  if (!client->service_is_ready()) {
    std::lock_guard<std::mutex> lock(mutex_);
    responses_.push_back(service.toStdString() + ": backend not available (" + kBackendCmd + ")");
    return;
  }
  const std::string name = service.toStdString();
  client->async_send_request(
    std::make_shared<std_srvs::srv::Trigger::Request>(),
    [this, name](rclcpp::Client<std_srvs::srv::Trigger>::SharedFuture future) {
      const auto r = future.get();
      std::lock_guard<std::mutex> lock(mutex_);
      responses_.push_back(name + ": " + (r->success ? "accepted: " : "REFUSED: ") + r->message);
    });
}

void EvTestPanel::callConfirmed(const QString & service, const QString & title, const QString & question)
{
  if (QMessageBox::question(this, title, question) == QMessageBox::Yes) {
    call(service);
  }
}

QString EvTestPanel::colorOf(const QString & name)
{
  if (name == "green") return "#2e7d32";
  if (name == "yellow") return "#f9a825";
  if (name == "red") return "#c62828";
  return "#9e9e9e";
}

void EvTestPanel::setLight(QLabel * light, const QString & color)
{
  light->setStyleSheet("background:" + colorOf(color) + "; border-radius:6px; border:1px solid #555;");
}

void EvTestPanel::buildScenarios(const QJsonObject & scen)
{
  scenarios_ = scen.value("scenarios").toObject();
  const auto order = scen.value("order").toArray();
  int i = 0;
  for (const auto & k : order) {
    const QString key = k.toString();
    const QString label = scenarios_.value(key).toObject().value("label").toString();
    addButton(scen_grid_, i / 2, i % 2, "run_" + key, label);
    buttons_["run_" + key]->setStyleSheet("text-align:left; padding-left:4px;");
    scen_combo_->addItem(label, key);
    ++i;
  }
  auto * all = addButton(scen_grid_, (i + 1) / 2, 0, "run_all", "Run all (a … g)", 2);
  all->setStyleSheet("font-weight:bold;");
  scen_built_ = true;
}

void EvTestPanel::buildIndicators(const QJsonObject & status)
{
  for (const auto & gv : status.value("indicators").toArray()) {
    const auto g = gv.toObject();
    const QString title = g.value("title").toString();
    auto * box = new QGroupBox(title);
    box->setStyleSheet("QGroupBox{font-weight:bold;}");
    auto * grid = new QGridLayout(box);
    int row = 0;
    for (const auto & iv : g.value("items").toArray()) {
      const QString name = iv.toObject().value("name").toString();
      auto * light = new QLabel();
      light->setFixedSize(12, 12);
      setLight(light, "grey");
      auto * value = new QLabel("–");
      value->setWordWrap(true);
      value->setTextInteractionFlags(Qt::TextSelectableByMouse);
      grid->addWidget(light, row, 0);
      grid->addWidget(new QLabel(name), row, 1);
      grid->addWidget(value, row, 2);
      items_[title + "/" + name] = qMakePair(light, value);
      ++row;
    }
    grid->setColumnStretch(2, 1);
    groups_layout_->addWidget(box);
  }
  groups_built_ = true;
}

void EvTestPanel::showSection()
{
  const QString key = scen_combo_->currentData().toString();
  section_->setPlainText(scenarios_.value(key).toObject().value("section").toString());
}

void EvTestPanel::refresh()
{
  std::string status_json, scen_json;
  bool have, new_scen;
  double age = 1e9;
  std::vector<std::string> responses;
  {
    std::lock_guard<std::mutex> lock(mutex_);
    status_json = status_json_;
    have = have_status_;
    new_scen = new_scen_;
    new_scen_ = false;
    scen_json = scen_json_;
    responses.swap(responses_);
    if (have) {
      age = std::chrono::duration<double>(std::chrono::steady_clock::now() - status_time_).count();
    }
  }
  for (const auto & r : responses) {
    log_->appendPlainText(QString("[panel] ") + QString::fromStdString(r));
  }
  if (new_scen && !scen_built_) {
    buildScenarios(QJsonDocument::fromJson(QByteArray::fromStdString(scen_json)).object());
  }
  if (!have || age > 2.0) {
    lock_label_->setText(QString("BACKEND NOT RUNNING — start it: ") + kBackendCmd);
    lock_label_->setStyleSheet("font-weight:bold; padding:3px; color:white; background:#424242;");
    for (auto * b : buttons_) {
      b->setEnabled(false);
    }
    return;
  }
  const auto st = QJsonDocument::fromJson(QByteArray::fromStdString(status_json)).object();
  if (!groups_built_) {
    buildIndicators(st);
  }
  const auto lock = st.value("lock").toObject();
  const bool ok = lock.value("ok").toBool();
  lock_label_->setText((ok ? "UNLOCKED: " : "LOCKED: ") + lock.value("reason").toString());
  lock_label_->setStyleSheet(QString("font-weight:bold; padding:3px; color:white; background:") +
                             (ok ? "#2e7d32" : "#6d4c41"));
  const auto en = st.value("enabled").toObject();
  for (auto it = buttons_.begin(); it != buttons_.end(); ++it) {
    it.value()->setEnabled(en.value(it.key()).toBool(false));
  }
  for (const auto & gv : st.value("indicators").toArray()) {
    const auto g = gv.toObject();
    const QString title = g.value("title").toString();
    for (const auto & iv : g.value("items").toArray()) {
      const auto item = iv.toObject();
      auto it = items_.find(title + "/" + item.value("name").toString());
      if (it != items_.end()) {
        setLight(it.value().first, item.value("color").toString());
        it.value().second->setText(item.value("text").toString());
      }
    }
  }
  const auto big = st.value("big").toObject();
  yield_state_->setText(big.value("yield_state").toString());
  yield_state_->setStyleSheet("font-size:20px; font-weight:bold; color:" +
                              colorOf(big.value("yield_color").toString()) + ";");
  tau_label_->setText("τ " + big.value("tau").toString());
  tau_label_->setStyleSheet("font-size:16px; font-weight:bold; color:" +
                            colorOf(big.value("tau_color").toString()) + ";");
  tau_bar_->setValue(big.value("tau_bar").toInt());
  brief_->setText(st.value("brief").toString());

  const auto r = st.value("runner").toObject();
  const QString busy = r.value("busy").toString();
  const QString scenario = r.value("scenario").toString();
  QString head = r.value("scenario_label").toString() + ": " + r.value("verdict").toString();
  if (!busy.isEmpty()) {
    head += "   [" + busy + ": " + r.value("step").toString() + "]";
  }
  const auto run_all = r.value("run_all").toObject();
  if (!run_all.isEmpty()) {
    head += QString("   Run all %1/%2").arg(run_all.value("index").toInt() + 1).arg(
      run_all.value("keys").toArray().size());
  }
  verdict_->setText(head);
  if (busy.startsWith("scenario") && scenario != last_running_) {
    last_running_ = scenario;
    const int i = scen_combo_->findData(scenario);
    if (i >= 0) {
      scen_combo_->setCurrentIndex(i);
    }
  }
  QStringList lines;
  for (const auto & l : r.value("check_lines").toArray()) {
    lines << l.toString();
  }
  QStringList results;
  const auto res = r.value("results").toObject();
  for (auto it = res.begin(); it != res.end(); ++it) {
    results << it.key() + "=" + it.value().toString();
  }
  checks_->setPlainText(lines.join("\n") + "\n\nresults: " + results.join(", "));
  const int seq = r.value("log_seq").toInt();
  if (seq != log_seq_) {
    log_seq_ = seq;
    QStringList log;
    for (const auto & l : r.value("log").toArray()) {
      log << l.toString();
    }
    log_->setPlainText(log.join("\n"));
    log_->verticalScrollBar()->setValue(log_->verticalScrollBar()->maximum());
  }
}

}  // namespace ev_test_panel_rviz

PLUGINLIB_EXPORT_CLASS(ev_test_panel_rviz::EvTestPanel, rviz_common::Panel)
