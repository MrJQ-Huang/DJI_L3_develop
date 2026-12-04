#include <array>

#include <QCheckBox>
#include <QColor>
#include <QComboBox>
#include <QDockWidget>
#include <QDoubleSpinBox>
#include <QFile>
#include <QFormLayout>
#include <QGroupBox>
#include <QHeaderView>
#include <QHBoxLayout>
#include <QJsonArray>
#include <QJsonDocument>
#include <QJsonObject>
#include <QLabel>
#include <QLineEdit>
#include <QMainWindow>
#include <QProcess>
#include <QPushButton>
#include <QScrollArea>
#include <QSpinBox>
#include <QTabWidget>
#include <QTableWidget>
#include <QTimer>
#include <QToolButton>
#include <QVBoxLayout>

#include <pluginlib/class_list_macros.hpp>
#include <rviz_common/config.hpp>
#include <rviz_common/panel.hpp>

namespace p450_rviz_panel {

class PerceptionPanel : public rviz_common::Panel {
  Q_OBJECT

 public:
  explicit PerceptionPanel(QWidget *parent = nullptr)
      : rviz_common::Panel(parent), root_(qEnvironmentVariable("P450_PERCEPTION_HOME")) {
    auto *layout = new QVBoxLayout(this);
    layout->setContentsMargins(10, 8, 10, 8);
    setMinimumWidth(375);
    buildConnection(layout);
    buildTelemetry(layout);
    auto *tabs = new QTabWidget;
    layout->addWidget(tabs, 1);
    buildModels(tabs);
    buildCalibration(tabs);
    buildTracks(tabs);

    refresh_.setSingleShot(true);
    refresh_.setInterval(140);
    connect(&refresh_, &QTimer::timeout, this, [this]() {
      sendControls(extrinsics_pending_);
      extrinsics_pending_ = false;
    });
    connect(&peer_, &QProcess::readyReadStandardOutput, this, &PerceptionPanel::readStatus);
    connect(&peer_, &QProcess::readyReadStandardError, this, &PerceptionPanel::readLogs);
    connect(&peer_, &QProcess::errorOccurred, this, [this](QProcess::ProcessError error) {
      if (error == QProcess::FailedToStart) finish(tr("无法启动接收端"));
    });
    connect(&peer_, qOverload<int, QProcess::ExitStatus>(&QProcess::finished), this,
            [this](int code, QProcess::ExitStatus) {
              readStatus();
              readLogs();
              finish(closing_ || code == 0 ? tr("已断开") : tr("连接结束，详见 viewer.log"));
            });
    QTimer::singleShot(550, this, &PerceptionPanel::arrangeDocks);
    updateButtons();
  }

  ~PerceptionPanel() override {
    if (peer_.state() == QProcess::NotRunning) return;
    peer_.closeWriteChannel();
    if (!peer_.waitForFinished(2500)) {
      peer_.terminate();
      if (!peer_.waitForFinished(2000)) {
        peer_.kill();
        peer_.waitForFinished(1000);
      }
    }
  }

  void save(rviz_common::Config config) const override {
    rviz_common::Panel::save(config);
    config.mapSetValue("Host", host_->text());
    config.mapSetValue("Port", port_->value());
    config.mapSetValue("User", user_->text());
    config.mapSetValue("Identity", identity_->text());
    config.mapSetValue("LidarBackend", lidar_backend_->currentData());
    config.mapSetValue("RgbBackend", rgb_backend_->currentData());
    config.mapSetValue("Sweeps", sweeps_->value());
    config.mapSetValue("LidarConfidence", lidar_conf_->value());
    config.mapSetValue("RgbConfidence", rgb_conf_->value());
    config.mapSetValue("Geometry", geometry_->isChecked());
    config.mapSetValue("Crop", crop_->isChecked());
    config.mapSetValue("Ceiling", ceiling_->value());
    config.mapSetValue("ShowYolo", show_yolo_->isChecked());
    config.mapSetValue("ShowProjection", show_projection_->isChecked());
    config.mapSetValue("ShowDepth", show_depth_->isChecked());
  }

  void load(const rviz_common::Config &config) override {
    rviz_common::Panel::load(config);
    loading_ = true;
    QString string;
    int integer;
    float real;
    bool checked;
    if (config.mapGetString("Host", &string)) host_->setText(string);
    if (config.mapGetString("User", &string)) user_->setText(string);
    if (config.mapGetString("Identity", &string)) identity_->setText(string);
    if (config.mapGetInt("Port", &integer)) port_->setValue(integer);
    if (config.mapGetInt("Sweeps", &integer)) sweeps_->setValue(integer);
    for (const auto &pair : {std::make_pair("LidarBackend", lidar_backend_),
                             std::make_pair("RgbBackend", rgb_backend_)}) {
      if (config.mapGetString(pair.first, &string) && pair.second->findData(string) >= 0) {
        pair.second->setCurrentIndex(pair.second->findData(string));
      }
    }
    for (const auto &pair : {std::make_pair("LidarConfidence", lidar_conf_),
                             std::make_pair("RgbConfidence", rgb_conf_),
                             std::make_pair("Ceiling", ceiling_)}) {
      if (config.mapGetFloat(pair.first, &real)) pair.second->setValue(real);
    }
    for (const auto &pair : {std::make_pair("Geometry", geometry_), std::make_pair("Crop", crop_),
                             std::make_pair("ShowYolo", show_yolo_),
                             std::make_pair("ShowProjection", show_projection_),
                             std::make_pair("ShowDepth", show_depth_)}) {
      if (config.mapGetBool(pair.first, &checked)) pair.second->setChecked(checked);
    }
    loading_ = false;
  }

 private:
  static QDoubleSpinBox *realInput(double low, double high, double increment, double value, int digits = 2) {
    auto *box = new QDoubleSpinBox;
    box->setDecimals(digits);
    box->setRange(low, high);
    box->setSingleStep(increment);
    box->setValue(value);
    box->setKeyboardTracking(false);
    return box;
  }

  static QFormLayout *scrollForm(QTabWidget *tabs, const QString &name) {
    auto *scroll = new QScrollArea;
    scroll->setWidgetResizable(true);
    scroll->setFrameShape(QFrame::NoFrame);
    auto *content = new QWidget;
    auto *form = new QFormLayout(content);
    form->setFieldGrowthPolicy(QFormLayout::AllNonFixedFieldsGrow);
    scroll->setWidget(content);
    tabs->addTab(scroll, name);
    return form;
  }

  void buildConnection(QVBoxLayout *layout) {
    auto *settings = new QToolButton;
    settings->setText(tr("SSH 连接设置"));
    settings->setToolButtonStyle(Qt::ToolButtonTextBesideIcon);
    settings->setArrowType(Qt::RightArrow);
    settings->setCheckable(true);
    layout->addWidget(settings);
    auto *address = new QWidget;
    auto *form = new QFormLayout(address);
    host_ = new QLineEdit("192.168.1.11");
    user_ = new QLineEdit("amov");
    identity_ = new QLineEdit(root_ + "/ssh/id_ed25519");
    identity_->setPlaceholderText(tr("留空使用默认 SSH 密钥"));
    port_ = new QSpinBox;
    port_->setRange(1, 65535);
    port_->setValue(22);
    form->addRow(tr("飞机地址"), host_);
    form->addRow(tr("SSH 端口"), port_);
    form->addRow(tr("账号"), user_);
    form->addRow(tr("密钥"), identity_);
    layout->addWidget(address);
    address->hide();
    connect(settings, &QToolButton::toggled, address, &QWidget::setVisible);
    connect(settings, &QToolButton::toggled, this, [settings](bool open) {
      settings->setArrowType(open ? Qt::DownArrow : Qt::RightArrow);
    });

    connect_button_ = new QPushButton(tr("连接飞机"));
    disconnect_button_ = new QPushButton(tr("断开"));
    start_button_ = new QPushButton(tr("启动感知"));
    stop_button_ = new QPushButton(tr("停止感知"));
    for (const auto &pair : {std::make_pair(connect_button_, disconnect_button_),
                             std::make_pair(start_button_, stop_button_)}) {
      auto *row = new QHBoxLayout;
      row->addWidget(pair.first);
      row->addWidget(pair.second);
      layout->addLayout(row);
    }
    connect(connect_button_, &QPushButton::clicked, this, &PerceptionPanel::openSession);
    connect(disconnect_button_, &QPushButton::clicked, this, &PerceptionPanel::closeSession);
    connect(start_button_, &QPushButton::clicked, this, [this]() {
      requested_ = true;
      sendControls(false);
      updateButtons();
    });
    connect(stop_button_, &QPushButton::clicked, this, [this]() {
      requested_ = false;
      sendControls(false);
      updateButtons();
    });
    for (auto *edit : {host_, user_, identity_}) {
      connect(edit, &QLineEdit::editingFinished, this, &PerceptionPanel::configChanged);
    }
    connect(port_, qOverload<int>(&QSpinBox::valueChanged), this, &PerceptionPanel::configChanged);
  }

  void buildTelemetry(QVBoxLayout *layout) {
    auto *form = new QFormLayout;
    state_ = new QLabel(tr("未连接"));
    pose_ = new QLabel(tr("等待点云与 IMU"));
    rgb_ = new QLabel(tr("等待连接"));
    lidar_ = new QLabel(tr("等待连接"));
    cloud_ = new QLabel(tr("等待连接"));
    for (auto *label : {state_, pose_, rgb_, lidar_, cloud_}) {
      label->setWordWrap(true);
      label->setTextFormat(Qt::PlainText);
    }
    form->addRow(tr("连接"), state_);
    form->addRow(tr("机体"), pose_);
    form->addRow(tr("可见光"), rgb_);
    form->addRow(tr("3D 推理"), lidar_);
    form->addRow(tr("点云回传"), cloud_);
    layout->addLayout(form);
  }

  void buildModels(QTabWidget *tabs) {
    auto *form = scrollForm(tabs, tr("模型与点云"));
    lidar_backend_ = new QComboBox;
    lidar_backend_->addItem(tr("CenterPoint-ShortRange (360°)"), "centerpoint");
    lidar_backend_->addItem(tr("PointPillars-360 (增强版)"), "pointpillars");
    lidar_backend_->addItem(tr("仅视觉视锥与近场几何"), "geometric_only");
    rgb_backend_ = new QComboBox;
    rgb_backend_->addItem(tr("YOLO11s (FP16)"), "yolo11s");
    rgb_backend_->addItem(tr("YOLO11n (轻量 FP16)"), "yolo11n");
    for (auto *box : {lidar_backend_, rgb_backend_}) {
      box->setSizeAdjustPolicy(QComboBox::AdjustToMinimumContentsLengthWithIcon);
      box->setMinimumContentsLength(12);
    }
    sweeps_ = new QSpinBox;
    sweeps_->setRange(1, 5);
    sweeps_->setValue(3);
    sweeps_->setSuffix(tr(" 帧"));
    lidar_conf_ = realInput(.10, .80, .01, .28);
    rgb_conf_ = realInput(.15, .85, .01, .35);
    geometry_ = new QCheckBox(tr("启用近场几何辅助"));
    crop_ = new QCheckBox(tr("裁剪天花板"));
    ceiling_ = realInput(.50, 12., .05, 2.15);
    ceiling_->setSuffix(tr(" m"));
    geometry_->setChecked(true);
    crop_->setChecked(true);
    form->addRow(tr("3D 引擎"), lidar_backend_);
    form->addRow(tr("2D 引擎"), rgb_backend_);
    form->addRow(tr("多帧累积"), sweeps_);
    form->addRow(tr("点云置信度"), lidar_conf_);
    form->addRow(tr("可见光置信度"), rgb_conf_);
    form->addRow(geometry_);
    form->addRow(crop_, ceiling_);

    const auto change = [this]() {
      if (loading_) return;
      refresh_.start();
      Q_EMIT configChanged();
    };
    for (auto *box : {lidar_backend_, rgb_backend_}) {
      connect(box, qOverload<int>(&QComboBox::currentIndexChanged), this, change);
    }
    for (auto *box : {lidar_conf_, rgb_conf_, ceiling_}) {
      connect(box, qOverload<double>(&QDoubleSpinBox::valueChanged), this, change);
    }
    connect(sweeps_, qOverload<int>(&QSpinBox::valueChanged), this, change);
    connect(geometry_, &QCheckBox::toggled, this, change);
    connect(crop_, &QCheckBox::toggled, this, change);
    connect(crop_, &QCheckBox::toggled, ceiling_, &QWidget::setEnabled);
  }

  void buildCalibration(QTabWidget *tabs) {
    auto *form = scrollForm(tabs, tr("叠加与外参"));
    show_yolo_ = new QCheckBox(tr("显示 2D YOLO 框"));
    show_projection_ = new QCheckBox(tr("显示 3D 跟踪框反投影"));
    show_depth_ = new QCheckBox(tr("叠加激光深度散点"));
    show_yolo_->setChecked(true);
    show_projection_->setChecked(true);
    for (auto *box : {show_yolo_, show_projection_, show_depth_}) {
      form->addRow(box);
      connect(box, &QCheckBox::toggled, this, [this]() {
        if (!loading_) {
          sendOverlay();
          Q_EMIT configChanged();
        }
      });
    }
    auto *calibration = new QGroupBox(tr("相机与雷达外参"));
    auto *values = new QFormLayout(calibration);
    const std::array<QString, 6> names = {"tx", "ty", "tz", tr("横滚"), tr("俯仰"), tr("偏航")};
    const std::array<double, 6> initial = {.05, 0., -.06, 0., 0., 0.};
    for (std::size_t i = 0; i < extrinsics_.size(); ++i) {
      const bool position = i < 3;
      const double limit = position ? 2.0 : 180.0;
      auto *box = realInput(-limit, limit, position ? .01 : .5, initial[i], position ? 3 : 1);
      box->setSuffix(position ? tr(" m") : tr(" °"));
      extrinsics_[i] = box;
      values->addRow(names[i], box);
      connect(box, qOverload<double>(&QDoubleSpinBox::valueChanged), this, [this]() {
        if (loading_) return;
        extrinsics_pending_ = true;
        calibration_state_->setText(tr("外参已调整"));
        refresh_.start();
      });
    }
    save_extrinsics_ = new QPushButton(tr("保存外参"));
    calibration_state_ = new QLabel(tr("连接后读取机载外参"));
    calibration_state_->setWordWrap(true);
    calibration_state_->setTextFormat(Qt::PlainText);
    values->addRow(save_extrinsics_);
    values->addRow(calibration_state_);
    form->addRow(calibration);
    connect(save_extrinsics_, &QPushButton::clicked, this, [this]() {
      sendJson({{"cmd", "save_extrinsics"}, {"extrinsics", extrinsics()}});
    });
  }

  void buildTracks(QTabWidget *tabs) {
    auto *page = new QWidget;
    auto *layout = new QVBoxLayout(page);
    layout->setContentsMargins(4, 7, 4, 4);
    track_count_ = new QLabel(tr("已确认目标 0"));
    layout->addWidget(track_count_);
    tracks_ = new QTableWidget(0, 6);
    tracks_->setHorizontalHeaderLabels({tr("ID"), tr("来源"), tr("距离 m"), tr("方位 °"),
                                        tr("速度 m/s"), tr("置信度")});
    tracks_->setEditTriggers(QAbstractItemView::NoEditTriggers);
    tracks_->verticalHeader()->hide();
    tracks_->horizontalHeader()->setSectionResizeMode(QHeaderView::Stretch);
    tracks_->horizontalHeader()->setSectionResizeMode(1, QHeaderView::ResizeToContents);
    tracks_->setAlternatingRowColors(true);
    layout->addWidget(tracks_);
    tabs->addTab(page, tr("目标"));
  }

  void updateTracks(const QJsonArray &entries) {
    track_count_->setText(tr("已确认目标 %1").arg(entries.size()));
    tracks_->setRowCount(entries.size());
    for (int row = 0; row < entries.size(); ++row) {
      const auto track = entries.at(row).toObject();
      const auto source = track.value("source").toString();
      const bool fused = source == "fused";
      const bool lidar = source == "lidar";
      const QString mode = fused ? tr("RGB+LiDAR") : (lidar ? tr("LiDAR-360") : tr("RGB 视锥"));
      QStringList columns{QString::number(track.value("id").toInt()), mode};
      for (auto key : {"distance_m", "bearing_deg", "speed_mps", "score"}) {
        columns.append(QString::number(track.value(key).toDouble(), 'f', 2));
      }
      for (int column = 0; column < columns.size(); ++column) {
        auto *item = tracks_->item(row, column);
        if (!item) {
          item = new QTableWidgetItem;
          tracks_->setItem(row, column, item);
        }
        item->setText(columns[column]);
        item->setTextAlignment(Qt::AlignCenter);
        if (column == 1) {
          item->setBackground(QColor(fused ? "#c1f2d3" : (lidar ? "#bcf0ff" : "#ffdfa5")));
          item->setForeground(QColor("#1d2935"));
        }
      }
    }
  }

  void arrangeDocks() {
    auto *window = qobject_cast<QMainWindow *>(this->window());
    if (!window) return;
    QDockWidget *image = nullptr;
    QDockWidget *console = nullptr;
    QDockWidget *displays = nullptr;
    for (auto *dock : window->findChildren<QDockWidget *>()) {
      if (dock->windowTitle() == "RealSense RGB") image = dock;
      if (dock->windowTitle() == "Displays") displays = dock;
      if (dock->widget() == this || dock->isAncestorOf(this)) console = dock;
    }
    if (image && console) {
      window->addDockWidget(Qt::RightDockWidgetArea, image);
      if (displays && displays->isVisible()) window->splitDockWidget(image, displays, Qt::Vertical);
      const int image_width = qMax(520, window->width() * 35 / 100);
      window->resizeDocks({console, image}, {402, image_width}, Qt::Horizontal);
      if (displays && displays->isVisible()) {
        window->resizeDocks({image, displays}, {image_width * 3 / 4 + 37, 210}, Qt::Vertical);
      }
    }
  }

  void openSession() {
    if (peer_.state() != QProcess::NotRunning) return;
    if (root_.isEmpty() || host_->text().trimmed().isEmpty() || user_->text().trimmed().isEmpty()) {
      state_->setText(tr("请通过 run.sh 启动，并填写飞机地址和账号"));
      return;
    }
    closing_ = received_error_ = false;
    status_buffer_.clear();
    state_->setText(tr("正在连接…"));
    rgb_->setText(tr("等待数据"));
    lidar_->setText(tr("等待数据"));
    peer_.start("/usr/bin/python3", {root_ + "/viewer.py", host_->text().trimmed(),
                                     QString::number(port_->value()), user_->text().trimmed(),
                                     identity_->text().trimmed()});
    updateButtons();
  }

  void closeSession() {
    if (peer_.state() == QProcess::NotRunning) return;
    closing_ = true;
    state_->setText(tr("正在断开…"));
    peer_.write("disconnect\n");
    peer_.closeWriteChannel();
    QTimer::singleShot(8000, this, [this]() {
      if (closing_ && peer_.state() != QProcess::NotRunning) peer_.terminate();
    });
    updateButtons();
  }

  QJsonObject extrinsics() const {
    QJsonArray translation, rotation;
    for (std::size_t i = 0; i < extrinsics_.size(); ++i) {
      (i < 3 ? translation : rotation).append(extrinsics_[i]->value());
    }
    return {{"translation_m", translation}, {"rotation_deg", rotation}};
  }

  void sendJson(const QJsonObject &command) {
    if (connected_ && !closing_) peer_.write(QJsonDocument(command).toJson(QJsonDocument::Compact) + '\n');
  }

  void sendControls(bool update_extrinsics) {
    QJsonObject fields{{"cmd", "set_config"}, {"enabled", requested_},
                       {"lidar_backend", lidar_backend_->currentData().toString()},
                       {"rgb_backend", rgb_backend_->currentData().toString()},
                       {"sweeps", sweeps_->value()}, {"lidar_conf", lidar_conf_->value()},
                       {"rgb_conf", rgb_conf_->value()}, {"geom_assist", geometry_->isChecked()},
                       {"ceiling_z", crop_->isChecked() ? QJsonValue(ceiling_->value())
                                                       : QJsonValue(QJsonValue::Null)}};
    if (update_extrinsics) fields.insert("extrinsics", extrinsics());
    sendJson(fields);
  }

  void sendOverlay() {
    sendJson({{"cmd", "set_overlay"}, {"yolo", show_yolo_->isChecked()},
              {"projection", show_projection_->isChecked()}, {"depth", show_depth_->isChecked()}});
  }

  void readStatus() {
    status_buffer_.append(peer_.readAllStandardOutput());
    int end;
    while ((end = status_buffer_.indexOf('\n')) >= 0) {
      const auto event = QJsonDocument::fromJson(status_buffer_.left(end)).object();
      status_buffer_.remove(0, end + 1);
      const auto model = event.value("model").toString();
      const auto status = event.value("state").toString();
      if (model == "session") {
        if (status == "connected") {
          connected_ = true;
          state_->setText(tr("已连接 · ROS 2 本地回传"));
          const auto calibration = event.value("settings").toObject().value("extrinsics").toObject();
          loading_ = true;
          for (std::size_t i = 0; i < extrinsics_.size(); ++i) {
            const auto values = calibration.value(i < 3 ? "translation_m" : "rotation_deg").toArray();
            if (values.size() == 3) extrinsics_[i]->setValue(values.at(i % 3).toDouble());
          }
          loading_ = false;
          calibration_state_->setText(tr("已读取机载外参"));
          sendControls(false);
          sendOverlay();
        } else if (status == "error") {
          received_error_ = true;
          state_->setText(event.value("error").toString());
        }
        updateButtons();
      } else if (model == "rgb" || model == "lidar") {
        updateTelemetry(model, status, event);
      } else if (model == "cloud") {
        if (event.contains("fps")) {
          cloud_->setText(tr("%1 Hz · %2 点")
              .arg(event.value("fps").toDouble(), 0, 'f', 1).arg(event.value("visible_points").toInt()));
          updatePose(event.value("pose").toObject());
        } else if (status == "error") {
          cloud_->setText(event.value("error").toString());
        }
      } else if (model == "tracks") {
        updateTracks(event.value("tracks_3d").toArray());
      } else if (model == "config" || model == "config_local") {
        if (status == "saved" && model == "config") calibration_state_->setText(tr("已保存到本机与机载端"));
        if (status == "error") calibration_state_->setText(event.value("error").toString());
      }
    }
  }

  void updateTelemetry(const QString &model, const QString &status, const QJsonObject &event) {
    auto *label = model == "rgb" ? rgb_ : lidar_;
    QString display = event.value("backend").toString();
    if (display == "geometric_only") display = tr("几何与视锥");
    if (!display.isEmpty()) display += " · ";
    if (status == "loading") display += tr("加载中");
    else if (status == "error") display += event.value("error").toString();
    else if (status == "running") display += tr("推理中");
    else display += tr("预览");
    if (event.contains("fps")) {
      display += tr(" · %1 Hz").arg(event.value("fps").toDouble(), 0, 'f', 1);
      if (status == "running") display += tr(" · %1 ms").arg(event.value("inference_ms").toDouble(), 0, 'f', 1);
    }
    label->setText(display);
  }

  void updatePose(const QJsonObject &pose) {
    if (!pose.isEmpty()) {
      const auto height = pose.value("floor_valid").toBool()
          ? tr("离地 %1 m").arg(pose.value("uav_height_m").toDouble(), 0, 'f', 2) : tr("估计地面中");
      const auto attitude = pose.value("imu_valid").toBool()
          ? tr("横滚 %1° / 俯仰 %2°").arg(pose.value("roll_deg").toDouble(), 0, 'f', 1)
                                   .arg(pose.value("pitch_deg").toDouble(), 0, 'f', 1) : tr("等待 IMU");
      pose_->setText(height + " · " + attitude);
    }
  }

  void readLogs() {
    const auto content = peer_.readAllStandardError();
    if (content.isEmpty()) return;
    QFile file(root_ + "/logs/viewer.log");
    if (file.open(QIODevice::WriteOnly | QIODevice::Append)) file.write(content);
  }

  void finish(const QString &state) {
    if (!received_error_) state_->setText(state);
    connected_ = requested_ = closing_ = false;
    rgb_->setText(tr("等待连接"));
    lidar_->setText(tr("等待连接"));
    cloud_->setText(tr("等待连接"));
    pose_->setText(tr("等待点云与 IMU"));
    updateTracks({});
    updateButtons();
  }

  void updateButtons() {
    const bool available = peer_.state() == QProcess::NotRunning;
    connect_button_->setEnabled(available);
    disconnect_button_->setEnabled(!available && !closing_);
    start_button_->setEnabled(connected_ && !closing_ && !requested_);
    stop_button_->setEnabled(connected_ && !closing_ && requested_);
    save_extrinsics_->setEnabled(connected_ && !closing_);
    for (auto *edit : {host_, user_, identity_}) edit->setEnabled(available);
    for (auto *box : extrinsics_) box->setEnabled(connected_ && !closing_);
    port_->setEnabled(available);
  }

  const QString root_;
  QProcess peer_;
  QTimer refresh_;
  QByteArray status_buffer_;
  bool connected_ = false, requested_ = false, closing_ = false, received_error_ = false;
  bool loading_ = false, extrinsics_pending_ = false;
  QLineEdit *host_, *user_, *identity_;
  QSpinBox *port_, *sweeps_;
  QComboBox *lidar_backend_, *rgb_backend_;
  QDoubleSpinBox *lidar_conf_, *rgb_conf_, *ceiling_;
  std::array<QDoubleSpinBox *, 6> extrinsics_;
  QCheckBox *geometry_, *crop_, *show_yolo_, *show_projection_, *show_depth_;
  QPushButton *connect_button_, *start_button_, *stop_button_, *disconnect_button_, *save_extrinsics_;
  QLabel *state_, *pose_, *rgb_, *lidar_, *cloud_, *track_count_, *calibration_state_;
  QTableWidget *tracks_;
};

}  // namespace p450_rviz_panel

PLUGINLIB_EXPORT_CLASS(p450_rviz_panel::PerceptionPanel, rviz_common::Panel)

#include "perception_panel.moc"
