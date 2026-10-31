#include "tf_shift_panel.h"
#include <ament_index_cpp/get_package_share_directory.hpp>
#include <pluginlib/class_list_macros.hpp>
#include <yaml-cpp/yaml.h>

#include <QFormLayout>
#include <QGridLayout>
#include <QGroupBox>

#include <lifecycle_msgs/msg/state.hpp>
#include <rviz_common/display_context.hpp>

#include <algorithm>
#include <cmath>
#include <exception>
#include <iostream>
#include <string>

namespace tf_shift_panel
{

    DirectionalControlWidget::DirectionalControlWidget(QWidget *parent)
        : QWidget(parent)
    {

        setFixedSize(200, 200);
        setMouseTracking(true);
        setFocusPolicy(Qt::StrongFocus);
        XYR_memory_list.setKey(QString::fromStdString("direction"));
    }

    DirectionalControlWidget::~DirectionalControlWidget()
    {
        if (XYR_memory_list.isAttached())
        {
            XYR_memory_list.detach();
        }
    }

    bool DirectionalControlWidget::eventFilter(QObject *obj, QEvent *event)
    {
        if (obj != this)
            return QWidget::eventFilter(obj, event);

        if (event->type() == QEvent::KeyPress)
        {
            QKeyEvent *keyEvent = static_cast<QKeyEvent *>(event);
            keyPressEvent(keyEvent);
            return true;
        }
        else if (event->type() == QEvent::KeyRelease)
        {
            QKeyEvent *keyEvent = static_cast<QKeyEvent *>(event);
            keyReleaseEvent(keyEvent);
            return true;
        }
        return QWidget::eventFilter(obj, event);
    }

    void DirectionalControlWidget::forcePublishValues(double x, double y, double yaw)
    {
        if (writeDirection(x, y, yaw))
        {
            emit directionChanged();
            setFocus();
            std::cout << "Force published TF params: X=" << x
                      << " Y=" << y << " Rotation=" << yaw << std::endl;
        }
    }

    void DirectionalControlWidget::paintEvent(QPaintEvent *event)
    {
        Q_UNUSED(event);
        QPainter painter(this);
        painter.setRenderHints(QPainter::Antialiasing | QPainter::SmoothPixmapTransform);

        QPoint centerPoint = rect().center();
        double radius = (std::min(width(), height()) - 20) / 2.0;
        drawRect_ = QRectF(centerPoint.x() - radius, centerPoint.y() - radius,
                           radius * 2, radius * 2);
        double arcHeight = radius / 2.0;

        painter.setPen(Qt::NoPen);
        painter.setBrush(QColor("#EAEAEA"));
        painter.drawEllipse(drawRect_);

        transShaped[0] = gradientArc(45.0, 90.0, arcHeight);
        transShaped[1] = gradientArc(225.0, 90.0, arcHeight);
        transShaped[2] = gradientArc(135.0, 90.0, arcHeight);
        transShaped[3] = gradientArc(315.0, 90.0, arcHeight);

        painter.setBrush(QColor("#D0D0D0"));
        for (auto &path : transShaped)
        {
            painter.drawPath(path);
        }

        double centerRadius = radius / 2.0;
        centerRect_ = QRectF(centerPoint.x() - centerRadius,
                             centerPoint.y() - centerRadius,
                             centerRadius * 2, centerRadius * 2);

        ccwPath_ = createSemiCircle(false);
        cwPath_ = createSemiCircle(true);

        painter.setBrush((pressedBtn_ == PressBtnType::CCW) ? QColor(0, 0, 0, 63) : QColor("#D0D0D0"));
        painter.drawPath(ccwPath_);

        painter.setBrush((pressedBtn_ == PressBtnType::CW) ? QColor(0, 0, 0, 63) : QColor("#D0D0D0"));
        painter.drawPath(cwPath_);

        painter.setPen(QPen(Qt::black, 2));
        QFont font = painter.font();
        font.setPixelSize(16);
        painter.setFont(font);

        painter.drawText(QRectF(drawRect_.x(), centerRect_.y(), radius / 2, radius),
                         Qt::AlignCenter, "<");
        painter.drawText(QRectF(centerRect_.x(), drawRect_.y(), radius, radius / 2),
                         Qt::AlignCenter, "^");
        painter.drawText(QRectF(centerRect_.topRight().x(), centerRect_.topRight().y(),
                                radius / 2, radius),
                         Qt::AlignCenter, ">");
        painter.drawText(QRectF(centerRect_.bottomLeft().x(),
                                centerRect_.bottomLeft().y(), radius, radius / 2),
                         Qt::AlignCenter, "v");

        font.setPixelSize(24);
        painter.setFont(font);
        painter.drawText(cwPath_.boundingRect(), Qt::AlignCenter, "↻");
        painter.drawText(ccwPath_.boundingRect(), Qt::AlignCenter, "↺");

        if (pressedBtn_ != PressBtnType::None &&
            (pressedBtn_ != PressBtnType::CCW && pressedBtn_ != PressBtnType::CW))
        {
            painter.setBrush(QColor(0, 0, 0, 63));
            int index = static_cast<int>(pressedBtn_) - 3;
            if (index >= 0 && index < 4)
            {
                painter.drawPath(transShaped[index]);
            }
        }
    }

    void DirectionalControlWidget::mousePressEvent(QMouseEvent *event)
    {
        if (event->button() == Qt::LeftButton)
        {
            QPoint point = event->pos();

            if (isPointInPath(point, ccwPath_))
            {
                pressedBtn_ = PressBtnType::CCW;
                createTwist(2, 0.017);
                emit directionChanged();
            }
            else if (isPointInPath(point, cwPath_))
            {
                pressedBtn_ = PressBtnType::CW;
                createTwist(2, -0.017);
                emit directionChanged();
            }
            else if (isPointInCircle(point, drawRect_.toRect()))
            {
                QPoint center = drawRect_.center().toPoint();
                double angle = atan2(point.y() - center.y(), point.x() - center.x());
                angle = -angle * (180.0 / M_PI);
                if (angle < 0)
                    angle += 360.0;

                if (angle < 45 || angle >= 315)
                {
                    pressedBtn_ = PressBtnType::Right;
                    createTwist(1, -0.05);
                    emit directionChanged();
                }
                else if (angle >= 45 && angle < 135)
                {
                    pressedBtn_ = PressBtnType::Up;
                    createTwist(0, 0.05);
                    emit directionChanged();
                }
                else if (angle >= 135 && angle < 225)
                {
                    pressedBtn_ = PressBtnType::Left;
                    createTwist(1, 0.05);
                    emit directionChanged();
                }
                else if (angle >= 225 && angle < 315)
                {
                    pressedBtn_ = PressBtnType::Down;
                    createTwist(0, -0.05);
                    emit directionChanged();
                }
            }
            update();
        }
        QWidget::mousePressEvent(event);
    }

    void DirectionalControlWidget::keyPressEvent(QKeyEvent *event)
    {
        switch (event->key())
        {
        case Qt::Key_W:
            pressedBtn_ = PressBtnType::Up;
            createTwist(0, 0.05);
            emit directionChanged();
            break;
        case Qt::Key_S:
            pressedBtn_ = PressBtnType::Down;
            createTwist(0, -0.05);
            emit directionChanged();
            break;
        case Qt::Key_A:
            pressedBtn_ = PressBtnType::Left;
            createTwist(1, 0.05);
            emit directionChanged();
            break;
        case Qt::Key_D:
            pressedBtn_ = PressBtnType::Right;
            createTwist(1, -0.05);
            emit directionChanged();
            break;
        case Qt::Key_Q:
            pressedBtn_ = PressBtnType::CCW;
            createTwist(2, 0.017);
            emit directionChanged();
            break;
        case Qt::Key_E:
            pressedBtn_ = PressBtnType::CW;
            createTwist(2, -0.017);
            emit directionChanged();
            break;
        default:
            QWidget::keyPressEvent(event);
            return;
        }

        update();
    }

    void DirectionalControlWidget::mouseReleaseEvent(QMouseEvent *event)
    {
        if (pressedBtn_ != PressBtnType::None)
        {
            pressedBtn_ = PressBtnType::None;
            update();
        }
        QWidget::mouseReleaseEvent(event);
    }

    void DirectionalControlWidget::keyReleaseEvent(QKeyEvent *event)
    {
        Q_UNUSED(event);
        pressedBtn_ = PressBtnType::None;
        update();
    }

    bool DirectionalControlWidget::isPointInCircle(const QPoint &point, const QRect &rect)
    {
        QPoint center = rect.center();
        int dx = point.x() - center.x();
        int dy = point.y() - center.y();
        return (dx * dx + dy * dy) <= (rect.width() / 2 * rect.width() / 2);
    }

    bool DirectionalControlWidget::isPointInPath(const QPoint &point, const QPainterPath &path)
    {
        return path.contains(point);
    }

    QPainterPath DirectionalControlWidget::gradientArc(double startAngle, double angleLength, double arcHeight)
    {
        QPainterPath path;
        path.arcMoveTo(drawRect_, startAngle);
        path.arcTo(drawRect_, startAngle, angleLength);

        QPainterPath innerPath;
        innerPath.addEllipse(drawRect_.adjusted(arcHeight, arcHeight, -arcHeight, -arcHeight));

        return path - innerPath;
    }

    QPainterPath DirectionalControlWidget::createSemiCircle(bool left)
    {
        QPainterPath path;
        QRectF baseRect = centerRect_.adjusted(2, 2, -2, -2);

        if (left)
        {
            path.arcMoveTo(baseRect, 90);
            path.arcTo(baseRect, 90, 180);
        }
        else
        {
            path.arcMoveTo(baseRect, 270);
            path.arcTo(baseRect, 270, 180);
        }
        path.closeSubpath();
        return path;
    }

    void DirectionalControlWidget::createTwist(int switchXYR, double delta)
    {
        if (ensureSharedMemoryAttached())
        {

            XYR_memory_list.lock();

            double *data = static_cast<double *>(XYR_memory_list.data());
            if (data)
            {
                data[switchXYR] += delta;
            }
            XYR_memory_list.unlock();
        }
        else
        {
            std::cerr << "Failed to attach shared memory: " << XYR_memory_list.errorString().toStdString() << std::endl;
        }
    }

    bool DirectionalControlWidget::ensureSharedMemoryAttached()
    {
        if (XYR_memory_list.isAttached())
        {
            return true;
        }

        if (XYR_memory_list.attach())
        {
            return true;
        }

        if (XYR_memory_list.create(sizeof(double) * QSharedMemoryLen))
        {
            XYR_memory_list.lock();
            double *data = static_cast<double *>(XYR_memory_list.data());
            if (data)
            {
                data[0] = directionArray[0];
                data[1] = directionArray[1];
                data[2] = directionArray[2];
            }
            XYR_memory_list.unlock();
            return true;
        }

        if (XYR_memory_list.error() == QSharedMemory::AlreadyExists && XYR_memory_list.attach())
        {
            return true;
        }

        std::cerr << "Failed to attach/create shared memory: "
                  << XYR_memory_list.errorString().toStdString() << std::endl;
        return false;
    }

    bool DirectionalControlWidget::writeDirection(double x, double y, double yaw)
    {
        if (!ensureSharedMemoryAttached())
        {
            return false;
        }

        XYR_memory_list.lock();
        double *data = static_cast<double *>(XYR_memory_list.data());
        if (!data)
        {
            XYR_memory_list.unlock();
            std::cerr << "Shared memory data is null" << std::endl;
            return false;
        }

        data[0] = x;
        data[1] = y;
        data[2] = yaw;
        directionArray[0] = x;
        directionArray[1] = y;
        directionArray[2] = yaw;
        XYR_memory_list.unlock();
        return true;
    }

    Rviz2Panel::Rviz2Panel(QWidget *parent)
        : rviz_common::Panel(parent)
    {
        auto *layout = new QVBoxLayout(this);
        controlWidget_ = new DirectionalControlWidget();
        xSpinBox_ = new QDoubleSpinBox();
        ySpinBox_ = new QDoubleSpinBox();
        rotationSpinBox_ = new QDoubleSpinBox();
        forceYamlButton_ = new QPushButton("强制发布");
        forceYamlButton_->setToolTip("将当前输入的 X/Y/Rotation 写入 map->odom 发布参数");

        for (QDoubleSpinBox *spin_box : {xSpinBox_, ySpinBox_, rotationSpinBox_})
        {
            spin_box->setRange(-10000.0, 10000.0);
            spin_box->setDecimals(6);
            spin_box->setSingleStep(0.05);
        }
        rotationSpinBox_->setSingleStep(0.017);

        auto *inputLayout = new QFormLayout();
        inputLayout->addRow("X", xSpinBox_);
        inputLayout->addRow("Y", ySpinBox_);
        inputLayout->addRow("Rotation", rotationSpinBox_);

        layout->addWidget(controlWidget_);
        layout->addLayout(inputLayout);
        layout->addWidget(forceYamlButton_);
        buildPreflightUi(layout);
        layout->addStretch();

        controlWidget_->installEventFilter(controlWidget_);
        controlWidget_->setFocus();
        loadYamlConfigToInputs();

        connect(forceYamlButton_, &QPushButton::clicked, this, [this]() {
            controlWidget_->forcePublishValues(
                xSpinBox_->value(),
                ySpinBox_->value(),
                rotationSpinBox_->value());
        });

        preflightTimer_ = new QTimer(this);
        preflightTimer_->setInterval(static_cast<int>(checkPeriod_.count()));
        connect(preflightTimer_, &QTimer::timeout, this, [this]() {
            pollPreflightChecks();
            refreshPreflightUi();
        });
        preflightTimer_->start();
    }

    Rviz2Panel::~Rviz2Panel()
    {
        if (preflightTimer_ != nullptr)
        {
            preflightTimer_->stop();
        }
        refereeSub_.reset();
        serialConnectionTimeSub_.reset();
        cmdVelChassisSub_.reset();
        lifecycleClients_.clear();
        node_.reset();
    }

    void Rviz2Panel::onInitialize()
    {
        auto node_abstraction = getDisplayContext()->getRosNodeAbstraction().lock();
        if (!node_abstraction)
        {
            nav2Detail_->setText("无法取得 RViz ROS 节点");
            serialDetail_->setText("无法取得 RViz ROS 节点");
            cmdVelDetail_->setText("无法取得 RViz ROS 节点");
            setLamp(nav2Lamp_, LampState::Error);
            setLamp(serialLamp_, LampState::Error);
            setLamp(cmdVelLamp_, LampState::Error);
            return;
        }

        node_ = node_abstraction->get_raw_node();
        initializeRosChecks();
        pollPreflightChecks();
        refreshPreflightUi();
    }

    void Rviz2Panel::buildPreflightUi(QVBoxLayout *layout)
    {
        auto *group = new QGroupBox("赛前自检", this);
        auto *grid = new QGridLayout(group);
        grid->setColumnStretch(2, 1);
        grid->setHorizontalSpacing(8);
        grid->setVerticalSpacing(8);

        auto add_row = [grid, group](
                           int row,
                           const QString &name,
                           QLabel *&lamp,
                           QLabel *&detail) {
            lamp = new QLabel(group);
            lamp->setFixedSize(16, 16);
            lamp->setToolTip("灰色：检测中；绿色：正常；红色：异常");
            setLamp(lamp, LampState::Unknown);

            auto *name_label = new QLabel(name, group);
            QFont font = name_label->font();
            font.setBold(true);
            name_label->setFont(font);

            detail = new QLabel("等待检测", group);
            detail->setWordWrap(true);
            detail->setTextInteractionFlags(Qt::TextSelectableByMouse);

            grid->addWidget(lamp, row, 0, Qt::AlignTop);
            grid->addWidget(name_label, row, 1, Qt::AlignTop);
            grid->addWidget(detail, row, 2, Qt::AlignTop);
        };

        add_row(0, "Nav2", nav2Lamp_, nav2Detail_);
        add_row(1, "串口", serialLamp_, serialDetail_);
        add_row(2, "cmd_vel_chassis", cmdVelLamp_, cmdVelDetail_);

        layout->addWidget(group);
    }

    void Rviz2Panel::initializeRosChecks()
    {
        if (!node_)
        {
            return;
        }

        {
            std::lock_guard<std::mutex> lock(statusMutex_);
            for (const auto &node_name : nav2LifecycleNodes_)
            {
                nav2Statuses_.try_emplace(node_name, NavNodeStatus{});
            }
        }

        for (const auto &node_name : nav2LifecycleNodes_)
        {
            lifecycleClients_[node_name] =
                node_->create_client<lifecycle_msgs::srv::GetState>(
                    node_name + "/get_state");
        }

        refereeSub_ = node_->create_subscription<referee_msg::msg::Referee>(
            "/Referee",
            rclcpp::QoS(10),
            [this](const referee_msg::msg::Referee::SharedPtr) {
                std::lock_guard<std::mutex> lock(statusMutex_);
                refereeReceived_ = true;
                lastRefereeTime_ = std::chrono::steady_clock::now();
            });

        serialConnectionTimeSub_ = node_->create_subscription<std_msgs::msg::Float64>(
            "/serial/connection_time",
            rclcpp::QoS(1).transient_local(),
            [this](const std_msgs::msg::Float64::SharedPtr msg) {
                if (!std::isfinite(msg->data) || msg->data < 0.0)
                {
                    return;
                }
                std::lock_guard<std::mutex> lock(statusMutex_);
                serialConnectionTimeSeconds_ = msg->data;
                serialConnectionTimeLogged_ = false;
            });

        cmdVelChassisSub_ = node_->create_subscription<geometry_msgs::msg::Twist>(
            "/cmd_vel_chassis",
            rclcpp::QoS(10),
            [this](const geometry_msgs::msg::Twist::SharedPtr msg) {
                std::lock_guard<std::mutex> lock(statusMutex_);
                cmdVelReceived_ = true;
                lastCmdVelTime_ = std::chrono::steady_clock::now();
                lastCmdVel_ = *msg;
            });
    }

    void Rviz2Panel::pollPreflightChecks()
    {
        if (!node_)
        {
            return;
        }
        pollNav2LifecycleStates();
    }

    void Rviz2Panel::pollNav2LifecycleStates()
    {
        if (!node_)
        {
            return;
        }

        const auto visible_nodes = getNodeNames();
        const auto now = std::chrono::steady_clock::now();

        for (const auto &node_name : nav2LifecycleNodes_)
        {
            const bool node_present = containsNode(visible_nodes, node_name);
            const auto client_it = lifecycleClients_.find(node_name);
            if (client_it == lifecycleClients_.end())
            {
                continue;
            }
            const auto client = client_it->second;
            bool should_send_request = false;

            {
                std::lock_guard<std::mutex> lock(statusMutex_);
                auto &status = nav2Statuses_[node_name];
                status.node_present = node_present;

                if (!node_present)
                {
                    status.request_pending = false;
                    status.has_response = false;
                    status.lamp = LampState::Error;
                    status.detail = "节点未启动";
                    continue;
                }

                if (!client->service_is_ready())
                {
                    status.request_pending = false;
                    status.lamp = LampState::Error;
                    status.detail = "get_state 服务不可用";
                    continue;
                }

                if (status.request_pending)
                {
                    if ((now - status.request_time) > lifecycleRequestTimeout_)
                    {
                        status.request_pending = false;
                        status.lamp = LampState::Error;
                        status.detail = "get_state 请求超时";
                    }
                    else
                    {
                        continue;
                    }
                }

                status.request_pending = true;
                status.request_time = now;
                if (!status.has_response)
                {
                    status.lamp = LampState::Unknown;
                    status.detail = "正在查询";
                }
                should_send_request = true;
            }

            if (!should_send_request)
            {
                continue;
            }

            auto request = std::make_shared<lifecycle_msgs::srv::GetState::Request>();
            try
            {
                client->async_send_request(
                    request,
                    [this, node_name](
                        rclcpp::Client<lifecycle_msgs::srv::GetState>::SharedFuture future) {
                        std::lock_guard<std::mutex> lock(statusMutex_);
                        auto &status = nav2Statuses_[node_name];
                        status.request_pending = false;

                        try
                        {
                            const auto response = future.get();
                            status.has_response = true;
                            const auto state_id = response->current_state.id;
                            const auto &state_label = response->current_state.label;
                            if (state_id == lifecycle_msgs::msg::State::PRIMARY_STATE_ACTIVE)
                            {
                                status.lamp = LampState::Ok;
                                status.detail = state_label.empty() ? "active" : state_label;
                            }
                            else
                            {
                                status.lamp = LampState::Error;
                                status.detail = state_label.empty()
                                                    ? ("state id=" + std::to_string(state_id))
                                                    : state_label;
                            }
                        }
                        catch (const std::exception &ex)
                        {
                            status.has_response = false;
                            status.lamp = LampState::Error;
                            status.detail = std::string("查询失败: ") + ex.what();
                        }
                    });
            }
            catch (const std::exception &ex)
            {
                std::lock_guard<std::mutex> lock(statusMutex_);
                auto &status = nav2Statuses_[node_name];
                status.request_pending = false;
                status.has_response = false;
                status.lamp = LampState::Error;
                status.detail = std::string("发送请求失败: ") + ex.what();
            }
        }
    }

    void Rviz2Panel::refreshPreflightUi()
    {
        if (!node_)
        {
            setLamp(nav2Lamp_, LampState::Unknown);
            setLamp(serialLamp_, LampState::Unknown);
            setLamp(cmdVelLamp_, LampState::Unknown);
            return;
        }

        const auto visible_nodes = getNodeNames();
        const auto now = std::chrono::steady_clock::now();

        LampState nav_lamp = LampState::Ok;
        std::size_t active_count = 0;
        std::vector<std::string> nav_errors;
        bool has_unknown = false;

        bool referee_received = false;
        double serial_connection_time = -1.0;
        bool serial_connection_time_logged = false;
        bool cmd_vel_received = false;
        std::chrono::steady_clock::time_point last_referee;
        std::chrono::steady_clock::time_point last_cmd_vel;
        geometry_msgs::msg::Twist last_cmd_vel_msg;

        {
            std::lock_guard<std::mutex> lock(statusMutex_);
            for (const auto &node_name : nav2LifecycleNodes_)
            {
                const auto status_it = nav2Statuses_.find(node_name);
                if (status_it == nav2Statuses_.end())
                {
                    has_unknown = true;
                    continue;
                }

                const auto &status = status_it->second;
                if (status.lamp == LampState::Ok)
                {
                    ++active_count;
                }
                else if (status.lamp == LampState::Unknown)
                {
                    has_unknown = true;
                }
                else
                {
                    nav_errors.push_back(
                        shortNodeName(node_name) + ": " + status.detail);
                }
            }

            referee_received = refereeReceived_;
            serial_connection_time = serialConnectionTimeSeconds_;
            serial_connection_time_logged = serialConnectionTimeLogged_;
            cmd_vel_received = cmdVelReceived_;
            last_referee = lastRefereeTime_;
            last_cmd_vel = lastCmdVelTime_;
            last_cmd_vel_msg = lastCmdVel_;
        }

        if (!nav_errors.empty())
        {
            nav_lamp = LampState::Error;
            nav2Detail_->setText(QString::fromStdString(joinLines(nav_errors)));
        }
        else if (has_unknown)
        {
            nav_lamp = LampState::Unknown;
            nav2Detail_->setText(
                QString("正在检查（%1/%2 ACTIVE）")
                    .arg(active_count)
                    .arg(nav2LifecycleNodes_.size()));
        }
        else
        {
            nav_lamp = LampState::Ok;
            nav2Detail_->setText(
                QString("%1/%2 ACTIVE")
                    .arg(active_count)
                    .arg(nav2LifecycleNodes_.size()));
        }
        setLamp(nav2Lamp_, nav_lamp);

        std::vector<std::string> serial_errors;
        for (const auto &serial_node : serialNodes_)
        {
            if (!containsNode(visible_nodes, serial_node))
            {
                serial_errors.push_back(shortNodeName(serial_node) + " 未启动");
            }
        }

        if (!referee_received)
        {
            serial_errors.emplace_back("尚未收到 /Referee");
        }
        else
        {
            const auto age =
                std::chrono::duration_cast<std::chrono::milliseconds>(now - last_referee);
            if (age > refereeTimeout_)
            {
                serial_errors.push_back(
                    "/Referee 超时 " + std::to_string(age.count()) + " ms");
            }
        }

        if (serial_errors.empty())
        {
            setLamp(serialLamp_, LampState::Ok);
            if (serial_connection_time >= 0.0)
            {
                serialDetail_->setText(
                    QString("收发节点正常，/Referee 持续更新，连接耗时 %1 s")
                        .arg(serial_connection_time, 0, 'f', 3));
                if (!serial_connection_time_logged)
                {
                    RCLCPP_INFO(
                        node_->get_logger(),
                        "串口判断正常：打开到首个有效 /Referee 用时 %.3f s",
                        serial_connection_time);
                    std::lock_guard<std::mutex> lock(statusMutex_);
                    serialConnectionTimeLogged_ = true;
                }
            }
            else
            {
                serialDetail_->setText("收发节点正常，/Referee 持续更新");
            }
        }
        else
        {
            {
                std::lock_guard<std::mutex> lock(statusMutex_);
                serialConnectionTimeSeconds_ = -1.0;
                serialConnectionTimeLogged_ = false;
            }
            setLamp(serialLamp_, LampState::Error);
            serialDetail_->setText(QString::fromStdString(joinLines(serial_errors)));
        }

        if (!cmd_vel_received)
        {
            setLamp(cmdVelLamp_, LampState::Error);
            cmdVelDetail_->setText("尚未收到 /cmd_vel_chassis");
        }
        else
        {
            const auto age =
                std::chrono::duration_cast<std::chrono::milliseconds>(now - last_cmd_vel);
            if (age > cmdVelTimeout_)
            {
                setLamp(cmdVelLamp_, LampState::Error);
                cmdVelDetail_->setText(
                    QString("消息超时 %1 ms\nvx=%2  vy=%3  wz=%4")
                        .arg(age.count())
                        .arg(last_cmd_vel_msg.linear.x, 0, 'f', 2)
                        .arg(last_cmd_vel_msg.linear.y, 0, 'f', 2)
                        .arg(last_cmd_vel_msg.angular.z, 0, 'f', 2));
            }
            else
            {
                setLamp(cmdVelLamp_, LampState::Ok);
                cmdVelDetail_->setText(
                    QString("vx=%1  vy=%2  wz=%3")
                        .arg(last_cmd_vel_msg.linear.x, 0, 'f', 2)
                        .arg(last_cmd_vel_msg.linear.y, 0, 'f', 2)
                        .arg(last_cmd_vel_msg.angular.z, 0, 'f', 2));
            }
        }
    }

    std::vector<std::string> Rviz2Panel::getNodeNames() const
    {
        std::vector<std::string> names;
        if (!node_)
        {
            return names;
        }

        try
        {
            const auto graph_names =
                node_->get_node_graph_interface()->get_node_names_and_namespaces();
            names.reserve(graph_names.size());
            for (const auto &item : graph_names)
            {
                const auto &name = item.first;
                const auto &node_namespace = item.second;
                if (node_namespace.empty() || node_namespace == "/")
                {
                    names.push_back("/" + name);
                }
                else if (node_namespace.back() == '/')
                {
                    names.push_back(node_namespace + name);
                }
                else
                {
                    names.push_back(node_namespace + "/" + name);
                }
            }
        }
        catch (const std::exception &ex)
        {
            RCLCPP_WARN_THROTTLE(
                node_->get_logger(),
                *node_->get_clock(),
                5000,
                "Failed to query ROS graph: %s",
                ex.what());
        }
        return names;
    }

    bool Rviz2Panel::containsNode(
        const std::vector<std::string> &node_names,
        const std::string &expected_name)
    {
        return std::find(node_names.begin(), node_names.end(), expected_name) !=
               node_names.end();
    }

    std::string Rviz2Panel::shortNodeName(const std::string &full_name)
    {
        const auto pos = full_name.find_last_of('/');
        if (pos == std::string::npos || pos + 1 >= full_name.size())
        {
            return full_name;
        }
        return full_name.substr(pos + 1);
    }

    std::string Rviz2Panel::joinLines(const std::vector<std::string> &lines)
    {
        std::string result;
        for (std::size_t i = 0; i < lines.size(); ++i)
        {
            if (i != 0)
            {
                result += "\n";
            }
            result += lines[i];
        }
        return result;
    }

    void Rviz2Panel::setLamp(QLabel *lamp, LampState state)
    {
        if (lamp == nullptr)
        {
            return;
        }

        QString color = "#8a8a8a";
        if (state == LampState::Ok)
        {
            color = "#2ecc71";
        }
        else if (state == LampState::Error)
        {
            color = "#e74c3c";
        }

        lamp->setStyleSheet(
            QString("background-color: %1; border: 1px solid #555; border-radius: 8px;")
                .arg(color));
    }

    bool Rviz2Panel::loadYamlConfig(double &x, double &y, double &yaw) const
    {
        try
        {
            const std::string config_path =
                ament_index_cpp::get_package_share_directory("modify_map_to_odom") +
                "/config/config.yaml";
            const YAML::Node root = YAML::LoadFile(config_path);
            YAML::Node params;

            if (root["/**"])
            {
                params = root["/**"]["ros__parameters"];
            }
            else
            {
                params = root["ros__parameters"];
            }

            if (!params || !params["X"] || !params["Y"] || !params["Rotation"])
            {
                std::cerr << "Missing X/Y/Rotation in " << config_path << std::endl;
                return false;
            }

            x = params["X"].as<double>();
            y = params["Y"].as<double>();
            yaw = params["Rotation"].as<double>();
            return true;
        }
        catch (const std::exception &ex)
        {
            std::cerr << "Failed to load YAML TF params: " << ex.what() << std::endl;
            return false;
        }
    }

    void Rviz2Panel::loadYamlConfigToInputs()
    {
        double x = 0.0;
        double y = 0.0;
        double yaw = 0.0;
        if (!loadYamlConfig(x, y, yaw))
        {
            return;
        }

        xSpinBox_->setValue(x);
        ySpinBox_->setValue(y);
        rotationSpinBox_->setValue(yaw);
    }

}  // namespace tf_shift_panel

PLUGINLIB_EXPORT_CLASS(tf_shift_panel::Rviz2Panel, rviz_common::Panel)
