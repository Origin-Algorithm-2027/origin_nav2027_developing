#ifndef TF_SHIFT_PANEL_HPP
#define TF_SHIFT_PANEL_HPP

#include <QApplication>
#include <QDoubleSpinBox>
#include <QLabel>
#include <QMouseEvent>
#include <QPainter>
#include <QPainterPath>
#include <QPushButton>
#include <QSharedMemory>
#include <QTimer>
#include <QVBoxLayout>
#include <QWidget>

#include <geometry_msgs/msg/twist.hpp>
#include <lifecycle_msgs/srv/get_state.hpp>
#include <rclcpp/rclcpp.hpp>
#include <referee_msg/msg/referee.hpp>
#include <rviz_common/panel.hpp>
#include <std_msgs/msg/float64.hpp>

#include <chrono>
#include <map>
#include <memory>
#include <mutex>
#include <string>
#include <unordered_map>
#include <vector>

namespace tf_shift_panel
{

class DirectionalControlWidget : public QWidget
{
    Q_OBJECT
public:
    explicit DirectionalControlWidget(QWidget *parent = nullptr);
    ~DirectionalControlWidget() override;

public slots:
    void forcePublishValues(double x, double y, double yaw);

signals:
    void directionChanged();

protected:
    void paintEvent(QPaintEvent *event) override;
    void mousePressEvent(QMouseEvent *event) override;
    void mouseReleaseEvent(QMouseEvent *event) override;
    void keyPressEvent(QKeyEvent *event) override;
    void keyReleaseEvent(QKeyEvent *event) override;
    bool eventFilter(QObject *obj, QEvent *event) override;

private:
    enum class PressBtnType
    {
        None,
        CCW,
        CW,
        Up,
        Down,
        Left,
        Right
    };

    PressBtnType pressedBtn_ = PressBtnType::None;

    QRectF drawRect_;
    QRectF centerRect_;
    QPainterPath transShaped[4];
    QPainterPath ccwPath_;
    QPainterPath cwPath_;

    double directionArray[3] = {0.88, -0.816, 0.0};
    int QSharedMemoryLen = 3;
    QSharedMemory XYR_memory_list;
    bool ensureSharedMemoryAttached();
    bool writeDirection(double x, double y, double yaw);
    void createTwist(int switchXYR, double delta);

    bool isPointInCircle(const QPoint &point, const QRect &rect);
    bool isPointInPath(const QPoint &point, const QPainterPath &path);
    QPainterPath gradientArc(double startAngle, double angleLength, double arcHeight);
    QPainterPath createSemiCircle(bool left);
};

class Rviz2Panel : public rviz_common::Panel
{
    Q_OBJECT
public:
    explicit Rviz2Panel(QWidget *parent = nullptr);
    ~Rviz2Panel() override;
    void onInitialize() override;

private:
    enum class LampState
    {
        Unknown,
        Ok,
        Error
    };

    struct NavNodeStatus
    {
        bool node_present{false};
        bool request_pending{false};
        bool has_response{false};
        LampState lamp{LampState::Unknown};
        std::string detail{"未检测"};
        std::chrono::steady_clock::time_point request_time{};
    };

    DirectionalControlWidget *controlWidget_{nullptr};
    QDoubleSpinBox *xSpinBox_{nullptr};
    QDoubleSpinBox *ySpinBox_{nullptr};
    QDoubleSpinBox *rotationSpinBox_{nullptr};
    QPushButton *forceYamlButton_{nullptr};

    QLabel *nav2Lamp_{nullptr};
    QLabel *nav2Detail_{nullptr};
    QLabel *serialLamp_{nullptr};
    QLabel *serialDetail_{nullptr};
    QLabel *cmdVelLamp_{nullptr};
    QLabel *cmdVelDetail_{nullptr};
    QTimer *preflightTimer_{nullptr};

    rclcpp::Node::SharedPtr node_;
    rclcpp::Subscription<referee_msg::msg::Referee>::SharedPtr refereeSub_;
    rclcpp::Subscription<std_msgs::msg::Float64>::SharedPtr serialConnectionTimeSub_;
    rclcpp::Subscription<geometry_msgs::msg::Twist>::SharedPtr cmdVelChassisSub_;
    std::unordered_map<
        std::string,
        rclcpp::Client<lifecycle_msgs::srv::GetState>::SharedPtr>
        lifecycleClients_;

    const std::vector<std::string> nav2LifecycleNodes_{
        "/map_server",
        "/controller_server",
        "/smoother_server",
        "/planner_server",
        // "/route_server",
        "/behavior_server",
        "/bt_navigator",
        "/waypoint_follower",
        "/velocity_smoother"};
    const std::vector<std::string> serialNodes_{
        "/receive_from_c",
        "/send_to_c"};

    mutable std::mutex statusMutex_;
    std::map<std::string, NavNodeStatus> nav2Statuses_;
    bool refereeReceived_{false};
    double serialConnectionTimeSeconds_{-1.0};
    bool serialConnectionTimeLogged_{false};
    bool cmdVelReceived_{false};
    std::chrono::steady_clock::time_point lastRefereeTime_{};
    std::chrono::steady_clock::time_point lastCmdVelTime_{};
    geometry_msgs::msg::Twist lastCmdVel_{};

    const std::chrono::milliseconds checkPeriod_{500};
    const std::chrono::milliseconds lifecycleRequestTimeout_{1500};
    const std::chrono::milliseconds refereeTimeout_{1200};
    const std::chrono::milliseconds cmdVelTimeout_{700};

    bool loadYamlConfig(double &x, double &y, double &yaw) const;
    void loadYamlConfigToInputs();

    void buildPreflightUi(QVBoxLayout *layout);
    void initializeRosChecks();
    void pollPreflightChecks();
    void pollNav2LifecycleStates();
    void refreshPreflightUi();

    std::vector<std::string> getNodeNames() const;
    static bool containsNode(
        const std::vector<std::string> &node_names,
        const std::string &expected_name);
    static std::string shortNodeName(const std::string &full_name);
    static std::string joinLines(const std::vector<std::string> &lines);
    static void setLamp(QLabel *lamp, LampState state);
};

}  // namespace tf_shift_panel

#endif  // TF_SHIFT_PANEL_HPP
