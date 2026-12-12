#include "gui/main_panel.hpp"

#include <rviz_common/display_context.hpp>
#include <rviz_common/display.hpp>
#include <rviz_common/properties/property.hpp>
#include <rviz_common/view_manager.hpp>
#include <rviz_rendering/render_window.hpp>
#include <rviz_common/render_panel.hpp>
#include <cctype>
#include <rviz_common/view_manager.hpp>
#include <rviz_common/rviz_common/visualization_manager.hpp>
#include <QApplication>

#include <QGridLayout>
#include <QMouseEvent>
#include <QWheelEvent>
#include <QDebug>
#include <rviz_common/tool_manager.hpp>
#include <rviz_common/tool.hpp>
#include <rviz_common/view_controller.hpp>

#include <rviz_common/ros_integration/ros_node_abstraction.hpp>
#include <cv_bridge/cv_bridge.hpp>
#include <sensor_msgs/image_encodings.hpp>

#include <opencv2/imgproc.hpp>
#include <QHBoxLayout>
#include <QVBoxLayout>
#include <QSizePolicy>
#include <QWidget>
#include <QImage>
#include <QPixmap>
#include <QLabel>
#include <cmath>
#include <QFrame>
#include <QMetaObject>
#include <Qt>

#include <functional>
#include <pluginlib/class_list_macros.hpp>



namespace gui
{
// Constructor
MainPanel::MainPanel(QWidget * parent)
: rviz_common::Panel(parent), map_view_(nullptr),  camera_view_(nullptr), set_goal_button_(nullptr), set_goal_tool_(nullptr), move_camera_tool_(nullptr)
{
    // overall layout
    auto* main_layout = new QHBoxLayout(this);

    main_layout->setContentsMargins(8, 8, 8, 8);
    main_layout->setSpacing(8);

    // left column (has camera at top)
    auto* left_layout = new QVBoxLayout();

    // camera view
    camera_view_ = new QLabel("No camera feed");
    camera_view_->setAlignment(Qt::AlignCenter);
    camera_view_->setMinimumSize(160, 120);
    camera_view_->setSizePolicy(QSizePolicy::Expanding, QSizePolicy::Expanding);

    camera_view_->setStyleSheet("background-color: black; color: white; border: 1px solid gray;");

    left_layout->addWidget(camera_view_, 1);
    

    // pose odom 
    auto* pose_frame = new QFrame(this);
    pose_frame->setFixedHeight(70);
    pose_frame->setSizePolicy(QSizePolicy::Expanding, QSizePolicy::Fixed);
    pose_frame->setFrameShape(QFrame::StyledPanel);
    pose_frame->setStyleSheet("QFrame { background-color: #333; border: 1px solid gray; }");

    auto* pose_layout = new QVBoxLayout(pose_frame);
    auto* pose_title = new QLabel("Robot Pose", pose_frame);
    pose_title->setStyleSheet("font-weight: bold; color: white; border: none; font-size: 11px;");
    pose_view_ = new QLabel("X: --\nY: --\nHeading: --", pose_frame);
    pose_view_->setStyleSheet("color: white; border: none; font-size: 10px;");
    pose_view_->setAlignment(Qt::AlignLeft | Qt::AlignVCenter);

    pose_layout->addWidget(pose_title);
    pose_layout->addWidget(pose_view_);

    left_layout->addWidget(pose_frame);


    // Current stage frame
    auto* stage_frame = new QFrame(this);
    stage_frame->setFixedHeight(65);
    stage_frame->setFrameShape(QFrame::StyledPanel);
    stage_frame->setStyleSheet(
        "QFrame { background-color: #333; border: 1px solid gray; }"
    );

    auto* stage_layout = new QVBoxLayout(stage_frame);

    auto* stage_title = new QLabel("Current Stage", stage_frame);
    stage_title->setStyleSheet(
        "font-weight: bold; color: white; border: none; font-size: 11px;"
    );

    stage_view_ = new QLabel("Waiting for stage...", stage_frame);
    stage_view_->setStyleSheet(
        "color: white; border: none; font-size: 11px;"
    );

    stage_layout->addWidget(stage_title);
    stage_layout->addWidget(stage_view_);

    left_layout->addWidget(stage_frame);

    // Robot status frame
    auto* status_frame = new QFrame(this);
    status_frame->setFrameShape(QFrame::StyledPanel);
    status_frame->setStyleSheet(
        "QFrame { background-color: #333; border: 1px solid gray; }"
    );

    auto* status_layout = new QVBoxLayout(status_frame);

    auto* status_title = new QLabel("Robot Status", status_frame);
    status_title->setStyleSheet(
        "font-weight: bold; color: white; border: none; font-size: 11px;"
    );

    status_view_ = new QPlainTextEdit(status_frame);
    status_view_->setReadOnly(true);
    status_view_->setMaximumBlockCount(100);
    status_view_->setPlaceholderText("Waiting for robot messages...");

    status_view_->setStyleSheet(
        "QPlainTextEdit {"
        "background-color: #222;"
        "color: white;"
        "border: none;"
        "font-size: 10px;"
        "}"
    );

    status_layout->addWidget(status_title);
    status_layout->addWidget(status_view_);

    left_layout->addWidget(status_frame, 1);

    left_layout->addStretch(2);

    // center column (only the map)
    auto* center_layout = new QVBoxLayout();

    // rviz render panel
    map_view_ = new rviz_common::RenderPanel(this);
    
    map_view_->setMinimumSize(300, 300);
    map_view_->setSizePolicy(
        QSizePolicy::Expanding, QSizePolicy::Expanding);

    center_layout->addWidget(map_view_);

    // right column  some click to nav
    auto* right_layout = new QVBoxLayout();

    // stage select 
    auto* stage_select_frame = new QFrame(this);
    stage_select_frame->setFrameShape(QFrame::StyledPanel);
    stage_select_frame->setStyleSheet(
        "QFrame {"
        "background-color: #333;"
        "border: 1px solid gray;"
        "border-radius: 5px;"
        "}"
    );

    auto* stage_select_layout = new QVBoxLayout(stage_select_frame);
    stage_select_layout->setContentsMargins(5, 5, 5, 5);
    stage_select_layout->setSpacing(5);

    // title
    auto* stage_select_title = new QLabel("STAGE SELECT", stage_select_frame);
    stage_select_title->setAlignment(Qt::AlignCenter);
    stage_select_title->setStyleSheet(
        "color: #4FC3F7;"
        "font-weight: bold;"
        "font-size: 13px;"
        "border: none;"
    );

    stage_select_layout->addWidget(stage_select_title);

    // button style
    QString button_style = 
        "QPushButton {"
        "background-color: #444:"
        "color: white;"
        "border: 1px solid #666;"
        "border-radius: 4px;"
        "padding: 8px;"
        "font-size: 12px;"
        "font-weight: bold;"
        "}";


    // driving button
    driving_button_ = new QPushButton("Driving", stage_select_frame);
    driving_button_->setMinimumHeight(20);
    driving_button_->setStyleSheet(button_style);
    stage_select_layout->addWidget(driving_button_);

    // extracting button
    extracting_button_ = new QPushButton("Extracting", stage_select_frame);
    extracting_button_->setMinimumHeight(20);
    extracting_button_->setStyleSheet(button_style);
    stage_select_layout->addWidget(extracting_button_);

    // depositing button
    depositing_button_ = new QPushButton("Depositing", stage_select_frame);
    depositing_button_->setMinimumHeight(20);
    depositing_button_->setStyleSheet(button_style);
    stage_select_layout->addWidget(depositing_button_);

    right_layout->addWidget(stage_select_frame);

    // connect stage buttons
    connect(driving_button_, &QPushButton::clicked, this, [this]() {
        publishMode("driving");
    });

    connect(extracting_button_, &QPushButton::clicked, this, [this]() {
        publishMode("extracting");
    });

    connect(depositing_button_, &QPushButton::clicked, this, [this]() {
        publishMode("depositing");
    });
    

    // drive pad
    auto* drive_pad_frame = new QFrame(this);
    drive_pad_frame->setFrameShape(QFrame::StyledPanel);
    drive_pad_frame->setStyleSheet(
        "QFrame {"
        "background-color: #333;"
        "border: 1px solid gray;"
        "border-radius: 5px;"
        "}"
    );

    auto* drive_pad_layout = new QVBoxLayout(drive_pad_frame);
    drive_pad_layout->setContentsMargins(5, 5, 5, 5);
    drive_pad_layout->setSpacing(4);

    auto* drive_pad_title = new QLabel("DRIVE PAD", drive_pad_frame);
    drive_pad_title->setAlignment(Qt::AlignCenter);
    drive_pad_title->setStyleSheet(
        "color: #4FC3F7;"
        "font-weight: bold;"
        "font-size: 13px;"
        "border: none;"
    );

    drive_pad_layout->addWidget(drive_pad_title);
    auto* direction_layout = new QGridLayout();
    direction_layout->setSpacing(3);
    QString direction_style =
        "QPushButton {"
        "background-color: #444:"
        "color: white;"
        "border: 1px solid #666;"
        "border-radius: 4px;"
        "font-size: 20px;"
        "font-weight: bold;"
        "}";

    auto* forward_button = new QPushButton(QString::fromUtf8("\u2191"));
    auto* backward_button = new QPushButton(QString::fromUtf8("\u2193"));
    auto* left_button = new QPushButton(QString::fromUtf8("\u2190"));
    auto* right_button = new QPushButton(QString::fromUtf8("\u2192"));

    forward_button->setMinimumSize(45, 35);
    backward_button->setMinimumSize(45, 35);
    left_button->setMinimumSize(45, 35);
    right_button->setMinimumSize(45, 35);

    forward_button->setStyleSheet(direction_style);
    backward_button->setStyleSheet(direction_style);
    left_button->setStyleSheet(direction_style);
    right_button->setStyleSheet(direction_style);

    direction_layout->addWidget(forward_button, 0, 1);
    direction_layout->addWidget(backward_button, 2, 1);
    direction_layout->addWidget(left_button, 1, 0);
    direction_layout->addWidget(right_button, 1, 2);
    drive_pad_layout->addLayout(direction_layout);
    right_layout->addWidget(drive_pad_frame);

    const double drive_speed = 0.2;
    const double turn_speed = 0.5;
    auto publish_drive = [this](double linear, double angular) {
        if (!stop_pub_) {
            return;
        }

        geometry_msgs::msg::Twist msg;
        msg.linear.x = linear;
        msg.angular.z = angular;

        stop_pub_->publish(msg);
    };

    connect(forward_button, &QPushButton::pressed, this, [=]() {
        publish_drive(drive_speed, 0.0);
    });
    connect(forward_button, &QPushButton::released, this, [=]() {
        publish_drive(0.0, 0.0);
    });

    connect(backward_button, &QPushButton::pressed, this, [=]() {
        publish_drive(-drive_speed, 0.0);
    });
    connect(backward_button, &QPushButton::released, this, [=]() {
        publish_drive(0.0, 0.0);
    });

    connect(left_button, &QPushButton::pressed, this, [=]() {
        publish_drive(0.0, turn_speed);
    });
    connect(left_button, &QPushButton::released, this, [=]() {
        publish_drive(0.0, 0.0);
    });

    connect(right_button, &QPushButton::pressed, this, [=]() {
        publish_drive(0.0, -turn_speed);
    });
    connect(right_button, &QPushButton::released, this, [=]() {
        publish_drive(0.0, 0.0);
    });

    // auto teleop (not functional rn)
    auto* mode_button = new QPushButton("auto / teleop");
    mode_button->setMinimumHeight(30);
    mode_button->setStyleSheet(
        "QPushButton {"
        "background-color: #444:"
        "color: white;"
        "border: 1px solid #666;"
        "border-radius: 4px;"
        "font-size: 12px;"
        "font-weight: bold;"
        "}"
    );

    right_layout->addWidget(mode_button);

    // goal button
    set_goal_button_ = new QPushButton("Set Goal");
    set_goal_button_->setMinimumHeight(30);

    right_layout->addWidget(set_goal_button_);
    right_layout->addStretch();

    connect(set_goal_button_, &QPushButton::clicked, this, [this]() {
        set_goal_button_->setText("set a goal...");

        if (!rviz_manager_ || !set_goal_tool_) {
            set_goal_button_->setText("Goal tool not available");
            return;
        }

        rviz_manager_->getToolManager()->setCurrentTool(set_goal_tool_);
    
    });

    // stop button
    auto* stop_button = new QPushButton("STOP");
    stop_button->setMinimumHeight(30);
    stop_button->setStyleSheet(
        "QPushButton {"
        "background-color: #B71C1C;"
        "color: white;"
        "border: 1px solid #D32F2F;"
        "border-radius: 4px;"
        "font-size: 13px;"
        "font-weight: bold;"
        "}"
    );

    right_layout->addWidget(stop_button);

    connect(stop_button, &QPushButton::clicked, this, [this]() {
        if (!stop_pub_) {
            return;
        }
        geometry_msgs::msg::Twist stop_msg;
        stop_pub_->publish(stop_msg);
        RCLCPP_INFO(
            node_ptr_->get_raw_node()->get_logger(),
            "STOP sent"
        );
    });

    right_layout->addStretch(2);

    // add columns to main layout
    main_layout->addLayout(left_layout, 1);
    main_layout->addLayout(center_layout, 2);
    main_layout->addLayout(right_layout, 1);


}

MainPanel::~MainPanel() = default;

void MainPanel::onInitialize()
{
    auto logger = rclcpp::get_logger("MainPanel");

    // Get the parent RViz ROS node
    node_ptr_ = getDisplayContext()->getRosNodeAbstraction().lock();


    if (!node_ptr_) {
        RCLCPP_ERROR(logger, "Failed to get ROS node abstraction");
        return;
    }

    auto node = node_ptr_->get_raw_node();

    // pub for stop robot
    stop_pub_ = node->create_publisher<geometry_msgs::msg::Twist>(
        "/drive_cmd_vel",
        10
    );

    // stage publisher (for now just a string bc jerome said so)
    mode_pub_ = node->create_publisher<std_msgs::msg::String>(
        "/mode_status",
        10
    );

    //stage subscription
    mode_sub_ = node->create_subscription<std_msgs::msg::String>(
        "/mode_status",
        10,
        std::bind(
            &MainPanel::modeCallback,
            this,
            std::placeholders::_1
        )
    );


    // Camera subscription uses the ORIGINAL RViz node
    image_sub_ = node->create_subscription<sensor_msgs::msg::Image>(
        "/camera/camera/color/image_raw",
        rclcpp::SensorDataQoS(),
        std::bind(
            &MainPanel::imageCallback,
            this,
            std::placeholders::_1));

    // odom sub
    odom_sub_ = node->create_subscription<nav_msgs::msg::Odometry>(
        "/odom",
        10,
        std::bind(
            &MainPanel::odomCallback,
            this,
            std::placeholders::_1
        )
    );

    // Subscribe to ROS logs
    log_sub_ = node->create_subscription<rcl_interfaces::msg::Log>(
        "/rosout",
        rclcpp::QoS(100),
        std::bind(
            &MainPanel::logCallback,
            this,
            std::placeholders::_1
        )
    );

    // initialize the embedded render window
    QApplication::processEvents();
    RCLCPP_INFO(logger, "A. Initializing embedded RViz render window");
    map_view_->getRenderWindow()->initialize();
    RCLCPP_INFO(logger, "B. Embedded RViz render window initialized");

    // new node bc keep getting seg faults
    rviz_node_ptr_ = std::make_shared<rviz_common::ros_integration::RosNodeAbstraction>(
        "embedded_map_rviz"
    );

    rviz_manager_ = std::make_unique<rviz_common::VisualizationManager>(
        map_view_,
        rviz_node_ptr_,
        nullptr,
        rviz_node_ptr_->get_raw_node()->get_clock()
    );

    RCLCPP_INFO(logger, "C. Embedded RViz VisualizationManager initializing");
    map_view_->initialize(rviz_manager_.get());
    rviz_manager_->initialize();
    auto * tool_manager = rviz_manager_->getToolManager();
    move_camera_tool_ = tool_manager->addTool("rviz_default_plugins/MoveCamera");
    set_goal_tool_ = tool_manager->addTool("rviz_default_plugins/SetGoal");
    if (move_camera_tool_) {
        tool_manager->setCurrentTool(move_camera_tool_);
    } 

    goal_sub_ = node_ptr_->get_raw_node()->create_subscription<
        geometry_msgs::msg::PoseStamped>(
        "/goal_pose",
        10,
        [this](const geometry_msgs::msg::PoseStamped::SharedPtr msg) {

            RCLCPP_INFO(
                node_ptr_->get_raw_node()->get_logger(),
                "goal set to X: %.2f, Y: %.2f, Z: %.2f",
                msg->pose.position.x,
                msg->pose.position.y,
                msg->pose.position.z
            );

            QMetaObject::invokeMethod(this, [this]() {
                rviz_manager_->getToolManager()->setCurrentTool(move_camera_tool_);
                set_goal_button_->setText("Set Goal");
            }, Qt::QueuedConnection);
        });
    rviz_manager_->getViewManager()->setCurrentViewControllerType("rviz_default_plugins/TopDownOrtho");
    
    map_view_->setFocusPolicy(Qt::StrongFocus);
    map_view_->setMouseTracking(true);
    map_view_->setAttribute(Qt::WA_AcceptTouchEvents, true);
    RCLCPP_INFO(logger, "D. Embedded RViz VisualizationManager initialized");

    // test 5004334  idek 
    rviz_manager_->setFixedFrame("camera_depth_optical_frame");
    rviz_common::Display* grid_display = rviz_manager_->createDisplay(
        "rviz_default_plugins/Grid",
        "Reference Grid",
        true
    );

    if (!grid_display) {
        RCLCPP_ERROR(logger, "Failed to create grid display");
        return;
    }

    rviz_common::Display* map_display = rviz_manager_->createDisplay(
        "rviz_default_plugins/Map",
        "Occupancy Grid",
        true
    );

    if (!map_display) {
        RCLCPP_ERROR(logger, "Failed to create occupancy grid display");
        return;
    } 

    auto topic_property = map_display->subProp("Topic");
    if (topic_property) {
        topic_property->setValue("/map");
    }

    rviz_manager_->startUpdate();

}

// mode callback
void MainPanel::modeCallback(const std_msgs::msg::String::ConstSharedPtr msg)
{
    std::string stage = msg->data;
    const std::string prefix = "Mode = ";
    if (stage.rfind(prefix, 0) == 0) {
        stage = stage.substr(prefix.length());
    }

    QMetaObject::invokeMethod(
        stage_view_,
        [this, stage]() {
            stage_view_->setText(QString::fromStdString(stage));
        },
        Qt::QueuedConnection
    );
}

// publish mode 
void MainPanel::publishMode(const std::string & mode)
{
    if (!mode_pub_) {
        return;
    }

    //       string right  now 

    std_msgs::msg::String msg;
    msg.data = "Mode = " + mode;
    mode_pub_->publish(msg);
    RCLCPP_INFO(
        node_ptr_->get_raw_node()->get_logger(),
        "%s",
        msg.data.c_str()
    );
    
}

// Callback function for image subscription
void MainPanel::imageCallback(const sensor_msgs::msg::Image::ConstSharedPtr msg)
{
    
    try
    {
        // convert ros image to open cv bgr image
        auto cv_image = cv_bridge::toCvCopy(
            msg, sensor_msgs::image_encodings::RGB8
        );

        // convert bgr to rgb
        cv::Mat rgb_image = cv_image->image;

        // convert open cv image to qt image
        QImage qt_image(
            rgb_image.data,
            rgb_image.cols,
            rgb_image.rows,
            static_cast<int>(rgb_image.step),
            QImage::Format_RGB888
        );

        QImage image_copy = qt_image.copy();

        // update gui in the main thread
        QMetaObject::invokeMethod(
            camera_view_,
            [this, image_copy]() {
                camera_view_->setPixmap(QPixmap::fromImage(image_copy).scaled(
                    camera_view_->size(),
                    Qt::KeepAspectRatio,
                    Qt::SmoothTransformation
                ));
            },
            Qt::QueuedConnection
        );
    }
    catch (const cv_bridge::Exception& e)
    {
        RCLCPP_ERROR(node_ptr_->get_raw_node()->get_logger(), 
        "main panel image callback error: %s", e.what());
    }
}

// callback for odom
void MainPanel::odomCallback(const nav_msgs::msg::Odometry::ConstSharedPtr msg)
{
    double x = msg->pose.pose.position.x;
    double y = msg->pose.pose.position.y;

    auto q = msg->pose.pose.orientation;
    double yaw = std::atan2(
        2.0 * (q.w * q.z + q.x * q.y),
        1.0 - 2.0 * (q.y * q.y + q.z * q.z)
    );

    double heading = yaw * 180.0 / M_PI;
    QMetaObject::invokeMethod(
        pose_view_,
        [this, x, y, heading]() {
            pose_view_->setText(
                QString("X: %1 m\nY: %2 m\nHeading: %3 deg")
                    .arg(x, 0, 'f', 2)
                    .arg(y, 0, 'f', 2)
                    .arg(heading, 0, 'f', 1)
            );
        },
        Qt::QueuedConnection
    );
}

void MainPanel::logCallback(
    const rcl_interfaces::msg::Log::ConstSharedPtr msg)
{
    QString level;

    switch (msg->level)
    {
        case rcl_interfaces::msg::Log::DEBUG:
            level = "DEBUG";
            break;

        case rcl_interfaces::msg::Log::INFO:
            level = "INFO";
            break;

        case rcl_interfaces::msg::Log::WARN:
            level = "WARN";
            break;

        case rcl_interfaces::msg::Log::ERROR:
            level = "ERROR";
            break;

        case rcl_interfaces::msg::Log::FATAL:
            level = "FATAL";
            break;

        default:
            level = "UNKNOWN";
            break;
    }

    QString log_message = QString("[%1] %2: %3")
        .arg(level)
        .arg(QString::fromStdString(msg->name))
        .arg(QString::fromStdString(msg->msg));

    QMetaObject::invokeMethod(
        status_view_,
        [this, log_message]() {
            status_view_->appendPlainText(log_message);
        },
        Qt::QueuedConnection
    );
}


} // namespace gui


PLUGINLIB_EXPORT_CLASS(gui::MainPanel, rviz_common::Panel)
