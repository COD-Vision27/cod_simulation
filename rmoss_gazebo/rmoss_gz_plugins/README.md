# rmoss_gz_plugins

## 1.简介

rmoss_gz_plugins: 提供Gazebo Plugins，为RoboMaster Gazebo仿真提供插件支持。

* MecanumDrive: 麦克拉姆轮插件，实现底盘全向移动功能。
* OmniDrive：双舵轮底盘插件，根据底盘速度和偏航角速度计算每个模块的转向角与轮速。
  转向是带死区的 P 控制，轮速按转向误差的 cos 连续衰减，并带指令低通、轮速加速度
  限幅和 180° 翻转滞回，避免变向时抖振。
* ProjectileShooter：子弹发射插件，实现射击功能。
* LightBarController: 灯条控制器，可动态改变灯条发光颜色，支持`none`,`red`,`blue`,`yellow`几种模式。

## 2.使用说明

MecanumDrive2:

```xml
<plugin filename="MecanumDrive" name="ignition::gazebo::systems::MecanumDrive2">
    <chassis_link>chassis</chassis_link>
    <front_left_joint>front_left_wheel_joint</front_left_joint>
    <front_right_joint>front_right_wheel_joint</front_right_joint>
    <rear_left_joint>rear_left_wheel_joint</rear_left_joint>
    <rear_right_joint>rear_right_wheel_joint</rear_right_joint>
</plugin>
```

OmniDrive:

```xml
<plugin filename="OmniDrive" name="gz::sim::systems::OmniDrive">
    <topic>/robot/cmd_vel</topic>
    <!-- 当前 cod27_sentry_omni 实测在用的值；改这里要同步抬高对应关节的 <velocity> 限位 -->
    <max_steer_velocity>25.0</max_steer_velocity>
    <max_wheel_velocity>60.0</max_wheel_velocity>
    <steer_gain>30.0</steer_gain>
    <steer_tolerance>0.01</steer_tolerance>
    <!-- 0 = 保持最后一条指令；>0 时超过该仿真秒数没有新指令就停车 -->
    <cmd_timeout>0</cmd_timeout>
    <!-- cmd_vel 一阶低通时间常数（仿真秒），0 = 关闭 -->
    <cmd_filter_tau>0.04</cmd_filter_tau>
    <!-- 轮速加速度上限 rad/s^2，100 约合车体 5 m/s^2，0 = 不限 -->
    <max_wheel_acceleration>100</max_wheel_acceleration>
    <!-- 180° 翻转的进入/释放阈值（弧度，100° / 80°），必须 enter > release -->
    <flip_enter_angle>1.7453292519943295</flip_enter_angle>
    <flip_release_angle>1.3962634015954636</flip_release_angle>
    <module>
        <steer_joint>Angle_1_joint</steer_joint>
        <wheel_joint>Speed_1_joint</wheel_joint>
        <!-- 该模块转向角为 0 时轮心在 baselink 下的位置 -->
        <wheel_position>0.180862563871 -0.215077097071 0</wheel_position>
        <wheel_radius>0.05</wheel_radius>
        <steer_axis_sign>1</steer_axis_sign>
        <wheel_axis_sign>1</wheel_axis_sign>
    </module>
</plugin>
```

ProjectileShooter:

```xml
<plugin filename="ProjectileShooter" name="ignition::gazebo::systems::ProjectileShooter">
    <shooter_name>small_shooter</shooter_name>
    <shooter_link>speed_monitor</shooter_link>
    <shooter_offset>0.15 0 0 0 0 0</shooter_offset>
    <projectile_velocity>20</projectile_velocity>
    <projectile_num>10000</projectile_num>
    <projectile_uri>model://rm_fluorescent_projectile_17mm</projectile_uri>
</plugin>
```

LightBarController:

```xml
<plugin filename="LightBarController" name="ignition::gazebo::systems::LightBarController">
    <controller_name>color_controller</controller_name>
    <link_visual>armor_0/light_bar_visual</link_visual>
    <link_visual>armor_1/light_bar_visual</link_visual>
    <link_visual>armor_2/light_bar_visual</link_visual>
    <link_visual>armor_3/light_bar_visual</link_visual>
    <link_visual>light_indicator/light_bar_visual</link_visual>
    <link_visual>speed_monitor/light_bar_visual</link_visual>
    <initial_color>red</initial_color>
</plugin>
```
