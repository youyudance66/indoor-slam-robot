# 实车与导航界面

## 整车

实车由两轮差速底盘、STM32 底板、ESP32-S3 网关和顶部二维激光雷达组成。

<img src="images/robot.jpg" alt="两轮差速小车斜侧视角" width="46%"> <img src="images/robot-second-view.jpg" alt="两轮差速小车另一角度" width="46%">

## 网页选点导航

网页展示局部代价地图、车体方向和规划路径，右侧可查看传感器数据年龄、电池电压及最近事件。

![实车网页导航界面](images/web-navigation.jpg)

## 障碍出现后的路线调整

同一导航目标下，左图为原路线，右图为检测到新障碍后更新的路线。绿色线表示规划路径。

![动态障碍出现前后的规划路线对比](images/obstacle-replan.jpg)
