作业2.1  视觉数据流：ROS 图像发布-订阅
==========================================

一、源码与图片素材（源码/）
  pub_image.py   发布者节点：读取 ball.jpeg，经 cv_bridge 转为 sensor_msgs/Image，
                 以 10 Hz 发布到 /soccer_image 话题
  sub_image.py   订阅者节点：订阅 /soccer_image，在回调函数中把消息转回 OpenCV
                 图像，并用 cv2.imshow("soccer", image) 显示
  ball.jpeg      发布节点读取的测试图片（JPEG，294×300，16293 字节）

  使用说明：把 源码/ 下的 pub_image.py、sub_image.py、ball.jpeg 一起放入功能包
  image_tutorial/scripts/ 目录，并 chmod +x *.py。
  pub_image.py 中的 image_path 已改为虚拟机内图片的实际绝对路径：
    /home/rosnoetic/robot_practice/task2/catkin_ws/src/image_tutorial/scripts/ball.jpeg
  换到其它机器/路径运行时，请把该路径改成自己机器上 ball.jpeg 的绝对路径。

二、运行截图（运行截图/）
  环境变量配置截图.png     新终端中 ROS_DISTRO=noetic、ROS_MASTER_URI 等环境变量，
                           ~/.bashrc 第 118 行 source /opt/ros/noetic/setup.bash；
                           以及 rosnode list / rostopic list 输出
  roscore运行截图.png       roscore 启动，process[master] 启动成功，/rosout 核心服务启动
  键盘控制乌龟运动.png       turtlesim 仿真器 + turtle_teleop_key 键盘控制海龟运动
  rostopic控制乌龟运动.png   rostopic pub 发布 /turtle1/cmd_vel 控制海龟运动
  虚拟机运行截图.png         pub_image / sub_image 两节点运行，soccer 窗口显示篮球图片，
                           终端打印 image recieved
  rqt_graph验证截图.png      rqt_graph 节点图：/pub_image → /soccer_image → /sub_image

三、流程图（流程图/）
  发布订阅流程图.png         ROS 图像发布-订阅数据流图（含 ROS Master 注册/牵线过程）

四、运行方法
  source /opt/ros/noetic/setup.bash
  source ~/robot_practice/task2/catkin_ws/devel/setup.bash
  roscore &
  rosrun image_tutorial pub_image.py &
  rosrun image_tutorial sub_image.py &
  rosrun rqt_graph rqt_graph        # 验证节点图
