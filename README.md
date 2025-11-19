基于FUEL在gazebo仿真场景下实现了自主探索：  
首先创建dev1_2024_ws/src文件，并在该文件夹下通过 git clone git@github.com:546454596/dev1_2024_ws.git 下载仿真包，然后在dev1_2024_ws文件下通过catkin_make进行编译，进行多次编译直至编译成功，若编译中出现问题，可首先参考FUEL原github  
下面仿真模拟了在1215房间进行自主探索的过程，仿真启动流程为：  
1. roslaunch mav_simulator tmux_gazebo_sim.launch  
2. roslaunch mav_simulator tmux_spawn.launch   
3. roslaunch mav_simulator tmux_control.launch   
4. roslaunch exploration_manager exploration_sim_refine.launch   
5. rosrun keyboard_control keyboard_control   

