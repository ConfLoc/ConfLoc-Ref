# proto_bot

This package launchs the description of the prototypes, and navigation 

Currently, there is no plug-in of TEB local planner in Nav2. If you would like to work with TEB, you can clone "ros2-master" branch of teb_local_planner, and build it (I cloned teb_local_planner to the nav2_ws/src (workspace of navigation2))

git clone https://github.com/rst-tu-dortmund/teb_local_planner.git --brach ros2-master

After build Nav2 work space, you can use teb_local_planner as a plug-in of Nav2 => check configurations in "~/proto_bot/params/nav2_params.yaml"

- However, I tested with all controllers (PP, RPP, MPPI, DWB, and TEB) => Found that:
      
            RPP generates smooth path (but there is no obstacle avoidance, the robot only check collision to stop in front of obstacles).
      
            MPPI is the best choice since it works smooth, and gives a potential to avoid obstacles
