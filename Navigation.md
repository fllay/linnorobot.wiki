## Global planer
The global planner has chnaged to `move_base_flex` [move_base_flex](http://wiki.ros.org/move_base_flex) as in 

`linnorobot/launch/include/move_base/move_base_2wd.launch`

```
<launch>

  <node name="move_base_flex" pkg="mbf_costmap_nav" type="mbf_costmap_nav" required="true" output="screen">
        <rosparam file="$(find linorobot)/param/navigation/costmap_common_params.yaml" command="load" ns="global_costmap" />
        <rosparam file="$(find linorobot)/param/navigation/costmap_common_params.yaml" command="load" ns="local_costmap" />
        <rosparam file="$(find linorobot)/param/navigation/local_costmap_params.yaml" command="load" />
        <rosparam file="$(find linorobot)/param/navigation/global_costmap_params.yaml" command="load" />
        <rosparam file="$(find linorobot)/param/navigation/base_local_planner_default_params.yaml" command="load" />
        <rosparam file="$(find linorobot)/param/navigation/move_base_mbf.yaml" command="load" />
        <rosparam file="$(find linorobot)/param/navigation/teb_local_planner_params.yaml" command="load" />
  </node>

  <node name="move_base_legacy_relay" pkg="agv_interface" type="mbf_relay.py"/>
</launch>
```
To install move_base_flex, `sudo apt install ros-melodic-mbf-costmap-nav`

The node `move_base_legacy_relay` is needed since it provides backward compatibility with `move_base` and the local planer is specified in `linnorobot/param/navigation/move_base_mbf.yaml`. Using `global_planner/GlobalPlanner` since `NavFn` has [BUG](https://www.fatalerrors.org/a/mobile-robot-ros-navigation.html)

```
#planners:
#  - name: NavfnROS
#    type: navfn/NavfnROS

planners:
  - name: GlobalPlanner
    type: global_planner/GlobalPlanner

#controllers:
#  - name: DWAPlannerROS
#    type: dwa_local_planner/DWAPlannerROS

controllers:
  - name: TebLocalPlannerROS
    type: teb_local_planner/TebLocalPlannerROS

controller_frequency: 5.0
controller_patience: 15.0

planner_frequency: 0.5
planner_patience: 5.0

oscillation_timeout: 10.0
oscillation_distance: 0.2

shutdown_costmaps: false

conservative_reset_dist: 0.1 #distance from an obstacle at which it will unstuck itself

cost_factor: 0.80
neutral_cost: 50
lethal_cost: 253
```
Now, it is using `teb_local_planner/TebLocalPlannerROS` [TebLocalPlanner](http://wiki.ros.org/teb_local_planner)for local planner


## Local planner

`Teb local planner`  can be installed by `sudo apt install ros-melodic-teb-local-planner`.  The configuration for `teb_local_planner/TebLocalPlannerROS`  is in 

`linnorobot/param/navigation/teb_local_planner_params.yaml`. 
```
TebLocalPlannerROS:

 odom_topic: odom
    
 # Trajectory
  
 teb_autosize: True
 dt_ref: 0.3
 dt_hysteresis: 0.1
 max_samples: 500
 global_plan_overwrite_orientation: True
 allow_init_with_backwards_motion: False
 max_global_plan_lookahead_dist: 3.0
 global_plan_viapoint_sep: -1
 global_plan_prune_distance: 1
 exact_arc_length: False
 feasibility_check_no_poses: 5
 publish_feedback: False
    
 # Robot
         
 max_vel_x: 0.15
 max_vel_x_backwards: 0.10
 max_vel_y: 0.0
 max_vel_theta: 0.3
 acc_lim_x: 0.5
 acc_lim_theta: 0.5
 min_turning_radius: 0.0 # diff-drive robot (can turn on place!)

 footprint_model:
   type: "point"

 # GoalTolerance
    
 xy_goal_tolerance: 0.1
 yaw_goal_tolerance: 0.1
 free_goal_vel: False
 complete_global_plan: True
    
 # Obstacles
    
 min_obstacle_dist: 0.25 # This value must also include our robot radius, since footprint_model is set to "point".
 inflation_dist: 0.6
 include_costmap_obstacles: True
 costmap_obstacles_behind_robot_dist: 1.5
 obstacle_poses_affected: 15

 dynamic_obstacle_inflation_dist: 0.6
 include_dynamic_obstacles: True

 costmap_converter_plugin: ""
 costmap_converter_spin_thread: True
 costmap_converter_rate: 5

 # Optimization
    
 no_inner_iterations: 5
 no_outer_iterations: 4
 optimization_activate: True
 optimization_verbose: False
 penalty_epsilon: 0.1
 obstacle_cost_exponent: 4
 weight_max_vel_x: 2
 weight_max_vel_theta: 1
 weight_acc_lim_x: 1
 weight_acc_lim_theta: 1
 weight_kinematics_nh: 1000
 weight_kinematics_forward_drive: 1
 weight_kinematics_turning_radius: 1
 weight_optimaltime: 1 # must be > 0
 weight_shortest_path: 0
 weight_obstacle: 100
 weight_inflation: 0.2
 weight_dynamic_obstacle: 10
 weight_dynamic_obstacle_inflation: 0.2
 weight_viapoint: 1
 weight_adapt_factor: 2

 # Homotopy Class Planner

 enable_homotopy_class_planning: True
 enable_multithreading: True
 max_number_classes: 4
 selection_cost_hysteresis: 1.0
 selection_prefer_initial_plan: 0.9
 selection_obst_cost_scale: 100.0
 selection_alternative_time_cost: False
 
 roadmap_graph_no_samples: 15
 roadmap_graph_area_width: 5
 roadmap_graph_area_length_scale: 1.0
 h_signature_prescaler: 0.5
 h_signature_threshold: 0.1
 obstacle_heading_threshold: 0.45
 switching_blocking_period: 0.0
 viapoints_all_candidates: True
 delete_detours_backwards: True
 max_ratio_detours_duration_best_duration: 3.0
 visualize_hc_graph: False
 visualize_with_time_as_z_axis_scale: False

# Recovery
 
 shrink_horizon_backup: True
 shrink_horizon_min_duration: 10
 oscillation_recovery: True
 oscillation_v_eps: 0.1
 oscillation_omega_eps: 0.1
 oscillation_recovery_min_duration: 10
 oscillation_filter_duration: 10
```

It seems that we can now set maximum velocity from here.


## Move base flex

https://uos.github.io/mbf_docs/tutorials/beginner/path_planning/



