"""Build an offline Gazebo Classic world with two LCOS-R-sized differential drives."""

from math import pi

from rover_clearance.geometry import Pose, Size

SPAWNS = {'A': Pose(.60, .20, 0.), 'B': Pose(.40, -.50, 0.)}
SIZE = Size()
TRACK = .28
RADIUS = .06


def inertial(mass, ix, iy, iz):
    return f"""<inertial><mass>{mass}</mass><inertia>
      <ixx>{ix}</ixx><iyy>{iy}</iyy><izz>{iz}</izz>
      <ixy>0</ixy><ixz>0</ixz><iyz>0</iyz>
    </inertia></inertial>"""


def wheel(side, y):
    # Cylinders roll about the model's +Y axis. Joint axes are specified in
    # the unrotated wheel link frame, not the rotated cylinder frame.
    shape = f'<geometry><cylinder><radius>{RADIUS}</radius><length>0.04</length></cylinder></geometry>'
    return f"""
    <link name="{side}">
      <pose>0 {y} {RADIUS} 0 0 0</pose>
      {inertial(1., .001033333, .0018, .001033333)}
      <collision name="tire"><pose>0 0 0 {pi/2} 0 0</pose>{shape}
        <surface><friction><ode><mu>1</mu><mu2>1</mu2></ode></friction></surface>
      </collision>
      <visual name="tire_visual"><pose>0 0 0 {pi/2} 0 0</pose>{shape}</visual>
    </link>
    <joint name="{side}_joint" type="revolute">
      <parent>body</parent><child>{side}</child>
      <axis><xyz>0 1 0</xyz><limit><lower>-1e16</lower><upper>1e16</upper></limit></axis>
    </joint>"""


def rover(robot, namespace):
    p = SPAWNS[robot]
    x, y, z = SIZE.length, SIZE.width, .15
    box = f'<geometry><box><size>{x} {y} {z}</size></box></geometry>'
    color = '.1 .36 .75 1' if robot == 'A' else '.9 .36 .08 1'
    # Two low-friction support spheres replace the single rear caster. This keeps
    # the 12 kg chassis level during both forward and reverse travel.
    supports = ''.join(f"""
      <collision name="support_{i}"><pose>{dx} 0 -0.13 0 0 0</pose>
        <geometry><sphere><radius>0.03</radius></sphere></geometry>
        <surface><friction><ode><mu>0.001</mu><mu2>0.001</mu2></ode></friction></surface>
      </collision>""" for i, dx in enumerate((-.16, .16)))
    return f"""
  <model name="rover_{robot}">
    <pose>{p.x} {p.y} 0.001 0 0 {p.yaw}</pose>
    <link name="body">
      <pose>0 0 0.16 0 0 0</pose>
      {inertial(12., y*y+z*z, x*x+z*z, x*x+y*y)}
      <collision name="chassis">{box}</collision>
      <visual name="body_visual">{box}<material><diffuse>{color}</diffuse></material></visual>
      {supports}
    </link>
    {wheel('left', TRACK/2)}
    {wheel('right', -TRACK/2)}
    <plugin name="drive_{robot}" filename="libgazebo_ros_diff_drive.so">
      <ros><namespace>/{namespace}/{robot}</namespace></ros>
      <update_rate>50</update_rate>
      <left_joint>left_joint</left_joint><right_joint>right_joint</right_joint>
      <wheel_separation>{TRACK}</wheel_separation><wheel_diameter>{2*RADIUS}</wheel_diameter>
      <max_wheel_torque>8.0</max_wheel_torque>
      <max_wheel_acceleration>1.0</max_wheel_acceleration>
      <odometry_source>1</odometry_source><odometry_frame>world</odometry_frame>
      <robot_base_frame>rover_{robot}_body</robot_base_frame>
      <publish_odom>true</publish_odom><publish_odom_tf>false</publish_odom_tf>
    </plugin>
  </model>"""


def world(namespace):
    return f"""<sdf version="1.6">
<world name="paired">
  <physics type="ode">
    <max_step_size>0.001</max_step_size><real_time_update_rate>1000</real_time_update_rate>
    <ode><solver><type>quick</type><iters>100</iters></solver></ode>
  </physics>
  <model name="ground"><static>true</static><link name="floor">
    <collision name="flat"><geometry><plane><normal>0 0 1</normal>
      <size>100 100</size></plane></geometry></collision>
  </link></model>
  {rover('A', namespace)}
  {rover('B', namespace)}
</world>
</sdf>
"""
