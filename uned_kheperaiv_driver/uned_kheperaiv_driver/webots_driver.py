# Copyright 2026 Robotic Park Lab
#
# Redistribution and use in source and binary forms, with or without
# modification, are permitted provided that the following conditions are met:
#
#    * Redistributions of source code must retain the above copyright
#      notice, this list of conditions and the following disclaimer.
#
#    * Redistributions in binary form must reproduce the above copyright
#      notice, this list of conditions and the following disclaimer in the
#      documentation and/or other materials provided with the distribution.
#
#    * Neither the name of the Robotic Park Lab nor the names of its
#      contributors may be used to endorse or promote products derived from
#      this software without specific prior written permission.
#
# THIS SOFTWARE IS PROVIDED BY THE COPYRIGHT HOLDERS AND CONTRIBUTORS "AS IS"
# AND ANY EXPRESS OR IMPLIED WARRANTIES, INCLUDING, BUT NOT LIMITED TO, THE
# IMPLIED WARRANTIES OF MERCHANTABILITY AND FITNESS FOR A PARTICULAR PURPOSE
# ARE DISCLAIMED. IN NO EVENT SHALL THE COPYRIGHT HOLDER OR CONTRIBUTORS BE
# LIABLE FOR ANY DIRECT, INDIRECT, INCIDENTAL, SPECIAL, EXEMPLARY, OR
# CONSEQUENTIAL DAMAGES (INCLUDING, BUT NOT LIMITED TO, PROCUREMENT OF
# SUBSTITUTE GOODS OR SERVICES; LOSS OF USE, DATA, OR PROFITS; OR BUSINESS
# INTERRUPTION) HOWEVER CAUSED AND ON ANY THEORY OF LIABILITY, WHETHER IN
# CONTRACT, STRICT LIABILITY, OR TORT (INCLUDING NEGLIGENCE OR OTHERWISE)
# ARISING IN ANY WAY OUT OF THE USE OF THIS SOFTWARE, EVEN IF ADVISED OF THE
# POSSIBILITY OF SUCH DAMAGE.

"""
KheperaWebotsDriver: Khepera IV virtual en Webots.

Plugin de webots_ros2_driver, referenciado desde el URDF como
`uned_kheperaiv_driver.webots_driver.KheperaWebotsDriver` (el nombre antiguo
`uned_kheperaiv_webots.khepera_driver.KheperaWebotsDriver` sigue funcionando).

Estado, igual que en el CrazyflieWebotsDriver:
  self.driver_cfg  configuración de solo lectura (driver_config.resolve_driver_config)
  self.variables   estado en ejecución (pose, consignas, formación, ley, eventos, IPC)
  self.publisher   / self.subscriber  interfaces ROS

El Khepera IV es diferencial: las leyes de formación se aplican siempre como un
paso de posición (consigna = pose + d) que sigue el controlador de posición
(IPC o campo de fuerzas). Las variantes `_v` se tratan igual que `_p`: antes
mandaban 2·dx como velocidad de avance del cuerpo, ignorando dy y el marco del
mundo.
"""

from math import atan2, cos, pi, radians, sin, sqrt

from geometry_msgs.msg import PoseStamped, Twist, TransformStamped
from nav_msgs.msg import Path
import numpy as np
import rclpy
from rclpy.time import Time
from sensor_msgs.msg import LaserScan, Range
from std_msgs.msg import Bool, Float64, Float64MultiArray, MultiArrayDimension, String
import tf_transformations
from tf2_ros import TransformBroadcaster
import yaml

from uned_kheperaiv_driver.driver_config import resolve_driver_config, resolve_variable_config
from uned_kheperaiv_driver.multi_agent_config import load_formation_params

WHEEL_DISTANCE = 0.10540  # m, separación entre ruedas
WHEEL_RADIUS = 0.021  # m (PROTO KheperaIV de Webots)
FL_OFFSET = 0.05  # m, punto adelantado de la linealización por realimentación (leyes _v)
# órdenes del enjambre que no aplican a un robot de suelo
GROUND_ORDERS = ('take_off', 'land', 'end')


class KheperaWebotsDriver:
    def init(self, webots_node, properties):
        self.robot = webots_node.robot
        timestep = int(self.robot.getBasicTimeStep())

        with open(properties.get('config_file'), 'r') as file:
            documents = yaml.safe_load(file)
        for robot in documents['Robots']:
            if documents['Robots'][robot]['name'] == properties.get('name_id'):
                self.config = documents['Robots'][robot]
        self.id = self.config['name']
        rclpy.init(args=None)
        self.node = rclpy.create_node(self.id + '_driver')

        self.driver_cfg = resolve_driver_config(self.config, self.node.get_logger())
        self.variables = resolve_variable_config()
        self.variables['t_event'] = self.robot.getTime()
        self.past_time = self.robot.getTime()
        self.global_x = self.global_y = self.global_yaw = 0.0

        # Motores y sensores
        self.motor_left = self.robot.getDevice('left wheel motor')
        self.motor_left.setPosition(float('inf'))
        self.motor_left.setVelocity(0)
        self.motor_right = self.robot.getDevice('right wheel motor')
        self.motor_right.setPosition(float('inf'))
        self.motor_right.setVelocity(0)
        for name in ('gyro', 'gps'):
            setattr(self, name, self.robot.getDevice(name))
            getattr(self, name).enable(timestep)
        self.imu = self.robot.getDevice('inertial unit')
        self.imu.enable(timestep)
        for attr, dev in (
            ('range_left', 'left'),
            ('range_frontleft', 'front left'),
            ('range_front', 'front'),
            ('range_frontright', 'front right'),
            ('range_right', 'right'),
        ):
            setattr(self, attr, self.robot.getDevice(dev + ' ultrasonic sensor'))
            getattr(self, attr).enable(timestep)

        self.initialize()

    def initialize(self):
        self.node.get_logger().info('Connected to Webots -> Khepera %s' % self.id)
        cfg = self.driver_cfg
        self.publisher, self.subscriber = {}, {}
        if cfg['local_pose_enable']:
            if cfg['path_enable']:
                self.publisher['path'] = self.node.create_publisher(Path, self.id + '/path', 10)
            if cfg['digital_twin']:
                pose_name = self.id + '/dt_pose'
                self.subscriber['dt_pose'] = self.node.create_subscription(
                    PoseStamped, self.id + '/pose_dt', self.dt_pose_callback, 1
                )
            else:
                pose_name = self.id + '/local_pose'
            self.publisher['pose'] = self.node.create_publisher(PoseStamped, pose_name, 10)
        if cfg['local_twist_enable']:
            self.publisher['twist'] = self.node.create_publisher(
                Twist, self.id + '/local_twist', 10
            )
        if cfg['mars_data_enable']:
            for key, topic in (('mrs_data', '/mr_data'), ('mrs_data_gt', '/mr_data_gt')):
                self.publisher[key] = self.node.create_publisher(
                    Float64MultiArray, self.id + topic, 10
                )
                self.publisher[key + '_mod'] = self.node.create_publisher(
                    Float64, self.id + topic + '_mod', 10
                )

        self.subscriber['cmd_vel'] = self.node.create_subscription(
            Twist, self.id + '/cmd_vel', self.cmd_vel_callback, 1
        )
        self.subscriber['goal_pose'] = self.node.create_subscription(
            PoseStamped, self.id + '/goal_pose', self.goal_pose_callback, 1
        )
        # target_pose: mismas consignas que goal_pose, pero la tarea de formación no la retira
        # (goal_pose pasa a ser publicador). Es el topic que usa el supervisor, como el Crazyflie
        self.subscriber['target_pose'] = self.node.create_subscription(
            PoseStamped, self.id + '/target_pose', self.goal_pose_callback, 1
        )
        self.subscriber['order'] = self.node.create_subscription(
            String, self.id + '/order', self.order_callback, 1
        )
        self.subscriber['swarm_order'] = self.node.create_subscription(
            String, 'swarm/order', self.order_callback, 1
        )
        self.publisher['laser'] = self.node.create_publisher(LaserScan, self.id + '/scan', 10)
        self.publisher['range'] = self.node.create_publisher(Range, self.id + '/range0', 10)

        self.variables['position_control'] = cfg['controller_enable']
        if cfg['task_enable'] or cfg['task_onboard']:
            load_formation_params(self)

        self.tfbr = TransformBroadcaster(self.node)
        self.node.create_timer(0.1, self.publish_laserscan_data)
        self.node.get_logger().info('Webots_Node::inicialize() ok. %s' % self.id)

    # ----------------------------------------------------------------- callbacks
    def current_pose(self):
        """Pose actual (la usa Agent)."""
        return self.variables['pose']

    def is_physical(self):
        return self.driver_cfg['physical']

    def order_callback(self, msg):
        self.node.get_logger().info('Order: "%s"' % msg.data)
        if msg.data == 'formation_run':
            if self.driver_cfg['task_enable']:
                self.variables['formation'] = True
                self.variables['position_control'] = True
        elif msg.data == 'formation_stop':
            self.variables['formation'] = False
            self.variables['position_control'] = True
            if self.variables['velocity_control']:
                # Ley _v: al parar, mantener la posición actual
                self.variables['velocity_control'] = False
                pose = self.variables['pose']
                self.variables['target_pose'].pose.position.x = pose.position.x
                self.variables['target_pose'].pose.position.y = pose.position.y
        elif msg.data.startswith('ellipsoid_') and hasattr(self, 'geometry'):
            a, b, c = (float(x) for x in msg.data.split('_')[1].split('-')[:3])
            self.geometry.a, self.geometry.b, self.geometry.c = a, b, c
        elif msg.data in GROUND_ORDERS or msg.data.startswith('led'):
            self.node.get_logger().debug('"%s": no aplica a un Khepera IV' % msg.data)
        else:
            self.node.get_logger().error('"%s": Unknown order' % msg.data)

    def publish_laserscan_data(self):
        max_range = 2.5
        ranges = [
            s.getValue()
            for s in (
                self.range_right,
                self.range_frontright,
                self.range_front,
                self.range_frontleft,
                self.range_left,
            )
        ]
        msg = LaserScan()
        msg.header.stamp = Time(seconds=self.robot.getTime()).to_msg()
        msg.header.frame_id = self.id + '/base_link'
        msg.range_min = 0.25
        msg.range_max = max_range
        msg.ranges = [float('inf') if r > max_range else r for r in ranges]
        msg.angle_min = -0.5 * pi
        msg.angle_max = 0.5 * pi
        msg.angle_increment = pi / 4
        self.publisher['laser'].publish(msg)

    def dt_pose_callback(self, pose):
        self.node.get_logger().debug(
            'DT Pose: X:%f Y:%f' % (pose.pose.position.x, pose.pose.position.y)
        )

    def cmd_vel_callback(self, twist):
        self.variables['target_twist'] = twist

    # ------------------------------------------------------------------------------------------
    # NAVEGACION: punto de entrada de los objetivos de posición de este robot (Khepera IV en Webots).
    # El driver NO planifica: el controlador de posición persigue en línea recta el último
    # target_pose recibido. La navegación con obstáculos (A*, RRT, campos de potencial, híbrida)
    # está fuera del driver, en el nodo navegacion/navegacion.py que genera el configurador web
    # (https://robotic-park-lab.github.io/configurador/, fuente en configurador/navegacion.py):
    #   supervisor --<robot>/nav_goal--> navegacion.py --<robot>/target_pose--> este callback
    # Para cambiar cómo navega un robot, edita navegacion.py (funciones marcadas con NAVEGACION:);
    # para integrarla aquí, sustituye este callback por la llamada a tu planificador.
    # ------------------------------------------------------------------------------------------
    def goal_pose_callback(self, pose):
        self.variables['target_pose'] = pose

    # --------------------------------------------------------------- formación
    def publish_formation_target(self, dx, dy, yaw=None):
        """
        Aplica la acción (dx, dy) de la ley y publica goal_pose = pose + (dx, dy).

        Leyes `_v`: (dx, dy) es la velocidad deseada en el plano y step() la aplica por
        linealización por realimentación. Resto (`_p`, sin sufijo, pid, reactiva): paso de
        posición que sigue el controlador de posición (IPC o campo de fuerzas).
        """
        if '_v' in self.variables['controller_type']:
            self.variables['formation_velocity'] = [dx, dy]
            self.variables['velocity_control'] = True
        pose = self.variables['pose']
        target = self.variables['target_pose']
        target.pose.position.x = pose.position.x + dx
        target.pose.position.y = pose.position.y + dy
        target.pose.position.z = pose.position.z
        if yaw is None:
            if sqrt(dx * dx + dy * dy) < 0.05:
                yaw = tf_transformations.euler_from_quaternion(
                    (
                        pose.orientation.x,
                        pose.orientation.y,
                        pose.orientation.z,
                        pose.orientation.w,
                    )
                )[2]
            else:
                yaw = atan2(dy, dx)
        q = tf_transformations.quaternion_from_euler(0.0, 0.0, yaw)
        target.pose.orientation.x, target.pose.orientation.y = q[0], q[1]
        target.pose.orientation.z, target.pose.orientation.w = q[2], q[3]
        target.header.stamp = self.node.get_clock().now().to_msg()
        self.variables['position_control'] = not self.variables['velocity_control']
        self.publisher['goal_pose'].publish(target)

    def publish_mrs_data(self, key, dx, dy, dz):
        if key not in self.publisher:
            return
        mod = sqrt(dx * dx + dy * dy + dz * dz)
        msg = Float64MultiArray()
        msg.data = [round(dx, 3), round(dy, 3), round(dz, 3), self.variables['N'], mod]
        msg.layout.data_offset = 0
        msg.layout.dim.append(MultiArrayDimension())
        msg.layout.dim[0].label = 'data'
        msg.layout.dim[0].size = 5
        msg.layout.dim[0].stride = 1
        self.publisher[key].publish(msg)
        out = Float64()
        out.data = mod
        self.publisher[key + '_mod'].publish(out)

    def publish_event(self, axis='x'):
        msg = Bool()
        msg.data = True
        self.publisher['event_f' + axis].publish(msg)

    def follow_lines(self):
        """Los vecinos 'line' se sustituyen por el punto más cercano de la recta."""
        pose = self.variables['pose']
        for agent in self.agent_list:
            if 'line' in agent.id:
                nearest = PoseStamped()
                nearest.header.frame_id = 'map'
                gamma = (
                    -np.dot(
                        [
                            agent.point.x - pose.position.x,
                            agent.point.y - pose.position.y,
                            agent.point.z - pose.position.z,
                        ],
                        [agent.vector.x, agent.vector.y, agent.vector.z],
                    )
                    / agent.mod
                )
                nearest.pose.position.x = agent.point.x + gamma * agent.vector.x
                nearest.pose.position.y = agent.point.y + gamma * agent.vector.y
                nearest.pose.position.z = agent.point.z + gamma * agent.vector.z
                agent.gtpose_callback(nearest)

    def distance_gradient_controller(self):
        if not self.variables['formation']:
            return
        law = self.variables['controller_type']
        pose = self.variables['pose']
        k = self.driver_cfg['task_contr_gain']
        msg_error = Float64()
        msg_error.data = 0.0
        dx = dy = dz = 0.0
        self.follow_lines()
        if 'ML2' in law:
            g = self.geometry
            projection = g.projection(pose.position)
            m_gain = g.R / sqrt(
                pow(pose.position.x - g.origin.x, 2)
                + pow(pose.position.y - g.origin.y, 2)
                + pow(pose.position.z - g.origin.z, 2)
            )
            R2, ez = pow(g.R, 2), pose.position.z - g.origin.z
            pxx = m_gain * (1 - pow(projection.x, 2) / R2)
            pxy = m_gain * (-projection.x * projection.y / R2)
            pxz = m_gain * (-projection.x * ez / R2)
            pyy = m_gain * (1 - pow(projection.y, 2) / R2)
            pyz = m_gain * (-projection.y * ez / R2)
            pzz = m_gain * (1 - pow(ez, 2) / R2)
        for agent in self.agent_list:
            error_x = pose.position.x - agent.pose.position.x
            error_y = pose.position.y - agent.pose.position.y
            error_z = pose.position.z - agent.pose.position.z
            distance = pow(error_x, 2) + pow(error_y, 2) + pow(error_z, 2)
            if agent.id in ('origin', 'sphere'):
                if 'gradient' in law or 'ML3' in law:
                    dx += -k * agent.k * (distance - pow(agent.d, 2)) * error_x
                    dy += -k * agent.k * (distance - pow(agent.d, 2)) * error_y
                    dz += -k * agent.k * (distance - pow(agent.d, 2)) * error_z
                if 'ML1' in law or 'ML2' in law:
                    projection = self.geometry.projection(pose.position)
                    dx += -k * agent.k * (pose.position.x - projection.x)
                    dy += -k * agent.k * (pose.position.y - projection.y)
                    dz += -k * agent.k * (pose.position.z - projection.z)
            elif agent.id == 'cone':
                g = self.geometry
                if 'gradient' in law:
                    fpi = g.value(pose.position)
                    dx += -0.25 * k * agent.k * fpi * (error_x / pow(g.a, 2))
                    dy += -0.25 * k * agent.k * fpi * (error_y / pow(g.a, 2))
                    dz += 0.25 * k * agent.k * fpi * ((error_z - g.c) / pow(g.c, 2))
                if 'ML1' in law:
                    projection = g.projection(pose.position)
                    dx += -k * agent.k * (pose.position.x - projection.x)
                    dy += -k * agent.k * (pose.position.y - projection.y)
                    dz += -k * agent.k * (pose.position.z - projection.z)
            elif agent.id == 'ellipsoid':
                g = self.geometry
                fpi = g.value(pose.position)
                dx += -k * agent.k * fpi * (error_x / pow(g.a, 2))
                dy += -k * agent.k * fpi * (error_y / pow(g.b, 2))
                dz += -k * agent.k * fpi * (error_z / pow(g.c, 2))
            elif 'ML2' in law:
                ex = projection.x - agent.pose.position.x
                ey = projection.y - agent.pose.position.y
                ez2 = projection.z - agent.pose.position.z
                distance = pow(ex, 2) + pow(ey, 2) + pow(ez2, 2)
                x = -k * agent.k * (distance - pow(agent.d, 2)) * ex
                y = -k * agent.k * (distance - pow(agent.d, 2)) * ey
                z = -k * agent.k * (distance - pow(agent.d, 2)) * ez2
                dx += pxx * x + pxy * y + pxz * z
                dy += pxy * x + pyy * y + pyz * z
                dz += pxz * x + pyz * y + pzz * z
            else:
                dx += -k * agent.k * (distance - pow(agent.d, 2)) * error_x
                dy += -k * agent.k * (distance - pow(agent.d, 2)) * error_y
                dz += -k * agent.k * (distance - pow(agent.d, 2)) * error_z
            if not self.driver_cfg['digital_twin']:
                msg_data = Float64()
                msg_data.data = sqrt(distance)
                agent.publisher_data_.publish(msg_data)
                msg_data.data = distance - pow(agent.d, 2)
                agent.publisher_error_.publish(msg_data)
                msg_error.data += msg_data.data

        if not self.driver_cfg['task_contr_protocol']:
            if not self.eval_threshold(0.0, sqrt(dx * dx + dy * dy + dz * dz)):
                return
        self.publish_event('x')

        if 'ML3' in law:
            o, R = self.geometry.origin, self.geometry.R
            px, py, pz = (
                pose.position.x + dx - o.x,
                pose.position.y + dy - o.y,
                pose.position.z + dz - o.z,
            )
            mod_p = sqrt(px * px + py * py + pz * pz)
            px, py, pz = px / mod_p * R + o.x, py / mod_p * R + o.y, pz / mod_p * R + o.z
            d1 = sqrt(
                pow(pose.position.x - px, 2)
                + pow(pose.position.y - py, 2)
                + pow(pose.position.z - pz, 2)
            )
            d2 = sqrt(
                pow(pose.position.x + px, 2)
                + pow(pose.position.y + py, 2)
                + pow(pose.position.z + pz, 2)
            )
            c = 1.0 if d1 < d2 else -1.0
            dx, dy, dz = (
                c * px - pose.position.x,
                c * py - pose.position.y,
                c * pz - pose.position.z,
            )

        self.publish_mrs_data('mrs_data', dx, dy, dz)
        mod = sqrt(dx * dx + dy * dy)
        if mod > self.ul:
            dx, dy = dx / mod * self.ul, dy / mod * self.ul
        self.publish_mrs_data('mrs_data_gt', dx, dy, 0.0)
        self.publish_formation_target(dx, dy)
        self.publisher['global_error'].publish(msg_error)

    def distance_pid_controller(self):
        if not self.variables['formation']:
            return
        pose = self.variables['pose']
        self.follow_lines()
        ex = ey = ez = 0.0
        for agent in self.agent_list:
            error_x = pose.position.x - agent.pose.position.x
            error_y = pose.position.y - agent.pose.position.y
            error_z = pose.position.z - agent.pose.position.z
            distance = sqrt(pow(error_x, 2) + pow(error_y, 2) + pow(error_z, 2))
            if distance < 1e-6:
                continue
            e = agent.d - distance
            ex += agent.k * e * (error_x / distance)
            ey += agent.k * e * (error_y / distance)
            ez += agent.k * e * (error_z / distance)
            if not self.driver_cfg['digital_twin']:
                msg_data = Float64()
                msg_data.data = e
                agent.publisher_data_.publish(msg_data)
        if not (
            self.formation_x_controller.eval_threshold(0.0, ex)
            or self.formation_y_controller.eval_threshold(0.0, ey)
            or self.driver_cfg['task_contr_protocol']
        ):
            return
        self.publish_event('x')
        dx = self._pid_step(self.formation_x_controller, ex)
        dy = self._pid_step(self.formation_y_controller, ey)
        self.publish_formation_target(dx, dy)

    def pose_gradient_controller(self):
        if not self.variables['formation']:
            return
        pose = self.variables['pose']
        k = self.driver_cfg['task_contr_gain']
        dx = dy = 0.0
        for agent in self.agent_list:
            error_x = pose.position.x - agent.pose.position.x
            error_y = pose.position.y - agent.pose.position.y
            d = sqrt(pow(error_x, 2) + pow(error_y, 2))
            if d < 1e-6:
                continue
            dx += k * agent.k * (pow(agent.x, 2) - pow(error_x, 2)) * error_x / d
            dy += k * agent.k * (pow(agent.y, 2) - pow(error_y, 2)) * error_y / d
            msg_data = Float64()
            msg_data.data = sqrt(pow(agent.x - error_x, 2) + pow(agent.y - error_y, 2))
            agent.publisher_data_.publish(msg_data)
        if not self.driver_cfg['task_contr_protocol']:
            if not self.eval_threshold(0.0, sqrt(dx * dx + dy * dy)):
                return
        self.publish_event('x')
        dx = min(max(dx, self.ll), self.ul)
        dy = min(max(dy, self.ll), self.ul)
        self.publish_formation_target(dx, dy)

    def pose_pid_controller(self):
        if not self.variables['formation']:
            return
        pose = self.variables['pose']
        ex = ey = 0.0
        for agent in self.agent_list:
            error_x = agent.x - (pose.position.x - agent.pose.position.x)
            error_y = agent.y - (pose.position.y - agent.pose.position.y)
            ex += agent.k * error_x
            ey += agent.k * error_y
            msg_data = Float64()
            msg_data.data = sqrt(pow(error_x, 2) + pow(error_y, 2))
            agent.publisher_data_.publish(msg_data)
        continuous = self.driver_cfg['task_contr_protocol']
        dx = dy = 0.0
        if self.formation_x_controller.eval_threshold(0.0, ex) or continuous:
            dx = self._pid_step(self.formation_x_controller, ex)
            self.publish_event('x')
        if self.formation_y_controller.eval_threshold(0.0, ey) or continuous:
            dy = self._pid_step(self.formation_y_controller, ey)
            self.publish_event('y')
        self.publish_formation_target(dx, dy)

    def reactive_controller(self):
        """Repulsión de los vecinos (la «oveja» del pastoreo)."""
        if not self.variables['formation']:
            return
        pose = self.variables['pose']
        dx = dy = 0.0
        k_rep, influence_radius, max_step = 1.0, 4.0, 0.6
        for agent in self.agent_list:
            error_x = pose.position.x - agent.pose.position.x
            error_y = pose.position.y - agent.pose.position.y
            dist = sqrt(error_x**2 + error_y**2)
            if 1e-6 < dist < influence_radius:
                force = k_rep / dist**2
                dx += force * error_x / dist
                dy += force * error_y / dist
        norm = sqrt(dx**2 + dy**2)
        if norm > max_step:
            dx, dy = dx / norm * max_step, dy / norm * max_step
        if norm < 0.05:
            dx = dy = 0.0
        self.node.get_logger().debug('Target: X: %.3f \ty: %.3f' % (dx, dy))
        yaw = atan2(dy, dx) if norm > 0.01 else None
        self.publish_formation_target(dx, dy, yaw)

    def _pid_step(self, pid, error):
        now = self.node.get_clock().now().to_msg()
        t = now.sec + now.nanosec * 1e-9
        pid.error[0] = error
        out = pid.update(t - pid.past_time)
        pid.past_time = t
        return out

    def eval_threshold(self, signal, ref):
        """Disparo por eventos de la ley (umbrales task.controller.threshold)."""
        v = self.variables
        th = v['trigger_co'] + min(v['trigger_ai'] * abs(signal - ref), v['trigger_ai'])
        if abs(abs(ref - signal) - v['trigger_last_signal']) >= abs(th):
            v['trigger_last_signal'] = abs(ref - signal)
            return True
        return False

    # ------------------------------------------------------------------- bucle
    def step(self):
        rclpy.spin_once(self.node, timeout_sec=0)
        v = self.variables
        dt = self.robot.getTime() - self.past_time

        self.global_x, self.global_y = self.gps.getValues()[0], self.gps.getValues()[1]
        roll, pitch, self.global_yaw = self.imu.getRollPitchYaw()
        q = tf_transformations.quaternion_from_euler(roll, pitch, self.global_yaw)
        pose = v['pose']
        pose.position.x, pose.position.y, pose.position.z = self.global_x, self.global_y, 0.0
        pose.orientation.x, pose.orientation.y, pose.orientation.z, pose.orientation.w = q

        t_base = TransformStamped()
        t_base.header.stamp = Time(seconds=self.robot.getTime()).to_msg()
        t_base.header.frame_id = 'map'
        t_base.child_frame_id = (
            self.id + ('_dt' if self.driver_cfg['digital_twin'] else '') + '/base_link'
        )
        t_base.transform.translation.x = self.global_x
        t_base.transform.translation.y = self.global_y
        t_base.transform.translation.z = self.gps.getValues()[2]
        t_base.transform.rotation.x, t_base.transform.rotation.y = q[0], q[1]
        t_base.transform.rotation.z, t_base.transform.rotation.w = q[2], q[3]
        self.tfbr.sendTransform(t_base)

        if not v['init_pose']:
            # Consigna inicial = posición inicial (antes la x se sobrescribía dos veces)
            v['target_pose'].pose.position.x = pose.position.x
            v['target_pose'].pose.position.y = pose.position.y
            v['target_pose'].pose.position.z = pose.position.z
            v['target_pose'].pose.orientation = pose.orientation.__class__(
                x=q[0], y=q[1], z=q[2], w=q[3]
            )
            v['last_pose'].position.x, v['last_pose'].position.y = pose.position.x, pose.position.y
            v['init_pose'] = True

        moved = sqrt(
            pow(pose.position.x - v['last_pose'].position.x, 2)
            + pow(pose.position.y - v['last_pose'].position.y, 2)
        )
        if 'pose' in self.publisher and (
            moved > 0.01
            or self.driver_cfg['communication']
            or self.robot.getTime() - v['t_event'] > 2.0
        ):
            v['t_event'] = self.robot.getTime()
            stamped = PoseStamped()
            stamped.header.frame_id = 'map'
            stamped.header.stamp = self.node.get_clock().now().to_msg()
            stamped.pose.position.x, stamped.pose.position.y = pose.position.x, pose.position.y
            stamped.pose.position.z = pose.position.z
            stamped.pose.orientation.x, stamped.pose.orientation.y = q[0], q[1]
            stamped.pose.orientation.z, stamped.pose.orientation.w = q[2], q[3]
            if 'path' in self.publisher:
                v['path'].header.stamp = stamped.header.stamp
                v['path'].poses.append(stamped)
                self.publisher['path'].publish(v['path'])
            self.publisher['pose'].publish(stamped)
            v['last_pose'].position.x, v['last_pose'].position.y = pose.position.x, pose.position.y

        if v['formation'] and v['velocity_control']:
            vx, vy = v['formation_velocity']
            yaw = self.global_yaw
            lin = vx * cos(yaw) + vy * sin(yaw)
            ang = (-vx * sin(yaw) + vy * cos(yaw)) / FL_OFFSET
            v['target_twist'] = Twist()
            v['target_twist'].linear.x, v['target_twist'].angular.z = lin, ang
            self.drive_si(lin, ang)
        elif v['position_control'] and (self.driver_cfg['controller_enable'] or v['formation']):
            if self.driver_cfg['controller_ipc']:
                v['target_twist'] = self.IPC_controller()
            else:
                target = v['target_pose'].pose.position
                distance_error = sqrt(
                    pow(target.x - self.global_x, 2) + pow(target.y - self.global_y, 2)
                )
                angle_error = -self.global_yaw + atan2(
                    target.y - self.global_y, target.x - self.global_x
                )
                v['target_twist'] = self.forces_field(dt, distance_error, angle_error)
                self.drive(v['target_twist'].linear.x / 2, v['target_twist'].angular.z)
        else:
            self.drive(v['target_twist'].linear.x / 2, v['target_twist'].angular.z)

        if 'twist' in self.publisher:
            self.publisher['twist'].publish(v['target_twist'])
        self.past_time = self.robot.getTime()

    def drive_si(self, v, w):
        """
        Ruedas a partir de v [m/s] y w [rad/s] en unidades físicas.

        Al saturar se escalan v y w a la vez, sin deformar la trayectoria.
        """
        right = (v + w * WHEEL_DISTANCE / 2) / WHEEL_RADIUS
        left = (v - w * WHEEL_DISTANCE / 2) / WHEEL_RADIUS
        vmax = self.motor_right.getMaxVelocity()
        scale = max(1.0, abs(right) / vmax, abs(left) / vmax)
        self.motor_right.setVelocity(right / scale)
        self.motor_left.setVelocity(left / scale)

    def drive(self, v, w):
        """Velocidades de rueda (rad/s) a partir de v y w, con la escala que ya usaba el driver."""
        self.motor_right.setVelocity(v + (w * WHEEL_DISTANCE * 100) / 2)
        self.motor_left.setVelocity(v - (w * WHEEL_DISTANCE * 100) / 2)

    # --------------------------------------------------- controladores de posición
    def forces_field(self, dt, error, angle_error):
        """Campo de fuerzas: atracción a la consigna y repulsión de los ultrasonidos."""
        target = self.variables['target_pose'].pose.position
        yaw = self.global_yaw
        Ka, Kr = -1.0, 150
        error_x = (target.x - self.global_x) * cos(yaw) + (target.y - self.global_y) * sin(yaw)
        error_y = -(target.x - self.global_x) * sin(yaw) + (target.y - self.global_y) * cos(yaw)
        Fa_x, Fa_y = Ka * error_x, Ka * error_y
        Fa = sqrt(Fa_x**2 + Fa_y**2)

        msg = Range()
        msg.radiation_type = 0
        msg.min_range = 0.1
        msg.max_range = 3.5
        msg.header.stamp = Time(seconds=self.robot.getTime()).to_msg()
        msg.header.frame_id = self.id
        msg.range = self.range_front.getValue()
        self.publisher['range'].publish(msg)

        limit_distance = 30
        Fr_x = Fr_y = 0.0
        for sensor, angle in (
            (self.range_left, 90),
            (self.range_frontleft, 45),
            (self.range_front, 0),
            (self.range_frontright, -45),
            (self.range_right, -90),
        ):
            value = sensor.getValue() * 100
            if 0 < value < limit_distance:
                f = Kr * ((1 / value) - (1 / limit_distance)) * (1 / pow(value, 2))
                Fr_x += f * cos(yaw + radians(angle))
                Fr_y += f * sin(yaw + radians(angle))
        if Fr_x > 600:
            Fr_x = -600
        if Fr_y > 600:
            Fr_y = 600
        Fr = sqrt(Fr_x**2 + Fr_y**2)
        F = sqrt(Fa**2 + Fr**2)
        vx = vy = 0.0
        if F > 0.01:
            vx = -(Fa_x + Fr_x) / F
            vy = -(Fa_y + Fr_y) / F
        if Fr_x > 0:
            vx = 0.0
        out = Twist()
        out.linear.x = -(Fa_x + Fr_x) if F > 0.001 else 0.0
        out.angular.z = 1.5 * sin(atan2(vy, vx)) * 10
        return out

    def IPC_controller(self):
        """Controlador de posición IPC (mismo ajuste que el driver original)."""
        v = self.variables
        target = v['target_pose'].pose
        Vmax, K1, Kp, Ki = 10.0, 1.0, 1.5, 0.008
        d = (
            sqrt(
                pow(target.position.x - self.global_x, 2)
                + pow(target.position.y - self.global_y, 2)
            )
            * 100
        )
        if d < 1.0:
            V = 0.0
            yaw_t = tf_transformations.euler_from_quaternion(
                (
                    target.orientation.x,
                    target.orientation.y,
                    target.orientation.z,
                    target.orientation.w,
                )
            )[2]
            oc = yaw_t - self.global_yaw
            if abs(oc) > 0.01:
                eo = atan2(sin(oc), cos(oc))
                v['eomas'] = eo + v['eomas']
                w = Kp * sin(eo) + Ki * v['eomas'] * 0.003
            else:
                w = 0.0
        else:
            alpha = atan2(target.position.y - self.global_y, target.position.x - self.global_x)
            eo = atan2(sin(alpha - self.global_yaw), cos(alpha - self.global_yaw))
            p = (3.14 - abs(eo)) / 3.14
            v['eomas'] = eo + v['eomas']
            w = Kp * sin(eo) + Ki * v['eomas'] * 0.003
            V = min(K1 * d * p, Vmax)
        V = min(V, 1.0)
        out = Twist()
        out.linear.x = V
        out.angular.z = w
        self.drive(V, w)
        return out
