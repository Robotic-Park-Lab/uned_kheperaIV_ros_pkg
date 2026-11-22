# Copyright 2015 Open Source Robotics Foundation, Inc.
#
# Licensed under the Apache License, Version 2.0 (the "License");
# you may not use this file except in compliance with the License.
# You may obtain a copy of the License at
#
#     http://www.apache.org/licenses/LICENSE-2.0
#
# Unless required by applicable law or agreed to in writing, software
# distributed under the License is distributed on an "AS IS" BASIS,
# WITHOUT WARRANTIES OR CONDITIONS OF ANY KIND, either express or implied.
# See the License for the specific language governing permissions and
# limitations under the License.

"""driver_config, multi_agent_config y la aplicación de la ley en webots_driver (sin Webots)."""

from math import cos, pi, sin
from unittest.mock import MagicMock

from builtin_interfaces.msg import Time
from multi_agent_pkg.lagrange_multipliers import Cone, Sphere
import pytest
from uned_kheperaiv_driver.driver_config import resolve_driver_config, resolve_variable_config
from uned_kheperaiv_driver.multi_agent_config import load_formation_params, parse_relationship
from uned_kheperaiv_driver.webots_driver import KheperaWebotsDriver


def task(ttype, law, relationship):
    return {
        'enable': True,
        'Onboard': False,
        'type': ttype,
        'role': 'consensus',
        'relationship': relationship,
        'controller': {
            'type': law,
            'protocol': 'Continuous',
            'period': 0.2,
            'gain': 0.3,
            'upperLimit': 0.3,
            'lowerLimit': -0.3,
            'threshold': {'co': 0.02, 'ai': 0.01},
        },
    }


def fake_driver(t):
    """Crea un KheperaWebotsDriver sin init(): nodo MagicMock y resolvers reales."""
    drv = KheperaWebotsDriver()
    drv.id = 'khepera01'
    drv.config = {'name': 'khepera01', 'type': 'virtual', 'task': t}
    drv.node = MagicMock()
    drv.node.get_clock.return_value.now.return_value.to_msg.return_value = Time()
    drv.driver_cfg = resolve_driver_config(drv.config)
    drv.variables = resolve_variable_config()
    drv.publisher = {}
    drv.subscriber = {'goal_pose': object()}
    return drv


def test_parse_relationship_formats():
    assert parse_relationship('khepera02_0.866') == ('khepera02', {'d': 0.866}, None)
    _, _, g = parse_relationship('sphere_1.0-0-0-0.6')
    assert isinstance(g, Sphere) and g.R == 1.0 and g.origin.z == 0.6
    _, _, g = parse_relationship('origin_1.0')
    assert isinstance(g, Sphere) and (g.origin.x, g.origin.y, g.origin.z) == (0, 0, 0)
    _, _, g = parse_relationship('cone_1.2-1.5-0-0-0.3')
    assert isinstance(g, Cone)
    id, kw, _ = parse_relationship('line_0_0_0_1_1_0')
    assert id == 'line' and kw['vector'].y == 1.0


def test_driver_config_defaults_without_task_or_controller():
    cfg = resolve_driver_config({'name': 'khepera09', 'type': 'virtual'})
    assert cfg['task_enable'] is False and cfg['controller_ipc'] is True
    assert cfg['local_pose_enable'] is True and cfg['mars_data_enable'] is False


@pytest.mark.parametrize(
    'ttype,law,rel,timer',
    [
        (
            'distance',
            'gradient_v',
            'khepera02_0.866, khepera03_0.866',
            'distance_gradient_controller',
        ),
        ('distance', 'pid', 'khepera02_0.866', 'distance_pid_controller'),
        ('pose', 'gradient', 'khepera02_0.75_-0.43_0.0', 'pose_gradient_controller'),
        ('pose', 'pid', 'khepera02_0.75_-0.43_0.0', 'pose_pid_controller'),
        ('reactive', 'reactive', 'dron01_1.0, dron02_1.0', 'reactive_controller'),
    ],
)
def test_every_law_gets_its_timer(ttype, law, rel, timer):
    # Antes solo las leyes por gradiente/ML y la reactiva tenían temporizador, y las
    # relaciones de tipo pose ni se leían.
    drv = fake_driver(task(ttype, law, rel))
    load_formation_params(drv)
    drv.node.create_timer.assert_called_once_with(0.2, getattr(drv, timer))
    assert drv.variables['controller_type'] == law
    assert len(drv.agent_list) == len(rel.split(','))
    assert {'goal_pose', 'global_error', 'event_fx'} <= set(drv.publisher)


def test_laws_without_surface_are_rejected():
    with pytest.raises(ValueError):
        load_formation_params(fake_driver(task('distance', 'ML1_v', 'khepera02_0.8')))
    with pytest.raises(ValueError):
        load_formation_params(
            fake_driver(task('distance', 'ML2_p', 'khepera02_0.8, cone_1-1-0-0-0'))
        )


def test_velocity_law_is_applied_by_feedback_linearization():
    drv = fake_driver(task('distance', 'gradient_v', 'khepera02_0.866'))
    load_formation_params(drv)
    drv.publish_formation_target(0.2, 0.0)
    assert drv.variables['velocity_control'] and not drv.variables['position_control']
    assert drv.variables['formation_velocity'] == [0.2, 0.0]
    # Mirando a +y, una velocidad deseada en +x es giro puro a la derecha (v = 0, w < 0)
    yaw = pi / 2
    vx, vy = drv.variables['formation_velocity']
    lin = vx * cos(yaw) + vy * sin(yaw)
    assert abs(lin) < 1e-9 and (-vx * sin(yaw) + vy * cos(yaw)) < 0


def test_position_law_sets_a_position_step():
    drv = fake_driver(task('distance', 'gradient_p', 'khepera02_0.866'))
    load_formation_params(drv)
    drv.variables['pose'].position.x = 1.0
    drv.publish_formation_target(0.1, -0.2)
    target = drv.variables['target_pose'].pose.position
    assert (round(target.x, 6), round(target.y, 6)) == (1.1, -0.2)
    assert drv.variables['position_control'] and not drv.variables['velocity_control']
    drv.publisher['goal_pose'].publish.assert_called_once()


def test_ground_robot_ignores_flight_orders():
    drv = fake_driver(task('distance', 'gradient_p', 'khepera02_0.866'))
    msg = MagicMock()
    for order in ('take_off', 'land'):
        msg.data = order
        drv.order_callback(msg)
    drv.node.get_logger.return_value.error.assert_not_called()
