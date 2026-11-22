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
Resolución de la configuración por robot del Khepera IV virtual (Webots).

Misma idea que uned_crazyflie_driver/driver_config.py: `driver_cfg` es la
configuración de solo lectura del `.yaml` de experiencia, con valores por
defecto cuando falta una clave, y `variables` el estado en ejecución.
"""

from geometry_msgs.msg import Pose, PoseStamped, Twist
from nav_msgs.msg import Path


def resolve_driver_config(config, logger=None):
    """Claves de configuración del robot, siempre presentes."""
    log = logger.info if logger is not None else (lambda *_: None)
    r = {}
    r['name'] = config.get('name', 'khepera00')
    r['physical'] = config.get('type') == 'physical'
    r['digital_twin'] = config.get('type') == 'digital_twin'
    r['positioning'] = config.get('positioning', 'Intern')

    communication = config.get('communication', {}) or {}
    r['communication'] = communication.get('type', 'Continuous') == 'Continuous'
    r['threshold'] = (
        0.001 if r['communication'] else (communication.get('threshold', {}) or {}).get('co', 0.01)
    )

    local_pose = config.get('local_pose', {}) or {}
    r['local_pose_enable'] = local_pose.get('enable', True)
    r['path_enable'] = local_pose.get('path', False)
    r['local_twist_enable'] = (config.get('local_twist', {}) or {}).get('enable', False)
    r['mars_data_enable'] = (config.get('mars_data', {}) or {}).get('enable', False)

    # Controlador de posición de bajo nivel: IPC o campo de fuerzas; sin él, lazo abierto (cmd_vel)
    controller = config.get('controller', {}) or {}
    r['controller_enable'] = controller.get('enable', True)
    r['controller_type'] = controller.get('type', 'ipc')
    r['controller_ipc'] = r['controller_type'] == 'ipc'
    log(
        'Khepera %s::Controller: %s%s'
        % (
            r['name'],
            r['controller_type'],
            '' if r['controller_enable'] else ' (disabled, open loop)',
        )
    )

    task = config.get('task', {}) or {}
    r['task_type'] = task.get('type', 'distance')
    r['task_role'] = task.get('role', 'consensus')
    r['task_enable'] = task.get('enable', False)
    r['task_onboard'] = task.get('Onboard', False)
    tc = task.get('controller', {}) or {}
    r['task_contr_type'] = tc.get('type', 'gradient')
    r['task_contr_protocol'] = tc.get('protocol', 'Continuous') == 'Continuous'
    r['task_contr_period'] = tc.get('period', 0.1)
    r['task_contr_ul'] = tc.get('upperLimit', 0.3)
    r['task_contr_ll'] = tc.get('lowerLimit', -0.3)
    r['task_contr_gain'] = tc.get('gain', 0.1)
    th = tc.get('threshold', {}) or {}
    r['task_contr_th_ai'] = th.get('ai', 0.01)
    r['task_contr_th_co'] = th.get('co', 0.1)
    return r


def resolve_variable_config():
    """Estado inicial en ejecución del driver."""
    v = {}
    v['pose'] = Pose()
    v['last_pose'] = Pose()
    v['target_pose'] = PoseStamped()
    v['target_pose'].header.frame_id = 'map'
    v['target_twist'] = Twist()
    v['path'] = Path()
    v['path'].header.frame_id = 'map'
    v['init_pose'] = False
    v['t_event'] = 0.0
    v['position_control'] = True  # lazo de posición activo (IPC / campo de fuerzas)
    v['velocity_control'] = False  # ley _v activa: step() aplica formation_velocity
    v['formation_velocity'] = [0.0, 0.0]
    v['eomas'] = 3.14  # integral del error de orientación del IPC
    v['formation'] = False
    v['controller_type'] = 'gradient'  # ley de la tarea de formación
    v['N'] = 1.0
    v['trigger_ai'] = 0.01
    v['trigger_co'] = 0.1
    v['trigger_last_signal'] = 0.0
    return v
