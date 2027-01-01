"""Orchestratore di tour: waypoints Nav2 + sweep 3D dopo ogni arrivo.

Il nodo e' un client semplice di Nav2 (action ``navigate_to_pose``) e di
``/map3d/sweep``: non modifica Nav2. Dopo ogni arrivo riuscito viene
avviato lo sweep di default (goal vuoto). Il tour si ferma se la
teleoperazione viene abilitata. Con ``--dry-run`` stampa solo il piano.
"""

from __future__ import annotations

import argparse
import math
from typing import List, Optional, Tuple

import rclpy
from action_msgs.msg import GoalStatus
from geometry_msgs.msg import Point, Pose, PoseStamped
from rclpy.action import ActionClient
from rclpy.client import Client
from rclpy.node import Node
from rclpy.qos import QoSProfile, ReliabilityPolicy
from rclpy.task import Future
from std_msgs.msg import Bool
from std_srvs.srv import Trigger

from tondo_mapping3d_interfaces.action import Map3dSweep

Waypoint = Tuple[float, float, float]

_SERVER_WAIT_TIMEOUT_SEC = 15.0
_NAV_TIMEOUT_SEC = 120.0
_SWEEP_TIMEOUT_SEC = 600.0


def parse_waypoints(raw_values: Optional[List[str]]) -> List[Waypoint]:
    """Parsa triple x,y,yaw_deg da stringhe separate da virgole."""
    waypoints: List[Waypoint] = []
    for raw in raw_values or []:
        parts = [p.strip() for p in raw.split(',') if p.strip()]
        if len(parts) % 3 != 0:
            raise ValueError(
                f'waypoint non valido (attesi gruppi di 3 valori): {raw!r}')
        for i in range(0, len(parts), 3):
            x, y, yaw_deg = (float(parts[i + k]) for k in range(3))
            waypoints.append((x, y, yaw_deg))
    return waypoints


def _yaw_quaternion(yaw_deg: float) -> Tuple[float, float, float, float]:
    half = math.radians(yaw_deg) / 2.0
    return (0.0, 0.0, math.sin(half), math.cos(half))


def _nav_action_type():
    """Importa NavigateToPose in modo differito (solo per i run reali)."""
    from nav2_msgs.action import NavigateToPose
    return NavigateToPose


class Map3dTourNode(Node):
    """Percorre i waypoint e avvia uno sweep dopo ogni arrivo."""

    def __init__(self, waypoints: List[Waypoint], dry_run: bool) -> None:
        super().__init__('map3d_tour')
        self._waypoints = waypoints
        self._dry_run = dry_run
        self._teleop = False
        teleop_qos = QoSProfile(
            depth=10, reliability=ReliabilityPolicy.RELIABLE)
        self.create_subscription(Bool, '/teleop/enable', self._on_teleop,
                                 teleop_qos)
        self._nav_client: Optional[ActionClient] = None
        self._sweep_client: Optional[ActionClient] = None
        self._trigger_client: Optional[Client] = None
        if not dry_run:
            self._nav_client = ActionClient(
                self, _nav_action_type(), 'navigate_to_pose')
            self._sweep_client = ActionClient(self, Map3dSweep, 'map3d/sweep')
            self._trigger_client = Client(self, Trigger, '/map3d')

    def _on_teleop(self, msg: Bool) -> None:
        self._teleop = bool(msg.data)
        if msg.data:
            self.get_logger().warning('teleoperazione abilitata: tour fermato')

    # ---------------------------------------------------------------- run
    def run(self, executor) -> bool:
        """Esegue il tour in modo sequenziale; restituisce True se completato."""
        if self._dry_run:
            self.get_logger().info(
                f'piano tour ({len(self._waypoints)} waypoint, dry-run):')
            for i, (x, y, yaw_deg) in enumerate(self._waypoints):
                self.get_logger().info(
                    f'  [{i + 1}/{len(self._waypoints)}] x={x} y={y} '
                    f'yaw={yaw_deg} deg -> sweep di default')
            return True

        if not self._wait_for_server(self._nav_client, 'navigate_to_pose'):
            return False
        if not self._wait_for_server(self._sweep_client, 'map3d/sweep'):
            self.get_logger().warning(
                'action map3d/sweep non disponibile: uso il trigger /map3d')
            if not self._trigger_client.wait_for_server(
                    timeout_sec=_SERVER_WAIT_TIMEOUT_SEC):
                self.get_logger().error('trigger /map3d non disponibile')
                return False

        total = len(self._waypoints)
        for i, (x, y, yaw_deg) in enumerate(self._waypoints):
            if self._teleop:
                self.get_logger().info('tour interrotto: teleoperazione attiva')
                return False
            self.get_logger().info(
                f'waypoint {i + 1}/{total}: x={x} y={y} yaw={yaw_deg} deg')
            if not self._navigate(x, y, yaw_deg):
                self.get_logger().error('navigazione fallita: tour interrotto')
                return False
            if not self._run_sweep():
                self.get_logger().error(
                    f'sweep al waypoint {i + 1} non riuscito: si prosegue')
        self.get_logger().info('tour completato')
        return True

    def _wait_for_server(self, client, name: str) -> bool:
        if client is None:
            return False
        ok = client.wait_for_server(timeout_sec=_SERVER_WAIT_TIMEOUT_SEC)
        if not ok:
            self.get_logger().error(f'server {name} non disponibile')
        return ok

    def _navigate(self, x: float, y: float, yaw_deg: float) -> bool:
        qx, qy, qz, qw = _yaw_quaternion(yaw_deg)
        goal = _nav_action_type().Goal()
        goal.pose = PoseStamped()
        goal.pose.header.frame_id = 'map'
        goal.pose.pose = Pose(
            position=Point(x=float(x), y=float(y), z=0.0),
            orientation=Pose().orientation)
        goal.pose.pose.orientation.x = qx
        goal.pose.pose.orientation.y = qy
        goal.pose.pose.orientation.z = qz
        goal.pose.pose.orientation.w = qw

        future = self._nav_client.send_goal_async(goal)
        rclpy.spin_until_future_complete(self, future)
        handle = future.result()
        if handle is None or not handle.accepted:
            self.get_logger().error('goal Nav2 rifiutato')
            return False
        future = handle.get_result_async()
        state = rclpy.spin_until_future_complete(
            self, future, timeout_sec=_NAV_TIMEOUT_SEC)
        if state != Future.State.DONE:
            handle.cancel_goal_async()
            self.get_logger().error('timeout navigazione')
            return False
        result = future.result()
        if result is None or result.status != GoalStatus.STATUS_SUCCEEDED:
            self.get_logger().error('navigazione non riuscita')
            return False
        return True

    def _run_sweep(self) -> bool:
        if self._sweep_client is not None and self._sweep_client.server_is_ready():
            goal = Map3dSweep.Goal()
            future = self._sweep_client.send_goal_async(goal)
            rclpy.spin_until_future_complete(self, future)
            handle = future.result()
            if handle is None or not handle.accepted:
                self.get_logger().error('goal sweep rifiutato')
                return False
            future = handle.get_result_async()
            state = rclpy.spin_until_future_complete(
                self, future, timeout_sec=_SWEEP_TIMEOUT_SEC)
            if state != Future.State.DONE:
                handle.cancel_goal_async()
                self.get_logger().error('timeout sweep')
                return False
            result = future.result()
            if result is None or not result.success:
                self.get_logger().error(f'sweep fallito: {result.message}')
                return False
            self.get_logger().info(
                f'sweep completato: {result.clouds_accumulated} nuvole, '
                f'{result.output_path}')
            return True
        # Fallback: trigger /map3d (sweep di default, senza attesa del risultato).
        future = self._trigger_client.call_async(Trigger.Request())
        rclpy.spin_until_future_complete(self, future)
        result = future.result()
        if result is None or not result.success:
            self.get_logger().error(f'trigger /map3d fallito: {result.message}')
            return False
        self.get_logger().info('sweep avviato via trigger /map3d')
        return True


def main() -> None:
    parser = argparse.ArgumentParser(
        description='Tour di mapping 3D: waypoints Nav2 + sweep Kinect.')
    parser.add_argument(
        '--waypoints', action='append', default=None,
        help='triplette x,y,yaw_deg separate da virgole (ripetibile)')
    parser.add_argument(
        '--dry-run', action='store_true',
        help='stampa il piano senza inviare goal o comandi')
    args = parser.parse_args()
    try:
        waypoints = parse_waypoints(args.waypoints)
    except ValueError as exc:
        parser.error(str(exc))
    if not waypoints:
        parser.error("almeno un waypoint e' richiesto")

    rclpy.init()
    node = Map3dTourNode(waypoints, args.dry_run)
    executor = rclpy.executors.SingleThreadedExecutor()
    executor.add_node(node)
    try:
        node.run(executor)
    finally:
        node.destroy_node()
        rclpy.shutdown()


if __name__ == '__main__':
    main()
