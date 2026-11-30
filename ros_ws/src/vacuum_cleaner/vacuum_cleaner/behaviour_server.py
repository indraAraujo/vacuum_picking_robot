#!/usr/bin/env python3
"""
behaviour_server
----------------
Manages the robot's *operational state* (independent from lifecycle state).
Publishes the mode to /myRobot/behaviour/mode, which all nodes listen to.

This keeps Nav2 lifecycle_manager responsible ONLY for lifecycle config/activate,
while this node orchestrates *behavior* according to telemetry + user commands.
"""
import threading
import time

import rclpy
from rclpy.lifecycle import Node as LifecycleNode
from rclpy.lifecycle import TransitionCallbackReturn
from rclpy.qos import QoSProfile
from rclpy.executors import MultiThreadedExecutor
from sensor_msgs.msg import BatteryState
from std_msgs.msg import Float32, String
from vacuum_cleaner_interfaces.srv import StartStop
from .modes import Mode


class BehaviourManager(LifecycleNode):
    def __init__(self):
        super().__init__('behaviour_server')
        self._battery = 1.0
        self._near_base = False
        self._stop_requested = False
        self._mode = Mode.CHARGED  # start docked & full
        self._docked = False
        self._dock_status = None
        self._resume_mode = Mode.CLEANING
        self._dock_threshold = float(
            self.declare_parameter('dock_battery_threshold', 0.40).value)
        self._mode_pub = None
        self._start_stop_srv = None
        self._tick_timer = None
        self._status_timer = None
        self._shutdown_event = threading.Event()
        self._shutdown_deadline = None

    def _shutdown_grace_period(self) -> float:
        # Give lifecycle manager time to query /get_state after shutdown transition
        return 2.0

    def _set_mode(self, new_mode: Mode, reason: str):
        """Update the behaviour mode and log the transition."""
        if new_mode == self._mode:
            return False
        old_mode = self._mode
        self._mode = new_mode
        self.get_logger().info(
            f'Behaviour mode {old_mode.value} -> {new_mode.value} ({reason})'
        )
        return True

    def _cancel_timers(self):
        for timer in (self._tick_timer, self._status_timer):
            if timer is not None and not timer.is_canceled():
                timer.cancel()

    def _destroy_timers(self):
        for name in ('_tick_timer', '_status_timer'):
            timer = getattr(self, name)
            if timer is not None:
                self.destroy_timer(timer)
                setattr(self, name, None)

    def _destroy_comms(self):
        if self._mode_pub is not None:
            self.destroy_publisher(self._mode_pub)
            self._mode_pub = None
        if self._start_stop_srv is not None:
            self.destroy_service(self._start_stop_srv)
            self._start_stop_srv = None

    def should_exit(self):
        if not self._shutdown_event.is_set():
            return False
        if self._shutdown_deadline is None:
            return False
        return time.monotonic() >= self._shutdown_deadline

    def on_configure(self, _):
        qos = QoSProfile(depth=1)
        # Inputs
        self.create_subscription(BatteryState, '/myRobot/battery_state', self._on_batt, qos)
        self.create_subscription(Float32, '/myRobot/charging_base/strengthSignal', self._on_strength, qos)
        self.create_subscription(String, '/myRobot/docking/status', self._on_dock_status, 10)
        # Output: operational mode
        self._mode_pub = self.create_publisher(String, '/myRobot/behaviour/mode', qos)
        # Service: absolute name so it's easy to call
        self._start_stop_srv = self.create_service(StartStop, '/myRobot/start_stop', self._on_start_stop)
        # Ticker that evaluates rules and publishes mode periodically
        self._tick_timer = self.create_timer(0.2, self._tick)
        # Slow ticker just to surface telemetry context in the logs
        self._status_timer = self.create_timer(5.0, self._log_battery_status)
        self.get_logger().info('behaviour configured')
        self.get_logger().info(
            'Initial behaviour state: mode=%s | battery=%.1f%% | near_base=%s | stop_requested=%s'
            % (
                self._mode.value,
                self._battery * 100.0,
                self._near_base,
                self._stop_requested,
            )
        )
        return TransitionCallbackReturn.SUCCESS

    def on_activate(self, _):
        for timer in (self._tick_timer, self._status_timer):
            if timer is not None and timer.is_canceled():
                timer.reset()
        self.get_logger().info('behaviour activated')
        return TransitionCallbackReturn.SUCCESS

    def on_deactivate(self, _):
        self.get_logger().info('behaviour deactivating: cancelling timers')
        self._cancel_timers()
        return TransitionCallbackReturn.SUCCESS

    def on_cleanup(self, _):
        self.get_logger().info('behaviour cleaning up resources')
        self._cancel_timers()
        self._destroy_timers()
        self._destroy_comms()
        return TransitionCallbackReturn.SUCCESS

    def on_shutdown(self, _):
        self.get_logger().info('behaviour shutting down')
        self._cancel_timers()
        self._destroy_timers()
        self._destroy_comms()
        self._shutdown_event.set()
        self._shutdown_deadline = time.monotonic() + self._shutdown_grace_period()
        return TransitionCallbackReturn.SUCCESS

    # -------- Inputs --------
    def _on_batt(self, msg: BatteryState):
        self._battery = float(msg.percentage)

    def _on_strength(self, msg: Float32):
        # "Near base" when signal strong enough; tweak threshold as needed
        self._near_base = msg.data > 0.8

    def _on_dock_status(self, msg: String):
        # docked, dock_failed, undocked ou undock_failed (autodocking_server)
        self._dock_status = msg.data
        if msg.data == 'docked':
            self._docked = True
        elif msg.data in ('undocked', 'undock_failed'):
            self._docked = False

    # -------- Service --------
    def _on_start_stop(self, req: StartStop.Request, resp: StartStop.Response):
        cmd = (req.command or '').strip().lower()
        if cmd not in ('start', 'stop'):
            resp.accepted = False
            resp.message = 'Use "start" or "stop".'
            return resp

        if cmd == 'start':
            self._stop_requested = False
            if self._mode in (Mode.AUTODOCKING, Mode.CHARGING, Mode.UNDOCKING):
                # Bateria baixa: a limpeza volta sozinha depois da carga.
                self._resume_mode = Mode.CLEANING
                resp.accepted = True
                resp.message = f'Em {self._mode.value}: a limpeza começa depois da carga.'
                return resp
            if self._docked:
                self._set_mode(Mode.UNDOCKING, 'start command received (saindo da base)')
            else:
                self._set_mode(Mode.CLEANING, 'start command received')
        else:
            self._stop_requested = True
            if self._mode in (Mode.AUTODOCKING, Mode.CHARGING, Mode.UNDOCKING):
                self._resume_mode = Mode.CHARGED   # volta à pose, mas parado
            if self._mode == Mode.CLEANING:
                self._set_mode(Mode.CHARGED, 'stop command received')

        resp.accepted = True
        resp.message = f'Command {cmd} accepted.'
        return resp

    # -------- Behaviour Rules --------
    def _tick(self):
        # Ciclo da bateria:
        #   CLEANING/CHARGED/IDLE --(bateria < limiar)--> AUTODOCKING
        #   AUTODOCKING --(docked)--> CHARGING
        #   CHARGING --(cheia)--> UNDOCKING --(undocked, de volta à pose)-->
        #                         modo de antes do autodocking (CLEANING ou parado)
        # Parado (CHARGED/IDLE) só vai à base se não estiver nela: o robô
        # começa em CHARGED, mas fora da base.
        status, self._dock_status = self._dock_status, None
        fora_da_base = self._mode == Mode.CLEANING or (
            self._mode in (Mode.CHARGED, Mode.IDLE) and not self._docked)
        if fora_da_base and self._battery < self._dock_threshold:
            self._resume_mode = self._mode
            self._set_mode(
                Mode.AUTODOCKING, f'battery {self._battery * 100.0:.1f}% < '
                f'{self._dock_threshold * 100.0:.1f}%')
        elif self._mode == Mode.AUTODOCKING and status == 'docked':
            self._set_mode(Mode.CHARGING, 'docked at the charging base')
        elif self._mode == Mode.CHARGING and self._battery >= 0.999:
            # Cheia: sai da base e volta à pose de antes, limpando ou parado.
            self._set_mode(Mode.UNDOCKING, 'fully charged')
        elif self._mode == Mode.UNDOCKING and status in ('undocked', 'undock_failed'):
            # "start" com o robô parado na base também passa por aqui: limpa.
            volta = self._resume_mode
            self._resume_mode = Mode.CLEANING
            self._set_mode(volta, f'{status}, de volta ao modo de antes do autodocking')

        # Publish the operational mode (idempotent)
        if self._mode_pub is not None:
            msg = String()
            msg.data = self._mode.value
            self._mode_pub.publish(msg)

    def _log_battery_status(self):
        self.get_logger().info(
            'Battery status: %.1f%% | mode=%s | near_base=%s | stop_requested=%s'
            % (
                self._battery * 100.0,
                self._mode.value,
                self._near_base,
                self._stop_requested,
            )
        )

def main():
    rclpy.init()
    node = BehaviourManager()
    executor = MultiThreadedExecutor()
    executor.add_node(node)
    try:
        while rclpy.ok():
            executor.spin_once(timeout_sec=0.1)
            if node.should_exit():
                break
    except KeyboardInterrupt:
        node.get_logger().info('Keyboard interrupt received, shutting down early')
    finally:
        executor.shutdown()
        node.destroy_node()
        rclpy.try_shutdown()

if __name__ == '__main__':
    main()
