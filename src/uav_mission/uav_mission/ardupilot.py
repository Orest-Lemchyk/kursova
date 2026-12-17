from ardupilot_msgs.srv import ArmMotors, ModeSwitch, Takeoff
from std_srvs.srv import Trigger

GUIDED = 4
LAND = 9


class ArduPilot:

    def __init__(self, node):
        self.clients = {
            "prearm": node.create_client(Trigger, "/ap/v1/prearm_check"),
            "mode": node.create_client(ModeSwitch, "/ap/v1/mode_switch"),
            "arm": node.create_client(ArmMotors, "/ap/v1/arm_motors"),
            "takeoff": node.create_client(Takeoff, "/ap/v1/experimental/takeoff"),
        }
        self.busy = False

    def ready(self):
        return all(client.service_is_ready() for client in self.clients.values())

    def call(self, name, value, on_done):
        if self.busy:
            return
        self.busy = True
        future = self.clients[name].call_async(self.request(name, value))
        future.add_done_callback(lambda f: self.finish(f, name, value, on_done))

    def finish(self, future, name, value, on_done):
        self.busy = False
        try:
            response = future.result()
        except Exception:
            on_done(False)
            return
        on_done(self.accepted(name, value, response))

    @staticmethod
    def request(name, value):
        if name == "prearm":
            return Trigger.Request()
        if name == "mode":
            return ModeSwitch.Request(mode=value)
        if name == "arm":
            return ArmMotors.Request(arm=value)
        return Takeoff.Request(alt=float(value))

    @staticmethod
    def accepted(name, value, response):
        if name == "prearm":
            return response.success
        if name == "mode":
            return response.status and response.curr_mode == value
        if name == "arm":
            return response.result
        return response.status
