import rclpy
import py_trees
from rclpy.action import ActionClient

class ActionClientInterface(py_trees.behaviour.Behaviour):
    def __init__(self, name, action_type, action_name):
        super(ActionClientInterface, self).__init__(name)
        self.action_type = action_type
        self.action_name = action_name
        self._action_client = None
        self._goal_handle = None
        self._result_future = None
        self._goal_sent = False
        self._goal_rejected = False

    def setup(self, **kwargs):
        self.node = kwargs.get('node')
        self._action_client = ActionClient(self.node, self.action_type, self.action_name)
        return True

    def initialise(self):
        self._goal_handle = None
        self._result_future = None
        self._goal_sent = False
        self._goal_rejected = False  # <--- Reset a ogni nuovo ciclo

    def update(self):
        if not self._goal_sent:
            self._send_goal()
            self._goal_sent = True
            return py_trees.common.Status.RUNNING

        # Se Nav2 ha rifiutato, restituisci FAILURE così l'albero ci riprova
        if self._goal_rejected:
            return py_trees.common.Status.FAILURE

        if not self._result_future:
            return py_trees.common.Status.RUNNING

        if self._result_future.done():
            return py_trees.common.Status.SUCCESS
        
        return py_trees.common.Status.RUNNING

    def _send_goal(self):
        raise NotImplementedError()