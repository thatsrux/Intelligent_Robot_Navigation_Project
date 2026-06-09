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

    def setup(self, **kwargs):
        self.node = kwargs.get('node')
        self._action_client = ActionClient(self.node, self.action_type, self.action_name)
        return True

    def initialise(self):
        """Metodo standard di py_trees: viene chiamato prima del primissimo update()"""
        self._goal_handle = None
        self._result_future = None
        self._goal_sent = False

    def update(self):
        # 1. Se non abbiamo ancora inviato il goal in questa iterazione, mandalo
        if not self._goal_sent:
            self._send_goal()
            self._goal_sent = True
            return py_trees.common.Status.RUNNING

        # 2. Se stiamo aspettando che Nav2 accetti il goal
        if not self._result_future:
            return py_trees.common.Status.RUNNING

        # 3. Se Nav2 ha finito il lavoro
        if self._result_future.done():
            return py_trees.common.Status.SUCCESS
        
        # 4. Il robot sta navigando
        return py_trees.common.Status.RUNNING

    def _send_goal(self):
        raise NotImplementedError("Devi implementare _send_goal nella classe specifica!")