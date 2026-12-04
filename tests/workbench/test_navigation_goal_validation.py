import math
import unittest
from types import SimpleNamespace
from unittest.mock import Mock

from workbench.api.routes import Api
from workbench.tasks.base import TaskResult


class NavigationGoalValidationTests(unittest.TestCase):
    def setUp(self):
        self.api = Api.__new__(Api)
        self.api.navigate = Mock()
        self.api.navigate._goal = {}
        self.api.navigate.active = False
        self.api.navigate.project = None
        self.api.navigate.set_goal.return_value = TaskResult.success()

    def test_missing_goal_has_user_facing_error_and_does_not_publish(self):
        for data in ({}, {'pose_id': ''}, {'x': 1}):
            with self.subTest(data=data):
                response = self.api._nav_goal(data)
                self.assertEqual(response.status, 400)
                self.assertIn('选择目的地', response.payload['error'])
        self.api.navigate.set_goal.assert_not_called()

    def test_zero_coordinate_is_valid(self):
        self.assertEqual(self.api._nav_goal({'x': 0, 'y': 1}).status, 200)
        self.api.navigate.set_goal.assert_called_once_with(0, 1, 0, 0)

    def test_nonfinite_goal_is_rejected(self):
        for value in (math.nan, math.inf, -math.inf):
            self.assertEqual(self.api._nav_goal({'x': value, 'y': 1}).status, 400)
        self.api.navigate.set_goal.assert_not_called()

    def test_named_pose_is_resolved_from_selected_project(self):
        pose = SimpleNamespace(x=2, y=3, z=.4, yaw=.2)
        store = Mock()
        store.get.return_value = pose
        project = Mock()
        project.poses_store.return_value = store
        self.api._project_of = Mock(return_value=project)
        data = {'project': 'selected-project', 'pose_id': 'door'}
        self.assertEqual(self.api._nav_goal(data).status, 200)
        self.api._project_of.assert_called_once_with(data)
        store.get.assert_called_once_with('door')
        self.api.navigate.set_goal.assert_called_once_with(2, 3, .4, .2)
