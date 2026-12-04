import unittest
from unittest.mock import Mock

from workbench.api.routes import Api
from workbench.tasks.base import TaskResult


class PreprocessDefaultTests(unittest.TestCase):
    def test_package_missing_or_empty_parameters_use_defaults(self):
        api = Api.__new__(Api)
        api._project_of = Mock(return_value=object())
        api.package = Mock()
        api.package.run.return_value = TaskResult.success()
        for data in ({}, {'resolution': None, 'robot_radius': None},
                     {'resolution': '', 'robot_radius': ''}):
            with self.subTest(data=data):
                self.assertTrue(api._package(data).payload['ok'])
                self.assertEqual(api.package.run.call_args.kwargs['resolution'], 0.3)
                self.assertEqual(api.package.run.call_args.kwargs['robot_radius'], 0.25)

    def test_missing_or_empty_voxel_uses_five_centimeters(self):
        api = Api.__new__(Api)
        api._project_of = Mock(return_value=object())
        api.preprocess = Mock()
        api.preprocess.run.return_value = TaskResult.success()
        for data in ({}, {'voxel': None}, {'voxel': ''}):
            with self.subTest(data=data):
                self.assertTrue(api._process(data).payload['ok'])
                self.assertEqual(api.preprocess.run.call_args.kwargs['voxel'], 0.05)
