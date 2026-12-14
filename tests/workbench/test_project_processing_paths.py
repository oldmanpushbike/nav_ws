"""Project jobs publish their outputs inside the project, never beside it."""
import subprocess
from pathlib import Path
from unittest.mock import Mock, patch

from workbench.maps.project import ProjectStore
from workbench.tasks.preprocess import PackageTask, PreprocessTask


def test_all_stages_publish_inside_the_project(tmp_path):
    store = ProjectStore(tmp_path)
    project = store.create('大厅')
    raw = project.raw_dir / 'scans.pcd'
    raw.write_bytes(b'raw')
    calls = []

    def stage_pcd(scratch, content):
        (scratch / 'localization.pcd').write_bytes(content)
        (scratch / 'processing.json').write_text('{}')

    def run_script(command, **kwargs):
        scratch = Path(command[command.index('--output-dir') + 1])
        calls.append(scratch)
        if Path(command[1]).name == 'workbench_process.py':
            assert scratch.parent == project.prepared_dir
            stage_pcd(scratch, b'prepared')
        else:
            assert scratch.parent == project.bundle_dir
            for item in ('localization.pcd', 'map.bt', 'occupied_preview.npz',
                         'navigation/meta.yaml', 'navigation/octomap_msg.npz', 'navigation/layers.npz'):
                path = scratch / item
                path.parent.mkdir(exist_ok=True)
                path.write_bytes(b'bundle product')
            (scratch / 'bundle.json').write_text('{"robot_radius": 0.25}')
        return subprocess.CompletedProcess(command, 0, stdout='', stderr='')

    def level(source, candidate, maps, *, output_dir):
        assert source == project.prepared_dir / 'prepared.pcd'
        assert output_dir.parent == project.leveled_dir
        calls.append(output_dir)
        stage_pcd(output_dir, b'leveled')

    ground = Mock(propose=Mock(return_value=[{'height': 0, 'tilt': 0}]), level=level)
    with patch('workbench.tasks.preprocess.subprocess.run', side_effect=run_script), \
            patch('workbench.tasks.preprocess._ground_module', return_value=ground):
        task = PreprocessTask(None)
        assert task.run(project).ok
        assert task.level(project, 0).ok
        project.poses_file.write_text('saved poses')
        assert PackageTask(None).run(project).ok

    assert len(calls) == 3 and all(not path.exists() for path in calls)
    assert list(tmp_path.iterdir()) == [project.root]
    assert raw.read_bytes() == b'raw'
    assert (project.prepared_dir / 'prepared.pcd').read_bytes() == b'prepared'
    assert (project.prepared_dir / 'processing.json').is_file()
    assert (project.leveled_dir / 'localization.pcd').read_bytes() == b'leveled'
    assert (project.leveled_dir / 'processing.json').is_file()
    assert project.poses_file.read_text() == 'saved poses'
    assert store.get(project.root.name).is_ready_for_nav()
