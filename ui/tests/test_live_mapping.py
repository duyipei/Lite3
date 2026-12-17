"""Offline tests. Factory actions, process files, ROS and map bytes are fixtures."""
import hashlib
import json
from pathlib import Path
import sys
import tempfile
from types import SimpleNamespace
import unittest
from unittest.mock import Mock, patch
import yaml

sys.path.insert(0,str(Path(__file__).resolve().parents[1]/'backend'))
import factory_mapping_orchestrator as flow
import factory_isolated_mapping as iso
import factory_console_map_service as service
from factory_console_agent import Jobs


class Node:
    def __init__(self,package,exe):
        self._Node__package = package
        self._Node__node_executable = exe
        self.parameters, self.remappings = object(), object()


class Declaration:
    pass


class FactoryIntegration(unittest.TestCase):
    def setUp(self):
        tmp=tempfile.TemporaryDirectory()
        self.addCleanup(tmp.cleanup)
        self.root=Path(tmp.name)
        self.job=self.root/'results/factory_console_mapping_x'
        self.out=self.job/'output'
        self.out.mkdir(parents=True)
        self.factory=self.root/'factory'
        (self.factory/'system/map').mkdir(parents=True)
        self.rviz=Node('rviz2','rviz2')

    def test_mapping_identity(self):
        actions=[Declaration(),Node('faster_lio','run_mapping_online'),self.rviz]
        self.assertEqual(flow.select(actions,'mapping',Node,Declaration),actions[:-1])

    def test_unknown_group_rejected(self):
        with self.assertRaises(ValueError):
            flow.select([Mock(),self.rviz],'mapping',Node,Declaration)

    def test_ambiguous_rviz_rejected(self):
        with self.assertRaises(ValueError):
            flow.select([Declaration(),Node('faster_lio','run_mapping_online'),Node('other','rviz2')],
                        'mapping',Node,Declaration)

    def test_reconnect(self):
        record=self.job/'mapping_result.json'
        record.write_text('{"phase":"mapping"}')
        entry=dict(job=str(self.job),marker='owned',pid=4321,start='100',result_file=str(record),stop_requested=True)
        (self.root/'results/.factory_console_jobs.json').write_text(json.dumps(dict(mapping=entry)))
        with patch('factory_console_agent.process_start',return_value='100'), patch.object(Path,'read_bytes',return_value=b'owned'):
            state=service.MappingService(self.root,self.factory,Jobs(self.root)).snapshot()
            self.assertTrue(state['active'])
            self.assertEqual(state['phase'],'saving')
        with patch('factory_console_agent.process_start',return_value='101'):
            self.assertEqual(service.MappingService(self.root,self.factory,Jobs(self.root)).snapshot()['phase'],'failed')

    def test_existing_sensors_reused_and_duplicates_rejected(self):
        from factory_console_agent import mapping_sensors,FACTORY
        jobs=Mock()
        node=Mock()
        node.count_publishers.return_value=0
        node.get_node_names.return_value=[]
        node.get_publishers_info_by_topic.side_effect=lambda t:[SimpleNamespace(
            node_name='motion_receiver' if t=='/imu/data' else 'livox_lidar_publisher')]
        imu=[str(FACTORY/'transfer/install/transfer/lib/transfer/jetson2motion')]
        driver=[str(FACTORY/'driver/mid360_ws/install/livox_ros_driver2/lib/livox_ros_driver2/livox_ros_driver2_node')]
        mapping_sensors(node,jobs,service.LIDAR_RUNNING,[imu,driver])
        for programs in ([imu,driver,driver],[imu,imu,driver],[driver]):
            with self.assertRaises(ValueError):
                mapping_sensors(node,jobs,service.LIDAR_RUNNING,programs)
        jobs.spawn.assert_not_called()

    def test_existing_map_saver_prevents_launch(self):
        with patch.object(Path,'glob',return_value=[SimpleNamespace(parent=Path('/proc/222'),read_bytes=lambda:b'/opt/ros/foxy/lib/nav2_map_server/map_saver_server\0')]):
            with self.assertRaises(RuntimeError):
                iso.check_conflicts()

    def test_mapping_display_only(self):
        import inspect
        import factory_console_agent as agent
        code=inspect.getsource(agent.run)
        self.assertNotIn('TransformBroadcaster',code)
        self.assertIn("target = 'map' if kind=='navigation' else frame",code)
        for topic in ('/cloud_registered','/path','/Odometry'):
            self.assertIn(topic,code)

        self.assertNotIn('/projected_map',code)
        self.assertEqual(list(flow.ACTIONS),['mapping'])
        self.assertFalse(hasattr(iso,'generate_grid'))

    def test_start_factory_script_once(self):
        import factory_console_agent as agent
        (self.root/'results').mkdir(exist_ok=True)
        jobs=Mock()
        jobs.active.return_value=False
        jobs.spawn.return_value={'pid':123}
        node=Mock()
        node.get_publishers_info_by_topic.side_effect=lambda t:[SimpleNamespace(node_name='motion_receiver')] if t=='/imu/data' else []
        imu=[str(agent.FACTORY/'transfer/install/transfer/lib/transfer/jetson2motion')]
        with patch.object(agent,'PROJECT',self.root):
            agent.mapping_sensors(node,jobs,'未发现雷达', [imu])
            jobs.active.return_value=True
            agent.mapping_sensors(node,jobs,'未发现雷达', [imu])
        jobs.spawn.assert_called_once()
        self.assertIn('./start_livox.sh',jobs.spawn.call_args.args[1][2])

    def test_sensor_continuity(self):
        from factory_console_agent import inputs_ready
        node=Mock()
        node.get_publishers_info_by_topic.side_effect=lambda t:[SimpleNamespace(
            node_name='motion_receiver',topic_type='sensor_msgs/msg/Imu') if t=='/imu/data' else
            SimpleNamespace(node_name='livox_lidar_publisher',topic_type='sensor_msgs/msg/PointCloud2')]
        samples={k:[(1,1,f),(2,1.1,f)] for k,f in [('imu','base_link'),('lidar','rslidar')]}
        self.assertTrue(inputs_ready(node,samples,1.2))
        self.assertFalse(inputs_ready(node,samples,5))
        samples['imu'][1]=(3,1.2,'livox')
        self.assertFalse(inputs_ready(node,samples,1.2))
