"""Scene recognition on the dog on its own: the live spotter and (optionally) the mock AI servers.

  ros2 launch lite3_obstacle_crossing scene.launch.py                      # spotter + mock servers
  ros2 launch lite3_obstacle_crossing scene.launch.py mock_ai:=false       # spotter only
  ros2 launch lite3_obstacle_crossing scene.launch.py room_model:=clip debug_image:=true

Runs beside whatever else is up (lab base layer, robot.launch.py). Watch:
  ros2 topic echo /objectives/seen       what the mission would walk to
  ros2 topic echo /scene/events          new sightings
  the spotter's "CPU ..." line every 10 s
robot.launch.py scene:=true starts the same nodes together with the mission. See
docs/SCENE_ON_DOG.md.
"""

from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, OpaqueFunction
from launch_ros.actions import Node


def nodes(context):
    from launch.substitutions import LaunchConfiguration
    lc = lambda n: LaunchConfiguration(n).perform(context).strip()  # noqa: E731
    out = []
    if lc('spotter').lower() == 'true' and lc('scene_node') == 'agnes':
        # Agnes's scene node (scene_agnes.py = her scene_new5): the ONE colour camera subscriber,
        # ranges from /scan, judges views with the VLM and reports M01-M05 itself
        mock = lc('mock_ai').lower() == 'true'
        env = {'SCENE_GROUP_ID': lc('group_id'), 'SCENE_IMAGE_TOPIC': lc('image_topic'),
               'SCENE_CINFO_TOPIC': lc('camera_info_topic'),
               'SCENE_SIM_TIME': '1' if lc('use_sim_time').lower() == 'true' else '0',
               'SCENE_NICE': '10', 'PYTHONUNBUFFERED': '1', 'OMP_NUM_THREADS': '1'}
        if mock:
            env.update(SCENE_VLM_URL='http://127.0.0.1:8000',
                       SCENE_REPORT_URL='http://127.0.0.1:8001/task_report')
        if lc('scene_log_dir'):
            env.update(SCENE_REPORT_LOG=lc('scene_log_dir') + '/scene_reports.jsonl',
                       SCENE_HISTORY_LOG=lc('scene_log_dir') + '/scene_history.jsonl')
        if lc('dry_run_reports').lower() == 'true':
            env['SCENE_DRY_RUN'] = '1'
        out.append(Node(package='lite3_obstacle_crossing', executable='scene_agnes',
                        output='screen', additional_env=env))
    elif lc('spotter').lower() == 'true':
        out.append(Node(
            package='lite3_obstacle_crossing', executable='scene_spotter', output='screen',
            prefix=['nice -n 10'],         # the camera never starves SLAM / Nav2
            additional_env={'OMP_NUM_THREADS': lc('torch_threads')},
            parameters=[{
                'image_topic': lc('image_topic'),
                'camera_info_topic': lc('camera_info_topic'),
                'depth_topic': lc('depth_topic'),
                'depth_info_topic': lc('depth_info_topic'),
                'people_model': lc('people_model'),
                'room_model': lc('room_model'),
                'torch_threads': int(lc('torch_threads')),
                'debug_image': lc('debug_image').lower() == 'true',
            }]))
    if lc('mock_ai').lower() == 'true':
        out.append(Node(package='lite3_obstacle_crossing', executable='mock_ai_server',
                        output='screen', arguments=lc('mock_args').split()))
    return out


def generate_launch_description():
    A = DeclareLaunchArgument
    return LaunchDescription([
        A('spotter', default_value='true'),
        A('scene_node', default_value='agnes',
          description="'agnes' = Agnes's scene node (reports itself); 'spotter' = the old scene_spotter"),
        A('group_id', default_value='group14_a141', description='VLM gateway + scoring server id'),
        A('use_sim_time', default_value='false'),
        A('scene_log_dir', default_value='', description="'' = ~/scene_reports.jsonl etc."),
        A('dry_run_reports', default_value='false', description='true = never POST task reports'),
        A('mock_ai', default_value='true', description='start the mock VLM + task report servers'),
        A('mock_args', default_value='', description='e.g. "--delay 4 --curtain-no 0.1"'),
        A('image_topic', default_value='/camera/color/image_raw/compressed'),
        A('camera_info_topic', default_value='/camera/color/camera_info'),
        A('depth_topic', default_value='/camera/depth/image_raw'),
        A('depth_info_topic', default_value='/camera/depth/camera_info'),
        A('people_model', default_value='yolov8n.pt', description="'' = no survivor spotting"),
        A('room_model', default_value='off', description="'clip' = CLIP room guess (heavier)"),
        A('torch_threads', default_value='2'),
        A('debug_image', default_value='false'),
        OpaqueFunction(function=nodes),
    ])
