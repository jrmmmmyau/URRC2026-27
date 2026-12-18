"""Check the rendered board, localization convention and robot TF mount offline."""

from pathlib import Path
import math
import xml.etree.ElementTree as ET

import cv2
import numpy as np
import xacro
import yaml


ROOT = Path(__file__).resolve().parents[1]


def rotation(roll, pitch, yaw):
    cx, sx = math.cos(roll), math.sin(roll)
    cy, sy = math.cos(pitch), math.sin(pitch)
    cz, sz = math.cos(yaw), math.sin(yaw)
    return np.array([
        [cz * cy, cz * sy * sx - sz * cx, cz * sy * cx + sz * sx],
        [sz * cy, sz * sy * sx + cz * cx, sz * sy * cx - cz * sx],
        [-sy, cy * sx, cy * cx],
    ])


def transform(r, t):
    result = np.eye(4)
    result[:3, :3], result[:3, 3] = r, t
    return result


def render_board(board, world_camera):
    """Project the SDF's actual cell geometry into a pinhole camera image."""
    width, height = 1280, 720
    focal = width / (2 * math.tan(1.21 / 2))
    calibration = np.array([[focal, 0, width / 2], [0, focal, height / 2], [0, 0, 1]])
    camera_optical = transform(rotation(-math.pi / 2, 0, -math.pi / 2), [0, 0, 0])
    optical_world = np.linalg.inv(world_camera @ camera_optical)
    board_center = np.array(list(map(float, board.findtext('pose').split()[:3])))
    # Subpixel coverage approximates rasterization without rounding each cell
    # independently to a whole sensor pixel (which distorts the square).
    scale = 8
    image = np.full((height * scale, width * scale), 190, np.uint8)
    for visual in board.findall('link/visual'):
        center = board_center + np.array(list(map(float, visual.findtext('pose').split()[:3])))
        size = np.array(list(map(float, visual.findtext('geometry/box/size').split())))
        # The board faces -X. Image-left = +Y and image-up = +Z.
        points = np.array([
            center + [-size[0] / 2, size[1] / 2, size[2] / 2],
            center + [-size[0] / 2, -size[1] / 2, size[2] / 2],
            center + [-size[0] / 2, -size[1] / 2, -size[2] / 2],
            center + [-size[0] / 2, size[1] / 2, -size[2] / 2],
        ])
        points = (optical_world @ np.c_[points, np.ones(4)].T).T[:, :3]
        pixels = (calibration @ points.T).T
        pixels = np.rint(scale * pixels[:, :2] / pixels[:, 2:]).astype(np.int32)
        color = 0 if visual.attrib['name'].startswith('black_') else 255
        cv2.fillConvexPoly(image, pixels, color)
    return cv2.resize(image, (width, height), interpolation=cv2.INTER_AREA), calibration, camera_optical


def test_board_pose_recovers_camera_and_robot_root():
    world = ET.parse(ROOT / 'worlds/apriltag_mapping.sdf').getroot()
    board = world.find('.//model[@name="tag_0_board"]')
    config = yaml.safe_load((ROOT / 'config/localization_gazebo.yaml').read_text())
    params = config['tag_localizer']['ros__parameters']
    assert params['tag_ids'] == [0]
    world_tag = transform(rotation(*(params[name][0] for name in
                                    ['tag_roll', 'tag_pitch', 'tag_yaw'])),
                          [params[name][0] for name in ['tag_x', 'tag_y', 'tag_z']])
    # Camera mount is base->chassis (0,0,.31), holder (.36,0,.45), camera (.03,0,.04).
    base_camera = transform(np.eye(3), [.39, 0, .80])
    detector = cv2.aruco.getPredefinedDictionary(cv2.aruco.DICT_APRILTAG_36h11)
    detector_config = yaml.safe_load((ROOT / 'config/apriltag_gazebo.yaml').read_text())
    s = detector_config['apriltag']['ros__parameters']['tag']['sizes'][0]
    black_cells = board.findall('link/visual')[1:]
    cell_width = float(black_cells[0].findtext('geometry/box/size').split()[1])
    assert abs(s - 8 * cell_width) < 1e-9
    # Same PnP order as apriltag_ros: bottom-left, bottom-right, top-right, top-left.
    corners_3d = np.array([[-s/2, -s/2, 0], [s/2, -s/2, 0],
                           [s/2, s/2, 0], [-s/2, s/2, 0]])
    for x, y, yaw in [(0., 0., 0.), (.1, .25, .08), (-.2, -.2, -.05)]:
        world_base = transform(rotation(0, 0, yaw), [x, y, .04])
        world_camera = world_base @ base_camera
        image, calibration, camera_optical = render_board(board, world_camera)
        parameters = (cv2.aruco.DetectorParameters() if hasattr(cv2.aruco, 'DetectorParameters')
                      else cv2.aruco.DetectorParameters_create())
        parameters.cornerRefinementMethod = cv2.aruco.CORNER_REFINE_APRILTAG
        if hasattr(cv2.aruco, 'ArucoDetector'):
            corners, ids, _ = cv2.aruco.ArucoDetector(detector, parameters).detectMarkers(image)
        else:
            corners, ids, _ = cv2.aruco.detectMarkers(image, detector, parameters=parameters)
        assert ids is not None and 0 in ids, 'Simulated tag board must decode as ID 0'
        index = list(ids.flatten()).index(0)
        # OpenCV's AprilTag dictionary starts at the printed bottom-right for
        # this official pattern; reorder to the apriltag_ros native convention.
        image_corners = corners[index][0][[1, 0, 3, 2]].astype(np.float64)
        ok, rvec, tvec = cv2.solvePnP(corners_3d, image_corners, calibration, None)
        assert ok
        optical_tag = transform(cv2.Rodrigues(rvec)[0], tvec.flatten())
        camera_tag = camera_optical @ optical_tag
        estimated_camera = world_tag @ np.linalg.inv(camera_tag)
        estimated_base = estimated_camera @ np.linalg.inv(base_camera)
        # Allow pixel/corner quantization in the synthetic rendered image.
        assert np.linalg.norm(estimated_camera[:3, 3] - world_camera[:3, 3]) < .18
        assert np.linalg.norm(estimated_base[:3, 3] - world_base[:3, 3]) < .18
        assert estimated_camera[2, 2] > .95, 'Camera up must remain world/map +Z'


def test_robot_defaults_and_simulation_camera_tf():
    path = ROOT.parent / 'description/urdf/basic_robot.urdf'
    default = ET.fromstring(xacro.process_file(str(path)).toxml())
    sim = ET.fromstring(xacro.process_file(str(path), mappings={
        'camera_width': '1280', 'camera_height': '720', 'camera_noise': '0.0',
        'camera_world_sensor_system': 'true',
    }).toxml())
    assert default.findtext('.//sensor/camera/image/width') == '640'
    assert sim.findtext('.//sensor/camera/image/width') == '1280'
    assert sim.findtext('.//sensor[@type="rgbd_camera"]/gz_frame_id') == 'camera_optical_link'
    assert not sim.findall('.//plugin[@name="gz::sim::systems::Sensors"]')
    parents = {joint.find('child').attrib['link']: joint for joint in sim.findall('joint')}
    mount = np.eye(4)
    child = 'camera_link'
    while child != 'base_link':
        joint = parents[child]
        assert joint.attrib['type'] == 'fixed'
        origin = joint.find('origin')
        t = list(map(float, origin.attrib.get('xyz', '0 0 0').split()))
        rpy = list(map(float, origin.attrib.get('rpy', '0 0 0').split()))
        mount = transform(rotation(*rpy), t) @ mount
        child = joint.find('parent').attrib['link']
    assert np.allclose(mount[:3, 3], [.39, 0, .80])
    assert np.allclose(mount[:3, :3], np.eye(3))


def test_bridge_has_all_mapping_inputs_and_no_ground_truth_tf():
    bridges = yaml.safe_load((ROOT / 'config/gazebo_bridge.yaml').read_text())
    topics = {entry['ros_topic_name']: entry for entry in bridges}
    for name in ['/clock', '/joint_states', '/camera/camera/color/image_raw',
                 '/camera/camera/color/camera_info', '/camera/camera/depth/image_rect_raw',
                 '/camera/camera/depth/camera_info']:
        assert topics[name]['direction'] == 'GZ_TO_ROS'
    assert '/tf' not in topics and '/tag_pose' not in topics
    assert len(topics) == len(bridges)
