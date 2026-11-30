import json
import math
import os
from pathlib import Path
import re
import shutil
import tempfile
import uuid

from nav_msgs.msg import OccupancyGrid
from pengro_interfaces.srv import ManageOccupancyMap
import rclpy
from rclpy.node import Node
import yaml


MAP_NAME_PATTERN = re.compile(r'[A-Za-z0-9][A-Za-z0-9 _.-]{0,63}\Z')
FREE_THRESHOLD = 0.25
OCCUPIED_THRESHOLD = 0.65
FREE_PIXEL = 254
OCCUPIED_PIXEL = 0
UNKNOWN_PIXEL = 205
DEFAULT_DISPLAY_COLOR = '#203b44'
DISPLAY_COLOR_PATTERN = re.compile(r'#[0-9a-fA-F]{6}\Z')


def _validate_name(name):
    normalized = name.strip()
    if normalized in {'.', '..'} or not MAP_NAME_PATTERN.fullmatch(normalized):
        raise ValueError(
            'Map names must start with a letter or number and contain only '
            'letters, numbers, spaces, dots, underscores, or hyphens.'
        )
    return normalized


def _validate_display_color(color):
    if not color:
        return DEFAULT_DISPLAY_COLOR
    if not DISPLAY_COLOR_PATTERN.fullmatch(color):
        raise ValueError('Map display color must be a six-digit hexadecimal color.')
    return color.lower()


def _validate_time(value, field_name):
    if (
        not isinstance(value.sec, int)
        or isinstance(value.sec, bool)
        or value.sec < 0
        or not isinstance(value.nanosec, int)
        or isinstance(value.nanosec, bool)
        or not 0 <= value.nanosec < 1_000_000_000
    ):
        raise ValueError(
            f'OccupancyGrid {field_name} must contain a valid ROS timestamp.'
        )


def _validate_grid(grid):
    if not isinstance(grid.header.frame_id, str) or not grid.header.frame_id.strip():
        raise ValueError('OccupancyGrid header.frame_id must be non-empty.')
    _validate_time(grid.header.stamp, 'header.stamp')
    info = grid.info
    width = info.width
    height = info.height
    if width <= 0 or height <= 0 or width * height != len(grid.data):
        raise ValueError('OccupancyGrid dimensions do not match its cell data.')
    if not math.isfinite(info.resolution) or info.resolution <= 0:
        raise ValueError('OccupancyGrid resolution must be a positive finite number.')
    _validate_time(info.map_load_time, 'info.map_load_time')
    if any(value < -1 or value > 100 for value in grid.data):
        raise ValueError('OccupancyGrid cells must be -1 or between 0 and 100.')
    pose = info.origin
    values = (
        pose.position.x, pose.position.y, pose.position.z,
        pose.orientation.x, pose.orientation.y, pose.orientation.z,
        pose.orientation.w,
    )
    if not all(math.isfinite(value) for value in values):
        raise ValueError('OccupancyGrid origin must contain finite coordinates.')
    if math.hypot(
        math.hypot(pose.orientation.x, pose.orientation.y),
        math.hypot(pose.orientation.z, pose.orientation.w),
    ) < 1e-12:
        raise ValueError('OccupancyGrid origin orientation must be a valid quaternion.')


def _yaw_from_quaternion(orientation):
    return math.atan2(
        2 * (orientation.w * orientation.z + orientation.x * orientation.y),
        1 - 2 * (orientation.y ** 2 + orientation.z ** 2),
    )


def _serialize_grid(grid):
    info = grid.info
    pose = info.origin
    return {
        'frame_id': grid.header.frame_id,
        'stamp': {
            'sec': grid.header.stamp.sec,
            'nanosec': grid.header.stamp.nanosec,
        },
        'map_load_time': {
            'sec': info.map_load_time.sec,
            'nanosec': info.map_load_time.nanosec,
        },
        'width': info.width,
        'height': info.height,
        'resolution': info.resolution,
        'origin': {
            'position': {
                'x': pose.position.x,
                'y': pose.position.y,
                'z': pose.position.z,
            },
            'orientation': {
                'x': pose.orientation.x,
                'y': pose.orientation.y,
                'z': pose.orientation.z,
                'w': pose.orientation.w,
            },
        },
        'data': list(grid.data),
    }


def _deserialize_grid(serialized):
    grid = OccupancyGrid()
    grid.header.frame_id = serialized['frame_id']
    grid.header.stamp.sec = serialized['stamp']['sec']
    grid.header.stamp.nanosec = serialized['stamp']['nanosec']
    grid.info.map_load_time.sec = serialized['map_load_time']['sec']
    grid.info.map_load_time.nanosec = serialized['map_load_time']['nanosec']
    grid.info.width = serialized['width']
    grid.info.height = serialized['height']
    grid.info.resolution = serialized['resolution']
    position = serialized['origin']['position']
    orientation = serialized['origin']['orientation']
    grid.info.origin.position.x = position['x']
    grid.info.origin.position.y = position['y']
    grid.info.origin.position.z = position['z']
    grid.info.origin.orientation.x = orientation['x']
    grid.info.origin.orientation.y = orientation['y']
    grid.info.origin.orientation.z = orientation['z']
    grid.info.origin.orientation.w = orientation['w']
    grid.data = serialized['data']
    _validate_grid(grid)
    return grid


def _write_map_files(directory, grid):
    _validate_grid(grid)
    info = grid.info
    image_path = directory / 'map.pgm'
    with image_path.open('wb') as image:
        image.write(f'P5\n{info.width} {info.height}\n255\n'.encode('ascii'))
        for row in range(info.height - 1, -1, -1):
            pixels = bytearray()
            start = row * info.width
            for value in grid.data[start:start + info.width]:
                if value < 0:
                    pixel = UNKNOWN_PIXEL
                elif value >= OCCUPIED_THRESHOLD * 100:
                    pixel = OCCUPIED_PIXEL
                elif value <= FREE_THRESHOLD * 100:
                    pixel = FREE_PIXEL
                else:
                    pixel = UNKNOWN_PIXEL
                pixels.append(pixel)
            image.write(pixels)

    yaml_data = {
        'image': 'map.pgm',
        'mode': 'trinary',
        'resolution': float(info.resolution),
        'origin': [
            float(info.origin.position.x),
            float(info.origin.position.y),
            _yaw_from_quaternion(info.origin.orientation),
        ],
        'negate': 0,
        'occupied_thresh': OCCUPIED_THRESHOLD,
        'free_thresh': FREE_THRESHOLD,
    }
    with (directory / 'map.yaml').open('w', encoding='utf-8') as metadata:
        yaml.safe_dump(yaml_data, metadata, sort_keys=False)
    with (directory / 'grid.json').open('w', encoding='utf-8') as metadata:
        json.dump(_serialize_grid(grid), metadata, separators=(',', ':'))


class MapStorage(Node):
    def __init__(self, map_directory=None):
        super().__init__('pengro_map_storage')
        self.declare_parameter('map_directory', '~/.ros/pengro_maps')
        self.map_directory = Path(
            map_directory or self.get_parameter('map_directory').value
        ).expanduser().resolve()
        self.map_directory.mkdir(parents=True, exist_ok=True)
        self.service = self.create_service(
            ManageOccupancyMap,
            '/pengro/map_storage',
            self._handle_request,
        )
        self.get_logger().info(f'Map storage directory: {self.map_directory}')

    def _map_path(self, name):
        normalized = _validate_name(name)
        path = self.map_directory / normalized
        if path.is_symlink() or path.resolve().parent != self.map_directory:
            raise ValueError('The requested map path is not a managed map directory.')
        return path

    def _list_maps(self):
        return sorted(
            path.name
            for path in self.map_directory.iterdir()
            if path.is_dir()
            and not path.is_symlink()
            and (path / 'map.yaml').is_file()
            and (path / 'map.pgm').is_file()
            and (path / 'grid.json').is_file()
        )

    def _save_map(self, name, grid, display_color):
        target = self._map_path(name)
        temporary = Path(tempfile.mkdtemp(
            prefix=f'.{target.name}.pending-',
            dir=self.map_directory,
        ))
        backup = self.map_directory / f'.{target.name}.backup-{uuid.uuid4().hex}'
        try:
            _write_map_files(temporary, grid)
            grid_metadata = _serialize_grid(grid)
            grid_metadata['display_color'] = display_color
            with (temporary / 'grid.json').open('w', encoding='utf-8') as metadata:
                json.dump(grid_metadata, metadata, separators=(',', ':'))
            if target.exists():
                if not target.is_dir() or target.is_symlink():
                    raise ValueError('The existing map entry is not a regular map directory.')
                os.replace(target, backup)
            try:
                os.replace(temporary, target)
            except OSError:
                if backup.exists():
                    os.replace(backup, target)
                raise
            if backup.exists():
                shutil.rmtree(backup)
        finally:
            if temporary.exists():
                shutil.rmtree(temporary)
        return grid

    def _load_map(self, name):
        path = self._map_path(name)
        if not path.is_dir() or path.is_symlink():
            raise ValueError(f'Saved map "{name}" does not exist.')
        with (path / 'grid.json').open('r', encoding='utf-8') as metadata:
            grid_metadata = json.load(metadata)
        grid = _deserialize_grid(grid_metadata)
        display_color = _validate_display_color(grid_metadata.get('display_color', ''))
        return grid, display_color

    def _handle_request(self, request, response):
        try:
            operation = request.operation.strip().lower()
            if operation == 'list':
                response.map_names = self._list_maps()
                response.success = True
                response.message = f'Found {len(response.map_names)} saved map(s).'
            elif operation == 'save':
                name = _validate_name(request.name)
                display_color = _validate_display_color(request.display_color)
                _validate_grid(request.occupancy_grid)
                response.occupancy_grid = self._save_map(
                    name, request.occupancy_grid, display_color
                )
                response.map_names = self._list_maps()
                response.success = True
                response.display_color = display_color
                response.message = (
                    f'Saved map "{name}" without modifying occupancy cells; '
                    'exact cell values are stored in grid.json.'
                )
            elif operation == 'load':
                name = _validate_name(request.name)
                response.occupancy_grid, response.display_color = self._load_map(name)
                response.map_names = self._list_maps()
                response.success = True
                response.message = f'Loaded map "{name}".'
            elif operation == 'rename':
                old_name = _validate_name(request.name)
                new_name = _validate_name(request.new_name)
                old_path = self._map_path(old_name)
                new_path = self._map_path(new_name)
                if not old_path.is_dir() or old_path.is_symlink():
                    raise ValueError(f'Saved map "{old_name}" does not exist.')
                if new_path.exists() or new_path.is_symlink():
                    raise ValueError(f'A saved map named "{new_name}" already exists.')
                os.replace(old_path, new_path)
                response.map_names = self._list_maps()
                response.success = True
                response.message = f'Renamed map "{old_name}" to "{new_name}".'
            elif operation == 'delete':
                name = _validate_name(request.name)
                path = self._map_path(name)
                if not path.is_dir() or path.is_symlink():
                    raise ValueError(f'Saved map "{name}" does not exist.')
                shutil.rmtree(path)
                response.map_names = self._list_maps()
                response.success = True
                response.message = f'Deleted map "{name}".'
            else:
                raise ValueError(f'Unsupported map-storage operation "{operation}".')
        except (OSError, ValueError, KeyError, TypeError, yaml.YAMLError) as error:
            self.get_logger().error(f'Map storage operation failed: {error}')
            response.success = False
            response.message = str(error)
            response.map_names = self._list_maps()
        return response


def main(args=None):
    rclpy.init(args=args)
    node = MapStorage()
    try:
        rclpy.spin(node)
    finally:
        node.destroy_node()
        rclpy.shutdown()
