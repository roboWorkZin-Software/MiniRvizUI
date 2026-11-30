import json
import math

from nav_msgs.msg import OccupancyGrid
from pengro_interfaces.srv import ManageOccupancyMap
from pengro_map_storage.map_storage import MapStorage
import rclpy
import yaml


def occupancy_grid_fixture(data=None):
    grid = OccupancyGrid()
    grid.header.frame_id = 'map'
    grid.header.stamp.sec = 12
    grid.header.stamp.nanosec = 345
    grid.info.map_load_time.sec = 8
    grid.info.map_load_time.nanosec = 910
    grid.info.width = 2
    grid.info.height = 2
    grid.info.resolution = 0.05
    grid.info.origin.position.x = -1.25
    grid.info.origin.position.y = 2.5
    grid.info.origin.position.z = 0.1
    grid.info.origin.orientation.z = math.sin(math.pi / 8)
    grid.info.origin.orientation.w = math.cos(math.pi / 8)
    grid.data = data or [0, 100, -1, 50]
    return grid


def call_service(node, operation, name='', new_name='', grid=None, display_color=''):
    request = ManageOccupancyMap.Request()
    request.operation = operation
    request.name = name
    request.new_name = new_name
    request.display_color = display_color
    if grid is not None:
        request.occupancy_grid = grid
    return node._handle_request(request, ManageOccupancyMap.Response())


def test_saves_ros_map_files_and_round_trips_exact_grid_metadata(tmp_path):
    if not rclpy.ok():
        rclpy.init()
    node = MapStorage(str(tmp_path))
    try:
        saved = call_service(
            node, 'save', 'Lounge 1',
            grid=occupancy_grid_fixture(),
            display_color='#e54635',
        )

        assert saved.success
        assert saved.map_names == ['Lounge 1']
        assert saved.display_color == '#e54635'
        map_dir = tmp_path / 'Lounge 1'
        metadata = yaml.safe_load((map_dir / 'map.yaml').read_text())
        assert metadata['image'] == 'map.pgm'
        assert metadata['mode'] == 'trinary'
        assert metadata['resolution'] == 0.05
        assert metadata['origin'][:2] == [-1.25, 2.5]
        assert math.isclose(metadata['origin'][2], math.pi / 4)
        assert (map_dir / 'map.pgm').read_bytes().endswith(bytes([205, 205, 254, 0]))

        grid_metadata = json.loads((map_dir / 'grid.json').read_text())
        assert grid_metadata['display_color'] == '#e54635'
        loaded = call_service(node, 'load', 'Lounge 1')
        assert loaded.success
        assert loaded.display_color == '#e54635'
        assert loaded.occupancy_grid.header.frame_id == 'map'
        assert loaded.occupancy_grid.header.stamp.sec == 12
        assert loaded.occupancy_grid.header.stamp.nanosec == 345
        assert loaded.occupancy_grid.info.map_load_time.sec == 8
        assert loaded.occupancy_grid.info.map_load_time.nanosec == 910
        assert loaded.occupancy_grid.info.width == 2
        assert loaded.occupancy_grid.info.height == 2
        assert loaded.occupancy_grid.info.resolution == 0.05
        assert loaded.occupancy_grid.info.origin.position.z == 0.1
        loaded_z = loaded.occupancy_grid.info.origin.orientation.z
        expected_z = occupancy_grid_fixture().info.origin.orientation.z
        assert loaded_z == expected_z
        assert list(loaded.occupancy_grid.data) == [0, 100, -1, 50]
    finally:
        node.destroy_node()


def test_save_preserves_occupancy_cells_and_round_trips_grid_json(tmp_path):
    if not rclpy.ok():
        rclpy.init()
    node = MapStorage(str(tmp_path))
    try:
        width = 13
        height = 13
        data = [-1] * (width * height)
        for y in range(4, 9):
            for x in range(4, 9):
                data[y * width + x] = 0
            data[y * width + 3] = 100
        data[4 * width + 2] = 100
        data[6 * width + 6] = 100
        data[1 * width + 1] = 100
        data[9 * width + 1] = 100
        data[11 * width + 1] = 50
        data[10 * width + 10] = 100
        data[11 * width + 10] = 100
        grid = occupancy_grid_fixture(data)
        grid.info.width = width
        grid.info.height = height
        original_data = list(grid.data)

        saved = call_service(
            node, 'save', 'Preserved', grid=grid, display_color='#e54635'
        )

        assert saved.success
        assert list(grid.data) == original_data
        assert list(saved.occupancy_grid.data) == original_data
        assert saved.occupancy_grid.info.width == width
        assert saved.occupancy_grid.info.height == height
        assert saved.occupancy_grid.info.resolution == grid.info.resolution
        assert saved.occupancy_grid.info.origin == grid.info.origin

        metadata = json.loads(
            (tmp_path / 'Preserved' / 'grid.json').read_text()
        )
        assert metadata['data'] == original_data
        yaml_data = yaml.safe_load(
            (tmp_path / 'Preserved' / 'map.yaml').read_text()
        )
        assert yaml_data['resolution'] == grid.info.resolution
        assert yaml_data['origin'][:2] == [-1.25, 2.5]
        pgm_pixels = (
            (tmp_path / 'Preserved' / 'map.pgm').read_bytes().split(b'\n', 3)[3]
        )
        pgm_row_for_y1 = (height - 1 - 1) * width
        pgm_row_for_y6 = (height - 1 - 6) * width
        assert pgm_pixels[pgm_row_for_y1 + 1] == 0
        assert pgm_pixels[pgm_row_for_y6 + 6] == 0
        assert pgm_pixels[0] == 205
        loaded = call_service(node, 'load', 'Preserved')
        assert loaded.success
        assert list(loaded.occupancy_grid.data) == original_data
        assert loaded.occupancy_grid.info.width == width
        assert loaded.occupancy_grid.info.height == height
        assert loaded.occupancy_grid.info.resolution == grid.info.resolution
        assert loaded.occupancy_grid.info.origin == grid.info.origin
    finally:
        node.destroy_node()


def test_loads_legacy_saved_map_without_color_metadata(tmp_path):
    if not rclpy.ok():
        rclpy.init()
    node = MapStorage(str(tmp_path))
    try:
        assert call_service(
            node, 'save', 'Legacy', grid=occupancy_grid_fixture()
        ).success
        metadata_path = tmp_path / 'Legacy' / 'grid.json'
        grid_metadata = json.loads(metadata_path.read_text())
        grid_metadata.pop('display_color')
        metadata_path.write_text(json.dumps(grid_metadata))

        loaded = call_service(node, 'load', 'Legacy')

        assert loaded.success
        assert loaded.display_color == '#203b44'
        assert list(loaded.occupancy_grid.data) == [0, 100, -1, 50]
    finally:
        node.destroy_node()


def test_invalid_display_color_does_not_replace_saved_map(tmp_path):
    if not rclpy.ok():
        rclpy.init()
    node = MapStorage(str(tmp_path))
    try:
        assert call_service(
            node, 'save', 'Safe Color',
            grid=occupancy_grid_fixture(),
            display_color='#e54635',
        ).success
        failed = call_service(
            node,
            'save',
            'Safe Color',
            grid=occupancy_grid_fixture([100, 100, -1, 0]),
            display_color='red',
        )
        assert not failed.success

        loaded = call_service(node, 'load', 'Safe Color')

        assert loaded.success
        assert loaded.display_color == '#e54635'
        assert list(loaded.occupancy_grid.data) == [0, 100, -1, 50]
    finally:
        node.destroy_node()


def test_map_management_renames_and_deletes_saved_maps(tmp_path):
    if not rclpy.ok():
        rclpy.init()
    node = MapStorage(str(tmp_path))
    try:
        assert call_service(
            node, 'save', 'Original', grid=occupancy_grid_fixture()
        ).success
        renamed = call_service(node, 'rename', 'Original', 'Renamed')
        assert renamed.success
        assert renamed.map_names == ['Renamed']

        deleted = call_service(node, 'delete', 'Renamed')
        assert deleted.success
        assert deleted.map_names == []
        assert not (tmp_path / 'Renamed').exists()
    finally:
        node.destroy_node()


def test_failed_save_does_not_replace_the_existing_map(tmp_path):
    if not rclpy.ok():
        rclpy.init()
    node = MapStorage(str(tmp_path))
    try:
        assert call_service(
            node, 'save', 'Safe', grid=occupancy_grid_fixture()
        ).success
        failed = call_service(
            node,
            'save',
            'Safe',
            grid=occupancy_grid_fixture([101, 100, -1, 0]),
        )
        assert not failed.success
        assert 'cells must be -1 or between 0 and 100' in failed.message

        loaded = call_service(node, 'load', 'Safe')
        assert loaded.success
        assert list(loaded.occupancy_grid.data) == [0, 100, -1, 50]
    finally:
        node.destroy_node()


def test_map_names_cannot_escape_the_configured_storage_directory(tmp_path):
    if not rclpy.ok():
        rclpy.init()
    node = MapStorage(str(tmp_path))
    try:
        response = call_service(
            node, 'save', '../outside', grid=occupancy_grid_fixture()
        )
        assert not response.success
        assert not (tmp_path.parent / 'outside').exists()
    finally:
        node.destroy_node()


def test_rejects_invalid_dimensions_and_data_length_with_clear_errors(tmp_path):
    if not rclpy.ok():
        rclpy.init()
    node = MapStorage(str(tmp_path))
    try:
        invalid_dimensions = occupancy_grid_fixture()
        invalid_dimensions.info.width = 3
        dimensions_response = call_service(
            node, 'save', 'Invalid dimensions', grid=invalid_dimensions
        )
        assert not dimensions_response.success
        assert 'dimensions do not match' in dimensions_response.message

        invalid_length = occupancy_grid_fixture([0, 100, -1])
        length_response = call_service(
            node, 'save', 'Invalid length', grid=invalid_length
        )
        assert not length_response.success
        assert 'dimensions do not match' in length_response.message
    finally:
        node.destroy_node()


def test_rejects_invalid_occupancy_grid_frame_and_timestamps(tmp_path):
    if not rclpy.ok():
        rclpy.init()
    node = MapStorage(str(tmp_path))
    try:
        invalid_frame = occupancy_grid_fixture()
        invalid_frame.header.frame_id = ''
        frame_response = call_service(
            node, 'save', 'Invalid frame', grid=invalid_frame
        )
        assert not frame_response.success
        assert 'header.frame_id must be non-empty' in frame_response.message

        invalid_stamp = occupancy_grid_fixture()
        invalid_stamp.header.stamp.nanosec = 1_000_000_000
        stamp_response = call_service(
            node, 'save', 'Invalid stamp', grid=invalid_stamp
        )
        assert not stamp_response.success
        assert 'header.stamp must contain a valid ROS timestamp' in stamp_response.message
    finally:
        node.destroy_node()


def test_missing_map_load_reports_a_service_failure(tmp_path):
    if not rclpy.ok():
        rclpy.init()
    node = MapStorage(str(tmp_path))
    try:
        response = call_service(node, 'load', 'Not saved')

        assert not response.success
        assert 'does not exist' in response.message
    finally:
        node.destroy_node()
