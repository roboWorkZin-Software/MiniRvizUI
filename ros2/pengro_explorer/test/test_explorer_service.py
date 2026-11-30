import pytest
import rclpy

from pengro_explorer.explorer import FrontierExplorer
from pengro_interfaces.srv import ManageExploration


@pytest.fixture(scope='module', autouse=True)
def ros_context():
    if not rclpy.ok():
        rclpy.init()
    yield
    if rclpy.ok():
        rclpy.shutdown()


@pytest.fixture
def explorer():
    node = FrontierExplorer()
    try:
        yield node
    finally:
        node.destroy_node()


def command(node, operation):
    request = ManageExploration.Request()
    request.operation = operation
    return node._manage(request, ManageExploration.Response())


def test_start_reports_missing_nav2_instead_of_claiming_exploration(explorer):
    response = command(explorer, 'start')

    assert not response.success
    assert response.state == 'error'
    assert 'Nav2 NavigateToPose' in response.message


def test_readiness_check_does_not_change_exploration_state(explorer):
    explorer.navigation_available = False
    response = command(explorer, 'check')

    assert not response.success
    assert 'Nav2 is not installed' in response.message
    assert response.state == 'stopped'
    assert explorer.state == 'stopped'


def test_pause_and_resume_require_their_actual_exploration_states(explorer):
    pause_stopped = command(explorer, 'pause')
    resume_stopped = command(explorer, 'resume')

    assert not pause_stopped.success
    assert pause_stopped.state == 'stopped'
    assert not resume_stopped.success
    assert resume_stopped.state == 'stopped'

    explorer.state = 'paused'
    resume_paused_without_nav2 = command(explorer, 'resume')
    assert not resume_paused_without_nav2.success
    assert resume_paused_without_nav2.state == 'paused'


def test_stop_and_finish_preserve_distinct_terminal_states(explorer):
    stopped = command(explorer, 'stop')
    assert stopped.success
    assert stopped.state == 'stopped'

    finished = command(explorer, 'finish')
    assert finished.success
    assert finished.state == 'completed'
