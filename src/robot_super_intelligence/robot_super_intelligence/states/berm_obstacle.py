"""Request an explicit berm keepout state without selecting a motion source."""

from rclpy.logging import get_logger
from std_srvs.srv import SetBool

from .state import State
from ..outcomes import Outcome


class _SetBermObstacle(State):
    def __init__(self, client):
        if client is None:
            raise ValueError('A SetBermObstacle client is required')
        self.client = client
        self.pending = None

    def start(self, dispatch, on_complete):
        logger = get_logger(type(self).__name__)
        if not self.client.service_is_ready():
            logger.error('SetBermObstacle service is unavailable')
            on_complete(Outcome.FAILED)
            return
        try:
            self.pending = self.client.call_async(SetBool.Request(data=self.enabled))
        except Exception as error:
            logger.error(f'Cannot send SetBermObstacle request: {error}')
            on_complete(Outcome.FAILED)
            return

        def completed(future):
            if future is not self.pending:
                return
            self.pending = None
            if future.cancelled():
                on_complete(Outcome.FAILED)
                return
            try:
                response = future.result()
            except Exception as error:
                logger.error(f'SetBermObstacle request failed: {error}')
                on_complete(Outcome.FAILED)
                return
            if not response.success:
                logger.error(f'SetBermObstacle rejected request: {response.message}')
            on_complete(self.success_outcome if response.success else Outcome.FAILED)

        self.pending.add_done_callback(completed)

    def cancel(self):
        # Cancel the local wait. A request already sent may still reach the server.
        pending, self.pending = self.pending, None
        if pending is not None:
            pending.cancel()


class EnableBermObstacle(_SetBermObstacle):
    enabled = True
    success_outcome = Outcome.BERM_OBSTACLE_ENABLED
    outcomes = frozenset({success_outcome, Outcome.FAILED})


class DisableBermObstacle(_SetBermObstacle):
    enabled = False
    success_outcome = Outcome.BERM_OBSTACLE_DISABLED
    outcomes = frozenset({success_outcome, Outcome.FAILED})
