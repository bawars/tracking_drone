from enum import Enum, auto

class FlightState(Enum):
    STARTING = auto()
    AWAITING_OFFBOARD_ACK = auto()
    AWAITING_ARM_ACK = auto()
    OFFBOARD_ACTIVE = auto()
    AWAITING_LAND_ACK = auto()
    LANDING = auto()
    FAILED = auto()


class FlightAction(Enum):
    REQUEST_OFFBOARD = auto()
    REQUEST_ARM = auto()
    REQUEST_LAND = auto()


class AckOutcome(Enum):
    ACCEPTED = auto()
    IN_PROGRESS = auto()
    RETRYABLE_FAILURE = auto()
    TERMINAL_FAILURE = auto()


class FlightSequence:
    """ROS-independent class for a flight states; current state, branching/conditional logic"""
        
    def __init__(self,*,offboarding_duration: float = 1.1, landing_duration: float = 15, auto_land: bool = False) -> None:

        self.current_state = FlightState.STARTING

        self.offboarding_duration = offboarding_duration
        self.landing_duration = landing_duration
        self.auto_land = auto_land

        self.offboarding_elapsed = 0.0
        self.landing_elapsed = 0.0

        self.ack_elapsed = 0.0
        self.ack_timeout = 2.0
        self.retry_count = 0
        self.max_retries = 2

    def continue_stream_setpoint(self) -> bool:
        """if True --> continue streaming setpoint position"""
        return self.current_state not in (FlightState.LANDING, FlightState.FAILED)



    def on_timer_advancement(self, dt_seconds: float) -> FlightAction | None:
        """Advance branching/timer-dependent logic"""

        if self.current_state == FlightState.STARTING:
            self.offboarding_elapsed += dt_seconds

            if self.offboarding_elapsed >= self.offboarding_duration:
                self.current_state = FlightState.AWAITING_OFFBOARD_ACK
                self.ack_elapsed = 0.0
                self.retry_count = 0
                return FlightAction.REQUEST_OFFBOARD


        elif self.current_state == FlightState.OFFBOARD_ACTIVE:
            if not self.auto_land:
                return None

            self.landing_elapsed += dt_seconds

            if self.landing_elapsed >= self.landing_duration:
                self.current_state = FlightState.AWAITING_LAND_ACK
                self.ack_elapsed = 0.0
                self.retry_count = 0
                return FlightAction.REQUEST_LAND
                


        elif self.current_state in (
                                    FlightState.AWAITING_OFFBOARD_ACK,
                                    FlightState.AWAITING_ARM_ACK,
                                    FlightState.AWAITING_LAND_ACK
                                    ):

            self.ack_elapsed += dt_seconds

            if self.ack_elapsed >= self.ack_timeout:
                return self._retry_pending_action()
        return None                



    def _retry_pending_action(self) -> FlightAction | None:
        """Retry the pending command or fail after the retry limit."""

        if self.retry_count >= self.max_retries:
            self.current_state = FlightState.FAILED
            return None

        self.retry_count += 1
        self.ack_elapsed = 0.0

        if self.current_state == FlightState.AWAITING_OFFBOARD_ACK:
            return FlightAction.REQUEST_OFFBOARD

        if self.current_state == FlightState.AWAITING_ARM_ACK:
            return FlightAction.REQUEST_ARM

        if self.current_state == FlightState.AWAITING_LAND_ACK:
            return FlightAction.REQUEST_LAND

        return None


    def on_offboard_ack(self, *, outcome: AckOutcome) -> FlightAction | None:

        """handles acknowledgement of offboard-mode request"""

        if self.current_state != FlightState.AWAITING_OFFBOARD_ACK:
            return None

        if outcome == AckOutcome.ACCEPTED:
            self.current_state = FlightState.AWAITING_ARM_ACK
            self.ack_elapsed = 0.0
            self.retry_count = 0

            return FlightAction.REQUEST_ARM

        if outcome == AckOutcome.IN_PROGRESS:
            self.ack_elapsed = 0.0
            return None

        if outcome == AckOutcome.RETRYABLE_FAILURE:
            self.ack_elapsed = 0.0
            return None

        self.current_state = FlightState.FAILED
        return None



    def on_arm_ack(self, *, outcome: AckOutcome) -> FlightAction | None:
        """Handle ack of an arming request"""

        if self.current_state != FlightState.AWAITING_ARM_ACK:
            return None

        if outcome == AckOutcome.ACCEPTED:
            self.current_state = FlightState.OFFBOARD_ACTIVE
            self.ack_elapsed = 0.0
            self.retry_count = 0

            return None

        if outcome == AckOutcome.IN_PROGRESS:
            self.ack_elapsed = 0.0
            return None

        if outcome == AckOutcome.RETRYABLE_FAILURE:
            self.ack_elapsed = 0.0
            return None
        self.current_state = FlightState.FAILED
        return None


    def on_land_ack(self, *, outcome: AckOutcome) -> FlightAction | None:
        """handle acknowledgement of a landing request."""

        if self.current_state != FlightState.AWAITING_LAND_ACK:
            return None

        if outcome == AckOutcome.ACCEPTED:
            self.current_state = FlightState.LANDING
            self.ack_elapsed = 0.0
            self.retry_count = 0

            return None

        if outcome == AckOutcome.IN_PROGRESS:
            self.ack_elapsed = 0.0
            return None

        if outcome == AckOutcome.RETRYABLE_FAILURE:
            self.ack_elapsed = 0.0
            return None

        self.current_state = FlightState.FAILED
        return None