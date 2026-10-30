from dataclasses import dataclass
from enum import Enum, auto
from px4_adapter.domain.validation import require_non_negative, require_positive




class FlightState(Enum):
    AWAITING_PREFLIGHT = auto()
    STARTING = auto()
    AWAITING_OFFBOARD_ACK = auto()
    AWAITING_ARM_ACK = auto()
    OFFBOARD_ACTIVE = auto()
    HOVERING = auto()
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



# Longest time step one timer tick may count (3 normal ticks).
MAX_TICK_DT_S = 0.3



@dataclass(frozen=True)
class FlightSequenceConfig:
    """Timing settings for the flight sequence. All times in seconds."""

    stream_before_offboard_s: float = 1.1   # send setpoints this long before asking PX4 for offboard
    hover_settle_s: float = 1.0             # stay at the takeoff setpoint this long to count as hovering
    hover_before_auto_land_s: float = 15.0  # hover this long before landing (only if auto_land)
    ack_timeout_s: float = 2.0              # wait this long for PX4's answer before retrying
    max_retries: int = 2                    # retries per request before giving up (FAILED)
    auto_land: bool = False


    def __post_init__(self) -> None:
        require_positive("stream_before_offboard_s", self.stream_before_offboard_s)
        require_non_negative("hover_settle_s", self.hover_settle_s)
        require_non_negative("hover_before_auto_land_s", self.hover_before_auto_land_s)
        require_positive("ack_timeout_s", self.ack_timeout_s)
        require_non_negative("max_retries", self.max_retries)


@dataclass(frozen=True)
class _AwaitingStep:

    request: FlightAction   # what we ask PX4 for
    on_accept: FlightState  # what follows after PX4 accepts request
    follow_up: FlightAction | None  # follow up, if anything


_AWAITING_STEPS = {
    FlightState.AWAITING_OFFBOARD_ACK: _AwaitingStep(
        request=FlightAction.REQUEST_OFFBOARD,
        on_accept=FlightState.AWAITING_ARM_ACK,
        follow_up=FlightAction.REQUEST_ARM,
    ),

    FlightState.AWAITING_ARM_ACK: _AwaitingStep(
        request=FlightAction.REQUEST_ARM,
        on_accept=FlightState.OFFBOARD_ACTIVE,
        follow_up=None,
    ),

    FlightState.AWAITING_LAND_ACK: _AwaitingStep(
        request=FlightAction.REQUEST_LAND,
        on_accept=FlightState.LANDING,
        follow_up=None,
    ),
}


class FlightSequence:
    """ROS-independent class for flight states and branching logic."""

    def __init__(
        self,
        *,
        config: FlightSequenceConfig = FlightSequenceConfig()
    ) -> None:

        self.current_state = FlightState.AWAITING_PREFLIGHT
        self.config = config

        # counters
        self.offboarding_elapsed = 0.0
        self.hover_settle_elapsed = 0.0
        self.landing_elapsed = 0.0

        self.ack_elapsed = 0.0
        self.retry_count = 0


    def _enter(self, state: FlightState) -> None:
        """Move to a new state with a fresh ack timer and retry count"""
        self.current_state = state
        self.ack_elapsed = 0.0
        self.retry_count = 0

    
    @property
    def awaited_action(self) -> FlightAction | None:
        """The request we are waiting for PX4 to anser (or None if not waiting)"""
        
        step = _AWAITING_STEPS.get(self.current_state)
        return step.request if step else None



    def on_ack(self, outcome: AckOutcome) -> FlightAction | None:
        """Handle PX4's answer to whichever request we're currently waiting on."""
        
        step = _AWAITING_STEPS.get(self.current_state)
        
        if step is None:
            return None                       # not waiting for anything: ignore

        if outcome == AckOutcome.ACCEPTED:
            self._enter(step.on_accept)
            return step.follow_up

        if outcome in (AckOutcome.IN_PROGRESS, AckOutcome.RETRYABLE_FAILURE):
            self.ack_elapsed = 0.0            # keep waiting; the timer handles retries
            return None

        self.current_state = FlightState.FAILED
        return None



    def continue_stream_setpoint(self) -> bool:
        """Return True while position setpoints should continue streaming.

        Streaming stops in LANDING (PX4's land mode is in control) and in FAILED.
        Stopping in FAILED is deliberate: PX4 notices the stream is gone within
        ~0.5 s and runs its own offboard-loss failsafe (set by a PX4 parameter).
        """
        return self.current_state not in (
            FlightState.AWAITING_PREFLIGHT,
            FlightState.LANDING,
            FlightState.FAILED,
        )


    def accepts_commands(self) -> bool:
        """True once takeoff has settled: the drone is ready to take commands"""
        return self.current_state == FlightState.HOVERING
        

    def on_timer_advancement(
        self,
        *,
        dt_seconds: float,
        preflight_ok: bool,
        at_setpoint: bool,
    ) -> FlightAction | None:
        """Advance timer-dependent flight logic."""

        dt_seconds = min(max(dt_seconds, 0.0), MAX_TICK_DT_S)   # bounded in both directions

        if self.current_state == FlightState.AWAITING_PREFLIGHT:
            if preflight_ok:
                self.offboarding_elapsed = 0.0          # warm-up always starts from zero
                self._enter(FlightState.STARTING)

        elif self.current_state == FlightState.STARTING:
            if not preflight_ok:
                self._enter(FlightState.AWAITING_PREFLIGHT)
                return None

            self.offboarding_elapsed += dt_seconds


            if self.offboarding_elapsed >= self.config.stream_before_offboard_s:
                self._enter(FlightState.AWAITING_OFFBOARD_ACK)
                return FlightAction.REQUEST_OFFBOARD


        elif self.current_state == FlightState.OFFBOARD_ACTIVE:
            if at_setpoint:
                self.hover_settle_elapsed += dt_seconds
            else:
                self.hover_settle_elapsed = 0.0

            if self.hover_settle_elapsed >= self.config.hover_settle_s:
                self.current_state = FlightState.HOVERING
                return self._landing_helper(dt_seconds)

        elif self.current_state == FlightState.HOVERING:
            return self._landing_helper(dt_seconds)

        elif self.current_state in (
            FlightState.AWAITING_OFFBOARD_ACK,
            FlightState.AWAITING_ARM_ACK,
            FlightState.AWAITING_LAND_ACK,
        ):
            self.ack_elapsed += dt_seconds

            if self.ack_elapsed >= self.config.ack_timeout_s:
                return self._retry_pending_action()

        return None

    def _landing_helper(self, dt_seconds: float) -> FlightAction | None:
        """Advance auto-land timing and request landing when due."""

        if not self.config.auto_land:
            return None

        self.landing_elapsed += dt_seconds

        if self.landing_elapsed >= self.config.hover_before_auto_land_s:
            self._enter(FlightState.AWAITING_LAND_ACK)
            return FlightAction.REQUEST_LAND

        return None

    def _retry_pending_action(self) -> FlightAction | None:
        """Retry the pending command or fail after the retry limit."""

        if self.retry_count >= self.config.max_retries:
            self.current_state = FlightState.FAILED
            return None

        self.retry_count += 1
        self.ack_elapsed = 0.0

        return self.awaited_action


    def request_land(self):

        if self.current_state == FlightState.HOVERING:
            self._enter(state = FlightState.AWAITING_LAND_ACK)
            return FlightAction.REQUEST_LAND

        return None