
from px4_adapter.flight_sequence import FlightSequence, FlightState, FlightAction, AckOutcome


fs = FlightSequence()


def test_requests_offboard_during_streaming_duration():

    
    assert fs.current_state == FlightState.STARTING

    dt = 0.9

    assert fs.on_timer_advancement(dt) is None
    assert fs.current_state == FlightState.STARTING









def test_retryable_arm_rejection_waits_before_retry():
    fs = FlightSequence()

    fs.current_state = FlightState.AWAITING_ARM_ACK
    fs.ack_elapsed = 0.5
    result = fs.on_arm_ack(outcome = AckOutcome.RETRYABLE_FAILURE)
    
    assert fs.ack_elapsed == 0.0

    assert result is None
    assert fs.current_state == FlightState.AWAITING_ARM_ACK

    result2 = fs.on_timer_advancement(fs.ack_timeout - 0.1)

    assert result2 is None
    
    result3 = fs.on_timer_advancement(0.2)

    assert result3 == FlightAction.REQUEST_ARM
    assert fs.current_state == FlightState.AWAITING_ARM_ACK
    assert fs.retry_count == 1



def test_retryable_offboarding_rejection():

    fs = FlightSequence()
    fs.current_state = FlightState.AWAITING_OFFBOARD_ACK

    fs.ack_elapsed = 0.5

    res = fs.on_offboard_ack(outcome = AckOutcome.RETRYABLE_FAILURE)

    assert res is None
    assert fs.ack_elapsed == 0.0
    assert fs.current_state == FlightState.AWAITING_OFFBOARD_ACK

    res = fs.on_timer_advancement(fs.ack_timeout - 0.1)
    assert res is None

    res = fs.on_timer_advancement(0.2)
    assert res == FlightAction.REQUEST_OFFBOARD
    assert fs.retry_count == 1



def test_retryable_landing_rejection():

    fs = FlightSequence()
    fs.current_state = FlightState.AWAITING_LAND_ACK

    fs.ack_elapsed = 0.5

    out = fs.on_land_ack(outcome = AckOutcome.RETRYABLE_FAILURE)

    assert out is None
    assert fs.ack_elapsed == 0.0
    assert fs.current_state == FlightState.AWAITING_LAND_ACK

    res = fs.on_timer_advancement(fs.ack_timeout - 0.1)
    assert res is None

    res = fs.on_timer_advancement(0.2)
    assert res == FlightAction.REQUEST_LAND
    assert fs.current_state == FlightState.AWAITING_LAND_ACK
    assert fs.retry_count == 1

