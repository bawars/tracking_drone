
from px4_adapter.flight_sequence import FlightSequence, FlightState


fs = FlightSequence()


def test_requests_offboard_during_streaming_duration():

    
    assert fs.current_state == FlightState.STARTING

    dt = 0.9

    assert fs.on_timer_advancement(dt) is None
    assert fs.current_state == FlightState.STARTING








