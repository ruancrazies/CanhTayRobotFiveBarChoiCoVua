"""Five-bar chess robot, simulation front end: chess play, a live view of the five-bar arm, and the ESP32 connection status.

It reuses ``desktop_app`` (GameState, FSM, engine, kinematics, board widget) and adds no vision: the human move is entered by
clicking the board, and the arm view is driven by the planned motion of the engine's move.
"""
