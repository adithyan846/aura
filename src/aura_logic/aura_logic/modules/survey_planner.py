class SurveyPlanner:
    def __init__(self, logger):
        self.logger = logger
        self.logger.info("Survey Planner module initialized.")
        self.waypoints = [
            (47.3977, 8.5456),  # Example fixed GPS waypoints
            (47.3978, 8.5457),
            (47.3977, 8.5458)
        ]
        self.current_waypoint_index = 0

    def get_next_waypoint(self, current_telemetry):
        """
        Stub function: Just returns a hard-coded waypoint for now.
        """
        # TODO: Implement real survey logic (linear, grid, etc.)
        # TODO: Add logic to check if we reached the waypoint
        
        # For testing, just return the next waypoint in the list
        waypoint = self.waypoints[self.current_waypoint_index]
        return waypoint # Return a simple tuple for now
