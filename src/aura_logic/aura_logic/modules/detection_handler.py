class DetectionHandler:
    def __init__(self, logger):
        self.logger = logger
        self.logger.info("Detection Handler module initialized.")

    def has_new_target(self, new_detections):
        """
        Stub function: Just checks if the detection list is not empty.
        """
        # TODO: Add real tracking logic (e.g., matching IDs)
        return len(new_detections) > 0

    def process_target(self, detections, telemetry):
        """
        Stub function: Just grabs the first detection.
        """
        # TODO: Implement GPS fusion logic
        
        # For testing, just create a fake target
        class FakeTarget:
            gps_location = (47.0, 8.0) # Fake GPS
            id = 0
            
        return FakeTarget()
