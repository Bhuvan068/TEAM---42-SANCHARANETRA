class NavigationStateMachine:

    def __init__(self):
        self.state = 'HOLD'

        self.confirm_samples = 3
        self.recovery_samples = 5
        self.reverse_turn_samples = 10

        self.pending_state = None
        self.pending_count = 0

        self.recovery_count = 0
        self.was_holding = True

    def reset_pending(self):
        self.pending_state = None
        self.pending_count = 0

    def confirm(self, candidate, required):
        if self.pending_state == candidate:
            self.pending_count += 1
        else:
            self.pending_state = candidate
            self.pending_count = 1

        if self.pending_count >= required:
            self.state = candidate
            self.reset_pending()
            return True

        return False

    def update(self, candidate, candidate_reason):

        # Invalid or stale sensor data: stop immediately.
        if candidate == 'HOLD':
            self.state = 'HOLD'
            self.was_holding = True
            self.recovery_count = 0
            self.reset_pending()
            return 'HOLD', candidate_reason

        # Emergency stop has priority.
        if candidate == 'STOP':
            self.state = 'STOP'
            self.was_holding = False
            self.recovery_count = 0
            self.reset_pending()
            return 'STOP', candidate_reason

        # No safe direction: stop the current turn immediately.
        if candidate == 'CAUTION':
            self.state = 'CAUTION'
            self.was_holding = False
            self.recovery_count = 0
            self.reset_pending()
            return 'CAUTION', candidate_reason

        # Validate sensors after recovering from HOLD.
        if self.was_holding:
            self.was_holding = False
            self.recovery_count = self.recovery_samples
            self.state = 'RECOVERY'
            self.reset_pending()
            return 'RECOVERY', 'Sensors recovered; validating navigation'

        if self.recovery_count > 0:
            self.recovery_count -= 1
            self.state = 'RECOVERY'
            return 'RECOVERY', 'Waiting for stable sensor readings'

        # BACKWARD has priority over turn-transition handling.
        # Stop the existing movement while confirming the rear escape.
        if candidate == 'BACKWARD':
            if self.state == 'BACKWARD':
                self.reset_pending()
                return 'BACKWARD', candidate_reason

            if self.confirm('BACKWARD', self.confirm_samples):
                return 'BACKWARD', candidate_reason

            self.state = 'CAUTION'
            return (
                'CAUTION',
                'Stopping current movement while confirming rear clearance'
            )

        # A reverse command must stop immediately when no longer requested.
        if self.state == 'BACKWARD':
            self.state = 'CAUTION'
            self.reset_pending()
            return (
                'CAUTION',
                'Reverse decision withdrawn; stopping and reassessing'
            )

        # Prevent rapid reversal between left and right.
        if self.state == 'TURN_LEFT':
            if candidate == 'TURN_RIGHT':
                if self.confirm('TURN_RIGHT', self.reverse_turn_samples):
                    return 'TURN_RIGHT', 'Right turn confirmed after stability check'

                return 'TURN_LEFT', 'Maintaining left turn; checking reversal'

            if candidate == 'TURN_LEFT':
                self.reset_pending()
                return 'TURN_LEFT', candidate_reason

            if candidate == 'FORWARD':
                if self.confirm('FORWARD', self.confirm_samples):
                    return 'FORWARD', 'Forward path confirmed'

                return 'CAUTION', 'Pausing turn while confirming forward path'

        elif self.state == 'TURN_RIGHT':
            if candidate == 'TURN_LEFT':
                if self.confirm('TURN_LEFT', self.reverse_turn_samples):
                    return 'TURN_LEFT', 'Left turn confirmed after stability check'

                return 'TURN_RIGHT', 'Maintaining right turn; checking reversal'

            if candidate == 'TURN_RIGHT':
                self.reset_pending()
                return 'TURN_RIGHT', candidate_reason

            if candidate == 'FORWARD':
                if self.confirm('FORWARD', self.confirm_samples):
                    return 'FORWARD', 'Forward path confirmed'

                return 'CAUTION', 'Pausing turn while confirming forward path'

        # Confirm new movement after HOLD, STOP, CAUTION or RECOVERY.
        if candidate in ('FORWARD', 'TURN_LEFT', 'TURN_RIGHT', 'BACKWARD'):
            if self.confirm(candidate, self.confirm_samples):
                return self.state, candidate_reason

            return self.state, 'Waiting for consecutive decision confirmation'

        return 'HOLD', 'Unknown navigation candidate'
